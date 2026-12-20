// SPDX-License-Identifier: GPL-3.0-or-later
// The Deluge's TRIBE drum voices on the FM-1: timed one by one from the console (bench), and as a whole kit inside the
// audio interrupt, on either core (tribe). Only integers cross to the C side. host_tribe.cpp gives the Mac's answers.
#include "dsp/drum_synth/tribe.h"
namespace tribe = deluge::dsp::drum_synth::tribe;
#include "tribe_kits.h"
#ifdef TRIBE_HOST
#define BIG
static uint32_t ticks() { return 0; }
#else
#define BIG __attribute__((section(".pool")))
extern "C" uint32_t bribe_ticks(void);
static uint32_t ticks() { return bribe_ticks(); }
#endif
constexpr int kHalf = 128;
constexpr float kRate = 44100.f;
using VoiceMem = tribe::Voice;
BIG static VoiceMem live[8];
BIG static VoiceMem one;
BIG static tribe::Settings liveS[8];
BIG static int32_t chunk[kHalf], chunk1[kHalf];
BIG static float sumL[kHalf], sumR[kHalf], sumSend[kHalf];
extern "C" { BIG int32_t tribe_out[3][kHalf]; } // the kit: left, right, reverb send

static void settingsOf(const KitRow& r, tribe::Settings& s) {
	for (int i = 0; i < 12; i++)
		s.knob[i] = (float)r.knob[i] * (1.f / 127.f);
	s.crush = (float)r.crush * (1.f / 127.f);
	s.punch = r.punch;
}

// ---- one voice, from the main loop
static tribe::Settings oneS;
extern "C" int tribe_kits(void) { return kNumKits; }
extern "C" const char* tribe_name(int kit) { return kKits[kit].name; }
// Ticks: what 0 the first half of a note (start and prepare), 1 two halves after it, 2 four samples as a knob has moved
extern "C" uint32_t tribe_time(int kit, int row, int what) {
	const KitRow& r = kKits[kit].row[row];
	settingsOf(r, oneS);
	uint32_t best = 0xFFFFFFFFu;
	for (int k = 0; k < 15; k++) {
		one.reset();
		one.trigger();
		uint32_t t = ticks();
		one.render(r.kind, oneS, r.inc, kRate, chunk1, kHalf);
		if (what) {
			if (what == 2)
				oneS.knob[tribe::TONE] = 0.3f + 0.02f * (float)k;
			t = ticks();
			one.render(r.kind, oneS, r.inc, kRate, chunk1, what == 2 ? 4 : kHalf);
			if (what == 1)
				one.render(r.kind, oneS, r.inc, kRate, chunk1, kHalf);
		}
		t = ticks() - t;
		best = t < best ? t : best;
	}
	return best;
}

// ---- a kit, from the audio interrupt
static uint32_t cfgKit, cfgPattern, cfgMoving, at, hash, hashed, spent, spentMost, count;
// 16ths, a bit per row, bottom first: KICK SNARE CH OH RIM TOM CLAP CYM
static const uint8_t kBusy[16] = {0x85, 0x00, 0x09, 0x10, 0x47, 0x00, 0x09, 0x20, 0x05, 0x01, 0x09, 0x10, 0x47, 0x00, 0x09, 0x24};
extern "C" void tribe_start(uint32_t kit, uint32_t pattern, uint32_t moving) { // interrupts off, or before the job
	cfgKit = kit < kNumKits ? kit : 0;
	cfgPattern = pattern;
	cfgMoving = moving;
	at = hashed = spent = spentMost = count = 0;
	hash = 2166136261u;
	for (int i = 0; i < 8; i++) {
		live[i].reset();
		settingsOf(kKits[cfgKit].row[i], liveS[i]);
	}
}
constexpr uint32_t kStep = 43; // halves: 16ths at 120
extern "C" void tribe_job(uint32_t) {
	const uint32_t t0 = ticks();
	if (at % kStep == 0) {
		const uint32_t step = at / kStep;
		const uint32_t hits = cfgPattern == 1 ? kBusy[step & 15] : cfgPattern == 2 ? ((step & 1) ? 0u : 255u) : 255u;
		for (int i = 0; i < 8; i++)
			if (hits >> i & 1u)
				live[i].trigger();
	}
	for (uint32_t i = 0; i < cfgMoving && i < 8; i++) { // TONE swept up and down, every half
		if (cfgMoving == 9 && i != (at & 7u))
			continue; // all eight moving, one of them taken each half
		const uint32_t p = at % 200u;
		liveS[i].knob[tribe::TONE] = 0.2f + 0.006f * (float)(p < 100u ? p : 200u - p);
	}
	for (int i = 0; i < kHalf; i++)
		sumL[i] = sumR[i] = sumSend[i] = 0.f;
	for (int v = 0; v < 8; v++) {
		const KitRow& r = kKits[cfgKit].row[v];
		if (live[v].finished() && !(at % kStep == 0))
			continue;
		live[v].render(r.kind, liveS[v], r.inc, kRate, chunk, kHalf);
		const float gl = 0.16f + 0.01f * (float)v, gr = 0.23f - 0.01f * (float)v, gs = 0.05f;
		for (int i = 0; i < kHalf; i++) {
			const float x = (float)chunk[i];
			sumL[i] += x * gl;
			sumR[i] += x * gr;
			sumSend[i] += x * gs;
		}
	}
	for (int i = 0; i < kHalf; i++) {
		const float lim = 2147483392.f;
		const float l = sumL[i], r = sumR[i];
		tribe_out[0][i] = (int32_t)(l > lim ? lim : l < -lim ? -lim : l);
		tribe_out[1][i] = (int32_t)(r > lim ? lim : r < -lim ? -lim : r);
		tribe_out[2][i] = (int32_t)sumSend[i];
	}
	const uint32_t t = ticks() - t0;
	spent += t;
	spentMost = t > spentMost ? t : spentMost;
	count++;
	if (hashed < 700) { // the first two seconds, every sample of all three
		uint32_t h = hash;
		for (int c = 0; c < 3; c++)
			for (int i = 0; i < kHalf; i++)
				h = (h ^ (uint32_t)tribe_out[c][i]) * 16777619u;
		hash = h;
		hashed++;
	}
	at++;
}
extern "C" uint32_t tribe_stat(int k) {
	return k == 0 ? count : k == 1 ? (count ? spent / count : 0) : k == 2 ? spentMost : k == 3 ? hash : hashed;
}
extern "C" void tribe_stat_clear(void) { spent = spentMost = count = 0; }
