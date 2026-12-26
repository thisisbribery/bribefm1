// SPDX-License-Identifier: GPL-3.0-only
// The Deluge's LXR, Cyc, BROPHET, BROOG, BRUNO106 and 303 on the FM-1: the speed test before any of them moves in.
// Timed one voice at a time from the console (engt), and as whole layouts on both cores inside the audio interrupt (eng).
// The engines are the Deluge's own source (tools/sync_engines.sh). The Mac builds this file too, for the sound (eng/host).
#include "dsp/drum_synth/broog.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/filter/broog.h"
#include "dsp/filter/brophet.h"
#include "dsp/filter/bruno106.h"
#include "dsp/tb303/open303.h"
#include "eng/eng_303.h"
#include "eng/eng_presets.h"
namespace tribe = deluge::dsp::drum_synth::tribe;
#include "tribe_kits.h"
using namespace deluge::dsp;
#ifdef ENG_HOST
#define BIG
static uint32_t ticks() { return 0; }
#else
#define BIG __attribute__((section(".pool")))
extern "C" uint32_t bribe_ticks(void);
static uint32_t ticks() { return bribe_ticks(); }
#endif
inline void* operator new(__SIZE_TYPE__, void* p, int) noexcept { return p; }
constexpr int kHalf = 128;
uint32_t eng_epoch = 0;   ///< 0: the patches here change with no setup, so every block looks
uint32_t eng_alt = 0;     ///< the FM-1's own ways (tools/eng_fm1_paths.py)
bool eng_reseed = false; ///< a sound check: every note from the same random numbers
extern "C" void eng_set_alt(uint32_t a) { eng_alt = a; }
constexpr int kWords303 = 2 * tb303::wavetables::kNumTables * (tb303::wavetables::kLength + 4);
#ifndef ENG_HOST
BIG static uint32_t tables303[kWords303];
extern const float tb303_scale;
const float tb303_scale = k303Scale;
const int16_t* tb303_tables_at = k303Tables;
BIG float tb303_silence[2052];
#endif

// ---- one synth voice or drum row
struct Slot {
	drum_synth::Voice v;
	drum_synth::Patch patch;
	drum_synth::DrumControls controls;
	filter::Bruno106Filter bruno;
	filter::BrophetFilter brophet;
	filter::BroogFilter broog;
	const EngPreset* p;
	uint32_t inc;
	int32_t cut, env2;
	uint32_t at;
};
BIG static Slot slots[8 + 8 + 1]; // poly, kit, mono
BIG static Slot one;
static tb303::Open303* s303;
BIG static uint64_t mem303[(sizeof(tb303::Open303) + 7) / 8];
BIG static drum_synth::tribe::Voice tribeV[8];
BIG static drum_synth::tribe::Settings tribeS[8];

static void slotStart(Slot& s, const EngPreset& p, uint32_t inc) {
	new (&s.v, 0) drum_synth::Voice{};
	auto& b = s.patch.bytes();
	for (unsigned i = 0; i < sizeof p.patch; i++)
		b[i] = p.patch[i];
	for (int i = 0; i < 14; i++)
		s.controls.values[i] = p.controls[i];
	s.bruno.reset();
	s.brophet.reset();
	s.broog.reset();
	s.p = &p;
	s.inc = inc;
	s.at = 0;
	s.cut = p.cutHi;
	s.env2 = 2147483647;
	s.v.trigger(s.patch);
}
/// The next half, into out (which it clears). The cutoff falls as an envelope would, so the filters always see it move.
static uint32_t slotRender(Slot& s, int32_t* out, int n, int32_t amplitude, bool moving) {
	const EngPreset& p = *s.p;
	for (int i = 0; i < n; i++)
		out[i] = 0;
	if (moving) // knobs moving: two of the engine's controls, a little every half
		for (int k = 0; k < 2; k++)
			s.controls.values[k] = (int32_t)((uint32_t)p.controls[k] + ((s.at & 63u) << 20));
	s.v.setPolyModEnvelope(s.env2);
	uint32_t t = ticks();
	s.v.render(s.patch, s.controls, out, n, s.inc, amplitude, 0);
	t = ticks() - t;
	switch (p.filter) {
	case 1:
		s.bruno.configure(s.cut, p.res, FilterMode::BRUNO106, p.morph, 0);
		s.bruno.doFilter(out, out + n, 1);
		break;
	case 2:
		s.brophet.configure(s.cut, p.res, FilterMode::BROPHET, p.morph, 0);
		s.brophet.doFilter(out, out + n, 1);
		break;
	case 3:
		s.broog.configure(s.cut, p.res, FilterMode::BROOG, p.morph, 0);
		s.broog.doFilter(out, out + n, 1);
		break;
	}
	drum_synth::broog::filterFm.numSamples = 0;
	if (p.filter) {
		s.cut -= (s.cut - p.cutLo) >> 7;
		s.env2 -= (s.env2 >> 7) + (1 << 22);
	}
	s.at++;
	return t; // the engine's own part
}

static float asFloat(uint32_t u) {
	float f;
	__builtin_memcpy(&f, &u, 4);
	return f;
}
static void controls303(int i, uint32_t at, tb303::Controls& c) {
	const Eng303& e = k303[i];
	float* const to[13] = {&c.cutoff, &c.resonance, &c.envMod, &c.decay, &c.accent, &c.waveform, &c.slideTime,
	                       &c.ampDecay, &c.ampSustain, &c.drive, &c.accentDecay, &c.softAttack, &c.tracking};
	for (int k = 0; k < 13; k++)
		*to[k] = asFloat(e.f[k]);
	c.filterFm = asFloat(k303Fm[i]);
	c.filterMode = (tb303::FilterMode)e.mode;
	c.sweepSpeed = (tb303::SweepSpeed)e.sweep;
	c.accentSweep = e.accentSweep;
	c.hiResonance = e.hi;
	c.fishRange = e.fish;
	c.muffler = (tb303::Muffler)e.muffler;
	c.oversampling = e.over;
	if (e.moving)
		c.cutoff = 400.f + 12.f * (float)(at % 128u);
}
static void start303() {
	s303 = new (mem303, 0) tb303::Open303();
	tb303::wavetables::ensureBuilt();
}
// the acid line: note, accent, slide, 16ths of 43 halves
static const int8_t kAcid[16][3] = {{36, 1, 0}, {36, 0, 0}, {48, 0, 1}, {46, 0, 0}, {36, 1, 0}, {-1, 0, 0}, {39, 0, 1}, {41, 0, 0},
                                    {36, 0, 0}, {43, 1, 1}, {41, 0, 0}, {36, 0, 0}, {48, 1, 0}, {-1, 0, 0}, {34, 0, 1}, {36, 0, 0}};
constexpr uint32_t kStep = 43;
static void render303(int i, uint32_t at, int32_t* out, int n) {
	const uint32_t step = at / kStep, in = at % kStep;
	const int8_t* now = kAcid[step & 15];
	if (in == 0 && now[0] >= 0)
		s303->noteOn(now[0], now[1] ? 110 : 80);
	if (in == 1 && step && kAcid[(step - 1) & 15][2])
		s303->noteOff(kAcid[(step - 1) & 15][0]);
	if (in == kStep / 2 && now[0] >= 0 && !now[2])
		s303->noteOff(now[0]);
	tb303::Controls c;
	controls303(i, at, c);
	s303->setControls(c);
	s303->setPitchOffset(0.f);
	for (int k = 0; k < n; k++)
		out[k] = 0;
	s303->render(std::span<int32_t>(out, n), 4194304.f);
}

// ---- one at a time: the fastest of three runs, half by half
constexpr int kMaxHalves = 256;
BIG static uint32_t halfAll[kMaxHalves], halfEng[kMaxHalves];
BIG static int32_t chunk1[kHalf];
static const EngPreset& preset(int set, int i) { return set == 0 ? kEng[i] : set == 1 ? kLxr[i] : kCyc[i]; }
extern "C" int eng_count(int set) { return set == 0 ? kNumEng : set == 1 ? kNumLxr : set == 2 ? kNumCyc : set == 3 ? kNum303 : 0; }
extern "C" const char* eng_name(int set, int i) { return set == 3 ? k303[i].name : preset(set, i).name; }
static void oneStart(int set, int i) {
	if (set == 3)
		start303();
	else
		slotStart(one, preset(set, i), preset(set, i).inc);
}
static uint32_t oneNext(int set, int i, int h, bool moving) {
	if (set == 3) {
		render303(i, (uint32_t)h, chunk1, kHalf);
		return 0;
	}
	return slotRender(one, chunk1, kHalf, (1 << 27) - 1, moving);
}
/// out: 0 first half, 1 mean, 2 worst after the first, 3 mean of the engine alone, 4 halves until it finished (all ticks)
extern "C" void eng_time(int set, int i, int halves, int moving, uint32_t* out, void (*feed)(void)) {
	halves = halves > kMaxHalves ? kMaxHalves : halves;
	int until = halves;
	for (int run = 0; run < 3; run++) {
		oneStart(set, i);
		for (int h = 0; h < halves; h++) {
			uint32_t t = ticks();
			const uint32_t e = oneNext(set, i, h, moving != 0);
			t = ticks() - t;
			halfAll[h] = run && halfAll[h] < t ? halfAll[h] : t;
			halfEng[h] = run && halfEng[h] < e ? halfEng[h] : e;
			if (set != 3 && set != 0 && one.v.finished()) {
				until = h + 1;
				break;
			}
		}
		if (feed)
			feed();
	}
	uint32_t sum = 0, sumE = 0, most = 0;
	for (int h = 0; h < until; h++) {
		sum += halfAll[h];
		sumE += halfEng[h];
		if (h && halfAll[h] > most)
			most = halfAll[h];
	}
	out[0] = halfAll[0];
	out[1] = sum / (uint32_t)until;
	out[2] = most;
	out[3] = sumE / (uint32_t)until;
	out[4] = (uint32_t)until;
}
/// The sound: half number h of a preset, 128 samples
extern "C" const int32_t* eng_sound(int set, int i, int h) {
	new (&one.broog, 0) filter::BroogFilter();
	oneStart(set, i);
	eng_reseed = true;
	for (int k = 0; k <= h; k++) {
		oneNext(set, i, k, false);
		eng_reseed = false;
	}
	return chunk1;
}
/// The 303's tables from the flash (0) or a copy in RAM (1)
extern "C" void eng_tables(int ram) {
#ifndef ENG_HOST
	if (ram)
		for (int i = 0; i < kWords303; i++)
			tables303[i] = k303Tables[i];
	tb303_tables_at = ram ? (const int16_t*)tables303 : k303Tables;
#endif
}
extern "C" uint32_t eng_size(int k) { return k == 0 ? sizeof(drum_synth::Voice) : k == 1 ? sizeof(Slot) : k == 2 ? sizeof(tb303::Open303) : 0; }

// ---- whole layouts, from the audio interrupt: each part has its core
// cfg: 0 poly preset (kEng), 1 poly notes, 2 poly core, 3 kit set (0 none, 1 LXR, 2 Cyc, 3 TRIBE), 4 kit number,
//      5 pattern (1 groove, 2 all eight every 8th, 3 all eight every 16th), 6 kit core, 7 303 patch + 1 (0 none), 8 303 core,
//      9 mono preset + 1 (0 none), 10 mono core, 11 knobs moving
constexpr int kCfg = 12;
static uint32_t cfg[kCfg], at[2], spent[2], spentMost[2], count[2];
BIG static int32_t chunk[2][kHalf];
BIG static float mix[2][3][kHalf];
extern "C" { BIG int32_t tribe_out[2][3][kHalf]; BIG int32_t eng_out0[2][2][kHalf]; }
static uint32_t outBack;
extern "C" void eng_buffers(uint32_t back) { outBack = back; }
static const uint8_t kBusy[16] = {0x85, 0x00, 0x09, 0x10, 0x47, 0x00, 0x09, 0x20, 0x05, 0x01, 0x09, 0x10, 0x47, 0x00, 0x09, 0x24};
static const uint8_t kChord[8] = {0, 3, 7, 10, 12, 15, 19, 22};
extern "C" void eng_start(const uint32_t* c) {
	for (int i = 0; i < kCfg; i++)
		cfg[i] = c[i];
	for (int k = 0; k < 2; k++)
		at[k] = spent[k] = spentMost[k] = count[k] = 0;
	start303();
	for (int i = 0; i < 8; i++) {
		tribeV[i].reset();
		const KitRow& r = kKits[cfg[4] % kNumKits].row[i];
		for (int k = 0; k < 12; k++)
			tribeS[i].knob[k] = (float)r.knob[k] * (1.f / 127.f);
		tribeS[i].crush = (float)r.crush * (1.f / 127.f);
		tribeS[i].punch = r.punch;
		slots[8 + i].p = nullptr;
	}
}
static void add(int core, const int32_t* x, float l, float r, float s) {
	float *ml = mix[core][0], *mr = mix[core][1], *ms = mix[core][2];
	for (int i = 0; i < kHalf; i++) {
		const float v = (float)x[i];
		ml[i] += v * l;
		mr[i] += v * r;
		ms[i] += v * s;
	}
}
extern "C" void eng_job(uint32_t core) {
	const uint32_t t0 = ticks();
	const uint32_t h = at[core];
	int32_t* const x = chunk[core];
	const bool moving = cfg[11] != 0;
	for (int c = 0; c < 3; c++)
		for (int i = 0; i < kHalf; i++)
			mix[core][c][i] = 0.f;
	if (cfg[1] && cfg[2] == core) { // a chord, struck again every two beats
		const EngPreset& p = kEng[cfg[0] % kNumEng];
		for (uint32_t v = 0; v < cfg[1] && v < 8; v++) {
			if (h % (kStep * 8) == 0) {
				float inc = (float)p.inc;
				for (int k = 0; k < kChord[v]; k++)
					inc *= 1.0594631f;
				slotStart(slots[v], p, (uint32_t)inc);
			}
			slotRender(slots[v], x, kHalf, 1 << 24, moving);
			add(core, x, 1.f, 0.f, 0.f);
		}
	}
	if (cfg[3] && cfg[6] == core) {
		const uint32_t hits = h % kStep ? 0u : cfg[5] == 1 ? kBusy[(h / kStep) & 15] : cfg[5] == 2 && (h / kStep & 1) ? 0u : 255u;
		for (int i = 0; i < 8; i++) {
			const float gl = 0.16f + 0.01f * (float)i, gr = 0.23f - 0.01f * (float)i;
			if (cfg[3] == 3) {
				const KitRow& r = kKits[cfg[4] % kNumKits].row[i];
				if (hits >> i & 1u)
					tribeV[i].trigger();
				else if (tribeV[i].finished())
					continue;
				tribeV[i].render(r.kind, tribeS[i], r.inc, 44100.f, x, kHalf);
				add(core, x, gl, gr, 0.05f);
				continue;
			}
			Slot& s = slots[8 + i];
			const int n = cfg[3] == 1 ? kNumLxr : kNumCyc;
			if (hits >> i & 1u) {
				const EngPreset& p = (cfg[3] == 1 ? kLxr : kCyc)[(cfg[4] * 8 + i) % n];
				slotStart(s, p, p.inc);
			}
			else if (!s.p || s.v.finished())
				continue;
			slotRender(s, x, kHalf, 1 << 26, moving);
			add(core, x, gl, gr, 0.05f);
		}
	}
	if (cfg[7] && cfg[8] == core) {
		render303((int)cfg[7] - 1, h, x, kHalf);
		add(core, x, 0.f, 0.5f, 0.f);
	}
	if (cfg[9] && cfg[10] == core) {
		const EngPreset& p = kEng[(cfg[9] - 1) % kNumEng];
		if (h % (kStep * 2) == 0)
			slotStart(slots[16], p, p.inc);
		slotRender(slots[16], x, kHalf, 1 << 26, moving);
		add(core, x, 0.f, 0.5f, 0.f);
	}
	for (int c = 0; c < (core ? 3 : 2); c++) {
		int32_t* o = core ? tribe_out[outBack][c] : eng_out0[outBack][c];
		for (int i = 0; i < kHalf; i++) {
			const float lim = 2147483392.f, v = mix[core][c][i];
			o[i] = (int32_t)(v > lim ? lim : v < -lim ? -lim : v);
		}
	}
	at[core] = h + 1;
	const uint32_t t = ticks() - t0;
	spent[core] += t;
	spentMost[core] = t > spentMost[core] ? t : spentMost[core];
	count[core]++;
}
extern "C" uint32_t eng_stat(int core, int k) { return k == 0 ? count[core] : k == 1 ? (count[core] ? spent[core] / count[core] : 0) : spentMost[core]; }
extern "C" void eng_stat_clear(void) { for (int k = 0; k < 2; k++) spent[k] = spentMost[k] = count[k] = 0; }
#ifndef ENG_HOST // (the TRIBE bench's names, for the console lines the two share)
extern "C" {
int tribe_kits(void) { return 0; }
const char* tribe_name(int) { return ""; }
uint32_t tribe_time(int, int, int) { return 0; }
void tribe_start(uint32_t, uint32_t, uint32_t) {}
void tribe_job(uint32_t) {}
uint32_t tribe_stat(int) { return 0; }
void tribe_stat_clear(void) {}
}
#endif
