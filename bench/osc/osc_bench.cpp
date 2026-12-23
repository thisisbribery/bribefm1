// SPDX-License-Identifier: GPL-3.0-only
// BRIBERSAW and the DX7 bare on the FM-1, before either moves in: what a voice costs, 64 frames a half (console: osct)
#include "../../bribe/saws.h"
#include "engine.h"
#include "math_lut.h"
#include "dx_presets.h"
#include "dx_tables.h"
#ifdef ENG_HOST
#define BIG
#define HOT
static uint32_t ticks() { return 0; }
#else
#define BIG __attribute__((section(".pool")))
extern "C" uint32_t bribe_ticks(void);
void operator delete(void*) noexcept {}
static uint32_t ticks() { return bribe_ticks(); }
#endif
inline void* operator new(__SIZE_TYPE__, void* p, int) noexcept { return p; }
extern "C" void neon_fm_kernel(const int32_t*, const int32_t*, int32_t*, int, int32_t, int32_t, int32_t, int32_t) {}
static uint32_t noise = 1;
int32_t getNoise() { noise = noise * 1664525u + 1013904223u; return (int32_t)noise; }
BIG static uint64_t memEngine[(sizeof(DxEngine) + 7) / 8], memPatch[(sizeof(DxPatch) + 7) / 8], memVoice[(sizeof(DxVoice) + 7) / 8];
DxEngine* dxEngine;
static fm1::Saws saws;
struct SawCase { const char* name; float hz; int density; int32_t wave; int shape, width, sub; int32_t shift; };
static const SawCase kSaws[] = {
    {"saw1.110", 110, 1, 0, 0, 0, 0, 0},           {"saw5.220", 220, 5, 0, 0, 0, 0, 0},
    {"saw9.110", 110, 9, 0, 0, 0, 0, 0},           {"saw9.440", 440, 9, 0, 0, 0, 0, 0},
    {"saw9.1760", 1760, 9, 0, 0, 0, 0, 0},         {"saw9.440.wide.sub", 440, 9, 0, 0, 30, 25, 0},
    {"saw9.440.wide.sub.shape", 440, 9, 0, 1, 30, 25, 0}, {"saw9.440.shift3oct", 440, 9, 0, 0, 0, 0, 11863284},
    {"saw9.440.everything", 440, 9, 0, 1, 30, 25, 6000000}};
constexpr int kNumSaws = sizeof kSaws / sizeof *kSaws, kNumDx = sizeof kDx / sizeof *kDx;
extern "C" int osc_count(void) { return kNumSaws + 2 * kNumDx; }
extern "C" const char* osc_name(int i) { return i < kNumSaws ? kSaws[i].name : kDx[(i - kNumSaws) % kNumDx].name; }
static int32_t outL[64], outR[64];
static void start(int i) {
	noise = 12345;
	if (i < kNumSaws) { uint32_t p[9]; for (uint32_t& x : p) x = (uint32_t)getNoise(); saws.start(p, (uint32_t)getNoise()); return; }
	i -= kNumSaws;
	DxPatch* patch = new (memPatch, 0) DxPatch(); __builtin_memcpy(patch->params, kDx[i % kNumDx].patch, 156);
	patch->lfo_phase = 0; patch->lfo_value = 0; patch->setEngineMode(i >= kNumDx ? 2 : 0, false);
	DxVoice* v = new (memVoice, 0) DxVoice(); v->init(*patch, 60, 100);
}
static void next(int i) {
	for (int k = 0; k < 64; k++) outL[k] = outR[k] = 0;
	if (i < kNumSaws) {
		const SawCase& c = kSaws[i];
		const fm1::SawSettings s{(uint32_t)(c.hz * (4294967296.f / 44100.f)), c.wave, c.shape ? 0x40000000u : 0u, c.shift, c.density, c.width, c.sub, true};
		static float fl[64], fr[64]; for (int k = 0; k < 64; k++) fl[k] = fr[k] = 0.f;
		saws.render(fl, c.width ? fr : nullptr, 64, s, 1 << 27, 100);
		for (int k = 0; k < 64; k++) outL[k] = (int32_t)fl[k], outR[k] = (int32_t)fr[k];
		return;
	}
	DxPatch* patch = (DxPatch*)memPatch; DxVoice* v = (DxVoice*)memVoice; const DxVoiceCtrl ctrl;
	patch->computeLfo(64);
	v->compute(outL, 64, 0, patch, &ctrl);
}
extern "C" void osc_boot(void) {
	dxEngine = new (memEngine, 0) DxEngine();
	dxEngine->exp2tab = kDxExp2; dxEngine->freq_lut = kDxFreq; dxEngine->tanhtab = nullptr;
	for (int i = 0; i < 2048; i++) dxEngine->sintab[i] = kDxSin[i];
}
/// Ticks of 24 MHz: the note's start, a half's mean and the worst, over 200 halves, each the best of 3 runs
extern "C" void osc_time(int i, uint32_t* out, void (*feed)(void)) {
	static uint16_t best[200]; uint32_t begin = 0xFFFFFFFF, sum = 0, most = 0;
	for (int run = 0; run < 3; run++) {
		uint32_t t = ticks(); start(i); t = ticks() - t; if (t < begin) begin = t;
		for (int h = 0; h < 200; h++) { t = ticks(); next(i); t = ticks() - t; if (t > 65535) t = 65535; if (!run || t < best[h]) best[h] = (uint16_t)t; }
		if (feed) feed();
	}
	for (int h = 0; h < 200; h++) { sum += best[h]; if (best[h] > most) most = best[h]; }
	out[0] = begin, out[1] = sum / 200u, out[2] = most;
}
/// The sound: half h of a note
extern "C" const int32_t* osc_sound(int i, int h) { start(i); for (int k = 0; k <= h; k++) next(i); return outL; }
#ifdef ENG_HOST
#include <cstdio>
#include <cstdlib>
int main(int argc, char** argv) { osc_boot(); for (int a = 1; a + 1 < argc; a += 2) { const int32_t* x = osc_sound(atoi(argv[a]), atoi(argv[a + 1])); printf("%s ", osc_name(atoi(argv[a]))); for (int i = 0; i < 64; i++) printf("%08x", (unsigned)x[i]); printf("\n"); } }
#endif
