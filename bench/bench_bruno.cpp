// SPDX-License-Identifier: GPL-3.0-or-later
// The v1.78 BRUNO106 oscillator and IR3109 filter, unchanged, timed on the FM-1 with its float unit on (tools/build.py
// passes -mcpu=r3 -mfprev1). Only integers cross to the C side. host_bruno.cpp prints the same checksums on the Mac.
#include "dsp/drum_synth/bruno106.h"
#include "dsp/filter/bruno106_core.h"
#include "bench_prims.h"
namespace b = deluge::dsp::drum_synth::bruno106;
namespace f = deluge::dsp::filter::bruno106;
constexpr int kVoices = 4;
constexpr int kBlock = 64; // (half the FM-1's own block: RAM is short)
static b::Voice g_v[kVoices];
static f::State g_st[kVoices];
static b::Settings g_s;
static f::Fixed g_fx;
static float g_g1, g_inv;
static float g_buf[kBlock];
static int32_t g_mix[kBlock];
// all: saw, pulse, sub and noise; otherwise the saw alone
extern "C" void bench_bruno_init(int all) {
	for (int i = 0; i < kVoices; i++) {
		g_v[i] = b::Voice{};
		b::trigger(g_v[i], 0.3f, 12345u + i);
		g_st[i] = f::State{};
		g_st[i].seed = 123456789u + i;
	}
	g_s.sawOn = true; g_s.pulseOn = all != 0; g_s.pw = 0.3f;
	g_s.sub = all ? b::subLevel(0.5f) : 0.f; g_s.noise = all ? b::noiseLevel(0.1f) : 0.f;
	g_g1 = f::coefs(0.4f, 0.12f, 0.6f, g_fx, g_inv);
}
static void voice(int v, int part) {
	const uint32_t inc = 4294967u * (5u + v); // ~220 Hz and up, at 44.1 kHz
	if (part & 1)
		b::render(g_v[v], g_s, inc, g_buf, kBlock);
	if (part & 2) {
		f::State st = g_st[v];
		for (int i = 0; i < kBlock; i++)
			g_buf[i] = f::tick(g_buf[i], st, g_g1, g_inv, g_fx);
		g_st[v] = st;
	}
}
// One block of one voice; part 1 oscillator, 2 filter, 3 both
extern "C" uint32_t bench_bruno_block(int part) {
	voice(0, part);
	uint32_t c;
	__builtin_memcpy(&c, &g_buf[kBlock - 1], 4);
	return c;
}
// One block of four different voices, summed to integers as a render would
extern "C" uint32_t bench_bruno_chord(void) {
	for (int i = 0; i < kBlock; i++)
		g_mix[i] = 0;
	for (int v = 0; v < kVoices; v++) {
		voice(v, 3);
		for (int i = 0; i < kBlock; i++)
			g_mix[i] += (int32_t)(g_buf[i] * 8388608.f);
	}
	return (uint32_t)g_mix[kBlock - 1];
}
// Every sample of 100 blocks of the chord, hashed: the same on the Mac when the float unit rounds alike
extern "C" uint32_t bench_bruno_hash(int all) {
	uint32_t h = 2166136261u;
	bench_bruno_init(all);
	for (int n = 0; n < 100; n++) {
		bench_bruno_chord();
		for (int i = 0; i < kBlock; i++)
			h = (h ^ (uint32_t)g_mix[i]) * 16777619u;
	}
	return h;
}
static uint32_t bitsOf(float x) { uint32_t u; __builtin_memcpy(&u, &x, 4); return u; }
extern "C" int32_t bench_bruno_sample(int i) { return g_mix[i]; }
extern "C" uint32_t bench_hard_fmac(uint32_t n) { volatile float a = 0.1f, c = 0.7f; float x = a, y = c; 
	union { uint32_t u; float f; } r; r.u = bp_fmac(n, x, y); return bitsOf(r.f); }
extern "C" uint32_t bench_hard_fdiv(uint32_t n) { volatile float a = 0.1f, c = 0.9f; return bp_fdiv(n, a, c); }
