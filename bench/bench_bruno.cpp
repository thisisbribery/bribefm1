// SPDX-License-Identifier: GPL-3.0-or-later
// Step 0 bench: the v1.78 BRUNO106 oscillator and IR3109 filter, unchanged, compiled for the FM-1 (soft float).
#include "dsp/drum_synth/bruno106.h"
#include "dsp/filter/bruno106_core.h"
namespace b = deluge::dsp::drum_synth::bruno106;
namespace f = deluge::dsp::filter::bruno106;
static b::Voice g_v;
static b::Settings g_s;
static f::State g_st;
static f::Fixed g_fx;
static float g_g1, g_inv;
static float g_buf[128];
extern "C" void bench_bruno_init(void) {
	g_v = b::Voice{};
	b::trigger(g_v, 0.3f, 12345u);
	g_s.sawOn = true; g_s.pulseOn = true; g_s.pw = 0.3f; g_s.sub = b::subLevel(0.5f); g_s.noise = b::noiseLevel(0.1f);
	g_st = f::State{}; g_st.seed = 123456789u;
	g_g1 = f::coefs(0.4f, 0.12f, 0.6f, g_fx, g_inv);
}
// One 128-sample block; part 1 oscillator, 2 filter, 3 both. Returns a checksum so nothing is optimised away.
extern "C" uint32_t bench_bruno_block(int part) {
	const uint32_t inc = 4294967u * 5u; // ~220 Hz at 44.1 kHz
	if (part & 1)
		b::render(g_v, g_s, inc, g_buf, 128);
	if (part & 2)
		for (int i = 0; i < 128; i++)
			g_buf[i] = f::tick(g_buf[i], g_st, g_g1, g_inv, g_fx);
	uint32_t c;
	__builtin_memcpy(&c, &g_buf[127], 4);
	return c;
}
