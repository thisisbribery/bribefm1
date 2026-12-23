// The Deluge's BRIBERSAW against bench/osc/saws.cpp, on the Mac
#include "dsp/oscillators/bribersaw.h"
#include "../../bribe/saws.h"
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
int main() {
	std::mt19937 g(5); double worstAll = -999; int bad = 0, count = 0;
	for (int t = 0; t < 1500; t++) {
		auto rnd = [&](int a, int b) { return a + (int)(g() % (unsigned)(b - a + 1)); };
		const int kind = t % 6; // plain, shape, stereo, shift, everything, high notes
		double hz = 32.7 * pow(2, rnd(0, kind == 5 ? 96 : 72) / 12.);
		deluge::dsp::Bribersaw::Settings s{(uint32_t)(hz / 44100 * 4294967296.), (int32_t)(rnd(0, 1000) / 1000. * 2147483647. - 1073741824.), kind == 1 || kind == 4 ? (uint32_t)rnd(0, 0x7fffffff) : 0u,
		    kind == 3 || kind == 4 ? rnd(200000, 11863284) : 0, rnd(1, 9), kind == 2 || kind == 4 ? rnd(1, 50) : 0, rnd(0, 1) ? rnd(1, 50) : 0, (bool)rnd(0, 1)};
		struct Peek { uint32_t p[9], sub; }; deluge::dsp::Bribersaw a; a.start(0xFFFFFFFF, false); Peek p; memcpy(&p, &a, sizeof p);
		fm1::Saws b; b.start(p.p, p.sub); fm1::SawSettings f{s.phaseIncrement, s.waveIndex, s.pulseWidth, s.shift, s.density, s.width, s.subLevel, s.subSquare};
		double e = 0, d = 0;
		for (int h = 0; h < 60; h++) {
			alignas(16) int32_t al[64] = {}, ar[64] = {}; float bl[64] = {}, br[64] = {}; const int amp = 1 << 28, st = h % 3 ? 100000 : -100000;
			a.render(al, ar, 64, s, amp, st, true); b.render(bl, br, 64, f, amp, st);
			if (!(s.width > 0)) memcpy(ar, al, sizeof ar);
			for (int i = 0; i < 64; i++) e += (double)al[i] * al[i] + (double)ar[i] * ar[i], d += pow((double)al[i] - bl[i], 2) + pow((double)ar[i] - br[i], 2);
		}
		const double r = 10 * log10(d / e + 1e-30); count++;
		if (r > -80) { if (bad++ < 12) printf("kind %d hz %.0f saws %d wave %d shape %x shift %d width %d sub %d: %.1f dB\n", kind, hz, s.density, s.waveIndex, s.pulseWidth, s.shift, s.width, s.subLevel, r); }
		if (r > worstAll) worstAll = r;
	}
	printf("%d cases, %d above -80 dB, worst %.1f dB\n", count, bad, worstAll);
}
