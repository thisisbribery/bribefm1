// The DX7's tables, by the Deluge's own maths (dsp/dx/math_lut.cpp and EngineMkI.cpp): prints bench/src_dx/dx_tables.h
#include <cmath>
#include <cstdint>
#include <cstdio>
struct E { int32_t exp2tab[2048], tanhtab[2048], sintab[2048], freq_lut[1025]; } e; E* dxEngine = &e;
#define EXP2_N_SAMPLES 1024
#define TANH_N_SAMPLES 1024
#define SIN_N_SAMPLES 1024
#define FREQ_N_SAMPLES 1024
#define FREQ_LG_N_SAMPLES 10
#define SIN_DELTA
using std::exp2;
#include "luts.inc"
template <class T> void out(const char* t, const char* n, const T* v, int c) { printf("static const %s %s[%d] = {\n", t, n, c); for (int i = 0; i < c; i++) printf("%d,%s", (int)v[i], i % 16 == 15 ? "\n" : ""); printf("};\n"); }
int main() {
	exp2_init(e.exp2tab); tanh_init(e.tanhtab); sin_init(e.sintab); freq_lut_init(e.freq_lut, 44100);
	uint16_t l[2048], x[1024];
	for (int i = 0; i < 1024; i++) { float bits = 1024, x1 = sin(((0.5 + i) / bits) * M_PI / 2.0); l[i] = l[2047 - i] = (uint16_t)round(-1024 * log2(x1)); float x2 = (pow(2, float(i) / bits) - 1) * 4096; x[1023 - i] = 4096 + (uint16_t)round(x2); }
	printf("#pragma once\n#include <cstdint>\n"); out("uint16_t", "kDxSinLog", l, 2048); out("uint16_t", "kDxSinExp", x, 1024);
	out("int32_t", "kDxExp2", e.exp2tab, 2048); out("int32_t", "kDxSin", e.sintab, 2048); out("int32_t", "kDxFreq", e.freq_lut, 1025);
}
