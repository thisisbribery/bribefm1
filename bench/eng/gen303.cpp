// SPDX-License-Identifier: GPL-3.0-only
// Mac tool: the 303's wave tables as its own builder makes them, and the bench patches' Controls -> eng_303.h
#define main render_main
#include "harness_303.cpp"
#undef main
template <class T> static uint32_t bits(T x) { uint32_t u = 0; memcpy(&u, &x, sizeof x); return u; }
int main() {
	printf("// Made by bench/eng/gen303.cpp. Do not edit.\n#pragma once\n");
	wavetables::ensureBuilt();
	printf("constexpr int k303Sounding = 10; // (the two highest tables of each wave are silence)\n");
	float top = 0;
	for (int w = 0; w < 2; w++) for (int t = 0; t < 10; t++) for (int i = 0; i < wavetables::kLength + 4; i++) top = std::max(top, std::fabs(wavetables::get((wavetables::Wave)w, t)[i]));
	const float scale = top / 32767.f;
	printf("constexpr float k303Scale = %.9gf; // of a table's 16 bit step\nstatic const int16_t k303Tables[2 * 12328] = { // (a wave: four tables of 2048 points and 4 more, two of 1024, four of 512)\n", scale);
	int n = 0;
	for (int w = 0; w < 2; w++) for (int t = 0; t < 10; t++) { const float* p = wavetables::get((wavetables::Wave)w, t);
		const int step = t < 4 ? 1 : t < 6 ? 2 : 4; // (few harmonics up there: 64 and 32, then 16 and under)
		for (int i = 0; i < wavetables::kLength + 4 * step; i += step) printf("%d,%s", (int)std::lround(p[i % wavetables::kLength] / scale), ++n % 16 ? "" : "\n"); }
	printf("};\nstruct Eng303 { const char* name; uint32_t f[13]; uint8_t mode, sweep, accentSweep, hi, fish, muffler, over, moving; };\nstatic const Eng303 k303[] = {\n");
	int count = 0;
	for (auto& p : cases()) { Controls c = toControls(p, p.cutoff); printf("\t{\"%s\", {", p.name);
		for (float x : {c.cutoff, c.resonance, c.envMod, c.decay, c.accent, c.waveform, c.slideTime, c.ampDecay, c.ampSustain, c.drive, c.accentDecay, c.softAttack, c.tracking}) printf("0x%xu,", bits(x));
		printf("}, %d,%d,%d,%d,%d,%d,%d,%d},\n", (int)c.filterMode, (int)c.sweepSpeed, c.accentSweep, c.hiResonance, c.fishRange, (int)c.muffler, (int)c.oversampling, p.cutoffSweep); count++; }
	printf("};\nstatic const uint32_t k303Fm[] = {"); for (auto& p : cases()) printf("0x%xu,", bits(toControls(p, p.cutoff).filterFm));
	printf("};\nconstexpr int kNum303 = %d;\n", count);
}
