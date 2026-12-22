// SPDX-License-Identifier: GPL-3.0-only
// Mac tool: writes eng_presets.h (kit rows, synth presets, 303 patches as plain numbers) from the published presets.
// gen_presets <lxr rows> <cyc rows>   (rows as harness/lxrlevels/extract.py prints them)
#define main harness_main
#include "harness_broog.cpp"
#undef main
#include <iostream>
static void row(const char* set, const std::string& line, int kitNo, int rowNo) {
	std::istringstream ss(line); std::string w; std::vector<std::string> t; while (ss >> w) t.push_back(w);
	const size_t n = t.size(); // ... HEX tr cents vol hpf hpfRes lpf + 12 controls, from the end
	const std::string hex = t[n - 19];
	DrumControls c; for (int i = 0; i < 12; i++) c.values[i] = (int32_t)atol(t[n - 12 + i].c_str());
	std::fill(c.values.begin() + 12, c.values.end(), 0);
	Patch p; auto& b = p.bytes(); std::fill(b.begin(), b.end(), 0); const int len = std::min<int>(hex.size() / 2, b.size());
	for (int i = 0; i < len; i++) b[i] = (uint8_t)strtoul(hex.substr(2 * i, 2).c_str(), nullptr, 16);
	p.clampAll(); p.loadedBytes(len);
	if (p.savedBeforeSwitchParams()) drum_synth::clearSwitchSlots(c, p.engine());
	const double hz = 261.6255653 * pow(2.0, atoi(t[n - 18].c_str()) / 12.0 + atoi(t[n - 17].c_str()) / 1200.0);
	printf("\t{\"%s%02d.%d\", 0, {", set, kitNo, rowNo);
	for (auto x : b) printf("%d,", x);
	printf("}, {"); for (auto x : c.values) printf("%d,", x == INT32_MIN ? -2147483647 : x);
	printf("}, %uu, 0, 0, 0, 0},\n", (uint32_t)std::min(hz / 44100.0 * 4294967296.0, 4294967295.0));
}
int main(int argc, char** argv) {
	printf("// Made by bench/eng/gen_presets.cpp from the published presets. Do not edit.\n#pragma once\n");
	printf("struct EngPreset { const char* name; uint8_t filter; uint8_t patch[%zu]; int32_t controls[14]; uint32_t inc; int32_t cutLo, cutHi, res, morph; };\n", sizeof(Patch().bytes()));
	printf("static const EngPreset kEng[] = {\n");
	int count = 0;
	for (auto& c : cases()) {
		Preset p = loadPreset(c.preset);
		for (auto& ps : c.patchSet) if (ps[0] >= 0) p.patch.set(static_cast<Patch::Param>(ps[0]), ps[1]);
		if (p.patch.savedBeforeSwitchParams()) drum_synth::clearSwitchSlots(p.controls, p.patch.engine());
		for (auto& cs : c.ctlSet) if (cs[0] >= 0) p.controls.values[cs[0]] = DrumControls::fromValue(cs[1]);
		const double base = c.cutHz > 0 ? c.cutHz : 30.0 * std::pow(2.0, 9.5 * knob01(p.lpfFreq));
		const int32_t res = (int32_t)((c.resKnob >= 0 ? c.resKnob : knob01(p.lpfRes)) * 536870912.0);
		const int32_t mor = (int32_t)((c.morphKnob >= 0 ? c.morphKnob : knob01(p.lpfMorph)) * 268435455.0);
		printf("\t{\"%s\", %d, {", c.name, 1 + (int)c.kind);
		for (auto x : p.patch.bytes()) printf("%d,", x);
		printf("}, {"); for (auto x : p.controls.values) printf("%d,", x == INT32_MIN ? -2147483647 : x);
		printf("}, %uu, %d, %d, %d, %d},\n", (uint32_t)(c.hz / 44100.0 * 4294967296.0), freqParamFor(base), freqParamFor(base * 2.828), res, mor);
		count++;
	}
	printf("};\nconstexpr int kNumEng = %d;\n", count);
	const char* sets[2] = {"lxr", "cyc"};
	for (int s = 0; s < 2; s++) {
		std::ifstream in(argv[1 + s]); std::string line, last; int kit = -1, r = 0;
		std::vector<std::string> keep; // which kits: the arguments after
		printf("static const EngPreset k%s[] = {\n", s ? "Cyc" : "Lxr");
		int out = 0, kits = 0; const int step = s ? 1 : 3; // every CYCLES kit, every third LXR one
		while (std::getline(in, line)) {
			const std::string name = line.substr(0, line.find(' '));
			if (name != last) { kit++; r = 0; last = name; if (kit % step == 0) kits++; }
			if (kit % step == 0) { row(sets[s], line, kit, r); out++; }
			r++;
		}
		printf("};\nconstexpr int kNum%s = %d; // rows, 8 a kit\n", s ? "Cyc" : "Lxr", out);
	}
	return 0;
}
