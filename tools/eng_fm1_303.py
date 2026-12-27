#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After sync_engines.sh: the 303 as the FM-1 runs it, a part of the voice at a time (bench/eng/open303_fm1.h). The Deluge's
# own loop stays for the filter FM, with the chip's min and max and the decimator a sample at a time.
from pathlib import Path
D = Path("bench/src_eng/dsp/tb303")
def patch(name, *subs):
    s = (D / name).read_text()
    for a, b, n in subs:
        assert s.count(a) == n, (name, a, s.count(a))
        s = s.replace(a, b)
    (D / name).write_text(s)
h = (D / "open303.h").read_text()
a = h.index("		// Each allpass, (c + z^-1) / (1 + c z^-1)"); b = h.index("	void reset() { state = {}; }", a)
h = h[:a] + """		// Each allpass as y = c (x - y1) + x1: one multiply, and an allpass's last output is the next one's last input
		const float in[2] = {x1, x0};
		float out = 0.f;
		for (int32_t p = 0; p < 2; p++) {
			float* const z = state[p];
			float v = in[p];
			for (int32_t s = 0; s < kNumStages; s++) {
				const float y = kCoefs[s][p] * (v - z[s + 1]) + z[s];
				z[s] = v;
				v = y;
			}
			z[kNumStages] = v;
			out += v;
		}
		return 0.5f * out;
	}
	void reset() {
		for (auto& chain : state) {
			for (float& z : chain) {
				z = 0.f;
			}
		}
	}
""" + h[b + len("	void reset() { state = {}; }\n"):]
a = h.index("#if defined(__ARM_NEON) || defined(__ARM_NEON__)\n	std::array<float32x2_t, kNumStages> state{};"); b = h.index("#endif\n", a) + len("#endif\n")
h = h[:a] + "	float state[2][kNumStages + 1] = {}; ///< the later sample's chain, the earlier's: each allpass's last input, then the last output\n" + h[b:]
(D / "open303.h").write_text(h)
patch("open303.h", ("private:\n", "public: // (open303_fm1.h works on their states)\n", 5),
      ("	return std::clamp(x, lo, hi);\n", "	return __builtin_fminf(__builtin_fmaxf(x, lo), hi);\n", 1),
      ("	template <int32_t oversampling>\n	void renderAt(std::span<int32_t> buffer, float gain);\n",
       "	template <int32_t oversampling>\n	void renderAt(std::span<int32_t> buffer, float gain);\n	void renderParts(int32_t* to, int32_t size, float gain); ///< the FM-1's (open303_fm1.h)\n", 1))
patch("open303.cpp",
      ("template <int32_t oversampling>\nvoid Open303::renderAt(", "#include \"eng/open303_fm1.h\"\n\ntemplate <int32_t oversampling>\nvoid Open303::renderAt(", 1),
      ("		if constexpr (oversampling > 1) {\n			if (plain) {\n				renderVoice<mode, oversampling, true>(buffer, gain);\n				return;\n			}\n		}\n		renderVoice<", "		renderVoice<", 1),
      ("	if (oversampling_ == 2) {\n		renderAt<2>", "	if (isZero(controls.filterFm)) {\n		renderParts(buffer.data(), (int32_t)buffer.size(), gain);\n	}\n	else if (oversampling_ == 2) {\n		renderAt<2>", 1))
patch("open303.cpp", ("	float c = std::log(controls.cutoff / c0) / std::log(c1 / c0);", "	constexpr float kLogRange = 2.03208843f; // log(c1 / c0)\n	float c = std::log(controls.cutoff / c0) / kLogRange;", 1))
s = (D / "open303.cpp").read_text() # (what decided for the plain loop goes with it)
a = s.index("	// Plain: what a stock 303 patch uses."); b = s.index("	auto run = [&](auto modeTag) {", a); s = s[:a] + s[b:]
(D / "open303.cpp").write_text(s)
