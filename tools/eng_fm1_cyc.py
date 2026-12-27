#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_lxr.py: the Cycles drums a sample at a time. The NEON passes go (here they're four lanes done one by one,
# with two Newton steps each for what's one 4 cycle divide), a machine's state stays in registers through its loop, min and
# max are the chip's own, and the output goes straight into eng_raw where the caller wants it before its level.
import re
from pathlib import Path
p = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth" / "cyc.cpp"
s = p.read_text()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (a[:80], s.count(a)); s = s.replace(a, b)
s = s.replace("#if defined(__ARM_NEON)", "#if 0 // (NEON)")
s = s.replace("std::min(", "least(").replace("std::max(", "most(")
s = re.sub(r"std::clamp\((?!static_cast<int)", "within(", s)
r("namespace deluge::dsp::drum_synth::cyc {\n", """extern float* eng_raw; ///< the caller takes the next block as it comes from the engine (set to null once it's there)
namespace deluge::dsp::drum_synth::cyc {
namespace {
template <class T> [[gnu::always_inline]] inline T least(T a, T b) { return b < a ? b : a; }
template <class T> [[gnu::always_inline]] inline T most(T a, T b) { return a < b ? b : a; }
[[gnu::always_inline]] inline float least(float a, float b) { return __builtin_fminf(a, b); }
[[gnu::always_inline]] inline float most(float a, float b) { return __builtin_fmaxf(a, b); }
[[gnu::always_inline]] inline float within(float x, float lo, float hi) { return __builtin_fmaxf(__builtin_fminf(x, hi), lo); }
} // namespace
""")
# a machine's state and the noise in registers: copies, put back at the end
for name, var, part in (("Kik", "k", "kik"), ("Snr", "d", "snr"), ("Metal", "m", "metal"), ("Perc", "d", "perc"), ("Tone", "d", "tone"), ("Vsnr", "d", "vsnr"), ("Clap", "d", "clap")):
    a = s.index("inline void render%s(Voice& v" % name); e = s.index("\n}\n", a); f = s[a:e]
    ref = "	auto& %s = v.s_.%s;\n" % (var, part); assert f.count(ref) == 1, name
    f = f.replace(ref, "	auto %s = v.s_.%s;\n	uint32_t rng = v.common_.rng;\n" % (var, part)).replace("noise(v.common_.rng)", "noise(rng)")
    s = s[:a] + f + "\n	v.s_.%s = %s;\n	v.common_.rng = rng;" % (part, var) + s[e:]
r("	int32_t i = 0;\n	auto one = [&]() {", """	int32_t i = 0;
	if (lane == 0) {
		const float p1 = pow[1], p2 = pow[2], p3 = pow[3];
		float a = anchor;
		for (; i + 4 <= n; i += 4, vals += 4) {
			vals[0] = a;
			vals[1] = a * p1;
			vals[2] = a * p2;
			vals[3] = a * p3;
			a *= pow4;
		}
		anchor = a;
		vals -= i;
	}
	auto one = [&]() {""")
r("	float buf[kChunk] = {};\n", "	float buf[kChunk];\n")
s = re.sub(r"\n\t+std::fill\(amps \+ n, amps \+ roundUp4\(n\), 0\.f\);", "", s)
r("punch(buf, amps, roundUp4(n));", "punch(buf, amps, n);")
r("	const float trim = kLevelTrim[static_cast<size_t>(kind)];\n	const bool driven = settings.drive > 0.f;\n", """	const float trim = kLevelTrim[static_cast<size_t>(kind)];
	const bool driven = settings.drive > 0.f;
""")
r("		output(buf, amps, out, n, trim, p_.driveGain, driven, amplitude, amplitudeIncrement);\n", """		{ // (render()'s 12 dB up, as its amplitude has it)
			const float gain = driven ? trim * p_.driveGain : trim;
			const auto pass = [&](auto shape) __attribute__((always_inline)) {
				int32_t i = 0;
				for (; i + 2 <= n; i += 2) {
					raw[i] = shape(buf[i] * amps[i] * gain) * 4.f;
					raw[i + 1] = shape(buf[i + 1] * amps[i + 1] * gain) * 4.f;
				}
				if (i < n) {
					raw[i] = shape(buf[i] * amps[i] * gain) * 4.f;
				}
			};
			if (driven) {
				pass([](float x) __attribute__((always_inline)) { return driveCurve(x); }); // (never past 1)
			}
			else {
				pass([](float x) __attribute__((always_inline)) { return within(x, -1.f, 1.f); });
			}
			raw += n;
		}
""")
i = s.index("	auto silence = [&]() {"); j = s.index("};\n", i) + 3
s = s[:i] + """	float* const room = raw;
	const int32_t total = numSamples;
	auto silence = [&]() { // the rest of the block
		for (int32_t i = total - numSamples; i < total; i++) {
			room[i] = 0.f;
		}
	};
""" + s[j:]
# (one way out: a caller with no use for the floats gets them added here)
i = s.index("void output(const float* in, const float* amp, int32_t* out"); i = s.index("void output(const float* in, const float* amp, int32_t* out", i + 9)
j = s.index("#endif", i); s = s[:i] + s[j:]
i = s.index("void Voice::renderAdd("); j = s.index("{\n", i)
s = s[:i] + "void Voice::renderRaw(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, float* raw, int32_t numSamples) " + s[j:]
r("		out += n;\n		numSamples -= n;", "		numSamples -= n;")
r("float ampDecaySeconds(Kind kind, float knob, bool punch) {", """void Voice::renderAdd(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                      int32_t numSamples, int32_t& amplitude, int32_t amplitudeIncrement) {
	if (eng_raw != nullptr) {
		renderRaw(kind, settings, phaseIncrement, sampleRate, eng_raw, numSamples);
		eng_raw = nullptr;
		return;
	}
	float own[64];
	renderRaw(kind, settings, phaseIncrement, sampleRate, own, numSamples);
	for (int32_t i = 0; i < numSamples; i++) {
		amplitude += amplitudeIncrement;
		out[i] += static_cast<int32_t>(own[i] * 0.25f * static_cast<float>(amplitude));
	}
}

float ampDecaySeconds(Kind kind, float knob, bool punch) {""")
p.write_text(s)
h = p.with_suffix(".h"); t = h.read_text(); a = "	void renderAdd("; assert t.count(a) == 1
h.write_text(t.replace(a, "	void renderRaw(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, float* raw, int32_t numSamples);\n" + a))
