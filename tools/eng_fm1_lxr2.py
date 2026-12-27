#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_lxr.py: the LXR drums with fewer steps, the same sound. What holds for a block (the mod oscs, the noise and its
# filter, the levels) is done a block at a time, and only the osc whose pitch falls goes from tick to tick; the mix, the decay
# and the level are one pass in float, straight into the block.
from pathlib import Path
d = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth"
p = d / "drum_synth.cpp"
s = p.read_text()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (a[:80], s.count(a)); s = s.replace(a, b)

# Most blocks bring the controls the last one did: told in half the steps
r("	if (settingsValid_ && eng_epoch && eng_epoch == epochWas_ && controls.values == rawControls_) {\n		return;\n	}\n", """	if (settingsValid_ && eng_epoch && eng_epoch == epochWas_) {
		static_assert(DrumControls::NUM_SLOTS % 7 == 0);
		const int32_t *a = controls.values.data(), *b = rawControls_.data();
		int32_t moved = 0;
		for (int32_t i = 0; i < DrumControls::NUM_SLOTS; i += 7, a += 7, b += 7) {
			moved |= (a[0] ^ b[0]) | (a[1] ^ b[1]) | (a[2] ^ b[2]) | (a[3] ^ b[3]) | (a[4] ^ b[4]) | (a[5] ^ b[5]) | (a[6] ^ b[6]);
		}
		if (moved == 0) {
			return;
		}
	}
""")
# The LXR past the other engines' questions
a = s.index("	updateSettings(patch, controls);\n	if (isBrophet(settings_.engine)) {"); b = s.index("	if (pendingTrigger_) {\n		pendingTrigger_ = false;\n		startLxr();", a)
body = s[a:b]
head = "	updateSettings(patch, controls);\n"
body = body[len(head):]
up = "	amplitude <<= 2;\n	amplitudeIncrement <<= 2;\n"
assert body.count(up) == 1
body = body.replace(up, up.replace("\t", "\t\t"))
s = s[:a] + head + "	if (isLxr(settings_.engine)) {\n		amplitude <<= 2; // (as the drum engines' below)\n		amplitudeIncrement <<= 2;\n	}\n	else {\n" + body + "	}\n" + s[b:]

# The waves two samples a turn rather than four: half the code, for two cycles a sample
r("""		for (; left >= 4; left -= 4, out += 4, by += FM ? 4 : 0) {
			one(0);
			one(1);
			one(2);
			one(3);
		}
		for (; left > 0; left--, out++, by += FM ? 1 : 0) {
			one(0);
		}
""", """		for (; left >= 2; left -= 2, out += 2, by += FM ? 2 : 0) {
			one(0);
			one(1);
		}
		if (left > 0) {
			one(0);
		}
""")
# The control tick: all that only a setting or the pitch moves, once until one does
r("void Voice::controlTick(uint32_t basePhaseIncrement) {", "void Voice::controlTick(uint32_t basePhaseIncrement, bool all) {")
r("""	const float base = static_cast<float>(basePhaseIncrement);
	main_.phaseIncrement = toPhaseIncrement(base * pitchMod);
	// The LXR's wavetable carriers get four times the FM depth of its sine
	const float carrierDepth = (s.oscWave == Wave::SINE) ? 1.f : 4.f;
""", """	const float base = static_cast<float>(basePhaseIncrement);
	main_.phaseIncrement = toPhaseIncrement(base * pitchMod);
	// The LXR's wavetable carriers get four times the FM depth of its sine
	const float carrierDepth = (s.oscWave == Wave::SINE) ? 1.f : 4.f;
	if (!all) {
		if (s.engine == Engine::DRUM && !s.mixMode) {
			fmDepth_ = toQ31(s.fmAmount * s.fmAmount * envelope * carrierDepth / 8);
		}
		return;
	}
""")
a = s.index("		// Let the filter state settle to true zero rather than drifting into denormals\n"); b = s.index("		break;\n", a)
s = s[:a] + s[b:]

# The snare's noise and its filter
a = s.index("/// The snare's noise through its state variable filter"); b = s.index("void Voice::render(const Patch& patch, const DrumControls& controls, int32_t* buffer", a)
s = s[:a] + """/// The snare's noise through its state variable filter (Zavalishin, "The Art of VA Filter Design"), no further than 1.
/// from: the noise, when it's there already
void Voice::lxrNoisy(const int32_t* from, float* out, int32_t n) {
	const Settings& s = settings_;
	if (from != nullptr) { // a held value at a time
		const uint32_t inc = noise_.phaseIncrement;
		noise_.phaseIncrement = 0;
		while (n > 0) {
			int32_t m = 1;
			while (m < n && from[m] == from[0]) {
				m++;
			}
			noise_.held = from[0];
			lxrNoisy(nullptr, out, m);
			from += m, out += m, n -= m;
		}
		noise_.phaseIncrement = inc;
		return;
	}
	const float a1 = s.filterA1, g = s.filterA2 / a1, gk = g + s.filterK;
	const uint32_t inc = noise_.phaseIncrement;
	uint32_t phase = noise_.phase;
	float held = static_cast<float>(noise_.held) * (1.f / 2147483648.f), s1 = filterState1_, s2 = filterState2_;
	const auto pass = [&](auto pick) __attribute__((always_inline)) {
		for (int32_t i = 0; i < n; i++) {
			const uint32_t was = phase;
			phase += inc;
			if (__builtin_expect(phase < was, 0)) {
				noise_.held = random();
				held = static_cast<float>(noise_.held) * (1.f / 2147483648.f);
			}
			const float high = (held - gk * s1 - s2) * a1;
			const float u = g * high;
			const float band = u + s1;
			s1 = band + u;
			const float w = g * band;
			const float low = w + s2;
			s2 = low + w;
			out[i] = __builtin_fmaxf(__builtin_fminf(pick(high, band, low), 1.f), -1.f);
		}
	};
	switch (s.noiseFilter) {
	case NoiseFilter::LOW_PASS:
		pass([](float, float, float low) __attribute__((always_inline)) { return low; });
		break;
	case NoiseFilter::HIGH_PASS:
		pass([](float high, float, float) __attribute__((always_inline)) { return high; });
		break;
	default:
		pass([](float, float band, float) __attribute__((always_inline)) { return band; });
		break;
	}
	noise_.phase = phase;
	filterState1_ = __builtin_fabsf(s1) < 1e-15f ? 0.f : s1;
	filterState2_ = __builtin_fabsf(s2) < 1e-15f ? 0.f : s2;
}

/// The osc that's heard, from control tick to control tick: its pitch and the depth it's bent by move with them. noise is
/// there already (and then n goes no further than the next tick)
void Voice::lxrMain(uint32_t base, const int32_t* by, const int32_t& depth, int32_t up, int32_t* out, int32_t n) {
	for (;;) {
		const int32_t m = lxrSteady_ ? n : std::min(n, samplesUntilTick_);
		lxrOsc(settings_.oscWave, main_, by, depth, up, out, m);
		samplesUntilTick_ = (samplesUntilTick_ - m) & (kTickSamples - 1);
		n -= m;
		if (n <= 0) {
			return;
		}
		out += m;
		by += by != nullptr ? m : 0;
		lxrTick(base);
	}
}
/// The control tick that's due, if anything still moves
void Voice::lxrTick(uint32_t base) {
	const bool all = stale_ || pitchFor_ != base;
	if (all || !lxrSteady_) {
		const bool snapping = settings_.transientMode == kTransientSnap && snapEnvelope_ > 0;
		controlTick(base, all);
		lxrSteady_ = !snapping && (settings_.engine == Engine::METAL || pitchEnvelope_ == 0.f);
		stale_ = false;
		pitchFor_ = base;
	}
	samplesUntilTick_ = kTickSamples;
}

namespace {
/// The voice's samples at their level, which falls by coef a sample: no further than top
template <class F>
[[gnu::always_inline]] inline void lxrOut(float* __restrict out, int32_t n, float& levelAt, float coef, float top, F x) {
	float level = levelAt;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		out[i] = __builtin_fmaxf(__builtin_fminf(x(i) * level, top), -top);
		level *= coef;
	};
	int32_t i = 0;
	for (; i + 2 <= n; i += 2) {
		one(i);
		one(i + 1);
	}
	if (i < n) {
		one(i);
	}
	levelAt = level;
}
/// Two of them mixed first, each at its own level, no further than 1
template <class T>
[[gnu::noinline]] void lxrMix(float* __restrict out, const int32_t* a, const T* b, float la, float lb, int32_t n, float& level, float coef, float top) {
	lxrOut(out, n, level, coef, top, [&](int32_t i) __attribute__((always_inline)) {
		return __builtin_fmaxf(__builtin_fminf(static_cast<float>(a[i]) * la + static_cast<float>(b[i]) * lb, 1.f), -1.f);
	});
}
} // namespace

/// n samples of the drum (64 at most) into out, four times over (render()'s 12 dB up), at a level that falls by coef a sample
void Voice::lxrBlock(uint32_t base, float* out, int32_t n, float& levelAt, float coef, float topAt) {
	const Settings& s = settings_;
	int32_t a[64], b[64];
	constexpr float kQ31 = 1.f / 2147483648.f;
	const bool own = s.oscWave == Wave::NOISE && (s.engine == Engine::METAL || (s.engine == Engine::DRUM && !s.mixMode)); // (a's a mod's)
	int32_t* const main = own ? reinterpret_cast<int32_t*>(out) : a;
	const bool snare = s.engine == Engine::SNARE, filtered = s.noiseFilter != NoiseFilter::OFF;
	const bool there = !filtered || s.oscWave == Wave::NOISE; // (the snare's noise: drawn with the osc's)
	Osc* noises[3];
	int32_t* to[3];
	int32_t count = 0;
	const auto noise = [&](bool is, Osc& osc, int32_t* into) {
		if (is) {
			noises[count] = &osc, to[count++] = into;
		}
	};
	noise(snare ? modLevel_ != 0 && there : s.modWave == Wave::NOISE, snare ? noise_ : mod_, s.engine == Engine::METAL ? a : b);
	noise(s.engine == Engine::METAL && mod2Level_ != 0 && s.mod2Wave == Wave::NOISE, mod2_, b);
	noise(s.oscWave == Wave::NOISE, main_, main);
	if (count) {
		lxrNoise(noises, to, count, n);
	}
	const float la = static_cast<float>(mainLevel_) * kQ31 * kQ31, lb = static_cast<float>(modLevel_) * kQ31;
	float level = levelAt * 4.f;
	const float top = topAt * 4.f;
	const bool transient = s.transientMode >= kTransientSampleFirst && transientPhase_ < kTransientEnd;
	const int32_t* full = main;
	switch (s.engine) {
	case Engine::DRUM:
		if (s.mixMode) {
			lxrOsc(s.modWave, mod_, nullptr, 0, 0, b, n);
			lxrMain(base, nullptr, 0, 0, a, n);
			if (transient) {
				lxrMix(a, b, mainLevel_, modLevel_, n);
				full = nullptr;
				break;
			}
			lxrMix(out, a, b, la, lb * kQ31, n, level, coef, top);
			levelAt = level * 0.25f;
			return;
		}
		// fmDepth_ is index / 8, and a full-scale mod should move the phase by index cycles: x 2^5 here
		if (fmDepth_ == 0 && s.modWave != Wave::NOISE) { // (it only falls from here)
			mod_.phase += mod_.phaseIncrement * static_cast<uint32_t>(n); // (it's not heard)
		}
		else {
			lxrOsc(s.modWave, mod_, nullptr, 0, 0, b, n);
		}
		lxrMain(base, b, fmDepth_, 5, main, n);
		break;
	case Engine::SNARE: {
		float* const noisy = reinterpret_cast<float*>(b);
		float loud = lb;
		if (modLevel_ == 0) { // (no noise in the mix: skip its osc and filter)
			loud = 0.f;
			std::fill(noisy, noisy + n, 0.f);
		}
		else if (filtered) {
			lxrNoisy(there ? b : nullptr, noisy, n);
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				noisy[i] = static_cast<float>(b[i]) * kQ31;
			}
		}
		lxrMain(base, nullptr, 0, 0, a, n);
		if (transient) {
			for (int32_t i = 0; i < n; i++) {
				const float x = static_cast<float>(a[i]) * la + noisy[i] * loud;
				a[i] = static_cast<int32_t>(__builtin_fmaxf(__builtin_fminf(x, 1.f), -1.f) * 1073741824.f);
			}
			full = nullptr;
			break;
		}
		lxrMix(out, a, noisy, la, loud, n, level, coef, top);
		levelAt = level * 0.25f;
		return;
	}
	default:
		lxrOsc(s.modWave, mod_, nullptr, 0, 0, a, n);
		if (mod2Level_ != 0) { // the two mods sum and clip like the LXR's saturating int16 add
			lxrOsc(s.mod2Wave, mod2_, nullptr, 0, 0, b, n);
			lxrMix(a, b, modLevel_, mod2Level_, n);
			// the sum is q30 and fmDepth_ is index / 8: x 2^6 makes a full-scale mod move the phase by index cycles
			lxrMain(base, a, fmDepth_, 6, main, n);
		}
		else {
			const int32_t depth = multiply_32x32_rshift32(modLevel_, fmDepth_);
			lxrMain(base, a, depth, 6, main, n);
		}
		break;
	}
	const float at = full != nullptr ? kQ31 : 2.f * kQ31; // (q31 or q30)
	const int32_t* x = main;
	if (transient) { // The transient's sample on top, to its end
		const int8_t* const table = drumSynthTransientData[s.transientMode - kTransientSampleFirst];
		const float loud = static_cast<float>(transientLevel_) * (kQ31 / 128.f);
		const uint32_t inc = s.transientPhaseIncrement;
		uint32_t phase = transientPhase_;
		const int32_t m = std::min(n, static_cast<int32_t>((kTransientEnd - 1 - phase) / inc) + 1);
		lxrOut(out, m, level, coef, top, [&](int32_t i) __attribute__((always_inline)) {
			const float t = static_cast<float>(static_cast<int32_t>(table[phase >> 20])) * loud;
			phase += inc;
			return static_cast<float>(x[i]) * at + t;
		});
		transientPhase_ = phase;
		x += m, out += m, n -= m;
	}
	lxrOut(out, n, level, coef, top, [&](int32_t i) __attribute__((always_inline)) { return static_cast<float>(x[i]) * at; });
	levelAt = level * 0.25f;
}

""" + s[b:]

a = s.index("	int32_t room[3][32];\n	float* raw = numSamples <= 64 ? eng_raw : nullptr;"); b = s.index("	if (plain) {\n		return;\n	}\n	lxrLevel_ = level;", a)
s = s[:a] + """	float* raw = numSamples <= 64 ? eng_raw : nullptr;
	eng_raw = nullptr;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	float own[64];
	while (remaining > 0) {
		if (samplesUntilTick_ <= 0) {
			if (lxrSteady_ && !stale_ && pitchFor_ == basePhaseIncrement) {
				samplesUntilTick_ = kTickSamples;
			}
			else {
				lxrTick(basePhaseIncrement);
			}
		}
		// To the end of the block, or to the next tick when that moves more than the osc that's heard
		const bool held = !stale_ && pitchFor_ == basePhaseIncrement;
		if (!held) {
			lxrSteady_ = false;
		}
		const int32_t n = std::min(remaining, held && (lxrSteady_ || settings_.oscWave != Wave::NOISE) ? 64 : samplesUntilTick_);
		remaining -= n;
		float* const x = raw != nullptr ? raw : own;
		lxrBlock(basePhaseIncrement, x, n, level, coef, driven ? 1e9f : top);
		if (driven) { // cyc::driveCurve(), x (27 + x^2) / (27 + 9 x^2), four times over
			const float by = gain * 0.25f;
			for (int32_t i = 0; i < n; i++) {
				const float y = __builtin_fmaxf(__builtin_fminf(x[i] * by, 3.f), -3.f);
				x[i] = y * (4.f / 9.f + (32.f / 3.f) / (y * y + 3.f));
			}
		}
		if (raw != nullptr) {
			raw += n;
			continue;
		}
		for (int32_t i = 0; i < n; i++) {
			amplitude += amplitudeIncrement;
			out[i] += static_cast<int32_t>(x[i] * 0.25f * static_cast<float>(amplitude));
		}
		out += n;
	}
""" + s[b:]
p.write_text(s)

p = d / "drum_synth.h"
s = p.read_text()
r("	void lxrFilter(int32_t* x, int32_t n);\n	int32_t* lxrBlock(int32_t (*room)[32], int32_t n, bool& full);\n",
  "	void lxrNoisy(const int32_t* from, float* out, int32_t n);\n	void lxrMain(uint32_t base, const int32_t* by, const int32_t& depth, int32_t up, int32_t* out, int32_t n);\n	void lxrTick(uint32_t base);\n	void lxrBlock(uint32_t base, float* out, int32_t n, float& levelAt, float coef, float topAt);\n")
r("void controlTick(uint32_t basePhaseIncrement);", "void controlTick(uint32_t basePhaseIncrement, bool all);")
p.write_text(s)
