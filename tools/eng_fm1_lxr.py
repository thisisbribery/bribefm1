#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_through.py: the LXR drums (kick / tom, snare, cymbal) a loop per wave instead of a choice per sample, and
# their level, drive and output in one pass, straight into eng_raw where the caller wants the samples before their level.
# The same sums as Voice::renderDrum(), renderSnare(), renderMetal() and renderLxrDriven(), which they replace.
from pathlib import Path
p = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth" / "drum_synth.cpp"
s = p.read_text()
def cut(a, b, new):
    global s
    i = s.index(a); assert s.count(a) == 1, a; j = s.index(b, i); s = s[:i] + new + s[j:]
cut("[[gnu::always_inline]] inline int32_t Voice::step(Wave w,", "void Voice::controlTick(", r'''namespace {
/// n samples of a wave from phase on, which moves on by inc. FM: each one's phase moved by by[i] times depth, up bits
template <bool FM>
[[gnu::noinline]] void lxrWave(Wave w, uint32_t& phaseAt, uint32_t inc, const int32_t* by, int32_t depth, int32_t up, int32_t* out,
                               int32_t n) {
	uint32_t phase = phaseAt;
	phaseAt = phase + inc * static_cast<uint32_t>(n);
	const auto pass = [&](auto value) __attribute__((always_inline)) {
		const auto one = [&](int32_t i) __attribute__((always_inline)) {
			out[i] = value(FM ? phase + (static_cast<uint32_t>(multiply_32x32_rshift32(by[i], depth)) << up) : phase);
			phase += inc;
		};
		int32_t left = n;
		for (; left >= 4; left -= 4, out += 4, by += FM ? 4 : 0) {
			one(0);
			one(1);
			one(2);
			one(3);
		}
		for (; left > 0; left--, out++, by += FM ? 1 : 0) {
			one(0);
		}
	};
	switch (w) {
	case Wave::SINE:
		pass([](uint32_t at) __attribute__((always_inline)) { // sine()
			const int16_t* const t = &sineWaveSmall[at >> 24];
			const int32_t a = t[0];
			return static_cast<int32_t>((static_cast<uint32_t>(a) << 16) + static_cast<uint32_t>((t[1] - a) * static_cast<int32_t>((at >> 8) & 65535)));
		});
		break;
	case Wave::TRIANGLE:
		pass([](uint32_t at) __attribute__((always_inline)) { return triangle(at); });
		break;
	case Wave::SAW:
		pass([](uint32_t at) __attribute__((always_inline)) { return static_cast<int32_t>(at); });
		break;
	default:
		pass([](uint32_t at) __attribute__((always_inline)) { return static_cast<int32_t>(0x7FFFFFFFu + (at >> 31)); });
		break;
	}
}
/// a = a * la + b * lb (q31 by q31: q30), no further than q30's 1
[[gnu::noinline]] void lxrMix(int32_t* a, const int32_t* b, int32_t la, int32_t lb, int32_t n) {
	constexpr int32_t kOne = 1 << 30;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		a[i] = std::max(std::min(multiply_32x32_rshift32(a[i], la) + multiply_32x32_rshift32(b[i], lb), kOne), -kOne);
	};
	for (; n >= 2; n -= 2, a += 2, b += 2) {
		one(0);
		one(1);
	}
	if (n > 0) {
		one(0);
	}
}
} // namespace

/// Sample-and-hold noise, a new value each cycle, so it can be tuned like the LXR's. Every one of the voice's that's
/// noise, sample by sample, as they share their random numbers
void Voice::lxrNoise(Osc* const* osc, int32_t* const* out, int32_t count, int32_t n) {
	for (int32_t i = 0; i < n; i++) {
		for (int32_t k = 0; k < count; k++) {
			Osc& o = *osc[k];
			const uint32_t next = o.phase + o.phaseIncrement;
			if (next < o.phase) {
				o.held = random();
			}
			o.phase = next;
			out[k][i] = o.held;
		}
	}
}
/// Any of the other waves (noise is there already), its phase moved by by (or none)
[[gnu::noinline]] void Voice::lxrOsc(Wave w, Osc& osc, const int32_t* by, int32_t depth, int32_t up, int32_t* out, int32_t n) {
	if (w == Wave::NOISE) {
		return;
	}
	if (by != nullptr && depth != 0) {
		lxrWave<true>(w, osc.phase, osc.phaseIncrement, by, depth, up, out, n);
	}
	else {
		lxrWave<false>(w, osc.phase, osc.phaseIncrement, nullptr, 0, 0, out, n);
	}
}

''')
cut("[[gnu::always_inline]] inline int32_t Voice::filterNoise(", "namespace {\nstatic_assert" if "namespace {\nstatic_assert" in s else "void Voice::render(const Patch& patch", r'''/// The snare's noise through its state variable filter (Zavalishin, "The Art of VA Filter Design")
void Voice::lxrFilter(int32_t* x, int32_t n) {
	const Settings& s = settings_;
	const float a1 = s.filterA1, a2 = s.filterA2, a3 = s.filterA3;
	const bool high = s.noiseFilter == NoiseFilter::HIGH_PASS;
	const float dry = high ? 1.f : 0.f, band = high ? -s.filterK : s.noiseFilter == NoiseFilter::LOW_PASS ? 0.f : 1.f,
	            low = high ? -1.f : s.noiseFilter == NoiseFilter::LOW_PASS ? 1.f : 0.f;
	float s1 = filterState1_, s2 = filterState2_;
	for (int32_t i = 0; i < n; i++) {
		const float in = static_cast<float>(x[i]) * (1.f / 2147483648.f);
		const float v3 = in - s2;
		const float v1 = a1 * s1 + a2 * v3;
		const float v2 = s2 + a2 * s1 + a3 * v3;
		s1 = 2.f * v1 - s1;
		s2 = 2.f * v2 - s2;
		x[i] = toQ31(in * dry + v1 * band + v2 * low);
	}
	filterState1_ = __builtin_fabsf(s1) < 1e-15f ? 0.f : s1;
	filterState2_ = __builtin_fabsf(s2) < 1e-15f ? 0.f : s2;
}

/// n samples of the drum, in one of room's buffers. full: they're q31, else q30 (with headroom for the transient)
int32_t* Voice::lxrBlock(int32_t (*room)[32], int32_t n, bool& full) {
	const Settings& s = settings_;
	int32_t *const a = room[0], *const b = room[1];
	const bool own = s.oscWave == Wave::NOISE && (s.engine == Engine::METAL || (s.engine == Engine::DRUM && !s.mixMode)); // (a's a mod's)
	int32_t* const main = own ? room[2] : a;
	Osc* noises[3];
	int32_t* to[3];
	int32_t count = 0;
	const auto noise = [&](bool is, Osc& osc, int32_t* out) {
		if (is) {
			noises[count] = &osc, to[count++] = out;
		}
	};
	noise(s.engine == Engine::SNARE ? modLevel_ != 0 : s.modWave == Wave::NOISE, s.engine == Engine::SNARE ? noise_ : mod_, s.engine == Engine::METAL ? a : b);
	noise(s.engine == Engine::METAL && mod2Level_ != 0 && s.mod2Wave == Wave::NOISE, mod2_, b);
	noise(s.oscWave == Wave::NOISE, main_, main);
	if (count) {
		lxrNoise(noises, to, count, n);
	}
	full = false;
	switch (s.engine) {
	case Engine::DRUM:
		if (s.mixMode) {
			lxrOsc(s.modWave, mod_, nullptr, 0, 0, b, n);
			lxrOsc(s.oscWave, main_, nullptr, 0, 0, a, n);
			lxrMix(a, b, mainLevel_, modLevel_, n);
		}
		else {
			// fmDepth_ is index / 8, and a full-scale mod should move the phase by index cycles: x 2^5 here
			if (fmDepth_ == 0 && s.modWave != Wave::NOISE) {
				mod_.phase += mod_.phaseIncrement * static_cast<uint32_t>(n); // (it's not heard)
			}
			else {
				lxrOsc(s.modWave, mod_, nullptr, 0, 0, b, n);
			}
			lxrOsc(s.oscWave, main_, b, fmDepth_, 5, main, n);
			full = true;
		}
		break;
	case Engine::SNARE: {
		if (modLevel_ != 0) { // (no noise in the mix: skip its osc and filter)
			if (s.noiseFilter != NoiseFilter::OFF) {
				lxrFilter(b, n);
			}
		}
		lxrOsc(s.oscWave, main_, nullptr, 0, 0, a, n);
		lxrMix(a, modLevel_ != 0 ? b : a, mainLevel_, modLevel_, n);
		break;
	}
	default:
		lxrOsc(s.modWave, mod_, nullptr, 0, 0, a, n);
		if (mod2Level_ != 0) { // the two mods sum and clip like the LXR's saturating int16 add
			lxrOsc(s.mod2Wave, mod2_, nullptr, 0, 0, b, n);
			lxrMix(a, b, modLevel_, mod2Level_, n);
			// the sum is q30 and fmDepth_ is index / 8: x 2^6 makes a full-scale mod move the phase by index cycles
			lxrOsc(s.oscWave, main_, a, fmDepth_, 6, main, n);
		}
		else {
			lxrOsc(s.oscWave, main_, a, multiply_32x32_rshift32(modLevel_, fmDepth_), 6, main, n);
		}
		full = true;
		break;
	}
	if (s.transientMode >= kTransientSampleFirst && transientPhase_ < kTransientEnd) {
		for (int32_t i = 0; i < n; i++) {
			main[i] = add_saturate(full ? main[i] >> 1 : main[i], transientSample());
		}
		full = false;
	}
	return main;
}

''')
cut("	int32_t* out = buffer;\n	int32_t remaining = numSamples;\n	while (remaining > 0) {\n		if (samplesUntilTick_ <= 0) {\n			controlTick(basePhaseIncrement);\n			samplesUntilTick_ = kTickSamples;\n		}\n		const int32_t n = std::min(remaining, samplesUntilTick_);\n", "}\n\nvoid Voice::renderLxrDriven(", "	renderLxrDriven(buffer, numSamples, basePhaseIncrement, amplitude, amplitudeIncrement, 0.f, -1);\n")
cut("	// The voice renders at unity into a scratch buffer,", "	const float gain = cyc::driveGainFor(driveKnob);", "	// The voice's samples, then in one pass the decay, drive and the Deluge's gain ramp. decayKnob -1: neither\n	constexpr float kQ30 = 1073741824.f;\n")
cut("	const float gain = cyc::driveGainFor(driveKnob);\n	// Decay: 30 ms", "	// Decay: 30 ms", "	const bool plain = decayKnob < 0, driven = driveKnob > 0.f;\n	const float gain = driven ? exp2f(0.75f * 3.32192809f * driveKnob * driveKnob) : 1.f;\n")
s = s.replace("	if (decayKnob != lxrDecayKnob_) {", "	if (!plain && decayKnob != lxrDecayKnob_) {")
cut("	const float coef = lxrDecayCoef_;\n	std::array<int32_t, 64> scratch;", "bool Voice::quiet() const {", r'''	const float coef = plain ? 1.f : lxrDecayCoef_, top = plain ? 2.f : 1.99f;
	float level = plain ? 1.f : lxrLevel_;
	int32_t room[3][32];
	float* raw = numSamples <= 64 ? eng_raw : nullptr;
	eng_raw = nullptr;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		bool steady = lxrSteady_ && !stale_ && pitchFor_ == basePhaseIncrement;
		if (samplesUntilTick_ <= 0) {
			if (!steady) {
				const bool snapping = settings_.transientMode == kTransientSnap && snapEnvelope_ > 0;
				controlTick(basePhaseIncrement);
				lxrSteady_ = steady = !snapping && (settings_.engine == Engine::METAL || pitchEnvelope_ == 0.f);
				stale_ = false;
				pitchFor_ = basePhaseIncrement;
			}
			samplesUntilTick_ = kTickSamples;
		}
		const int32_t n = std::min(remaining, steady ? 32 : samplesUntilTick_);
		samplesUntilTick_ = (samplesUntilTick_ - n) & (kTickSamples - 1);
		remaining -= n;
		bool full;
		int32_t* const a = lxrBlock(room, n, full);
		const float scale = (full ? 0.5f : 1.f) * (1.f / kQ30) * gain;
		float* const x = reinterpret_cast<float*>(a);
		if (driven) {
			for (int32_t i = 0; i < n; i++, level *= coef) {
				x[i] = cyc::driveCurve(static_cast<float>(a[i]) * scale * level);
			}
		}
		else {
			const auto one = [&](int32_t i) __attribute__((always_inline)) {
				x[i] = __builtin_fmaxf(__builtin_fminf(static_cast<float>(a[i]) * scale * level, top), -top);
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
		}
		if (raw != nullptr) {
			for (int32_t i = 0; i < n; i++) {
				raw[i] = x[i] * 4.f; // (render()'s 12 dB up)
			}
			raw += n;
			continue;
		}
		for (int32_t i = 0; i < n; i++) {
			amplitude += amplitudeIncrement;
			out[i] += static_cast<int32_t>(x[i] * static_cast<float>(amplitude));
		}
		out += n;
	}
	if (plain) {
		return;
	}
	lxrLevel_ = level;
	// Once the decay has died away, so has the voice: 60 dB down, counting the drive's gain
	level *= std::max(gain, 1.f);
	xiaFinished_ = level < kEndLevel;
	lxrQuiet_ = level < kQuietLevel;
}

''')
cut("void Voice::startLxr() {\n", "	", "void Voice::startLxr() {\n	lxrSteady_ = false;\n")
# (the compiler sends std::clamp() on floats through the stack; the chip has the two instructions)
s = s.replace("return static_cast<int32_t>(std::clamp(f, -1.f, 1.f) * 2147483647.f);", "return static_cast<int32_t>(__builtin_fmaxf(__builtin_fminf(f, 1.f), -1.f) * 2147483647.f);")
s = s.replace("return static_cast<uint32_t>(std::clamp(f, 0.f, kMaxPhaseIncrement));", "return static_cast<uint32_t>(__builtin_fmaxf(__builtin_fminf(f, kMaxPhaseIncrement), 0.f));")
p.write_text(s)
for name, n in (("cyc.h", 1), ("cyc.cpp", 1)):
    q = p.with_name(name); u = q.read_text(); assert u.count("x = std::clamp(x, -3.f, 3.f);") == n, name
    q.write_text(u.replace("x = std::clamp(x, -3.f, 3.f);", "x = __builtin_fmaxf(__builtin_fminf(x, 3.f), -3.f);"))
h = p.with_suffix(".h"); t = h.read_text()
i = t.index("	int32_t step(Wave w, Osc& osc, uint32_t phaseOffset = 0);"); j = t.index("	int32_t transientSample();", i)
t = t[:i] + """	int32_t random();
	void lxrNoise(Osc* const* osc, int32_t* const* out, int32_t count, int32_t n);
	void lxrOsc(Wave w, Osc& osc, const int32_t* by, int32_t depth, int32_t up, int32_t* out, int32_t n);
	void lxrFilter(int32_t* x, int32_t n);
	int32_t* lxrBlock(int32_t (*room)[32], int32_t n, bool& full);
	bool lxrSteady_ = false; ///< The last controlTick() left nothing still moving: until a setting or the pitch does, the next would be the same
""" + t[j:]
h.write_text(t)
