#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_cyc.py: the Cycles drums with fewer steps a sample, the same sound. Each machine goes a layer at a time, so
# a layer's state and settings fit the chip's registers; what a block's settings make (levels, sweeps) is multiplied out
# once a block; the filters take the form with the fewest steps; the amp envelope, level and clip are one pass.
import re
from pathlib import Path
p = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth" / "cyc.cpp"
s = p.read_text()
def r(a, b, n=1):
    global s
    assert s.count(a) == n, (a[:80], s.count(a)); s = s.replace(a, b)
def fn(head, new):
    """a whole function, from its first line to its closing brace"""
    global s
    assert s.count(head) == 1, (head, s.count(head)); a = s.index(head); e = s.index("\n}\n", a) + 3; s = s[:a] + new.strip("\n") + "\n" + s[e:]

r("inline SvfOut svf(Voice::Svf& s, const SvfCoefs& c, float x) {", """/// The top word of a product. (The barrier keeps the shifts after it apart: one step each on the top word, against a shift
/// and a mask of both)
[[gnu::always_inline]] inline int32_t top(int32_t a, int32_t b) {
	int32_t h = static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 32);
	__asm__("" : "+r"(h));
	return h;
}
/// The same by one that stays as it is all through a loop (which would keep it as 64 bits, two registers)
[[gnu::always_inline]] inline int32_t topBy(int32_t a, int32_t still) {
	__asm__("" : "+r"(still));
	return top(a, still);
}
/// sine() and sineStep() (its phase half a step on already), the table's address in a register
[[gnu::always_inline]] inline int32_t sineAt(const int32_t* table, uint32_t phase) {
	__asm__("" : "+r"(phase)); // (or a loop keeps the phase twice over, once shifted, and runs out of registers)
	const int32_t* const t = table + (phase >> (32 - sine_q31::kBits));
	const int32_t a = t[0];
	return a + top(t[1] - a, static_cast<int32_t>((phase << sine_q31::kBits) >> 1)) * 2;
}
constexpr uint32_t kHalfStep = 1u << (31 - sine_q31::kBits);
[[gnu::always_inline]] inline int32_t stepAt(const int32_t* table, uint32_t biased) {
	return table[biased >> (32 - sine_q31::kBits)];
}
/// pmOffset()
[[gnu::always_inline]] inline uint32_t bendBy(int32_t x, int32_t depth) {
	return static_cast<uint32_t>(top(x, depth)) << 4;
}
[[gnu::always_inline]] inline int32_t noiseInt(uint32_t& state) {
	state ^= state << 13;
	state ^= state >> 17;
	state ^= state << 5;
	return static_cast<int32_t>(state);
}
constexpr float kQ31 = 1.f / 2147483648.f;

/// svf() in ten steps rather than fifteen: from its high pass on. The same filter, its states and all
struct Svf3 {
	float ic1, ic2, g, gk, a1;
	Svf3(const Voice::Svf& s, const SvfCoefs& c) : ic1(s.ic1), ic2(s.ic2), g(c.a2 / c.a1), gk(g + c.k), a1(c.a1) {}
	/// Its band pass, and its high pass in hp
	[[gnu::always_inline]] float band(float x, float& hp) {
		hp = (x - gk * ic1 - ic2) * a1;
		const float u = g * hp;
		const float v1 = u + ic1;
		ic1 = v1 + u;
		const float w = g * v1;
		ic2 = (w + ic2) + w;
		return v1;
	}
	void keep(Voice::Svf& s) const { s.ic1 = ic1, s.ic2 = ic2; }
};

/// n samples of in through a filter's band pass. A direct form: six steps a sample, from the same state and back to it, so
/// a knob can move between blocks as it could
[[gnu::noinline]] void bandRun(float* __restrict out, const float* in, Voice::Svf& s, const SvfCoefs& c, int32_t n) {
	const float g = c.a2 / c.a1, two = 2.f * c.a1, b = c.a2, p1 = two * (1.f - g * g), p2 = 1.f - two * (1.f + g * g);
	float s1 = c.a1 * (s.ic1 - g * s.ic2), s2 = -c.a1 * (s.ic1 + g * s.ic2);
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		const float t = b * in[i];
		const float y = t + s1;
		s1 = s2 + p1 * y;
		s2 = p2 * y - t;
		out[i] = y;
	};
	for (; n >= 2; n -= 2, in += 2, out += 2) {
		one(0);
		one(1);
	}
	if (n > 0) {
		one(0);
	}
	s.ic1 = (s1 - s2) / two;
	s.ic2 = -(s1 + s2) / (two * g);
}

/// A pitch sweep: from up to depth times over a frequency down to it with an envelope, no further up than most. (Multiplied
/// in this order: a rounding that differs, small as it is, is a pitch that differs, and a long tail drifts out of phase)
struct Sweep {
	float hz, depth, most, incPerHz, env, coef;
	[[gnu::always_inline]] uint32_t next() {
		const float inc = least(hz * (1.f + depth * env), most) * incPerHz;
		env *= coef;
		return static_cast<uint32_t>(static_cast<int32_t>(inc)); // (under 2^31: most is 0.45 of a cycle)
	}
};

inline SvfOut svf(Voice::Svf& s, const SvfCoefs& c, float x) {""")

r("struct Ctx {", """/// n samples of a sine at a level into out
[[gnu::noinline]] void sineRun(float* __restrict out, uint32_t& phaseAt, uint32_t inc, float level, int32_t n) {
	const int32_t* const table = sine_q31::kTable.data();
	uint32_t phase = phaseAt;
	level *= kQ31;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		phase += inc;
		out[i] = static_cast<float>(sineAt(table, phase)) * level;
	};
	for (; n >= 2; n -= 2, out += 2) {
		one(0);
		one(1);
	}
	if (n > 0) {
		one(0);
	}
	phaseAt = phase;
}
/// The same, its pitch falling, and its level by coef a sample
[[gnu::noinline]] void sineFall(float* __restrict out, uint32_t& phaseAt, Sweep& sweepAt, float& levelAt, float coef, int32_t n) {
	const int32_t* const table = sine_q31::kTable.data();
	uint32_t phase = phaseAt;
	Sweep sweep = sweepAt;
	float level = levelAt * kQ31;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		phase += sweep.next();
		out[i] = static_cast<float>(sineAt(table, phase)) * level;
		level *= coef;
	};
	for (; n >= 2; n -= 2, out += 2) {
		one(0);
		one(1);
	}
	if (n > 0) {
		one(0);
	}
	phaseAt = phase;
	sweepAt.env = sweep.env;
	levelAt = level * 2147483648.f;
}

struct Ctx {""")

# --- Kik
i = s.index("	const bool sweeping = k.pitchEnv != 0.f;\n	const bool full = p.spikes"); j = s.index("	v.s_.kik = k;", i)
s = s[:i] + """	const bool full = p.spikes || k.clickEnv != 0.f; // Spikes or knock, both riding on the noise
	float level = full || p.colored ? 1.f : kKikLevel * p.spikeNorm;
	if (k.pitchEnv != 0.f) {
		Sweep sweep{p.fEnd, p.depth, p.maxHz, p.incPerHz, k.pitchEnv, p.pitchCoef};
		sineFall(out, k.body.phase, sweep, level, 1.f, n);
		k.pitchEnv = sweep.env;
	}
	else {
		sineRun(out, k.body.phase, p.restInc, level, n);
	}
	if (full || p.colored) {
		// Color: clean, and through the soft clip, x (27 + x^2) / (27 + 9 x^2), as x (1 / 9) (1 + 24 / (3 + x^2))
		const float norm = p.spikeNorm, dry = p.colored ? kKikLevel * p.dry : kKikLevel, wet = kKikLevel * p.driveNorm * (1.f / 9.f), wet24 = 24.f * wet, drive = p.drive;
		const auto color = [&](float x) __attribute__((always_inline)) { 
			const float y = within(drive * x, -3.f, 3.f);
			return dry * x + y * (wet + wet24 / (y * y + 3.f));
		};
		if (full) {
			const float amount = p.spikeAmount, noisy = p.spikeNoise, coef = p.clickCoef;
			float fold = k.fold, click = p.knock * k.clickEnv;
			const auto pass = [&](auto shape) __attribute__((always_inline)) {
				for (int32_t i = 0; i < n; i++) {
					const float nz = static_cast<float>(noiseInt(rng)) * kQ31;
					float x = out[i];
					x = (x + (amount + noisy * nz) * spike(x)) * norm;
					out[i] = shape(x) + click * (nz - fold); // The knock: noise through a one-pole high pass, dying in a few ms
					fold = nz;
					click *= coef;
				}
			};
			if (p.colored) {
				pass(color);
			}
			else {
				pass([&](float x) __attribute__((always_inline)) { return dry * x; });
			}
			k.fold = fold;
			k.clickEnv = click / p.knock; // (never 0)
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				out[i] = color(out[i] * norm);
			}
		}
	}
""" + s[j:]

# --- Snr
i = s.index("	const bool bodyOn = d.bodyEnv != 0.f;\n"); j = s.index("	v.s_.snr = d;", i)
s = s[:i] + """	const bool rattleMod = d.rattleEnv != 0.f;
	const bool noiseOn = (rattleMod && p.noiseAmount != 0.f) || d.noiseEnv != 0.f;
	const int32_t* const table = sine_q31::kTable.data();

	// The body
	if (d.bodyEnv != 0.f) {
		Sweep sweep{noteHz, p.depth, p.maxHz, p.incPerHz, d.pitchEnv, p.pitchCoef};
		float level = kSnrBody * d.bodyEnv;
		sineFall(out, d.body.phase, sweep, level, p.bodyCoef, n);
		d.pitchEnv = sweep.env;
		d.bodyEnv = level * (1.f / kSnrBody);
	}
	else {
		for (int32_t i = 0; i < n; i++) {
			out[i] = 0.f;
		}
	}
	// The rattle, and its noise's envelope
	const float rattleWas = d.rattleEnv;
	{
		uint32_t car = d.rattle[0].phase, mod = d.mod.phase + kHalfStep;
		const uint32_t carInc = p.carInc, modInc = p.modInc;
		constexpr float kLevel = kSnrRattle * kQ31;
		if (rattleMod) {
			const float toDepth = p.index * 536870912.f, coef = p.rattleCoef;
			float depth = d.rattleEnv * toDepth;
			for (int32_t i = 0; i < n; i++) {
				mod += modInc;
				car += carInc;
				const uint32_t by = bendBy(stepAt(table, mod), static_cast<int32_t>(depth));
				depth *= coef;
				out[i] += static_cast<float>(sineAt(table, car + by)) * kLevel;
			}
			d.rattleEnv = depth / toDepth; // (the index is never 0)
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				car += carInc;
				out[i] += static_cast<float>(sineAt(table, car)) * kLevel;
			}
			mod += modInc * static_cast<uint32_t>(n);
		}
		d.rattle[0].phase = car, d.mod.phase = mod - kHalfStep;
	}
	if (noiseOn) {
		Svf3 f(d.noiseBp, p.hp);
		float a = kSnrNoise * p.noiseAmount * rattleWas * kQ31, b = kSnrBurst * d.noiseEnv * kQ31;
		const float ca = p.rattleCoef, cb = p.bodyCoef;
		for (int32_t i = 0; i < n; i++) {
			float hp;
			f.band(static_cast<float>(noiseInt(rng)), hp);
			out[i] += (a + b) * hp;
			a *= ca;
			b *= cb;
		}
		f.keep(d.noiseBp);
		d.noiseBp.ic1 *= kQ31, d.noiseBp.ic2 *= kQ31;
		d.noiseEnv = b * (2147483648.f / kSnrBurst);
	}
	if (d.attack < 1.f) {
		float attack = d.attack;
		const float step = p.attackStep;
		for (int32_t i = 0; i < n; i++) {
			attack = least(attack + step, 1.f);
			out[i] *= attack;
		}
		d.attack = attack;
	}
""" + s[j:]
r("		Svf3 f(d.noiseBp, p.hp);\n		float a = kSnrNoise", "		Svf3 f(d.noiseBp, p.hp);\n		f.ic1 *= 2147483648.f, f.ic2 *= 2147483648.f; // (the noise as it comes, 2^31)\n		float a = kSnrNoise")

# --- Metal
i = s.index("[[gnu::always_inline]] inline void renderMetal("); 
s = s[:i] + """/// The three pairs' sum, a quarter of each. at: the six phases, the modulators' half a step on, and their increments
template <bool kSweep>
[[gnu::noinline]] void metalPairs(float* __restrict out, uint32_t (*at)[2], int32_t* last, const Voice::MetalCoefs& p, float& envAt, int32_t n) {
	const int32_t* const table = sine_q31::kTable.data();
	const int32_t half = p.halfIndex, index = p.index;
	int32_t x0 = last[0], x1 = last[1], x2 = last[2];
	const auto one = [&](uint32_t p0, uint32_t p1, uint32_t p2, uint32_t p3, uint32_t p4, uint32_t p5) __attribute__((always_inline)) {
		// Pairs: 1 > 0, 3 > 2, 5 > 4, and each pair's last output also rocks the next pair's modulator
		const int32_t was = x0;
		x0 = stepAt(table, p0 + bendBy(stepAt(table, p1 + bendBy(x2, half)), index));
		x2 = stepAt(table, p4 + bendBy(stepAt(table, p5 + bendBy(x1, half)), index));
		x1 = stepAt(table, p2 + bendBy(stepAt(table, p3 + bendBy(was, half)), index));
		return static_cast<float>((x0 >> 2) + (x1 >> 2) + (x2 >> 2));
	};
	float bend = 1.f, env = envAt;
	const float depth = p.depth, coef = p.pitchCoef;
	const auto phase = [&](int32_t k) __attribute__((always_inline)) {
		return at[k][0] += kSweep ? static_cast<uint32_t>(static_cast<int32_t>(p.inc[k] * bend)) : at[k][1];
	};
	for (int32_t i = 0; i < n; i++) {
		if (kSweep) {
			bend = 1.f + depth * env;
			env *= coef;
		}
		out[i] = one(phase(0), phase(1), phase(2), phase(3), phase(4), phase(5));
	}
	last[0] = x0, last[1] = x1, last[2] = x2;
	envAt = env;
}

""" + s[i:]
i = s.index("	const bool sweeping = m.pitchEnv != 0.f;\n	int32_t x0 = m.osc[0].last;"); j = s.index("	v.s_.metal = m;", i)
s = s[:i] + """	{
		uint32_t at[6][2];
		int32_t last[3] = {m.osc[0].last, m.osc[2].last, m.osc[4].last};
		for (size_t k = 0; k < 6; k++) {
			at[k][0] = m.osc[k].phase + kHalfStep, at[k][1] = p.restInc[k];
		}
		if (m.pitchEnv != 0.f) {
			metalPairs<true>(out, at, last, p, m.pitchEnv, n);
		}
		else {
			metalPairs<false>(out, at, last, p, m.pitchEnv, n);
		}
		for (size_t k = 0; k < 6; k++) {
			m.osc[k].phase = at[k][0] - kHalfStep;
		}
		m.osc[0].last = last[0], m.osc[2].last = last[1], m.osc[4].last = last[2];
	}
	constexpr float kIn = 4.f * 0.4f * kQ31 * kLevel; // (the filters, and all they hold, at the level they come out at)
	float ringing[kChunk];
	{
		Svf3 hp(m.hp, p.hp);
		for (int32_t i = 0; i < n; i++) {
			float x;
			hp.band(out[i] * kIn, x);
			out[i] = x;
		}
		hp.keep(m.hp);
	}
	bandRun(ringing, out, m.ring, p.ring, n); // the cymbal's ringing band
	const float cutLo = p.cutLo, cutBy = p.cutHi - p.cutLo, brightCoef = p.brightCoef;
	float bright = m.brightEnv, lp = m.lp;
	const auto filters = [&](const bool moving) __attribute__((always_inline)) {
		const float still = cutLo + cutBy * bright;
		for (int32_t i = 0; i < n; i++) {
			const float x = out[i] + 0.35f * ringing[i];
			// Contour: a one-pole low pass closing from wide open, so the top dies first
			const float cut = moving ? cutLo + cutBy * bright : still;
			if (moving) {
				bright *= brightCoef;
			}
			lp += cut * (x - lp);
			out[i] = lp;
		}
	};
	if (brightCoef != 1.f && bright != 0.f) {
		filters(true);
	}
	else {
		filters(false);
	}
	m.brightEnv = bright, m.lp = lp;
""" + s[j:]

# --- Perc
i = s.index("	const bool sweeping = d.pitchEnv != 0.f;\n	const bool modulated = p.index != 0;"); j = s.index("	v.s_.perc = d;", i)
s = s[:i] + """	const bool sweeping = d.pitchEnv != 0.f;
	const bool overtone = p.levelC != 0.f && d.indexEnv != 0.f;
	const int32_t* const table = sine_q31::kTable.data();
	float hz[kChunk]; // the first sine's pitch, which the others follow
	if (sweeping) {
		const float depth = p.depth, coef = p.pitchCoef;
		float env = d.pitchEnv;
		for (int32_t i = 0; i < n; i++) {
			hz[i] = noteHz * (1.f + depth * env);
			env *= coef;
		}
		d.pitchEnv = env;
	}
	// A layer: its phase, falling or not
	const float most = p.maxHz, incPerHz = p.incPerHz;
	const auto up = [&](float hz) __attribute__((always_inline)) {
		return static_cast<uint32_t>(static_cast<int32_t>(least(hz, most) * incPerHz));
	};
	const auto layer = [&](uint32_t& phaseAt, float ratio, uint32_t rest, auto one) __attribute__((always_inline)) {
		uint32_t phase = phaseAt;
		if (sweeping) {
			for (int32_t i = 0; i < n; i++) {
				one(i, phase += up(hz[i] * ratio));
			}
		}
		else {
			for (int32_t i = 0; i < n; i++) {
				one(i, phase += rest);
			}
		}
		phaseAt = phase;
	};
	constexpr float kLevel = kPercLevel * kQ31;
	int32_t first[kChunk]; // (the overtone rides on the first sine)
	if (p.index != 0) { // its modulator
		uint32_t phase = d.sub.phase + kHalfStep;
		const int32_t index = p.index;
		layer(phase, 0.52f, p.restInc[3], [&](int32_t i, uint32_t at) __attribute__((always_inline)) {
			first[i] = static_cast<int32_t>(bendBy(stepAt(table, at), index));
		});
		d.sub.phase = phase - kHalfStep;
	}
	else {
		d.sub.phase += p.restInc[3] * static_cast<uint32_t>(n); // (not heard)
	}
	{
		const float level = p.levelB * kLevel;
		uint32_t car = d.car.phase, mod = d.mod.phase;
		const auto pass = [&](auto bent, auto moves) __attribute__((always_inline)) {
			for (int32_t i = 0; i < n; i++) {
				moves(i);
				const int32_t a = sineAt(table, car + bent(i));
				first[i] = a;
				out[i] = static_cast<float>(a) * kLevel + static_cast<float>(sineAt(table, mod)) * level;
			}
		};
		const auto falls = [&](int32_t i) __attribute__((always_inline)) { car += up(hz[i]), mod += up(hz[i] * 1.26f); };
		const uint32_t carInc = p.restInc[0], modInc = p.restInc[1];
		const auto rests = [&](int32_t) __attribute__((always_inline)) { car += carInc, mod += modInc; };
		const auto by = [&](int32_t i) __attribute__((always_inline)) { return static_cast<uint32_t>(first[i]); };
		const auto straight = [](int32_t) __attribute__((always_inline)) { return 0u; };
		if (p.index != 0) {
			if (sweeping) {
				pass(by, falls);
			}
			else {
				pass(by, rests);
			}
		}
		else if (sweeping) {
			pass(straight, falls);
		}
		else {
			pass(straight, rests);
		}
		d.car.phase = car, d.mod.phase = mod;
	}
	if (overtone) {
		const float levelC = p.levelC * kLevel, coef = p.overtoneCoef;
		float level = d.indexEnv * levelC;
		layer(d.mod2.phase, p.ratioC, p.restInc[2], [&](int32_t i, uint32_t at) __attribute__((always_inline)) {
			out[i] += static_cast<float>(sineAt(table, at + bendBy(first[i], depthQ29(0.08f)))) * level;
			level *= coef;
		});
		d.indexEnv = level / levelC;
	}
""" + s[j:]

# --- Tone
i = s.index("	if (modulated) {\n		for (int32_t i = 0; i < n; i++) {\n			d.car.phase += p.carInc;"); j = s.index("	v.s_.tone = d;", i)
s = s[:i] + """	if (modulated) {
		const int32_t* const table = sine_q31::kTable.data();
		uint32_t car = d.car.phase, mod = d.mod.phase;
		int32_t m = d.mod.last;
		const uint32_t carInc = p.carInc, modInc = p.modInc;
		const float toIndex = p.index * 536870912.f, toBurst = p.burst * 536870912.f, indexCoef = p.indexCoef, burstCoef = p.burstCoef;
		float index = d.indexEnv * toIndex, burst = d.pitchEnv * toBurst;
		for (int32_t i = 0; i < n; i++) {
			mod += modInc;
			car += carInc;
			m = sineAt(table, mod + bendBy(m, depthQ29(kToneFeedback)));
			const uint32_t by = bendBy(m, static_cast<int32_t>(index + burst));
			index *= indexCoef;
			burst *= burstCoef;
			out[i] = static_cast<float>(sineAt(table, car + by)) * (kToneLevel * kQ31);
		}
		d.car.phase = car, d.mod.phase = mod, d.mod.last = m;
		// (one that isn't heard only has to fall)
		d.indexEnv = toIndex != 0.f ? index / toIndex : 0.f;
		d.pitchEnv = toBurst != 0.f ? burst / toBurst : 0.f;
	}
	else {
		// No index: just the carrier
		sineRun(out, d.car.phase, p.carInc, kToneLevel, n);
		d.indexEnv = d.pitchEnv = 0.f;
		d.mod.phase += p.modInc * static_cast<uint32_t>(n);
	}
""" + s[j:]

# --- Chord
i = s.index("/// The chord's samples, with the odd harmonics (kOdd)"); j = s.index("[[gnu::always_inline]] inline void renderChord(", i)
s = s[:i] + """/// How far the chord's wave moves each phase: the odd harmonics' depth, going evenly by a step, and how much of that the
/// feedback's is (always less than all, q31)
struct Wave2 {
	int32_t odd, oddBy, fb;
};
/// One of the chord's voices, a quarter of it, added to sum. kWave: with the wave's odd harmonics and feedback
template <bool kWave>
[[gnu::noinline]] void chordVoice(Voice::Osc& osc, Voice::Osc& modOsc, uint32_t inc, uint32_t inc2, const Wave2& w, int32_t* __restrict sum, int32_t n) {
	const int32_t* const table = sine_q31::kTable.data();
	uint32_t phase = osc.phase, mod = modOsc.phase + kHalfStep;
	int32_t x = osc.last;
	modOsc.phase += inc2 * static_cast<uint32_t>(n);
	int32_t odd = w.odd;
	const int32_t oddBy = w.oddBy, fb = w.fb;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		phase += inc;
		uint32_t at = phase;
		if (kWave) {
			mod += inc2;
			at += static_cast<uint32_t>(top((stepAt(table, mod) >> 1) + topBy(x, fb), odd)) << 5;
			odd += oddBy;
		}
		x = sineAt(table, at);
		sum[i] += x >> 2;
	};
	for (; n >= 2; n -= 2, sum += 2) {
		one(0);
		one(1);
	}
	if (n > 0) {
		one(0);
	}
	osc.phase = phase, osc.last = x;
}

""" + s[j:]
i = s.index("	const bool odd = d.sweepEnv != 0.f && p.odd != 0.f;"); j = s.index("\n}\n", i) + 1
s = s[:i] + """	const bool wave = d.sweepEnv != 0.f && (p.odd != 0.f || p.fb != 0.f);
	int32_t* const sum = reinterpret_cast<int32_t*>(out); // (its samples as they add up)
	std::fill(sum, sum + n, 0);
	// (when the wave's off its envelope waits: nothing reads it)
	const bool falls = wave && p.sweepCoef != 1.f;
	const float c2 = p.sweepCoef * p.sweepCoef, c4 = c2 * c2, c8 = c4 * c4, c16 = c8 * c8;
	for (int32_t i = 0; i < n;) {
		// Its envelope takes a quarter of a second at the least: sixteen samples of it are a straight line to -94 dB
		const int32_t m = falls ? least(n - i, 16) : n;
		Wave2 w{};
		if (wave) {
			const float odd = p.odd * 536870912.f, env = d.sweepEnv;
			w.odd = static_cast<int32_t>(env * odd), w.fb = static_cast<int32_t>(p.fb / p.odd * 2147483648.f); // (odd's never 0 alone)
			if (falls) {
				const float by = env * (c16 - 1.f) * (1.f / 16.f);
				w.oddBy = static_cast<int32_t>(by * odd);
				if (m == 16) {
					d.sweepEnv = env * c16;
				}
				else {
					for (int32_t k = 0; k < m; k++) {
						d.sweepEnv *= p.sweepCoef;
					}
				}
			}
		}
		for (size_t k = 0; k < 4; k++) {
			(wave ? chordVoice<true> : chordVoice<false>)(d.osc[k], d.mod[k], p.inc[k], p.inc2[k], w, sum + i, m);
		}
		i += m;
	}
	for (int32_t i = 0; i < n; i++) {
		out[i] = static_cast<float>(sum[i]) * (4.f * kChordLevel * kQ31);
	}
""" + s[j:]

# --- Vsnr
i = s.index("	const bool sweeping = d.pitchEnv != 0.f;\n	const bool modulated = d.modEnv != 0.f;"); j = s.index("	v.s_.vsnr = d;", i)
s = s[:i] + """	const int32_t* const table = sine_q31::kTable.data();
	{ // The body
		if (d.modEnv != 0.f) {
			const float ratio = p.ratio, most = p.maxHz, incPerHz = p.incPerHz, pitchDepth = p.depth, pitchCoef = p.pitchCoef;
			float env = d.pitchEnv;
			uint32_t car = d.body.phase, mod = d.bodyMod.phase + kHalfStep;
			const float toDepth = p.modDepth * 536870912.f, coef = p.modCoef;
			float depth = d.modEnv * toDepth;
			for (int32_t i = 0; i < n; i++) {
				const float hz = noteHz * (1.f + pitchDepth * env);
				env *= pitchCoef;
				mod += static_cast<uint32_t>(static_cast<int32_t>(least(hz * ratio, most) * incPerHz));
				car += static_cast<uint32_t>(static_cast<int32_t>(least(hz, most) * incPerHz));
				out[i] = static_cast<float>(sineAt(table, car + bendBy(stepAt(table, mod), static_cast<int32_t>(depth)))) * (kVsnrBody * kQ31);
				depth *= coef;
			}
			d.body.phase = car, d.bodyMod.phase = mod - kHalfStep;
			d.pitchEnv = env;
			d.modEnv = toDepth != 0.f ? depth / toDepth : 0.f;
		}
		else if (d.pitchEnv != 0.f) {
			Sweep body{noteHz, p.depth, p.maxHz, p.incPerHz, d.pitchEnv, p.pitchCoef};
			float level = kVsnrBody;
			sineFall(out, d.body.phase, body, level, 1.f, n);
			d.pitchEnv = body.env;
		}
		else {
			sineRun(out, d.body.phase, p.restInc, kVsnrBody, n);
			d.bodyMod.phase += p.restModInc * static_cast<uint32_t>(n);
		}
	}
	if (d.clusterEnv != 0.f) {
		// The snares: four modes, each phase-jittered by band passed noise
		float rattle[kChunk];
		{
			Svf3 f(d.noiseBp, p.bp); // (not bandRun(): the phases it moves show its rounding)
			for (int32_t i = 0; i < n; i++) {
				float unused;
				rattle[i] = f.band(static_cast<float>(noiseInt(rng)) * kQ31, unused);
			}
			f.keep(d.noiseBp);
		}
		const float rough = p.roughness * 268435456.f, level = p.clusterLevel;
		float cluster = d.clusterEnv, sqrtAmp = d.sqrtAmp, invAmp = d.invAmp;
		for (int32_t i = 0; i < n; i++) {
			const float nz = rattle[i];
			// Mode k is jittered by k times the noise: in phase, multiplying the offset wraps it as the phase does
			const uint32_t jitter = static_cast<uint32_t>(static_cast<int32_t>(rough * nz)) << 4;
			uint32_t by = kHalfStep;
			int32_t cl = 0; // a quarter of each mode
			for (size_t k = 0; k < 4; k++) {
				by += jitter;
				cl += stepAt(table, (d.cluster[k].phase += p.modeInc[k]) + by) >> 2;
			}
			out[i] += level * (least(cluster, sqrtAmp) * invAmp) * (static_cast<float>(cl) * kQ31 + 1.5f * nz);
			cluster *= p.clusterCoef;
			sqrtAmp *= p.sqrtAmpCoef;
			invAmp = least(invAmp * p.invAmpCoef, 1e5f);
		}
		d.clusterEnv = cluster, d.sqrtAmp = sqrtAmp, d.invAmp = invAmp;
	}
""" + s[j:]

# --- Clap
i = s.index("	for (int32_t i = 0; i < n; i++) {\n		if (d.burstIndex < kClapBursts && --d.samplesToBurst <= 0) {"); j = s.index("	v.s_.clap = d;", i)
s = s[:i] + """	float one[kChunk], two[kChunk];
	{ // The noise, each value held a few samples, and its two bands
		const int32_t hold = p.holdSamples;
		int32_t left = static_cast<int32_t>(d.holdLeft);
		float held = d.held;
		for (int32_t i = 0; i < n; i++) {
			if (left-- == 0) {
				held = static_cast<float>(noiseInt(rng)) * kQ31;
				left = hold - 1;
			}
			out[i] = held;
		}
		d.holdLeft = static_cast<uint32_t>(left), d.held = held;
		bandRun(one, out, d.bp1, p.bp, n);
		bandRun(two, out, d.bp2, p.bp2, n);
	}
	for (int32_t i = 0; i < n;) {
		// To the next clap, then the tail for good
		int32_t to = n;
		if (d.burstIndex < kClapBursts) {
			if (d.samplesToBurst <= 1) {
				d.burstEnv = 1.f;
				d.burstIndex++;
				d.samplesToBurst = p.spacing + 1;
			}
			if (d.burstIndex < kClapBursts) {
				to = std::min<int32_t>(n, i + d.samplesToBurst - 1);
				d.samplesToBurst -= to - i;
			}
			else {
				d.samplesToBurst = p.spacing;
			}
		}
		float burst = d.burstIndex > 0 ? p.burstLevel * d.burstEnv : 0.f;
		const float burstWas = burst, bright2 = p.burstBright, burstCoef = p.burstCoef;
		if (d.burstIndex < kClapBursts) {
			for (; i < to; i++) {
				out[i] = burst * (one[i] + bright2 * two[i]);
				burst *= burstCoef;
			}
		}
		else {
			const float level = p.tailLevel * 0.2f, ringing = p.bodyGain, darkCoef = p.darkCoef, tailCoef = p.tailFastCoef;
			const float toTail = p.tailLevel * 0.8f;
			float dark = 0.5f * d.bodyEnv, tail = d.tailEnv;
			const int32_t from = i;
			for (; i < to; i++) {
				const float b1 = one[i], b2 = two[i];
				out[i] = burst * (b1 + bright2 * b2);
				one[i] = b1 + b2 * dark;
				burst *= burstCoef;
				dark *= darkCoef;
			}
			bandRun(two + from, one + from, d.hp, p.body, to - from); // the room's body
			for (int32_t k = from; k < to; k++) {
				out[k] += (level + toTail * tail) * (one[k] + ringing * two[k]);
				tail *= tailCoef;
			}
			d.bodyEnv = 2.f * dark, d.tailEnv = tail;
		}
		if (burstWas != 0.f) {
			d.burstEnv = burst / p.burstLevel;
		}
	}
""" + s[j:]

# --- the level: punch, the amp envelope, the fade at the end, drive or clip, in one pass
i = s.index("void runFill(float* vals, int32_t n, float& anchor"); i = s.rindex("\n/// A run of a per sample", 0, i); j = s.index("} // namespace\n", i)
s = s[:i] + """
/// An envelope falling by a coefficient a sample, the same at any host block size: kept as its value at the start of its
/// current group of four (anchor) and how far into it it is (lane), and only the groups' starts carry on from one another.
/// one(i, value) for n samples from i on. pow holds 1, c, c^2, c^3, and pow4 is c^4. scale: what each value's multiplied by
template <class F>
[[gnu::always_inline]] inline void falling(int32_t i, int32_t n, float& anchorAt, uint8_t& laneAt, const std::array<float, 4>& pow, float pow4,
                                           float scale, F one) {
	float a = anchorAt;
	float value = a * pow[laneAt] * scale;
	const float coef = pow[1];
	const int32_t to = laneAt + (n - i);
	for (; i + 2 <= n; i += 2) {
		one(i, value);
		value *= coef;
		one(i + 1, value);
		value *= coef;
	}
	if (i < n) {
		one(i, value);
	}
	int32_t groups = to >> 2;
	for (; groups >= 4; groups -= 4) {
		a = a * pow4 * pow4 * pow4 * pow4;
	}
	for (; groups > 0; groups--) {
		a *= pow4;
	}
	anchorAt = a, laneAt = static_cast<uint8_t>(to & 3);
}
""" + s[j:]
r("""		const int32_t n = least(numSamples, kChunk - offset);
""", """		// (across a chunk's start in one go, if there's nothing there to end)
		const int32_t n = least(numSamples, across(*this, kind) ? kChunk : kChunk - offset);
""")
r("void Voice::renderRaw(Kind kind,", """/// What a chunk's start asks of each machine's envelopes: where one is, and where it's over
struct Over {
	uint8_t at; ///< In Voice::s_, in floats
	float below;
};
#define AT(x) static_cast<uint8_t>((__builtin_offsetof(Voice, x) - __builtin_offsetof(Voice, s_)) / sizeof(float))
constexpr float kToneGone = goneFor(Kind::TONE) / (kToneLevel * 6.2831853f * kToneMaxIndex);
constexpr Over kOver[][4] = {
    {{AT(s_.kik.pitchEnv), kSweepOver / kKikMaxDepth}, {AT(s_.kik.clickEnv), goneFor(Kind::KIK) / (kKikMaxKnock * 2.f)}},
    {{AT(s_.snr.pitchEnv), kSweepOver / kSnrMaxDepth},
     {AT(s_.snr.bodyEnv), goneFor(Kind::SNR) / kSnrBody},
     {AT(s_.snr.rattleEnv), goneFor(Kind::SNR) / (kSnrRattle * 6.2831853f * kSnrMaxIndex)},
     {AT(s_.snr.noiseEnv), goneFor(Kind::SNR) / (kSnrBurst * kSnrMaxNoise)}},
    {{AT(s_.metal.pitchEnv), kSweepOver / kMetalMaxDepth}, {AT(s_.metal.brightEnv), 1e-6f}},
    {{AT(s_.perc.pitchEnv), kSweepOver / kPercMaxDepth}, {AT(s_.perc.indexEnv), goneFor(Kind::PERC) / (kPercLevel * kPercMaxOvertone)}},
    {{AT(s_.tone.indexEnv), kToneGone}, {AT(s_.tone.pitchEnv), kToneGone}},
    {{AT(s_.chord.sweepEnv), goneFor(Kind::CHORD) / (4.f * kChordLevel * 6.2831853f * kChordMaxWave)}},
    {}, // (VSNR: chunk by chunk)
    {},
};
#undef AT
static_assert(static_cast<int>(Kind::KIK) == 0 && static_cast<int>(Kind::SNR) == 1 && static_cast<int>(Kind::METAL) == 2 && static_cast<int>(Kind::PERC) == 3
              && static_cast<int>(Kind::TONE) == 4 && static_cast<int>(Kind::CHORD) == 5 && static_cast<int>(Kind::VSNR) == 6 && static_cast<int>(Kind::CLAP) == 7);
/// Whether nothing's near being over, a chunk early (none of these falls 24 dB in one)
static bool across(const Voice& v, Kind kind) {
	constexpr float kMargin = 16.f;
	if (v.common_.ending || v.common_.level < kEndLevel * kMargin || kind == Kind::VSNR) {
		return false;
	}
	const float* const s = reinterpret_cast<const float*>(&v.s_);
	for (const Over& o : kOver[static_cast<int>(kind)]) {
		if (o.below == 0.f) {
			break;
		}
		const float env = s[o.at];
		if (env != 0.f && env < o.below * kMargin) {
			return false;
		}
	}
	return true;
}

void Voice::renderRaw(Kind kind,""")
i = s.index("		// Punch: the amp decay also runs a quarter longer\n"); j = s.index("		common_.pos += n;\n		numSamples -= n;", i)
s = s[:i] + """		// Punch: the amp decay also runs a quarter longer
		if (settings.punch) {
			// A soft clipper driven hard at the start and easing off over about 60 ms, which squares up and lifts the
			// attack like a compressor slamming: x (27 + x^2) (1 + env / 2) / ((27 + 9 x^2) drive), drive being 2 + 2 env,
			// and here 36 times that
			falling(0, n, common_.punchEnv, common_.punchLane, p_.punchPow, p_.punchCoef4, 2.f,
			        [&](int32_t i, float env2) __attribute__((always_inline)) {
				        const float drive = env2 + 2.f;
				        const float x = within(buf[i] * drive, -3.f, 3.f);
				        const float x2 = x * x;
				        buf[i] = x * (x2 + 27.f) * (drive + 2.f) / ((x2 + 3.f) * drive);
			        });
		}
		if (common_.ending) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] *= static_cast<float>(kChunk - offset - i) * (1.f / kChunk);
			}
		}

		// The amp envelope, which waits out any hold, then falls from where the hold left it, with the level
		// trim, then drive (so the tail cleans up as it dies away) or the clip. render()'s 12 dB up, as its amplitude has it
		const int32_t held = static_cast<int32_t>(least(common_.ampHold, static_cast<uint32_t>(n)));
		const float gain = (driven ? trim * p_.driveGain : trim * 4.f) * (settings.punch ? 1.f / 36.f : 1.f);
		const auto pass = [&](auto shape) __attribute__((always_inline)) {
			const float heldAt = common_.amp * gain;
			for (int32_t i = 0; i < held; i++) {
				raw[i] = shape(buf[i] * heldAt);
			}
			if (held > 0) {
				common_.ampHold -= held;
				common_.ampAnchor = common_.amp;
				common_.ampLane = 0;
			}
			if (common_.ampHold == 0) {
				falling(held, n, common_.ampAnchor, common_.ampLane, p_.ampPow, p_.ampCoef4, gain,
				        [&](int32_t i, float amp) __attribute__((always_inline)) { raw[i] = shape(buf[i] * amp); });
				common_.amp = common_.ampAnchor * p_.ampPow[common_.ampLane];
			}
		};
		if (driven) {
			pass([](float x) __attribute__((always_inline)) { // driveCurve(), four times over: x (4 / 9) (27 + x^2) / (3 + x^2)
				x = within(x, -3.f, 3.f);
				return x * (4.f / 9.f + (32.f / 3.f) / (x * x + 3.f));
			});
		}
		else {
			pass([](float x) __attribute__((always_inline)) { return within(x, -4.f, 4.f); });
		}
		raw += n;
		const float amp = common_.amp;
""" + s[j:]
r("	float amps[kChunk];\n", "")
r("	// The passes that run four at a time read and write on to the end of a group of four: zeroed so that's never junk\n", "")
# What only runs when a knob or a note comes: for its size (it's in the FM-1's RAM too)
r("void Voice::prepare(Kind kind,", "#ifdef BRIBE_FM1\n__attribute__((minsize))\n#endif\nvoid Voice::prepare(Kind kind,")
r("void Voice::start(Kind kind,", "#ifdef BRIBE_FM1\n__attribute__((minsize))\n#endif\nvoid Voice::start(Kind kind,")
p.write_text(s)
