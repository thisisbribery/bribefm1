/*
 * Cyc engines. See cyc.h for what these are.
 *
 * Copyright © 2026 the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/cyc.h"
#include "dsp/drum_synth/sine_q31.h"
#include <algorithm>
#include <cmath>
#if 0 // (NEON)
#include <arm_neon.h>
#endif

extern float* eng_raw; ///< the caller takes the next block as it comes from the engine (set to null once it's there)
namespace deluge::dsp::drum_synth::cyc {
namespace {
template <class T> [[gnu::always_inline]] inline T least(T a, T b) { return b < a ? b : a; }
template <class T> [[gnu::always_inline]] inline T most(T a, T b) { return a < b ? b : a; }
[[gnu::always_inline]] inline float least(float a, float b) { return __builtin_fminf(a, b); }
[[gnu::always_inline]] inline float most(float a, float b) { return __builtin_fmaxf(a, b); }
[[gnu::always_inline]] inline float within(float x, float lo, float hi) { return __builtin_fmaxf(__builtin_fminf(x, hi), lo); }
} // namespace

namespace cyc_detail {

constexpr float kPhaseToCycles = 1.f / 4294967296.f;
constexpr float kFullScale = 2147483520.f; ///< The largest float below 2^31, so clipping can't wrap

// The oscillators are integer: a phase is a uint32, 2^32 to the cycle, and a sine comes out q31. Phase modulation adds
// a fixed point offset to the phase, so the 32-bit wrap takes it into the cycle for nothing.

/// sin(2 pi phase / 2^32), q31: the drum synth's shared table (sine_q31.h)
using sine_q31::sine;

/// The same, from the nearest of the table's 1024 steps without interpolating: within 0.3% of full scale (-50 dB), for
/// modulators (where the error is a little phase noise) and for Metal's dense noise. Two instructions rather than
/// seven.
[[gnu::always_inline]] inline int32_t sineStep(uint32_t phase) {
	return sine_q31::kTable[(phase + (1u << (31 - sine_q31::kBits))) >> (32 - sine_q31::kBits)];
}

/// q31 to a float, -1 to 1
inline float toFloat(int32_t x) {
	return static_cast<float>(x) * (1.f / 2147483648.f);
}

/// A phase modulation depth in cycles, under 4 either way, as q29 for pmOffset()
constexpr int32_t depthQ29(float cycles) {
	return static_cast<int32_t>(cycles * 536870912.f);
}

/// The phase offset of a modulator x (q31) at a depth (q29 cycles): x * depth cycles, wrapped into the cycle
inline uint32_t pmOffset(int32_t x, int32_t depth) {
	return static_cast<uint32_t>(static_cast<int32_t>((static_cast<int64_t>(x) * depth) >> 32)) << 4;
}

/// A phase offset in cycles, under 8 either way, wrapped into the cycle
inline uint32_t cyclesOffset(float c) {
	return static_cast<uint32_t>(static_cast<int32_t>(c * 268435456.f)) << 4;
}

/// Per sample multiplier that falls by 60 dB in t60 seconds
inline float decayFor(float t60, float sampleRate) {
	if (t60 <= 0.f) {
		return 0.f;
	}
	return expf(-6.907755f / (t60 * sampleRate));
}

/// Uniform noise, -1 to 1
inline float noise(uint32_t& state) {
	state ^= state << 13;
	state ^= state >> 17;
	state ^= state << 5;
	return static_cast<float>(static_cast<int32_t>(state)) * (1.f / 2147483648.f);
}

/// A TPT state variable filter, after Andrew Simper's
using SvfCoefs = Voice::SvfCoefs;

inline SvfCoefs svfCoefs(float hz, float q, float sampleRate) {
	const float g = tanf(3.14159265f * within(hz, 10.f, 0.45f * sampleRate) / sampleRate);
	const float k = 1.f / q;
	SvfCoefs c;
	c.a1 = 1.f / (1.f + g * (g + k));
	c.a2 = g * c.a1;
	c.a3 = g * c.a2;
	c.k = k;
	return c;
}

struct SvfOut {
	float lp, bp, hp;
};

/// The top word of a product. (The barrier keeps the shifts after it apart: one step each on the top word, against a shift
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

inline SvfOut svf(Voice::Svf& s, const SvfCoefs& c, float x) {
	const float v3 = x - s.ic2;
	const float v1 = c.a1 * s.ic1 + c.a2 * v3;
	const float v2 = s.ic2 + c.a2 * s.ic1 + c.a3 * v3;
	s.ic1 = 2.f * v1 - s.ic1;
	s.ic2 = 2.f * v2 - s.ic2;
	return {v2, v1, x - c.k * v1 - v2};
}

/// Soft clip with unity slope at zero, approaching +-1
inline float softClip(float x) {
	x = __builtin_fmaxf(__builtin_fminf(x, 3.f), -3.f);
	return x * (27.f + x * x) / (27.f + 9.f * x * x);
}

#if 0 // (NEON)
/// 1 / d, four at a time: a reciprocal estimate and two Newton steps, to a couple of bits of float. No divide, which
/// the A9 does one at a time in 15 cycles.
[[gnu::always_inline]] inline float32x4_t recip4(float32x4_t d) {
	float32x4_t r = vrecpeq_f32(d);
	r = vmulq_f32(r, vrecpsq_f32(d, r));
	return vmulq_f32(r, vrecpsq_f32(d, r));
}
/// softClip(), four at a time
[[gnu::always_inline]] inline float32x4_t softClip4(float32x4_t x) {
	x = vminq_f32(vmaxq_f32(x, vdupq_n_f32(-3.f)), vdupq_n_f32(3.f));
	const float32x4_t x2 = vmulq_f32(x, x);
	const float32x4_t num = vmulq_f32(x, vaddq_f32(vdupq_n_f32(27.f), x2));
	return vmulq_f32(num, recip4(vmlaq_n_f32(vdupq_n_f32(27.f), x2, 9.f)));
}
#endif

/// Groups of four from n samples: the passes that run four at a time go on past n to the end of the group, into the
/// rest of the chunk buffer, so a part chunk costs no extra pass and the samples kept come out the same as in a whole
/// one
inline int32_t roundUp4(int32_t n) {
	return (n + 3) & ~3;
}

constexpr float kHoldKnob = 0.995f;

/// Samples per chunk. Which layers still sound is looked at once a chunk, the chunks counted from the start of the
/// note, so it sounds the same at any host block size.
constexpr int32_t kChunk = 64;
/// A voice ends once its level is below -60 dB, fading out over a chunk so it doesn't click
constexpr float kEndLevel = 1e-3f;
/// An envelope times the deepest sweep below this leaves the pitch within 0.02 cents of where it settles: the sweep is
/// over, and the oscillators go on at their resting pitch
constexpr float kSweepOver = 1e-5f;
/// A layer whose part of the output has fallen below this, at full scale, is left out: -110 dB, so a few left out
/// together still come to less than -100 dB
constexpr float kInaudible = 3e-6f;
/// The most the output stage can raise an engine's output: full drive, and punch at its start
constexpr float kMaxOutputGain = 5.6234133f * 1.5f;

} // namespace cyc_detail

using namespace cyc_detail;

// Engines -------------------------------------------------------------------------------------------------------------
// Each renders mono float samples, about -1 to 1, before the common amp envelope. prepare*() works out what the
// settings make, only when they change; render*() runs a chunk or part of one, chunkStart at the start of a chunk.

namespace {

/// n samples of a sine at a level into out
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

struct Ctx {
	const Settings& st;
	float sr;
	float hz; ///< The note's frequency
};

/// Linear interpolation through (x, y) points, x ascending
template <size_t N>
float interp(const std::array<float, N>& xs, const std::array<float, N>& ys, float x) {
	if (x <= xs[0]) {
		return ys[0];
	}
	for (size_t i = 1; i < N; i++) {
		if (x <= xs[i]) {
			const float f = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
			return ys[i - 1] + f * (ys[i] - ys[i - 1]);
		}
	}
	return ys[N - 1];
}

/// Amp decay: knob (0-127) to the time in seconds to fall 60 dB, through measured points, interpolated in log time.
/// On the engines whose originals hold at the top of the knob, so does this.
struct DecayCurve {
	std::array<float, 6> knob;
	std::array<float, 6> logT60;
	bool holdsAtTop = false;
};

constexpr DecayCurve kKikDecay{
    {0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-3.0f, -0.80f, 0.35f, 1.10f, 2.07f, 2.71f}, true};
constexpr DecayCurve kMetalDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -2.30f, -0.19f, 0.97f, 2.07f, 2.63f}};
constexpr DecayCurve kPercDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-3.0f, -1.97f, -0.06f, 1.07f, 2.16f, 2.69f}};
constexpr DecayCurve kToneDecay{
    {0.f, 16.f, 42.f, 64.f, 100.f, 127.f}, {-4.61f, -1.5f, -0.03f, 0.99f, 2.09f, 2.68f}, true};
constexpr DecayCurve kChordDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -1.6f, 0.f, 0.99f, 2.09f, 2.67f}};
constexpr DecayCurve kVsnrDecay{{0.f, 16.f, 33.f, 64.f, 100.f, 127.f}, {-3.0f, -2.6f, -2.3f, -1.31f, -0.76f, -0.12f}};
constexpr DecayCurve kClapDecay{{0.f, 32.f, 64.f, 100.f, 120.f, 127.f}, {-3.9f, -0.6f, -0.1f, 0.45f, 0.65f, 0.72f}};
constexpr DecayCurve kSnrDecay{{0.f, 16.f, 40.f, 64.f, 100.f, 127.f}, {-4.61f, -3.91f, -2.04f, -0.94f, 0.13f, 0.72f}};

float ampDecayTime(const DecayCurve& curve, float knob) {
	return expf(interp(curve.knob, curve.logT60, knob));
}

/// Each engine's level, so they all start near full scale at their default settings, before drive: peaks around -3 dB
/// for the tonal ones, -1 dB for the ones whose peak is a short crack
constexpr std::array<float, static_cast<size_t>(Kind::NUM_KINDS)> kLevelTrim{
    2.92f, // Cyc Kik
    3.13f, // Cyc Snr
    4.52f, // Cyc Metal
    3.85f, // Cyc Perc
    5.69f, // Cyc Tone
    7.24f, // Cyc Chord
    2.26f, // Vtg Snr
    2.02f, // clap eng
};

/// A part of an engine's output below this, before the level trim, is inaudible (see kInaudible)
constexpr float goneFor(Kind kind) {
	return kInaudible / (kLevelTrim[static_cast<size_t>(kind)] * kMaxOutputGain);
}

const DecayCurve& decayCurveFor(Kind kind) {
	switch (kind) {
	case Kind::SNR:
		return kSnrDecay;
	case Kind::METAL:
		return kMetalDecay;
	case Kind::PERC:
		return kPercDecay;
	case Kind::TONE:
		return kToneDecay;
	case Kind::CHORD:
		return kChordDecay;
	case Kind::VSNR:
		return kVsnrDecay;
	case Kind::CLAP:
		return kClapDecay;
	default:
		return kKikDecay;
	}
}

// Cyc Kik -------------------------------------------------------------------------------------------------------------
// A sine body two octaves under the note, swept down from above by a pitch envelope, then shaped:
// - Color: drive into a soft clipper, adding odd harmonics that last as long as the body
// - Shape: below 16 it rounds the peaks off; above, it adds a sharp spike on each peak, a buzz of odd harmonics, then
//   noise riding on those spikes, strongest around 96
// - Sweep: depth and speed of the pitch sweep, from none to about 13 times the final pitch
// - Contour: the length of the pitch sweep, from a short blip (0) to a long, boomy drop (127), plus the knock at the
//   start, a short burst of filtered noise and a click. The original's Contour barely does anything; at its default
//   (24) the sweep is as voiced.

constexpr std::array<float, 6> kKikSweepKnob{0.f, 16.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 6> kKikSweepDepth{0.f, 1.46f, 1.70f, 1.90f, 2.30f, 3.09f}; ///< ln(1 + start ratio)
constexpr std::array<float, 6> kKikSweepTime{0.010f, 0.011f, 0.022f, 0.046f, 0.023f, 0.012f};
constexpr std::array<float, 6> kKikShapeKnob{0.f, 16.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 6> kKikSpike{-0.05f, 0.f, 0.1f, 0.45f, 0.5f, 0.2f};
constexpr std::array<float, 6> kKikSpikeNoise{0.f, 0.f, 0.f, 0.f, 2.5f, 0.5f};
constexpr float kKikLevel = 0.23f;
constexpr float kKikMaxDepth = 22.f; ///< Deeper than the deepest sweep, e^3.09 - 1
constexpr float kKikMaxKnock = 0.54f;

/// sign(x) |x|^20: a narrow spike at each peak of a sine
inline float spike(float x) {
	const float x2 = x * x;
	const float x4 = x2 * x2;
	const float x8 = x4 * x4;
	const float x16 = x8 * x8;
	return x * x16 * x2;
}

/// How much Contour stretches a pitch sweep's time: 0.35 times at 0, as voiced at the engine's default, 5 times at 127
float sweepTimeScale(float contour, float atDefault) {
	if (contour <= atDefault) {
		return 0.35f * powf(1.f / 0.35f, contour / atDefault);
	}
	return powf(5.f, (contour - atDefault) / (1.f - atDefault));
}
constexpr float kKikContourDefault = 24.f / 127.f;

void startKik(Voice& v, const Ctx& c) {
	auto& k = v.s_.kik;
	k = {};
	k.pitchEnv = 1.f;
	k.clickEnv = 1.f;
	k.body.phase = 0;
}

void prepareKik(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.kik;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];

	p.fEnd = c.hz * 0.25f;
	p.depth = expf(interp(kKikSweepKnob, kKikSweepDepth, sweepKnob)) - 1.f;
	p.pitchCoef = decayFor(interp(kKikSweepKnob, kKikSweepTime, sweepKnob) * 6.907755f
	                           * sweepTimeScale(contour, kKikContourDefault),
	                       c.sr);
	p.incPerHz = 4294967296.f / c.sr;
	p.maxHz = 0.45f * c.sr;
	p.restInc = static_cast<uint32_t>(least(p.fEnd, p.maxHz) * p.incPerHz);

	// Shape: spikes, then feedback
	p.spikeAmount = interp(kKikShapeKnob, kKikSpike, shape * 127.f);
	p.spikeNorm = 1.f / (1.f + p.spikeAmount);
	p.spikeNoise = interp(kKikShapeKnob, kKikSpikeNoise, shape * 127.f);
	// The spikes reach the output through Color's drive (up to 6 times) and the level
	p.spikes = (std::abs(p.spikeAmount) + std::abs(p.spikeNoise)) * 1.05f * 6.f * kKikLevel >= goneFor(Kind::KIK);
	// Color: a blend from clean into a soft clipper driven harder as it comes in
	p.drive = 1.f + 5.f * color;
	p.driveNorm = color / softClip(p.drive);
	p.dry = 1.f - color;
	p.colored = color != 0.f;
	// Contour: knock level
	p.knock = 0.04f + 0.5f * contour * contour;
	p.clickCoef = decayFor(0.004f, c.sr);
}

[[gnu::always_inline]] inline void renderKik(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto k = v.s_.kik;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.kik;
	if (chunkStart && k.pitchEnv * kKikMaxDepth < kSweepOver) {
		k.pitchEnv = 0.f; // Over, at any Sweep
	}
	if (chunkStart && kKikMaxKnock * 2.f * k.clickEnv < goneFor(Kind::KIK)) {
		k.clickEnv = 0.f; // The knock is gone
	}
	const bool full = p.spikes || k.clickEnv != 0.f; // Spikes or knock, both riding on the noise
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
	v.s_.kik = k;
	v.common_.rng = rng;
}

// Cyc Snr -------------------------------------------------------------------------------------------------------------
// A sine body on the note with a short pitch drop, and a rattle: an FM pair (carrier three times the note, modulator
// twice it) whose index runs from a few clean odd partials up into noise. A burst of noise at the start gives the
// crack.
// - Color: tunes the rattle up, from 3 to 6 times the note
// - Shape: rattle index and noise, from tonal to all noise
// - Sweep: depth and length of the body's pitch drop
// - Contour: how fast the rattle's noise dies away, leaving its tone ringing

constexpr float kSnrBody = 0.3f;
constexpr float kSnrRattle = 0.035f;
constexpr float kSnrNoise = 0.05f;
constexpr float kSnrBurst = 0.045f;
constexpr float kSnrMaxDepth = 2.5f;
constexpr float kSnrMaxIndex = 1.2f;
constexpr float kSnrMaxNoise = 3.f; ///< The most the high passed noise reaches

void startSnr(Voice& v, const Ctx& c) {
	auto& d = v.s_.snr;
	d = {};
	d.pitchEnv = 1.f;
	d.rattleEnv = 1.f;
	d.noiseEnv = 1.f;
	d.bodyEnv = 1.f;
}

void prepareSnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.snr;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	p.incPerHz = 4294967296.f / c.sr;
	p.maxHz = 0.45f * c.sr;

	p.depth = 2.2f * powf(sweep, 0.8f);
	p.pitchCoef = decayFor(0.004f + 0.05f * sweep, c.sr);
	p.restInc = static_cast<uint32_t>(least(c.hz, p.maxHz) * p.incPerHz);
	p.modInc = static_cast<uint32_t>(least(2.f * c.hz, p.maxHz) * p.incPerHz);
	const float ratio = 3.f * powf(2.f, powf(color, 1.4f));
	p.carInc = static_cast<uint32_t>(least(ratio * c.hz, p.maxHz) * p.incPerHz);
	p.index = 0.1f + 1.1f * shape * shape;
	p.noiseAmount = powf(shape, 1.5f);
	// Contour: the rattle's index and noise fall away, from lasting the whole hit (0) to 70 ms (127)
	p.rattleCoef = (contour < 0.01f) ? 1.f : decayFor(0.07f / (contour * contour * 0.99f + 0.01f), c.sr);
	// The body cracks and dies quickly; the rattle carries the tail
	p.bodyCoef = decayFor(0.045f + 0.05f * sweep, c.sr);
	p.attackStep = 1.f / (0.0015f * c.sr);
	p.hp = svfCoefs(500.f, 0.7f, c.sr);
}

[[gnu::always_inline]] inline void renderSnr(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto d = v.s_.snr;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.snr;
	const float noteHz = v.p_.hz;
	if (chunkStart && d.pitchEnv * kSnrMaxDepth < kSweepOver) {
		d.pitchEnv = 0.f;
	}
	if (chunkStart) {
		const float gone = goneFor(Kind::SNR);
		if (kSnrBody * d.bodyEnv < gone) {
			d.bodyEnv = 0.f; // The body is gone
		}
		// The rattle's modulation moves its phase by up to index * rattleEnv cycles; the noise on it is quieter still
		if (kSnrRattle * 6.2831853f * kSnrMaxIndex * d.rattleEnv < gone) {
			d.rattleEnv = 0.f;
		}
		if (kSnrBurst * kSnrMaxNoise * d.noiseEnv < gone) {
			d.noiseEnv = 0.f;
		}
	}
	const bool rattleMod = d.rattleEnv != 0.f;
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
		f.ic1 *= 2147483648.f, f.ic2 *= 2147483648.f; // (the noise as it comes, 2^31)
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
	v.s_.snr = d;
	v.common_.rng = rng;
}

// Cyc Metal -----------------------------------------------------------------------------------------------------------
// Three phase modulation pairs at inharmonic ratios around five times the note, cross-coupled, driven hard enough to
// spread into a dense forest of partials, then high passed. Each pair's modulator is rocked by the last sample of the
// pair before it, so the three pairs run side by side rather than one after another. Hats at short decays, cymbals and
// bells at long ones.
// - Color: how far the ratios are pulled apart, from clustered to wide and bright
// - Shape: modulation depth, from a few metallic tones to dense noise
// - Sweep: a pitch drop on all partials at the start
// - Contour: how fast the top end dies away against the rest

constexpr std::array<float, 6> kMetalRatioLo{1.f, 1.3420f, 1.2001f, 1.6830f, 1.4513f, 2.1260f};
constexpr std::array<float, 6> kMetalRatioHi{1.f, 1.8137f, 1.5873f, 2.7461f, 2.2389f, 3.4317f};
constexpr float kMetalMaxDepth = 1.f;

void startMetal(Voice& v, const Ctx& c) {
	auto& m = v.s_.metal;
	m = {};
	m.pitchEnv = 1.f;
	m.brightEnv = 1.f;
	for (size_t i = 0; i < m.osc.size(); i++) {
		m.osc[i].phase = static_cast<uint32_t>(i) * 0x2545F491u; // spread the start phases
	}
}

void prepareMetal(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.metal;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;

	const float base = c.hz * 5.03f;
	for (size_t i = 0; i < p.inc.size(); i++) {
		const float ratio = kMetalRatioLo[i] + color * (kMetalRatioHi[i] - kMetalRatioLo[i]);
		p.inc[i] = least(base * ratio, 0.49f * c.sr) * incPerHz;
		p.restInc[i] = static_cast<uint32_t>(p.inc[i]);
	}
	const float index = 0.25f + 1.1f * shape * shape;
	p.index = depthQ29(index);
	p.halfIndex = depthQ29(0.5f * index);
	p.depth = 0.9f * sweep * sweep;
	p.pitchCoef = decayFor(0.02f + 0.06f * sweep, c.sr);
	p.brightCoef = (contour < 0.01f) ? 1.f : decayFor(0.03f / (contour * contour * 0.99f + 0.01f), c.sr);
	p.hp = svfCoefs(within(base * 1.5f, 300.f, 6000.f), 0.6f, c.sr);
	p.ring = svfCoefs(within(base * 2.5f, 500.f, 12000.f), 4.f, c.sr);
	// Contour's low pass closes from open to about 5 kHz
	p.cutLo = 1.f - expf(-6.2831853f * 4000.f / c.sr);
	p.cutHi = 1.f - expf(-6.2831853f * least(15000.f, 0.4f * c.sr) / c.sr);
}

/// The three pairs' sum, a quarter of each. at: the six phases, the modulators' half a step on, and their increments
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

[[gnu::always_inline]] inline void renderMetal(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto m = v.s_.metal;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.metal;
	constexpr float kLevel = 0.14f;
	if (chunkStart && m.pitchEnv * kMetalMaxDepth < kSweepOver) {
		m.pitchEnv = 0.f;
	}
	// Contour's low pass: once fully closed, it stays there (and its envelope doesn't sink into denormals)
	if (chunkStart && m.brightEnv < 1e-6f) {
		m.brightEnv = 0.f;
	}
	{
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
	v.s_.metal = m;
	v.common_.rng = rng;
}

// Cyc Perc ------------------------------------------------------------------------------------------------------------
// Two sines a major third apart (the note and 1.26 times it), the first phase modulated from just over half its pitch,
// plus a bright overtone riding on it. Toms, congas, blocks and bells.
// - Color: the overtone, coming in and climbing from 3 to 7 times the note
// - Shape: the modulation, growing sidebands around the note as the third fades: hollow to gnarly
// - Sweep: the pitch drop, slow and shallow in the middle of the knob, fast and deep at the top
// - Contour: how fast the overtone dies against the body, and the length of the pitch drop (as voiced at the default,
//   64), so it still does something with no overtone

constexpr float kPercContourDefault = 64.f / 127.f;
constexpr std::array<float, 5> kPercSweepKnob{0.f, 32.f, 64.f, 100.f, 127.f};
constexpr std::array<float, 5> kPercSweepDepth{0.f, 0.4f, 0.75f, 0.35f, 1.2f};
constexpr std::array<float, 5> kPercSweepTime{0.05f, 0.2f, 0.2f, 0.025f, 0.012f};
constexpr float kPercLevel = 0.1f;
constexpr float kPercMaxDepth = 1.25f;
constexpr float kPercMaxOvertone = 1.2f;

void startPerc(Voice& v, const Ctx& c) {
	auto& d = v.s_.perc;
	d = {};
	d.pitchEnv = 1.f;
	d.indexEnv = 1.f;
}

void preparePerc(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.perc;
	const float color = c.st.macro[0];
	const float shape = c.st.macro[1];
	const float sweepKnob = c.st.macro[2] * 127.f;
	const float contour = c.st.macro[3];
	p.incPerHz = 4294967296.f / c.sr;
	p.maxHz = 0.45f * c.sr;

	p.depth = interp(kPercSweepKnob, kPercSweepDepth, sweepKnob);
	p.pitchCoef = decayFor(interp(kPercSweepKnob, kPercSweepTime, sweepKnob) * 6.907755f
	                           * sweepTimeScale(contour, kPercContourDefault),
	                       c.sr);
	p.index = depthQ29(0.24f * shape * shape);
	p.levelB = 0.9f * (1.f - 0.75f * shape);
	p.ratioC = 1.f + 6.f * powf(color, 1.3f);
	p.levelC = 1.2f * powf(color, 0.8f);
	p.overtoneCoef = decayFor(0.08f + 6.f * (1.f - contour) * (1.f - contour), c.sr);
	p.restInc[0] = static_cast<uint32_t>(least(c.hz, p.maxHz) * p.incPerHz);
	p.restInc[1] = static_cast<uint32_t>(least(c.hz * 1.26f, p.maxHz) * p.incPerHz);
	p.restInc[2] = static_cast<uint32_t>(least(c.hz * p.ratioC, p.maxHz) * p.incPerHz);
	p.restInc[3] = static_cast<uint32_t>(least(c.hz * 0.52f, p.maxHz) * p.incPerHz);
}

[[gnu::always_inline]] inline void renderPerc(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto d = v.s_.perc;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.perc;
	const float noteHz = v.p_.hz;
	if (chunkStart && d.pitchEnv * kPercMaxDepth < kSweepOver) {
		d.pitchEnv = 0.f;
	}
	if (chunkStart && kPercLevel * kPercMaxOvertone * d.indexEnv < goneFor(Kind::PERC)) {
		d.indexEnv = 0.f; // The overtone is gone
	}
	const bool sweeping = d.pitchEnv != 0.f;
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
	v.s_.perc = d;
	v.common_.rng = rng;
}

// Cyc Tone ------------------------------------------------------------------------------------------------------------
// Two-operator FM on the note: a sine carrier phase modulated by a sine with a little self feedback, which spreads the
// sidebands into a smooth, slowly falling series.
// - Color: the modulator's ratio, knob / 12, so every 12 steps is a whole number ratio (24 = 2, odd harmonics) and the
//   steps between are inharmonic
// - Shape: modulation index, from a pure sine to a hollow, then folded, spectrum
// - Sweep: an extra burst of index at the start that falls away
// - Contour: how fast the index fades, from never (0) to a pluck that settles on a sine (127)

constexpr std::array<float, 5> kToneShapeKnob{0.f, 32.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 5> kToneIndex{0.f, 0.07f, 0.17f, 0.5f, 1.2f}; ///< cycles
constexpr std::array<float, 4> kToneSweepKnob{0.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 4> kToneBurst{0.f, 0.1f, 1.2f, 0.12f};
constexpr std::array<float, 4> kToneBurstTime{0.05f, 0.1f, 0.05f, 2.f};
constexpr float kToneFeedback = 0.127f;
constexpr std::array<float, 5> kToneContourKnob{0.f, 48.f, 64.f, 96.f, 127.f};
constexpr std::array<float, 5> kToneIndexTime{4.6f, 3.f, -1.2f, -3.5f, -4.6f}; ///< ln(seconds to fall 60 dB)
constexpr float kToneLevel = 0.125f;
constexpr float kToneMaxIndex = 1.2f; ///< The most of the index and of the burst

void startTone(Voice& v, const Ctx& c) {
	auto& d = v.s_.tone;
	d = {};
	d.indexEnv = 1.f;
	d.pitchEnv = 1.f; // the sweep's burst
}

void prepareTone(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.tone;
	const float colorKnob = c.st.macro[0] * 127.f;
	const float shapeKnob = c.st.macro[1] * 127.f;
	const float sweep = c.st.macro[2];
	const float contourKnob = c.st.macro[3] * 127.f;
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	p.carInc = static_cast<uint32_t>(least(c.hz, maxHz) * incPerHz);
	p.modInc = static_cast<uint32_t>(least(c.hz * colorKnob / 12.f, maxHz) * incPerHz);
	p.index = interp(kToneShapeKnob, kToneIndex, shapeKnob);
	p.indexCoef =
	    (contourKnob < 1.f) ? 1.f : decayFor(expf(interp(kToneContourKnob, kToneIndexTime, contourKnob)), c.sr);
	p.burst = interp(kToneSweepKnob, kToneBurst, sweep * 127.f);
	p.burstCoef = decayFor(interp(kToneSweepKnob, kToneBurstTime, sweep * 127.f), c.sr);
}

[[gnu::always_inline]] inline void renderTone(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto d = v.s_.tone;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.tone;
	if (chunkStart) {
		// The modulation moves the carrier's phase by up to idx cycles
		const float gone = goneFor(Kind::TONE) / (kToneLevel * 6.2831853f * kToneMaxIndex);
		if (d.indexEnv < gone) {
			d.indexEnv = 0.f;
		}
		if (d.pitchEnv < gone) {
			d.pitchEnv = 0.f;
		}
	}
	const bool modulated = (p.index != 0.f && d.indexEnv != 0.f) || (p.burst != 0.f && d.pitchEnv != 0.f);

	if (modulated) {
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
	v.s_.tone = d;
	v.common_.rng = rng;
}

// Cyc Chord -----------------------------------------------------------------------------------------------------------
// Four voices playing a chord from one note. Each voice is a sine bent towards a hollow, then a buzzy wave.
// - Color: the voicing, in 8 steps: unison, close, close, first inversion, dropped, second inversion, close with the
//   octave, spread
// - Shape: the chord, one of kNumChordShapes
// - Sweep: the wave, from sine through hollow (odd harmonics) to buzzy (all harmonics)
// - Contour: how fast the wave mellows back towards a sine

/// Semitones above the root for each voice. The same chords in the same order as the Cycles' CHORD machine (measured
/// from its output): three-note chords double the root.
constexpr std::array<std::array<int8_t, 4>, kNumChordShapes> kChords{{
    {0, 0, 12, 19}, // root, octave and fifth
    {0, 0, 0, 0},   // unison
    {0, 0, 0, 0},   // unison
    {0, 3, 7, 0},   // minor
    {0, 4, 7, 0},   // major
    {0, 2, 7, 0},   // sus2
    {0, 5, 7, 0},   // sus4
    {0, 3, 7, 10},  // m7
    {0, 4, 7, 10},  // 7
    {0, 3, 7, 11},  // m(maj7)
    {0, 4, 7, 11},  // maj7
    {0, 5, 7, 10},  // 7sus4
    {0, 3, 6, 9},   // dim7
    {0, 3, 7, 14},  // m(add9)
    {0, 4, 7, 14},  // add9
    {0, 3, 7, 9},   // m6
    {0, 4, 7, 9},   // 6
    {0, 3, 6, 0},   // dim
    {0, 4, 6, 0},   // (b5)
    {0, 3, 6, 10},  // m7b5
    {0, 4, 6, 10},  // 7b5
    {0, 4, 8, 0},   // aug
    {0, 3, 8, 10},  // m7#5
    {0, 4, 8, 10},  // 7#5
    {0, 3, 7, 8},   // m(b6)
    {0, 3, 10, 14}, // m9 (no 5th)
    {0, 4, 10, 14}, // 9 (no 5th)
    {0, 4, 6, 14},  // add9 b5
    {0, 4, 6, 11},  // maj7b5
    {0, 4, 10, 13}, // 7b9 (no 5th)
    {1, 5, 8, 1},   // a half step up, major
    {0, 5, 7, 8},   // sus4 b6
    {0, 4, 6, 7},   // major add b5
    {0, 4, 5, 9},   // 6 add 4
    {0, 4, 9, 11},  // 6 maj7
    {0, 4, 11, 14}, // maj9 (no 5th)
    {0, 5, 12, 17}, // fourths
    {0, 7, 12, 19}, // fifths
}};

/// Octaves added to each voice for each voicing
constexpr std::array<std::array<int8_t, 4>, 8> kVoicings{{
    {0, 0, 0, 0},   // unison: everything on the root
    {0, 0, 0, 0},   // close
    {0, 0, 0, 0},   // close
    {1, 0, 0, 0},   // first inversion: root up
    {0, -1, -1, 0}, // dropped: middle voices down
    {1, 1, 0, 0},   // second inversion
    {0, 0, 0, 1},   // close, top voice up an octave
    {0, 1, 1, 1},   // spread
}};

constexpr float kChordLevel = 0.045f;
constexpr float kChordMaxWave = 0.22f + 0.12f; ///< The most of odd and fb together

void startChord(Voice& v, const Ctx& c) {
	auto& d = v.s_.chord;
	d = {};
	d.sweepEnv = 1.f;
	for (size_t i = 0; i < d.osc.size(); i++) {
		d.osc[i].phase = static_cast<uint32_t>(i) * 0x2545F491u;
	}
}

void prepareChord(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.chord;
	const float colorKnob = c.st.macro[0] * 127.f;
	const int32_t shape =
	    std::clamp<int32_t>(static_cast<int32_t>(c.st.macro[1] * kNumChordShapes), 0, kNumChordShapes - 1);
	const float sweep = c.st.macro[2];
	const float contour = c.st.macro[3];
	const float incPerHz = 4294967296.f / c.sr;
	const float maxHz = 0.45f * c.sr;

	const int32_t voicing = std::clamp<int32_t>(static_cast<int32_t>(colorKnob / 16.f), 0, 7);
	for (size_t i = 0; i < 4; i++) {
		const int32_t semis = (voicing == 0) ? 0 : kChords[shape][i] + 12 * kVoicings[voicing][i];
		// Unison spreads its voices by a few cents, so it's thick rather than just loud
		const float detune = (voicing == 0) ? (static_cast<float>(i) - 1.5f) * 0.004f : 0.f;
		const float hz = least(c.hz * exp2f(static_cast<float>(semis) / 12.f + detune), maxHz);
		p.inc[i] = static_cast<uint32_t>(hz * incPerHz);
		p.inc2[i] = static_cast<uint32_t>(least(2.f * hz, maxHz) * incPerHz);
	}
	// Sweep: odd harmonics from a modulator at twice the pitch, then all of them from feedback
	p.odd = 0.22f * least(sweep * 2.f, 1.f) * least(sweep * 2.f, 1.f);
	p.fb = 0.12f * most(sweep - 0.3f, 0.f) / 0.7f;
	p.sweepCoef = (contour < 0.2f) ? 1.f : decayFor(0.15f / ((contour - 0.2f) * (contour - 0.2f) + 0.002f), c.sr);
}

/// How far the chord's wave moves each phase: the odd harmonics' depth, going evenly by a step, and how much of that the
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

[[gnu::always_inline]] inline void renderChord(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& d = v.s_.chord;
	const auto& p = v.p_.e.chord;
	// The wave moves each voice's phase by up to sweepEnv * (odd + fb) cycles
	if (chunkStart && 4.f * kChordLevel * 6.2831853f * kChordMaxWave * d.sweepEnv < goneFor(Kind::CHORD)) {
		d.sweepEnv = 0.f;
	}
	const bool wave = d.sweepEnv != 0.f && (p.odd != 0.f || p.fb != 0.f);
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
}

// Vtg Snr -------------------------------------------------------------------------------------------------------------
// A vintage-style snare: a two-operator FM body on the note with a pitch sweep, and a cluster of high inharmonic modes
// (fixed in pitch, around 3 to 6 kHz) roughened by noise, the snares.
// - Inharm: the body's modulator ratio, from harmonic to clangy
// - Freq Complex: how strong and dense the high cluster is against the body
// - Pitch Sweep: depth and length of the body's pitch drop
// - Mod Envelope: depth and length of the body's modulation, the knock in the attack

constexpr std::array<float, 4> kVsnrModes{2870.f, 3730.f, 4610.f, 5330.f};
constexpr float kVsnrBody = 0.3f;
constexpr float kVsnrMaxDepth = 1.f;
constexpr float kVsnrMaxModDepth = 0.25f;
/// The most the snares come to for each unit of their envelope: the top cluster level, four modes, and the noise
constexpr float kVsnrMaxSnares = 0.15f * (0.25f * 4.f + 1.5f * 3.f);

void startVsnr(Voice& v, const Ctx& c) {
	auto& d = v.s_.vsnr;
	d = {};
	d.pitchEnv = 1.f;
	d.modEnv = 1.f;
	d.clusterEnv = 1.f;
	for (size_t i = 0; i < d.cluster.size(); i++) {
		d.cluster[i].phase = static_cast<uint32_t>(i) * 0x2545F491u;
	}
}

void prepareVsnr(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.vsnr;
	const float inharm = c.st.macro[0];
	const float complex = c.st.macro[1];
	const float sweep = c.st.macro[2];
	const float menv = c.st.macro[3];
	p.incPerHz = 4294967296.f / c.sr;
	p.maxHz = 0.45f * c.sr;

	p.depth = 0.75f * sweep * sweep;
	p.pitchCoef = decayFor(0.02f + 0.12f * sweep * sweep, c.sr);
	p.ratio = 1.f + 1.41f * inharm;
	p.modDepth = 0.25f * menv;
	p.modCoef = decayFor(0.01f + 0.15f * menv * menv, c.sr);
	p.restInc = static_cast<uint32_t>(least(c.hz, p.maxHz) * p.incPerHz);
	p.restModInc = static_cast<uint32_t>(least(c.hz * p.ratio, p.maxHz) * p.incPerHz);
	// The body follows the amp decay. The snares have their own 0.25 s decay, and only feel the amp decay half as much,
	// so at short decays they ring past the body and at long ones the body rings past them. The common amp envelope is
	// applied after, so it's divided back out here: sqrt(amp) and 1 / amp are followed as envelopes of their own.
	p.clusterCoef = decayFor(0.25f, c.sr);
	const float ampCoef = v.p_.ampCoef;
	p.sqrtAmpCoef = sqrtf(ampCoef);
	p.invAmpCoef = 1.f / ampCoef;
	float coef64 = ampCoef;
	for (int32_t i = 0; i < 6; i++) {
		coef64 *= coef64;
	}
	p.ampCoef64 = coef64;
	for (size_t i = 0; i < 4; i++) {
		p.modeInc[i] = static_cast<uint32_t>(least(kVsnrModes[i], p.maxHz) * p.incPerHz);
	}
	p.clusterLevel = 0.15f * (0.25f + 0.75f * complex);
	p.roughness = 0.05f + 0.25f * complex;
	p.bp = svfCoefs(3500.f, 0.9f, c.sr);
}

[[gnu::always_inline]] inline void renderVsnr(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto d = v.s_.vsnr;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.vsnr;
	const float noteHz = v.p_.hz;
	if (chunkStart && d.pitchEnv * kVsnrMaxDepth < kSweepOver) {
		d.pitchEnv = 0.f;
	}
	if (chunkStart) {
		const float gone = goneFor(Kind::VSNR);
		// The body's modulation moves its phase by up to modDepth * modEnv cycles
		if (kVsnrBody * 6.2831853f * kVsnrMaxModDepth * d.modEnv < gone) {
			d.modEnv = 0.f;
		}
		const float amp = v.common_.amp;
		d.sqrtAmp = sqrtf(amp);
		d.invAmp = 1.f / most(amp, 1e-5f);
		// Once the amp envelope is on them, the snares come out at min(clusterEnv, sqrt(amp)) at most
		if (kVsnrMaxSnares * least(d.clusterEnv, d.sqrtAmp) < gone) {
			d.clusterEnv = 0.f;
		}
	}
	const int32_t* const table = sine_q31::kTable.data();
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
	v.s_.vsnr = d;
	v.common_.rng = rng;
}

/// Vtg Snr's level: its snares outlast the amp envelope at short decays. It ends no later than at the amp envelope's
/// -100 dB, where every engine used to end.
float vsnrLevel(const Voice& v) {
	const float amp = v.common_.amp;
	if (amp * v.p_.e.vsnr.ampCoef64 < 1e-5f) {
		return amp;
	}
	return most(amp, least(v.s_.vsnr.clusterEnv, sqrtf(amp)));
}

// clap eng ------------------------------------------------------------------------------------------------------------
// Three quick claps of band passed noise, then a tail through a resonant body that drops fast, then rings on. The amp
// decay shapes only the tail, so the claps stay the same at any decay. The note moves the body and filters.
// - Body Char: brightness of the claps and the body's resonance, from a dull thud to a ringing box
// - Balance: the tail against the claps, from all tail to claps alone
// - Spacing Crunch: the gap between claps (6 to 24 ms), and grit in the noise as it goes up
// - Body Envelope: how fast the tail darkens

constexpr int32_t kClapBursts = 3;

void startClap(Voice& v, const Ctx& c) {
	auto& d = v.s_.clap;
	d = {};
	d.burstEnv = 1.f;
	d.tailEnv = 1.f;
	d.bodyEnv = 1.f;
	d.burstIndex = 0;
	d.samplesToBurst = 0;
	const float spacing = 0.006f + 0.018f * c.st.macro[2];
	v.common_.ampHold = static_cast<uint32_t>(spacing * kClapBursts * c.sr);
}

void prepareClap(Voice& v, const Ctx& c) {
	auto& p = v.p_.e.clap;
	const float bodyChar = c.st.macro[0];
	const float balance = c.st.macro[1];
	const float crunch = c.st.macro[2];
	const float bodyEnvKnob = c.st.macro[3];
	const float pitch = c.hz / 261.63f; // the note moves the filters, C4 = as measured

	p.spacing = static_cast<int32_t>((0.006f + 0.018f * crunch) * c.sr);
	p.burstCoef = decayFor(0.022f, c.sr);
	p.bp = svfCoefs(1000.f * pitch, 1.1f, c.sr);
	p.bp2 = svfCoefs(2400.f * pitch, 1.5f, c.sr);
	p.body = svfCoefs(900.f * pitch, 1.f + 9.f * bodyChar, c.sr);
	p.bodyGain = 1.f / (1.f + 4.f * bodyChar); // a band pass peaks at its Q
	p.darkCoef = decayFor(0.05f + 1.5f * (1.f - bodyEnvKnob) * (1.f - bodyEnvKnob), c.sr);
	p.burstLevel = 0.4f * (0.8f + 0.4f * balance);
	p.tailLevel = 0.4f * (1.f - balance * balance);
	p.burstBright = 0.3f + 1.5f * bodyChar * bodyChar;
	p.tailFastCoef = decayFor(0.2f, c.sr);                  // the tail's first drop, before the amp decay takes over
	const float grit = most(crunch - 0.4f, 0.f) * 1.6f; // sample-and-hold roughness
	p.holdSamples = 1 + static_cast<int32_t>(grit * 6.f);
}

[[gnu::always_inline]] inline void renderClap(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto d = v.s_.clap;
	uint32_t rng = v.common_.rng;
	const auto& p = v.p_.e.clap;

	float one[kChunk], two[kChunk];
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
	v.s_.clap = d;
	v.common_.rng = rng;
}

/// Level trim, then drive after the amp envelope (amp, sample by sample), so the tail cleans up as it dies away. Added
/// into out at the Deluge's level: each sample (1 = full scale) times amplitude, which steps by amplitudeIncrement
/// before each sample, and amplitude comes back moved on. in and amp are read in whole groups of four, past n to the
/// end of the group.
#if 0 // (NEON)
[[gnu::always_inline]] inline float32x4_t shape4(const float* in, const float* amp, float trim, float gain,
                                                 bool driven) {
	float32x4_t x = vmulq_n_f32(vmulq_f32(vld1q_f32(in), vld1q_f32(amp)), trim);
	if (driven) {
		x = softClip4(vmulq_n_f32(x, gain));
	}
	return vminq_f32(vmaxq_f32(x, vdupq_n_f32(-1.f)), vdupq_n_f32(1.f));
}

void output(const float* in, const float* amp, int32_t* out, int32_t n, float trim, float gain, bool driven,
            int32_t& amplitude, int32_t amplitudeIncrement) {
	const int32_t whole = n & ~3;
	int32x4_t amps = vaddq_s32(vdupq_n_s32(amplitude), vmulq_n_s32(int32x4_t{1, 2, 3, 4}, amplitudeIncrement));
	const int32x4_t step = vdupq_n_s32(amplitudeIncrement * 4);
	for (int32_t i = 0; i < whole; i += 4) {
		const float32x4_t y = shape4(in + i, amp + i, trim, gain, driven);
		const int32x4_t add = vcvtq_s32_f32(vmulq_f32(y, vcvtq_f32_s32(amps)));
		vst1q_s32(out + i, vaddq_s32(vld1q_s32(out + i), add));
		amps = vaddq_s32(amps, step);
	}
	if (whole < n) {
		// The last one to three, the same way, so they come out the same at any host block size
		const float32x4_t y = shape4(in + whole, amp + whole, trim, gain, driven);
		std::array<int32_t, 4> rest{};
		std::copy(out + whole, out + n, rest.begin());
		const int32x4_t add = vcvtq_s32_f32(vmulq_f32(y, vcvtq_f32_s32(amps)));
		vst1q_s32(rest.data(), vaddq_s32(vld1q_s32(rest.data()), add));
		std::copy(rest.begin(), rest.begin() + (n - whole), out + whole);
	}
	amplitude += amplitudeIncrement * n;
}
#else
#endif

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
} // namespace

// Voice ---------------------------------------------------------------------------------------------------------------

void Voice::reset() {
	*this = Voice{};
	kind_ = Kind::NUM_KINDS;
	pendingTrigger_ = false;
	finished_ = true;
	prepared_ = false;
}

#ifdef BRIBE_FM1
__attribute__((minsize))
#endif
void Voice::start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	finished_ = false;
	const uint32_t seed = common_.rng;
	common_ = Common{};
	common_.rng = (seed != 0) ? seed : 0x9E3779B9u;
	common_.amp = 1.f;
	common_.ampAnchor = 1.f;
	common_.punchEnv = 1.f;
	common_.level = 1.f;
	const Ctx c{settings, sampleRate, static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate};
	switch (kind) {
	case Kind::KIK:
		startKik(*this, c);
		break;
	case Kind::SNR:
		startSnr(*this, c);
		break;
	case Kind::METAL:
		startMetal(*this, c);
		break;
	case Kind::PERC:
		startPerc(*this, c);
		break;
	case Kind::TONE:
		startTone(*this, c);
		break;
	case Kind::CHORD:
		startChord(*this, c);
		break;
	case Kind::VSNR:
		startVsnr(*this, c);
		break;
	case Kind::CLAP:
		startClap(*this, c);
		break;
	case Kind::NUM_KINDS:
		break;
	}
}

bool Voice::preparedFor(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) const {
	return prepared_ && p_.kind == kind && p_.phaseIncrement == phaseIncrement && p_.sampleRate == sampleRate
	       && p_.macro == settings.macro && p_.decay == settings.decay && p_.drive == settings.drive
	       && p_.punch == settings.punch;
}

/// 1, c, c^2, c^3, and c^4 into pow4, for runs of a per sample coefficient c four at a time
inline std::array<float, 4> powers(float c, float& pow4) {
	const float c2 = c * c;
	pow4 = c2 * c2;
	return {1.f, c, c2, c2 * c};
}

#ifdef BRIBE_FM1
__attribute__((minsize))
#endif
void Voice::prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	// A patch cable on a knob or on pitch changes one of these every buffer: only the part that changed is worked out
	// again. Vtg Snr's engine part follows the amp decay too.
	const bool sameAmp = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.decay == settings.decay
	                     && p_.punch == settings.punch;
	const bool sameDrive = prepared_ && p_.drive == settings.drive;
	const bool sameEngine = prepared_ && p_.kind == kind && p_.sampleRate == sampleRate && p_.macro == settings.macro
	                        && p_.phaseIncrement == phaseIncrement && (sameAmp || kind != Kind::VSNR);
	const bool sameRate = prepared_ && p_.sampleRate == sampleRate;
	p_.macro = settings.macro;
	p_.decay = settings.decay;
	p_.drive = settings.drive;
	p_.sampleRate = sampleRate;
	p_.phaseIncrement = phaseIncrement;
	p_.kind = kind;
	p_.punch = settings.punch;
	prepared_ = true;

	p_.hz = static_cast<float>(phaseIncrement) * kPhaseToCycles * sampleRate;
	if (!sameAmp) {
		const DecayCurve& curve = decayCurveFor(kind);
		const bool hold = curve.holdsAtTop && settings.decay >= kHoldKnob;
		const float punchStretch = settings.punch ? 1.25f : 1.f;
		p_.ampCoef = hold ? 1.f : decayFor(ampDecayTime(curve, settings.decay * 127.f) * punchStretch, sampleRate);
		p_.ampPow = powers(p_.ampCoef, p_.ampCoef4);
	}
	if (!sameDrive) {
		p_.driveGain = driveGainFor(settings.drive);
	}
	if (!sameRate) {
		p_.punchCoef = decayFor(0.18f, sampleRate);
		p_.punchPow = powers(p_.punchCoef, p_.punchCoef4);
	}
	if (sameEngine) {
		return;
	}

	const Ctx c{settings, sampleRate, p_.hz};
	switch (kind) {
	case Kind::KIK:
		prepareKik(*this, c);
		break;
	case Kind::SNR:
		prepareSnr(*this, c);
		break;
	case Kind::METAL:
		prepareMetal(*this, c);
		break;
	case Kind::PERC:
		preparePerc(*this, c);
		break;
	case Kind::TONE:
		prepareTone(*this, c);
		break;
	case Kind::CHORD:
		prepareChord(*this, c);
		break;
	case Kind::VSNR:
		prepareVsnr(*this, c);
		break;
	case Kind::CLAP:
		prepareClap(*this, c);
		break;
	case Kind::NUM_KINDS:
		break;
	}
}

void Voice::render(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                   int32_t numSamples) {
	// Added at full scale into a cleared buffer: the same samples as replacing it
	std::fill(out, out + numSamples, 0);
	int32_t amplitude = static_cast<int32_t>(kFullScale);
	renderAdd(kind, settings, phaseIncrement, sampleRate, out, numSamples, amplitude, 0);
}

/// What a chunk's start asks of each machine's envelopes: where one is, and where it's over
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

void Voice::renderRaw(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, float* raw, int32_t numSamples) {
	// Nothing to play: out is left as it is, and the Deluge's amplitude moves on
	float* const room = raw;
	const int32_t total = numSamples;
	auto silence = [&]() { // the rest of the block
		for (int32_t i = total - numSamples; i < total; i++) {
			room[i] = 0.f;
		}
	};
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			// Never triggered: nothing to play
			silence();
			return;
		}
		start(kind, settings, phaseIncrement, sampleRate);
	}
	if (finished_) {
		silence();
		return;
	}
	if (!preparedFor(kind, settings, phaseIncrement, sampleRate)) {
		prepare(kind, settings, phaseIncrement, sampleRate);
	}

	const float trim = kLevelTrim[static_cast<size_t>(kind)];
	const bool driven = settings.drive > 0.f;
	float buf[kChunk];
	while (numSamples > 0) {
		// Chunks count from the start of the note, so a host block can start or end part way through one
		const int32_t offset = static_cast<int32_t>(common_.pos % kChunk);
		// (across a chunk's start in one go, if there's nothing there to end)
		const int32_t n = least(numSamples, across(*this, kind) ? kChunk : kChunk - offset);
		const bool chunkStart = offset == 0;
		// Below -60 dB the voice fades out over the next chunk, then it's done
		if (chunkStart && common_.level < kEndLevel) {
			common_.ending = true;
		}

		switch (kind) {
		case Kind::KIK:
			renderKik(*this, buf, n, chunkStart);
			break;
		case Kind::SNR:
			renderSnr(*this, buf, n, chunkStart);
			break;
		case Kind::METAL:
			renderMetal(*this, buf, n, chunkStart);
			break;
		case Kind::PERC:
			renderPerc(*this, buf, n, chunkStart);
			break;
		case Kind::TONE:
			renderTone(*this, buf, n, chunkStart);
			break;
		case Kind::CHORD:
			renderChord(*this, buf, n, chunkStart);
			break;
		case Kind::VSNR:
			renderVsnr(*this, buf, n, chunkStart);
			break;
		case Kind::CLAP:
			renderClap(*this, buf, n, chunkStart);
			break;
		case Kind::NUM_KINDS:
			std::fill(buf, buf + n, 0.f);
			break;
		}

		// Punch: the amp decay also runs a quarter longer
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
		common_.pos += n;
		numSamples -= n;

		const float level = (kind == Kind::VSNR) ? vsnrLevel(*this) : amp;
		if (!common_.ending) {
			common_.level = level;
		}
		else if (common_.pos % kChunk != 0) {
			common_.level = level * static_cast<float>(kChunk - offset - n) * (1.f / kChunk);
		}
		else {
			finished_ = true;
			common_.amp = 0.f;
			common_.level = 0.f;
			silence();
			return;
		}
	}
}

void Voice::renderAdd(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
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

float ampDecaySeconds(Kind kind, float knob, bool punch) {
	const DecayCurve& curve = decayCurveFor(kind);
	if (curve.holdsAtTop && knob / 127.f >= kHoldKnob) {
		return 1000.f;
	}
	return ampDecayTime(curve, knob) * (punch ? 1.25f : 1.f);
}

} // namespace deluge::dsp::drum_synth::cyc
