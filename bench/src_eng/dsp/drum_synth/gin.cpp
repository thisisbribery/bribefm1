/*
 * GIN drum voice. See gin.h for what this is, where it comes from, and the MIT notices of the code it is derived from.
 *
 * Deluge port Copyright © 2026 thisisbribery and the Deluge community.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Portions derived from libpo32 (Copyright (c) 2026 Eric Lewis) and the GIN synthesis core (Copyright (c) 2026
 * SquareWave Studio), both MIT licensed: see gin.h.
 */

#include "dsp/drum_synth/gin.h"
#include <algorithm>
#include <cmath>

namespace deluge::dsp::drum_synth::gin {

namespace {

constexpr float kSampleRate = 44100.f;
constexpr float kInvSampleRate = 1.f / kSampleRate;
constexpr float kTwoPi = 6.283185307f;
constexpr float kPhaseToCycles = 1.f / 4294967296.f;

constexpr float kEnvFloor = 0.001f; ///< Envelopes run from here to 1 and back: 60 dB
constexpr float kEnvSpan = 1.f / kEnvFloor;
/// Envelope time to 60 dB down: where the voice is called finished
constexpr float kEndScale = 1.f;
/// And for 40 dB, where culling treats it like a releasing voice
constexpr float kQuietScale = 40.f / 60.f;
constexpr float kOneThird = 1.f / 3.f;
constexpr float kTwoThirds = 2.f / 3.f;

// libpo32's control maps
// -----------------------------------------------------------------------------------------------

float attackSeconds(float x) {
	return (x <= 0.f) ? 0.f : x * 0.03981071706f * std::pow(10.f, 2.4f * x);
}

float decaySeconds(float x) {
	return 0.01f * std::pow(1000.f, x);
}

/// 20 Hz to 20 kHz
float paramToHz(float x) {
	return 20.f * std::pow(1000.f, x);
}

float modHz(float rate, bool sine) {
	return (sine ? 2000.f : 20000.f) * rate * std::pow(10.f, (sine ? 3.5f : 4.f) * (rate - 1.f));
}

float dbToGain(float db) {
	return std::pow(10.f, db * 0.05f);
}

/// The mix control as a pan between the two layers, each dipping 25 dB as it goes
float mixOscGain(float mix) {
	const float pan = mix * 2.f - 1.f;
	return (pan < 0.f) ? 1.f : (1.f - pan) * dbToGain(-25.f * pan);
}
float mixNoiseGain(float mix) {
	const float pan = mix * 2.f - 1.f;
	return (pan >= 0.f) ? 1.f : (1.f + pan) * dbToGain(25.f * pan);
}

// Filters: the RBJ cookbook biquads, as libpo32 designs them
// -----------------------------------------------------------

using Biquad = Voice::Biquad;

Biquad biquad(float b0, float b1, float b2, float a0, float a1, float a2) {
	return {b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0};
}

Biquad noiseFilterFor(NoiseFilter type, float hz, float q) {
	const float w0 = kTwoPi * hz * kInvSampleRate;
	const float alpha = std::sin(w0) / (2.f * q);
	const float c = std::cos(w0);
	switch (type) {
	case NoiseFilter::LOW_PASS:
		return biquad((1.f - c) * 0.5f, 1.f - c, (1.f - c) * 0.5f, 1.f + alpha, -2.f * c, 1.f - alpha);
	case NoiseFilter::BAND_PASS:
		return biquad(alpha, 0.f, -alpha, 1.f + alpha, -2.f * c, 1.f - alpha);
	case NoiseFilter::HIGH_PASS:
		return biquad((1.f + c) * 0.5f, -(1.f + c), (1.f + c) * 0.5f, 1.f + alpha, -2.f * c, 1.f - alpha);
	default:
		return {1.f, 0.f, 0.f, 0.f, 0.f}; // Off: the noise as it is
	}
}

Biquad peakFor(float hz, float db) {
	const float a = std::pow(10.f, db / 40.f);
	const float w0 = kTwoPi * hz * kInvSampleRate;
	const float alpha = std::sin(w0) * 0.5f;
	const float c = std::cos(w0);
	return biquad(1.f + alpha * a, -2.f * c, 1.f - alpha * a, 1.f + alpha / a, -2.f * c, 1.f - alpha / a);
}

/// Transposed direct form II
inline float process(const Biquad& f, float& z1, float& z2, float x) {
	const float y = f.b0 * x + z1;
	z1 = f.b1 * x - f.a1 * y + z2;
	z2 = f.b2 * x - f.a2 * y;
	return y;
}

// Per sample helpers
// ---------------------------------------------------------------------------------------------------

/// sin(2 pi phase / 2^32), to about -100 dB, without a table: for a phase already folded into the quarter cycles either
/// side of nothing, 2^30 to the quarter
[[gnu::always_inline]] inline float sineOf(int32_t quarter) {
	const float x = static_cast<float>(quarter) * kPhaseToCycles;
	const float x2 = x * x;
	return x * (6.283185307f + x2 * (-41.341702f + x2 * (81.605249f + x2 * (-76.705859f + x2 * 42.058693f))));
}
/// sin(2 pi phase / 2^32), to about -100 dB, without a table
inline float sine(uint32_t phase) {
	float x = static_cast<float>(static_cast<int32_t>(phase)) * kPhaseToCycles;
	if (x > 0.25f) {
		x = 0.5f - x;
	}
	else if (x < -0.25f) {
		x = -0.5f - x;
	}
	const float x2 = x * x;
	return x * (6.283185307f + x2 * (-41.341702f + x2 * (81.605249f + x2 * (-76.705859f + x2 * 42.058693f))));
}

/// 2^x, to about 1e-7, for the pitch modulation
inline float exp2Fast(float x) {
	x = std::clamp(x, -120.f, 120.f);
	int32_t i = static_cast<int32_t>(x);
	if (x < static_cast<float>(i)) {
		i--;
	}
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f + f * (0.69314718f + f * (0.24022650f + f * (0.05550411f + f * (0.00961813f + f * 0.00133336f))));
	union {
		uint32_t u;
		float f;
	} scale{static_cast<uint32_t>(i + 127) << 23};
	return p * scale.f;
}

/// libpo32's noise: a linear congruential generator, 0 to 1
inline float randomUnit(uint32_t& state) {
	state = state * 1103515245u + 12345u;
	return static_cast<float>(state & 0x7fffffffu) * (1.f / 2147483647.f);
}

inline float symLimit(float x) {
	return 0.5f * (std::abs(x + 1.f) - std::abs(x - 1.f));
}

} // namespace

float levelGain(float level) {
	if (level < 1.0e-4f) {
		return 0.f;
	}
	const float db = 60.f * level - 49.f - 1.f / level;
	return (db < -500.f) ? 0.f : dbToGain(db);
}

float levelForDb(float db) {
	// 60 L - 49 - 1 / L = db, solved for L
	const float b = 49.f + db;
	return std::clamp((b + std::sqrt(b * b + 240.f)) / 120.f, 0.f, 1.f);
}

void Voice::reset() {
	prepared_ = false;
	pendingTrigger_ = false;
	finished_ = true;
	start();
	finished_ = true;
}

void Voice::start() {
	n_ = 0;
	phase_ = 0;
	rand_ = 123456789u;
	oscEnv_ = kEnvFloor;
	oscSynced_ = false;
	nEnv_ = kEnvFloor;
	nSynced_ = false;
	modEnv_ = 1.f;
	modS_ = 1.f;
	modC_ = 0.f;
	modState_ = 0.f;
	if (prepared_ && preparedFor_.modMode == ModMode::NOISE) {
		modState_ = randomUnit(rand_) * 2.f - 1.f;
	}
	nz1_ = nz2_ = ez1_ = ez2_ = 0.f;
	finished_ = false;
}

void Voice::prepare(const Settings& s) {
	preparedFor_ = s;
	prepared_ = true;

	oscAtk_ = attackSeconds(s.toneAttack);
	oscDcy_ = decaySeconds(s.toneDecay);
	nAtk_ = attackSeconds(s.noiseAttack);
	nDcy_ = decaySeconds(s.noiseDecay);

	oscAtkCoef_ = (oscAtk_ > 0.f) ? std::pow(kEnvSpan, kInvSampleRate / oscAtk_) : 1.f;
	oscDcyCoef_ = std::pow(kEnvFloor, kInvSampleRate / oscDcy_);
	nAtkCoef_ = (nAtk_ > 0.f) ? std::pow(kEnvSpan, kInvSampleRate / nAtk_) : 1.f;
	nDcyCoef_ = std::pow(kEnvFloor, kInvSampleRate / nDcy_);

	linAtk_ = nAtk_ * kTwoThirds;
	linDcy_ = nDcy_ * kTwoThirds;
	invLinAtk_ = (linAtk_ > 0.f) ? 1.f / linAtk_ : 0.f;
	invLinDcy_ = 1.f / linDcy_;

	// Pitch modulation. The sweep reaches 8 octaves, the LFO and noise 4.
	const bool decayMod = s.modMode == ModMode::DECAY;
	const float amount = std::clamp(s.modAmount, -1.f, 1.f);
	modPitchScale_ = amount * std::abs(amount) * (decayMod ? 8.f : 4.f);
	const float rate = std::clamp(s.modRate, 0.f, 1.f);
	const float hz = modHz(rate, s.modMode != ModMode::NOISE);
	modAlpha_ = std::clamp(1.f - std::exp(-kTwoPi * hz * kInvSampleRate), 0.f, 1.f);
	// The sweep's rate zero holds its starting pitch
	modDcyCoef_ = (decayMod && rate > 0.f) ? std::pow(kEnvFloor, kInvSampleRate * 3.f * rate / (1.03f - rate)) : 1.f;
	rotS_ = std::sin(kTwoPi * hz * kInvSampleRate);
	rotC_ = std::cos(kTwoPi * hz * kInvSampleRate);

	// The modulated noise envelope's bursts
	ringPeriod_ = 0.f;
	ringGain_ = 1.f;
	if (s.noiseEnv == NoiseEnv::MOD && s.burstSpacing > 1.0e-4f) {
		ringPeriod_ = (s.burstSpacing * kInvSampleRate) * std::pow(10000.f, s.burstSpacing);
		if (ringPeriod_ < 1.5e-3f) {
			ringPeriod_ *= 8.f;
			ringGain_ = std::sqrt(0.5f / ringPeriod_);
		}
		else {
			ringPeriod_ *= 2.f;
		}
	}
	invRingPeriod_ = (ringPeriod_ > 0.f) ? 1.f / ringPeriod_ : 0.f;

	oscGain_ = mixOscGain(s.mix);
	noiseGain_ = mixNoiseGain(s.mix);

	const float maxHz = 0.45f * kSampleRate;
	noiseFilter_ =
	    noiseFilterFor(s.noiseFilter, std::min(paramToHz(s.noiseFreq), maxHz), 0.1f * std::pow(100000.f, s.noiseQ));
	filterNoise_ = s.noiseFilter != NoiseFilter::OFF;

	// A boost takes half its dB off the whole channel
	const float eqDb = (s.eqGain - 0.5f) * 80.f;
	level_ = s.level;
	if (eqDb > 0.f) {
		level_ *= dbToGain(-0.5f * eqDb);
	}
	useEq_ = std::abs(eqDb) > 0.5f;
	if (useEq_) {
		eq_ = peakFor(std::min(paramToHz(s.eqFreq), maxHz), eqDb);
	}

	// Distortion: gentle below a drive of 1, a folding clipper above
	distDrive_ = 200.f * s.drive * s.drive * s.drive;
	if (s.drive <= 0.01f || distDrive_ <= 0.f) {
		distDrive_ = 0.f;
	}
	else if (distDrive_ < 1.f) {
		distGain_ = 1.f - distDrive_ * (1.f / 30.f);
		distClip_ = (1.f + std::sqrt((distDrive_ + 3.f) / distDrive_)) * kOneThird;
		distBias_ = (-2.f / 27.f) * distDrive_ - 9.f / 27.f;
	}
	else {
		distGain_ = 0.2f / (distDrive_ - 0.4827586f) + 0.58f;
		distBias_ = -11.f / 27.f;
	}

	// Done once each layer that can be heard is 60 dB down, and quiet at 40 dB
	float end = 0.f;
	float quiet = 0.f;
	if (oscGain_ > 0.f) {
		end = oscAtk_ + oscDcy_ * kEndScale;
		quiet = oscAtk_ + oscDcy_ * kQuietScale;
	}
	if (noiseGain_ > 0.f) {
		const bool linear = s.noiseEnv == NoiseEnv::LINEAR;
		end = std::max(end, linear ? linAtk_ + linDcy_ : nAtk_ + nDcy_ * kEndScale);
		quiet = std::max(quiet, linear ? linAtk_ + linDcy_ * 0.99f : nAtk_ + nDcy_ * kQuietScale);
	}
	endTime_ = end;
	quietTime_ = quiet;
}

namespace {

// Written for the FM-1: its maths runs one operation at a time with 16 registers for everything, and a turn of a loop
// costs as much as three multiplies. So the block is cut where an envelope turns a corner, each layer goes through a
// stretch in its own pass four samples to a turn, and constant gains are folded into one another.

[[gnu::always_inline]] inline float least(float a, float b) {
	return __builtin_fminf(a, b);
}
[[gnu::always_inline]] inline float most(float a, float b) {
	return __builtin_fmaxf(a, b);
}
template <typename F>
[[gnu::always_inline]] inline void inFours(int32_t n, F one) {
	for (int32_t left = n >> 2; left > 0; left--) {
		one();
		one();
		one();
		one();
	}
	for (int32_t left = n & 3; left > 0; left--) {
		one();
	}
}
/// x times itself n times over
float power(float x, int32_t n) {
	float y = 1.f;
	for (; n > 0; n >>= 1) {
		if ((n & 1) != 0) {
			y *= x;
		}
		x *= x;
	}
	return y;
}
/// The first of n samples from `from` on whose time isn't before t, n if there is none
int32_t samplesBefore(float t, uint32_t from, int32_t n) {
	if (!(static_cast<float>(from) * kInvSampleRate < t)) {
		return 0;
	}
	if (static_cast<float>(from + n - 1) * kInvSampleRate < t) {
		return n;
	}
	int32_t i = 1;
	while (static_cast<float>(from + i) * kInvSampleRate < t) {
		i++;
	}
	return i;
}

/// The noise generator's next, and two steps on where the pitch's noise takes every other number
constexpr uint32_t kStep = 1103515245u;
constexpr uint32_t kAdd = 12345u;
/// The number, -2^30 to 2^30, rounded as randomUnit(state) * 2 - 1 is (a sharp filter at 20 Hz makes a lot of that)
[[gnu::always_inline]] inline float noiseOf(uint32_t state) {
	return static_cast<float>(static_cast<int32_t>(state & 0x7fffffffu)) - 1073741824.f;
}
constexpr float kNoiseScale = 1.f / 1073741824.f;

/// 2^x for x from -64 to 64. (Just under a whole number it comes out a seventh of a cent flat: a downward sweep's pitch
/// rests there, so it stays in.)
[[gnu::always_inline]] inline float bent(float x) {
	int32_t i = static_cast<int32_t>(x);
	if (x < static_cast<float>(i)) {
		i--;
	}
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f + f * (0.69314718f + f * (0.24022650f + f * (0.05550411f + f * (0.00961813f + f * 0.00133336f))));
	union {
		uint32_t u;
		float f;
	} scale{static_cast<uint32_t>(i + 127) << 23};
	return p * scale.f;
}

/// The oscillator's wave at a phase
template <Wave kWave>
[[gnu::always_inline]] inline float waveAt(uint32_t phase) {
	if (kWave == Wave::SINE) {
		const int32_t p = static_cast<int32_t>(phase + 0x40000000u);
		return sineOf(static_cast<int32_t>((p < 0 ? 0u - static_cast<uint32_t>(p) : static_cast<uint32_t>(p)) - 0x40000000u));
	}
	const float saw = static_cast<float>(static_cast<int32_t>(phase - 0x80000000u)) * (1.f / 2147483648.f);
	return (kWave == Wave::TRIANGLE) ? 2.f * __builtin_fabsf(saw) - 1.f : saw;
}

/// A stretch of tone at a pitch that stands still
template <Wave kWave>
[[gnu::noinline]] uint32_t steadyTone(uint32_t phase, uint32_t step, float level, float coef, float* __restrict out,
                                      int32_t n) {
	inFours(n, [&]() __attribute__((always_inline)) {
		phase += step;
		*out++ = level * waveAt<kWave>(phase);
		level *= coef;
	});
	return phase;
}
/// And one whose pitch each sample is in out[] already, as the octaves it is bent by
template <Wave kWave>
[[gnu::noinline]] uint32_t bentTone(uint32_t phase, float base, float level, float coef, float* __restrict out,
                                    int32_t n) {
	for (int32_t i = 0; i < n; i++) {
		phase += static_cast<uint32_t>(least(base * bent(out[i]), 2147483520.f));
		out[i] = level * waveAt<kWave>(phase);
		level *= coef;
	}
	return phase;
}

/// A stretch of noise through its filter, times an envelope: with kFalls, the next is a times this. Without, the next is
/// `on` further, which itself goes on as a times itself plus b times the envelope: a straight line and a falling cosine
/// both do
struct Noise {
	uint32_t state;
	uint32_t step, add; ///< On to the next
	float z1, z2;
};
template <bool kFilter, bool kFalls, bool kOver>
[[gnu::noinline]] void noiseRun(Noise& s, const Voice::Biquad& f, float level, float env, float on, float a, float b,
                                float* __restrict out, int32_t n) {
	uint32_t state = s.state;
	const uint32_t step = s.step;
	const uint32_t add = s.add;
	// Transposed direct form II, its state 2^30 up with the noise. The original's sums in the original's order: down at
	// 20 Hz their rounding is what there is to hear of them
	env *= kNoiseScale * level;
	on *= kNoiseScale * level;
	float z1 = kFilter ? s.z1 * (1.f / kNoiseScale) : 0.f;
	float z2 = kFilter ? s.z2 * (1.f / kNoiseScale) : 0.f;
	const float b0 = f.b0;
	const float b1 = f.b1;
	const float b2 = f.b2;
	const float a1 = f.a1;
	const float a2 = f.a2;
	inFours(n, [&]() __attribute__((always_inline)) {
		state = state * step + add;
		const float x = noiseOf(state);
		float y = x;
		if (kFilter) {
			y = b0 * x + z1;
			z1 = b1 * x - a1 * y + z2;
			z2 = b2 * x - a2 * y;
		}
		y *= env;
		*out = kOver ? *out + y : y;
		out++;
		if (kFalls) {
			env *= a;
		}
		else {
			env += on;
			on = a * on + b * env;
		}
	});
	s.state = state;
	if (kFilter) {
		s.z1 = z1 * kNoiseScale;
		s.z2 = z2 * kNoiseScale;
	}
}

/// GIN's folding clipper, without its bias
[[gnu::always_inline]] inline float fold(float x) {
	x = most(least(x, 1.f), -1.f);
	return x * (__builtin_fabsf(x) - x * x + 1.f);
}

} // namespace

/// The tone over a stretch, its envelope at `level`, falling (or rising) by coef a sample
void Voice::tone(float* out, int32_t n, uint32_t phaseIncrement, float level, float coef, bool sharing) {
	const float base = static_cast<float>(phaseIncrement);
	const float scale = modPitchScale_;
	bool steady = scale == 0.f;
	uint32_t step = static_cast<uint32_t>(least(base, 2147483520.f));
	switch (preparedFor_.modMode) {
	case ModMode::DECAY: {
		// A sweep that has died away under what the pitch can show, or one that holds, is a steady pitch
		float env = modEnv_;
		if (steady || modDcyCoef_ == 1.f || std::abs(env * scale) < 1e-7f) {
			if (!steady) {
				step = static_cast<uint32_t>(least(base * bent(env * scale), 2147483520.f));
			}
			steady = true;
			modEnv_ *= power(modDcyCoef_, n);
			break;
		}
		const float fall = modDcyCoef_;
		float* o = out;
		inFours(n, [&]() __attribute__((always_inline)) {
			*o++ = env * scale;
			env *= fall;
		});
		modEnv_ = env;
		break;
	}
	case ModMode::SINE: {
		float ms = modS_;
		float mc = modC_;
		const float rs = rotS_;
		const float rc = rotC_;
		for (int32_t i = 0; i < n; i++) {
			out[i] = ms * scale;
			const float next = ms * rc + mc * rs;
			mc = mc * rc - ms * rs;
			ms = next;
		}
		modS_ = ms;
		modC_ = mc;
		break;
	}
	default: {
		// Every number of the generator's, or every other one with the noise layer taking the rest
		uint32_t state = rand_;
		float now = modState_;
		const float in = modAlpha_;
		const float keep = 1.f - modAlpha_;
		for (int32_t i = 0; i < n; i++) {
			state = state * kStep + kAdd;
			now = now * keep + noiseOf(state) * kNoiseScale * in;
			out[i] = now * scale;
			if (sharing) {
				state = state * kStep + kAdd;
			}
		}
		modState_ = now;
		if (!sharing) {
			rand_ = state;
		}
		break;
	}
	}
	switch (preparedFor_.wave) {
	case Wave::SINE:
		phase_ = steady ? steadyTone<Wave::SINE>(phase_, step, level, coef, out, n)
		                : bentTone<Wave::SINE>(phase_, base, level, coef, out, n);
		break;
	case Wave::TRIANGLE:
		phase_ = steady ? steadyTone<Wave::TRIANGLE>(phase_, step, level, coef, out, n)
		                : bentTone<Wave::TRIANGLE>(phase_, base, level, coef, out, n);
		break;
	default:
		phase_ = steady ? steadyTone<Wave::SAW>(phase_, step, level, coef, out, n)
		                : bentTone<Wave::SAW>(phase_, base, level, coef, out, n);
		break;
	}
}

void Voice::renderRaw(const Settings& s, uint32_t phaseIncrement, float* out, int32_t numSamples) {
	if (!prepared_ || !(s == preparedFor_)) {
		prepare(s);
	}
	if (pendingTrigger_) {
		pendingTrigger_ = false;
		start();
	}
	if (finished_) {
		std::fill(out, out + numSamples, 0.f);
		return;
	}
	const ModMode modMode = preparedFor_.modMode;
	const NoiseEnv noiseEnv = preparedFor_.noiseEnv;
	if (modMode == ModMode::SINE) {
		// Keep the sine LFO's rotation on the unit circle: it drifts over a long note otherwise
		const float r = modS_ * modS_ + modC_ * modC_;
		if (r > 0.f) {
			const float norm = 1.f / std::sqrt(r);
			modS_ *= norm;
			modC_ *= norm;
		}
	}

	const bool distort = distDrive_ > 0.f;
	// A layer the mix has turned all the way off isn't rendered: hats and claps are all noise, many kicks all tone.
	// Its envelope still runs, so it comes in right if the mix moves.
	const bool toneOn = oscGain_ > 0.f;
	const bool noiseOn = noiseGain_ > 0.f;
	const bool sharing = toneOn && noiseOn && modMode == ModMode::NOISE; // the pitch and the noise, turn about
	// The level goes in with the layers' where nothing between here and there depends on it
	// (the EQ's rounding shows, 40 dB up at 20 Hz: it gets its samples as the original does, and the level after)
	const float level = useEq_ ? 1.f : level_ * kFull;
	const float oscGain = distort ? oscGain_ : oscGain_ * level;
	const float noiseGain = distort ? noiseGain_ : noiseGain_ * level;

	for (int32_t at = 0; at < numSamples;) {
		// As far as the next corner of either envelope
		const uint32_t from = n_ + static_cast<uint32_t>(at);
		const float t = static_cast<float>(from) * kInvSampleRate;
		int32_t n = numSamples - at;
		const auto upTo = [&](float corner) {
			const int32_t before = samplesBefore(corner, from, n);
			if (before > 0) {
				n = before;
			}
			return before > 0;
		};
		const bool rising = oscAtk_ > 0.f && upTo(oscAtk_);
		bool striking = false;
		bool gone = false;
		if (noiseEnv == NoiseEnv::LINEAR) {
			striking = upTo(linAtk_);
			gone = !striking && !upTo(linAtk_ + linDcy_);
		}
		else {
			striking = upTo(nAtk_);
		}

		// Tone envelope: exponential attack from -60 dB, then exponential decay
		if (!rising && !oscSynced_) {
			oscEnv_ = std::pow(kEnvFloor, (t - oscAtk_) / oscDcy_);
			oscSynced_ = true;
		}
		const float oscCoef = rising ? oscAtkCoef_ : oscDcyCoef_;
		float* const to = out + at;
		if (toneOn) {
			tone(to, n, phaseIncrement, oscEnv_ * oscGain, oscCoef, sharing);
		}
		oscEnv_ *= power(oscCoef, n);

		// Noise envelope: where it is, and how it goes on (see noiseRun)
		float env = 1.f;
		float on = 0.f;
		float a = 1.f;
		float b = 0.f;
		bool falls = true;
		if (noiseEnv == NoiseEnv::LINEAR) {
			env = gone ? 0.f : striking ? t * invLinAtk_ : 1.f - (t - linAtk_) * invLinDcy_;
			on = striking ? invLinAtk_ * kInvSampleRate : -invLinDcy_ * kInvSampleRate;
			falls = gone;
		}
		else if (!(striking && noiseEnv == NoiseEnv::MOD)) {
			if (!striking && !nSynced_) {
				nEnv_ = std::pow(kEnvFloor, (t - nAtk_) / nDcy_);
				nSynced_ = true;
			}
			env = nEnv_;
			a = striking ? nAtkCoef_ : nDcyCoef_;
			nEnv_ *= power(a, n);
			if (noiseEnv == NoiseEnv::MOD && ringPeriod_ > 0.f) {
				// The bursts: a cosine, a burst at each end of its cycle
				const auto sineOfCycles = [](float cycles) {
					if (cycles >= 1.f) {
						cycles -= 1.f;
					}
					return sine(static_cast<uint32_t>(cycles * 4294967040.f));
				};
				// (whole cycles off first: the fastest bursts come round many times a sample)
				float turn = (t - nAtk_) * invRingPeriod_;
				turn -= static_cast<float>(static_cast<int32_t>(turn));
				float step = kInvSampleRate * invRingPeriod_;
				step -= static_cast<float>(static_cast<int32_t>(step));
				const float now = env * ringGain_;
				const float half = sineOfCycles(0.5f * step);
				const float across = sineOfCycles(turn + 0.5f * step);
				env = now * sineOfCycles(turn + 0.25f);
				// cos(x + 2h) - cos(x) = -2 sin(x + h) sin(h), then a sample's decay
				on = -2.f * a * now * across * half - (1.f - a) * env;
				b = -((1.f - a) * (1.f - a) + 4.f * a * half * half);
				a *= a;
				falls = false;
			}
		}
		if (noiseOn) {
			Noise run{rand_, kStep, kAdd, nz1_, nz2_};
			if (sharing) {
				run.step = kStep * kStep;
				run.add = kAdd * kStep + kAdd;
			}
			const auto which = filterNoise_
			                       ? (falls ? (toneOn ? noiseRun<true, true, true> : noiseRun<true, true, false>)
			                                : (toneOn ? noiseRun<true, false, true> : noiseRun<true, false, false>))
			                       : (falls ? (toneOn ? noiseRun<false, true, true> : noiseRun<false, true, false>)
			                                : (toneOn ? noiseRun<false, false, true> : noiseRun<false, false, false>));
			which(run, noiseFilter_, noiseGain, env, on, a, b, to, n);
			rand_ = run.state;
			nz1_ = run.z1;
			nz2_ = run.z2;
		}
		else if (!toneOn) {
			std::fill(to, to + n, 0.f);
		}
		at += n;
	}

	if (distort) {
		float* o = out;
		if (distDrive_ < 1.f) {
			const float clip = distClip_;
			const float drive = distDrive_;
			const float gain = distGain_ * level;
			const float bias = distBias_ * gain;
			inFours(numSamples, [&]() __attribute__((always_inline)) {
				const float x = most(least(*o - kOneThird, clip), -clip);
				*o++ = x * (drive * (__builtin_fabsf(x) - x * x) + 1.f) * gain - bias;
			});
		}
		else {
			const float drive = distDrive_;
			const float gain = 0.5f * distGain_ * level;
			inFours(numSamples, [&]() __attribute__((always_inline)) {
				const float x = *o * drive;
				*o++ = (fold(x - kOneThird) - fold(-kOneThird - x)) * gain;
			});
		}
	}
	float* o = out;
	if (useEq_) {
		const float b0 = eq_.b0, b1 = eq_.b1, b2 = eq_.b2, a1 = eq_.a1, a2 = eq_.a2;
		const float after = level_ * kFull;
		float z1 = ez1_;
		float z2 = ez2_;
		inFours(numSamples, [&]() __attribute__((always_inline)) {
			const float x = *o;
			const float y = b0 * x + z1;
			z1 = b1 * x - a1 * y + z2;
			z2 = b2 * x - a2 * y;
			*o++ = most(least(y * after, kFull), -kFull);
		});
		ez1_ = z1;
		ez2_ = z2;
	}
	else if (distort || (noiseOn && filterNoise_) || std::abs(oscGain) + std::abs(noiseGain) * std::max(1.f, ringGain_) > kFull) {
		// (nothing else can go over)
		inFours(numSamples, [&]() __attribute__((always_inline)) {
			*o = most(least(*o, kFull), -kFull);
			o++;
		});
	}
	n_ += static_cast<uint32_t>(numSamples);
	finished_ = static_cast<float>(n_) * kInvSampleRate > endTime_;
}

bool Voice::quiet() const {
	return finished_ || static_cast<float>(n_) * kInvSampleRate > quietTime_;
}

} // namespace deluge::dsp::drum_synth::gin
