// SPDX-License-Identifier: GPL-3.0-or-later
// The 303's voice as the FM-1 runs it (tools/eng_fm1_303.py puts this in open303.cpp): the same sums as renderVoice(),
// but one part of the voice at a time over the block, so each loop's state fits the chip's 16 registers. renderVoice()
// stays for the filter FM, which needs each sample's end result before the next.
#ifdef TRIBE_PROF // (tribeprof with no kit playing: kick pitch and envelopes, snare VCA, clap oscillator, tom filter, rim drive, hat decimator, bell the rest)
} // namespace deluge::dsp::tb303
extern "C" uint32_t tribe_prof[8][2], bribe_ticks(void);
namespace deluge::dsp::tb303 {
#define T303_LAP(k) (tribe_prof[k][0] += bribe_ticks() - lapAt, tribe_prof[k][1] += (uint32_t)n, lapAt = bribe_ticks())
#else
#define T303_LAP(k)
#endif

namespace {
constexpr int32_t kPart = 64, kPartBlocks = kPart / Open303::kControlInterval;
/// What a block is worked out in: the scratch of the core it's on, which a synth's voices have when it's their turn
/// (bribe_voice.cpp). It's never both, and it's off the stack, as the second core's is small
struct Parts {
	float wave[2 * kPart];                       ///< the oversampled signal, in place from the oscillator to the decimator
	float out[kPart];                            ///< at the output's rate
	float amp[kPart];                            ///< the main envelope, then the VCA's level
	uint32_t inc[kPart];                         ///< the oscillator's step, while it slides
	TeeBeeFilter::Coefficients coef[kPartBlocks];
};
} // namespace
} // namespace deluge::dsp::tb303
#ifdef BRIBE_FM1
#include "this_core.h"
extern "C" float bribe_work[2][6 * 64];
#endif
namespace deluge::dsp::tb303 {
namespace {
#ifdef BRIBE_FM1
static_assert(sizeof(Parts) <= sizeof bribe_work[0]);
[[gnu::always_inline]] inline Parts& partsHere() { return *(Parts*)bribe_work[fm1::thisCore()]; }
#else
Parts parts;
inline Parts& partsHere() { return parts; }
#endif

[[gnu::always_inline]] inline float held(float x, float lo, float hi) { return __builtin_fminf(__builtin_fmaxf(x, lo), hi); }

/// The filter's gain on its input, taken into the oscillator's level
constexpr float inputGain(FilterMode mode) { return mode == FilterMode::DIRT ? 0.5f : mode == FilterMode::LP18 ? 0.125f : 1.f; }

/// count samples of a wave (or of two) through the input highpass: p the last scaled input, y the highpass's output
[[gnu::always_inline]] inline float* oscRun(float* to, int32_t count, uint32_t& phaseIo, uint32_t inc, const int16_t* one, int32_t shorter, float level,
                                            const int16_t* two, float level2, float a1, float& pIo, float& yIo) {
	const int32_t fracBits = 32 - wavetables::kLengthMagnitude + shorter;
	uint32_t ph = phaseIo;
	float p = pIo, y = yIo;
	const auto read = [&](const int16_t* t) __attribute__((always_inline)) { // (15 bits of the way between two points)
		t += ph >> fracBits;
		const int32_t a = t[0], b = t[1];
		return (float)(a * 32768 + (b - a) * (int32_t)((ph >> (fracBits - 15)) & 0x7FFF));
	};
	if (two == nullptr) {
		for (; count >= 2; count -= 2, to += 2) {
			const float x = read(one) * level;
			ph += inc;
			y = (x - p) + a1 * y;
			to[0] = y;
			p = read(one) * level;
			ph += inc;
			y = (p - x) + a1 * y;
			to[1] = y;
		}
		if (count > 0) {
			const float x = read(one) * level;
			ph += inc;
			y = (x - p) + a1 * y;
			p = x;
			*to++ = y;
		}
	}
	else {
		for (float* const end = to + count; to != end; to++) {
			const float x = read(one) * level + read(two) * level2;
			ph += inc;
			y = (x - p) + a1 * y;
			p = x;
			*to = y;
		}
	}
	phaseIo = ph, pIo = p, yIo = y;
	return to;
}

/// 303 V2's saw and square through the input highpass: the square is the saw less itself further on (high), sagging
[[gnu::always_inline]] inline float* oscRunV2(float* to, int32_t count, uint32_t& phaseIo, uint32_t inc, const int16_t* saw, int32_t shorter, float level, float level2,
                                              uint32_t high, float sag, float a1, float& pIo, float& yIo, float& lowIo) {
	const int32_t fracBits = 32 - wavetables::kLengthMagnitude + shorter;
	uint32_t ph = phaseIo;
	float p = pIo, y = yIo, low = lowIo;
	const auto read = [&](uint32_t at) __attribute__((always_inline)) {
		const int16_t* const t = saw + (at >> fracBits);
		const int32_t a = t[0], b = t[1];
		return a * 32768 + (b - a) * (int32_t)((at >> (fracBits - 15)) & 0x7FFF);
	};
	for (float* const end = to + count; to != end; to++) {
		const int32_t a = read(ph);
		const float wave = (float)(a - read(ph + high)); // (each is under 2^30)
		ph += inc;
		low += sag * (wave - low);
		const float x = (float)a * level + (wave - low) * level2;
		y = (x - p) + a1 * y;
		p = x;
		*to = y;
	}
	phaseIo = ph, pIo = p, yIo = y, lowIo = low;
	return to;
}

/// The filter over n output samples, gliding to each control block's coefficients. x comes with inputGain() in it
template <FilterMode mode, bool hot, int32_t os>
[[gnu::noinline]] void ladderRun(TeeBeeFilter& f, float* x, const TeeBeeFilter::Coefficients* target, int32_t n) {
	const float hb = f.feedbackHighpass.b0, ha = f.feedbackHighpass.a1, hotAmount = f.hotAmount_;
	constexpr float out = mode == FilterMode::DIRT ? 4.f : 2.f;
	float y1 = f.y1, y2 = f.y2, y3 = f.y3, y4 = f.y4, h = f.feedbackHighpass.y1, last = f.feedbackHighpass.x1 * hb;
	// c: b0, or LP18's a1. k with the feedback highpass's gain in it, g with the output's
	float c = mode == FilterMode::LP18 ? f.now.a1 : f.now.b0, k = f.now.k * hb, g = f.now.g * out;
	for (int32_t left = n; left > 0; left -= Open303::kControlInterval, target++) {
		int32_t m = left < Open303::kControlInterval ? left : Open303::kControlInterval;
		static constexpr float kInverse[5] = {0.f, 1.f, 1.f / 2.f, 1.f / 3.f, 1.f / 4.f};
		const float scale = kInverse[m];
		const float dc = ((mode == FilterMode::LP18 ? target->a1 : target->b0) - c) * scale, dk = (target->k * hb - k) * scale,
		            dg = (target->g * out - g) * scale;
		do {
			c += dc, k += dk;
			if (mode != FilterMode::LP18)
				g += dg;
			const auto one = [&](float in) __attribute__((always_inline)) {
				const float fb = k * y4;
				h = (fb - last) + ha * h;
				last = fb;
				float y0 = in - h;
				if constexpr (mode == FilterMode::DIRT) {
					constexpr float kBias = 0.2f, kCube = 4.f / 27.f, kBiasOut = kBias - kCube * kBias * kBias * kBias;
					y0 = held(y0 + kBias, -1.5f, 1.5f);
					y0 = y0 * (1.f - kCube * (y0 * y0)) - kBiasOut;
					if (hot)
						y0 -= TeeBeeFilter::hotClip(hotAmount * h, 0.05f);
				}
				else if (hot) {
					constexpr bool classic = mode == FilterMode::CLASSIC;
					y0 = TeeBeeFilter::hotClip(y0 - TeeBeeFilter::hotClip(hotAmount * h, classic ? 0.1f : 0.008f), classic ? 2.f : 0.25f);
				}
				if constexpr (mode == FilterMode::LP18) {
					y1 = y0 + c * (y0 - y1);
					y2 = y1 + c * (y1 - y2);
					y3 = y2 + c * (y2 - y3);
					y4 = y3 + c * (y3 - y4);
					return 8.f * y3;
				}
				else {
					const float up = c * ((y0 - y1) + y2);
					y1 += up + up;
					y2 += c * (((y1 - y2) - y2) + y3);
					y3 += c * (((y2 - y3) - y3) + y4);
					y4 += c * ((y3 - y4) - y4);
					return g * y4;
				}
			};
			x[0] = one(x[0]);
			if constexpr (os == 2)
				x[1] = one(x[1]);
			x += os;
		} while (--m);
	}
	f.y1 = y1, f.y2 = y2, f.y3 = y3, f.y4 = y4;
	f.feedbackHighpass.y1 = h;
	f.feedbackHighpass.x1 = last * (1.f / hb);
	f.now = target[-1];
}

/// One phase of the decimator, every other sample of x, in place
[[gnu::noinline]] void halfbandRun(float* x, int32_t n, HalfbandDecimator& d, int32_t phase) {
	const float c0 = HalfbandDecimator::kCoefs[0][phase], c1 = HalfbandDecimator::kCoefs[1][phase], c2 = HalfbandDecimator::kCoefs[2][phase],
	            c3 = HalfbandDecimator::kCoefs[3][phase];
	float* const z = d.state[phase];
	float a0 = z[0], a1 = z[1], a2 = z[2], a3 = z[3], a4 = z[4];
	for (; n >= 2; n -= 2, x += 4) { // (two to a turn, the memory's names the other way round, so nothing's moved)
		const float b0 = x[0];
		const float b1 = c0 * (b0 - a1) + a0;
		const float b2 = c1 * (b1 - a2) + a1;
		const float b3 = c2 * (b2 - a3) + a2;
		const float b4 = c3 * (b3 - a4) + a3;
		x[0] = b4;
		a0 = x[2];
		a1 = c0 * (a0 - b1) + b0;
		a2 = c1 * (a1 - b2) + b1;
		a3 = c2 * (a2 - b3) + b2;
		a4 = c3 * (a3 - b4) + b3;
		x[2] = a4;
	}
	if (n > 0) {
		const float b0 = x[0];
		const float b1 = c0 * (b0 - a1) + a0;
		const float b2 = c1 * (b1 - a2) + a1;
		const float b3 = c2 * (b2 - a3) + a2;
		a4 = c3 * (b3 - a4) + a3;
		a0 = b0, a1 = b1, a2 = b2, a3 = b3;
		x[0] = a4;
	}
	z[0] = a0, z[1] = a1, z[2] = a2, z[3] = a3, z[4] = a4;
}

/// The VCA and the drive after it, as renderVoice() has them
[[gnu::noinline]] void driveRun(Open303& v, float* x, int32_t n, int32_t os) {
	Parts& here = partsHere();
	const float low = 2.f * kPiF * 250.f / (Open303::kSampleRate * (float)os), pre = v.driveIn, post = v.driveOut, tones = v.driveToneCoeff;
	float in = v.driveLowIn, out = v.driveLowOut, tone = v.driveTone;
	const auto one = [&](float y) __attribute__((always_inline)) {
		in += low * (y - in);
		constexpr float kBias = 0.2f, kBiasOut = kBias * (27.f + kBias * kBias) / (27.f + 9.f * kBias * kBias);
		const float z = held((y - 0.5f * in) + kBias, -3.f, 3.f), z2 = z * z;
		const float clipped = (z * (27.f + z2) / (27.f + 9.f * z2) - kBiasOut) + 0.5f * out;
		out += low * (clipped - out);
		tone += tones * (clipped - tone);
		return tone * post;
	};
	const float* amp = here.amp;
	for (; n > 0; n--) {
		const float level = *amp++ * pre;
		*x = one(*x * level), x++;
		if (os == 2) {
			*x = one(*x * level), x++;
		}
	}
	v.driveLowIn = in, v.driveLowOut = out, v.driveTone = tone;
}

/// 303 V2: the VCA, then the output's coupling, which comes before the drive and the muffler. The VCA's done, then
[[gnu::noinline]] void coupleRun(Open303& v, float* x, int32_t n, int32_t os) {
	Parts& here = partsHere();
	const float to = 2.f * kPiF / (Open303::kSampleRate * (float)os), c = to * v.couplingHz(), b = to * Open303::kBiteHz, bite = v.bite;
	float low = v.couplingLow, low2 = v.biteLow;
	const auto one = [&](float in) __attribute__((always_inline)) {
		low += c * (in - low);
		low2 += b * (in - low2);
		return (in - low) + bite * (in - low2);
	};
	float* amp = here.amp;
	for (; n > 0; n--) {
		const float level = *amp;
		*amp++ = 1.f;
		*x = one(*x * level), x++;
		if (os == 2) {
			*x = one(*x * level), x++;
		}
	}
	v.couplingLow = low, v.biteLow = low2;
}

[[gnu::noinline]] void mufflerRun(float* x, int32_t count, float coeff, bool hard, float& lowIo) {
	float low = lowIo;
	for (; count > 0; count--, x++) {
		low += coeff * (*x - low);
		const float high = *x - low;
		*x = low + (hard ? Open303::muffle<Muffler::HARD>(high) : Open303::muffle<Muffler::SOFT>(high));
	}
	lowIo = low;
}
/// The VCA's level while a soft attack comes up. Returns the envelope
[[gnu::noinline]] float softRun(Open303& v, float env, float target, float coeff, float vca, int32_t n) {
	Parts& here = partsHere();
	float next = env;
	for (int32_t i = 0; i < n; i++) {
		env = next;
		here.amp[i] = env + vca * here.amp[i];
		if (isBelow(v.attackRamp, 1.f)) {
			v.attackRamp = held(v.attackRamp + v.attackStep, 0.f, 1.f);
			here.amp[i] *= v.attackRamp;
		}
		next = env + coeff * (target - env);
	}
	return env;
}
/// The oscillator's steps through a slide, and the filter's tracking at each control block's start (depth not 0)
[[gnu::noinline]] void slideRun(Open303& v, int32_t n, float across, float depth, float* track) {
	Parts& here = partsHere();
	uint32_t inc = v.phaseIncrement;
	float at = v.pitchSlew;
	for (int32_t i = 0; i < n; i++) {
		if (!isZero(depth) && (i & (Open303::kControlInterval - 1)) == 0) {
			track[i / Open303::kControlInterval] = depth * std::log2(at * (1.f / 65.406f));
		}
		at = v.oscFreq + v.pitchSlewCoeff * (at - v.oscFreq);
		if (isPositive(at) && isBelow(at, 20000.f)) {
			inc = (uint32_t)(at * across);
		}
		here.inc[i] = inc;
	}
	v.pitchSlew = at;
	v.phaseIncrement = inc;
}
/// The sweep's wear, n samples on (4 samples at a time, as renderVoice() has it: fastExp2()'s own error adds up the same)
[[gnu::always_inline]] inline float wornAfter(float worn, int32_t n) {
	constexpr float kFatigueLog2 = -1.4426950f / (0.25f * Open303::kSampleRate);
	float fade = fastExp2((float)Open303::kControlInterval * kFatigueLog2);
	for (int32_t blocks = n / Open303::kControlInterval; blocks > 0; blocks >>= 1, fade *= fade) {
		if (blocks & 1) {
			worn *= fade;
		}
	}
	n &= Open303::kControlInterval - 1;
	return n > 0 ? worn * fastExp2((float)n * kFatigueLog2) : worn;
}
/// The filter's settings from the cutoffs: coefficientsFor(), with what doesn't move with the cutoff worked out first
[[gnu::noinline]] void settingsRun(const TeeBeeFilter& filter, const float* cutoffs, const float* cut) {
	Parts& here = partsHere();
	TeeBeeFilter::Coefficients* to = here.coef;
	if (filter.mode() == FilterMode::LP18) {
		for (const float* c = cutoffs; c != cut; c++) {
			*to++ = filter.coefficientsFor(*c);
		}
	}
	else {
		const float toFx = filter.twoPiOverSampleRate * (0.70710678f / (2.f * kPiF)), lowest = filter.lowestCutoff_, highest = filter.highestCutoff_, reso = filter.resonanceSkewed;
		const float gSlope = reso * (1.f + reso) * (1.f / 17.f), gBase = (1.f - reso) * (1.f + reso);
		for (const float* c = cutoffs; c != cut; c++, to++) {
			const float fx = toFx * held(*c, lowest, highest);
			const float k = fx * (fx * (fx * (fx * (fx * (fx + 7198.6997f) - 5837.7917f) - 476.47308f) + 614.95611f) + 213.87126f) + 16.998792f;
			to->a1 = 0.f;
			to->k = k * reso;
			to->g = k * gSlope + gBase;
			to->b0 = (0.00045522346f + 6.1922189f * fx) / (1.f + fx * (12.358354f + 4.4156345f * fx));
		}
	}
}
[[gnu::noinline]] void jumpRun(Open303& v, float from, int32_t n) {
	Parts& here = partsHere();
	v.filter.jumpTo(v.filter.coefficientsFor(from), here.coef[0], std::min(n, Open303::kControlInterval));
	v.filterJump = false;
}
/// PALM's pull on the cutoffs (one a control block), and on the jump's. And its level, into the VCA's
[[gnu::noinline]] void palmCutoffs(const Open303& v, float* cutoffs, const float* cut, int32_t n, float& jumpFrom) {
	int32_t at = 0;
	jumpFrom = v.palmNow.cutoff(jumpFrom, 1);
	for (float* c = cutoffs; c != cut; c++) {
		at = std::min(at + Open303::kControlInterval, n);
		*c = v.palmNow.cutoff(*c, at);
	}
}
[[gnu::noinline]] void palmLevels(const Open303& v, float* amp, int32_t n) {
	float level = v.palmNow.level;
	const float step = v.palmNow.levelStep;
	for (int32_t i = 0; i < n; i++) {
		level += step;
		amp[i] *= level;
	}
}
/// The end of envRun(), whichever it was
[[gnu::noinline]] void settingsRunOn(Open303& v, float* cutoffs, const float* cut, int32_t n, float jumpFrom) {
	if (v.palm.moving) {
		palmCutoffs(v, cutoffs, cut, n, jumpFrom);
	}
	settingsRun(v.filter, cutoffs, cut);
	if (v.filterJump) {
		jumpRun(v, jumpFrom, n);
	}
}
/// The main envelope into Parts::amp, the sweep behind it, and the filter's settings at each control block's last sample.
/// up and down: the held sweep's two speeds, else what the sweep takes of the envelope and what it keeps. slid: the
/// tracking at each control block, or null and it's trackHeld
enum class Sweep : uint8_t { TAKEN, HELD, CIRCUIT }; ///< (off or NORMAL, FAST or SLOW, 303 V2's NORMAL)
template <Sweep kind>
[[gnu::noinline]] void envRun(Open303& v, int32_t n, float cutoffStep, float rcTo, float up, float down, float trackHeld, const float* slid) {
	Parts& here = partsHere();
	const float fall = v.mainEnvCoeff, kick = isPositive(v.accentGain) ? v.sweepKickNow : 0.f, scaler = v.envScaler, back0 = scaler * v.envOffset;
	float env = v.mainEnv, rc = v.rc2, cutoffNow = v.cutoffNow;
	const auto on = [&]() __attribute__((always_inline)) {
		env *= fall;
		if constexpr (kind == Sweep::HELD) {
			const float to = kick * env, fromTarget = rc - to;
			rc = to + ((floatBits(fromTarget) < 0) ? up : down) * fromTarget;
		}
		else if constexpr (kind == Sweep::TAKEN) {
			rc = env * up + down * rc;
		}
	};
	// The accent's envelope charges a capacitor, which takes longer than a note to empty: accents close together climb,
	// and the notes after them open too. It moves slowly enough to do once a control block
	const float reach = v.accentReach, through = v.sweepThrough;
	const auto over = [&]() __attribute__((always_inline)) { return __builtin_fmaxf(env * reach - (Open303::kAccentFloor + rc), 0.f); };
	// The cutoffs first, then the filter's settings from them, each with its own numbers at hand
	float* at = here.amp;
	float jumpFrom = 0.f;
	float cutoffs[kPartBlocks];
	float* cut = cutoffs;
	float back = trackHeld - back0;
	int32_t left = n;
	const float step4 = cutoffStep * (float)Open303::kControlInterval;
	if (v.filterJump) { // (a new note's first sample: the filter starts from its own settings)
		const float env0 = env, rc0 = rc;
		on();
		if constexpr (kind == Sweep::CIRCUIT) {
			rc += over() * through;
		}
		jumpFrom = (cutoffNow + cutoffStep) * fastExp2(scaler * env + rcTo * rc + (slid != nullptr ? slid[0] - back0 : back));
		env = env0, rc = rc0;
	}
	for (; left > 0; left -= Open303::kControlInterval) {
		if (left >= Open303::kControlInterval) {
			cutoffNow += step4;
			on(), at[0] = env;
			on(), at[1] = env;
			on(), at[2] = env;
			on(), at[3] = env;
			at += 4;
		}
		else {
			cutoffNow += cutoffStep * (float)left;
			for (int32_t m = left; m > 0; m--) {
				on(), *at++ = env;
			}
		}
		if (slid != nullptr) {
			back = *slid++ - back0;
		}
		if constexpr (kind == Sweep::CIRCUIT) {
			const float into = over();
			*cut++ = cutoffNow * fastExp2(scaler * env + rcTo * (rc + into * through) + back);
			rc += (float)(left < Open303::kControlInterval ? left : Open303::kControlInterval) * (v.sweepCharge * into - v.sweepDrain * rc);
		}
		else {
			*cut++ = cutoffNow * fastExp2(scaler * env + rcTo * rc + back);
		}
	}
	v.mainEnv = env, v.rc2 = rc, v.cutoffNow = cutoffNow;
	settingsRunOn(v, cutoffs, cut, n, jumpFrom);
}
/// The VCA's level into Parts::amp (which has the main envelope): the note's decay or its release, the envelope, the declicker
[[gnu::noinline]] void levelRun(Open303& v, int32_t n, float vca) {
	Parts& here = partsHere();
	const float target = v.ampNoteOn ? v.controls.ampSustain : 0.f, coeff = v.ampNoteOn ? v.ampDecayCoeff : v.ampReleaseCoeff;
	float env = v.ampAttackPending ? 1.f : v.ampEnv + coeff * (target - v.ampEnv);
	v.ampAttackPending = false;
	if (isBelow(v.attackRamp, 1.f)) {
		env = softRun(v, env, target, coeff, vca, n);
	}
	else {
		float* at = here.amp;
		*at = env + vca * *at;
		int32_t i = n - 1;
		for (; i >= 2; i -= 2, at += 2) {
			env += coeff * (target - env);
			at[1] = env + vca * at[1];
			env += coeff * (target - env);
			at[2] = env + vca * at[2];
		}
		if (i > 0) {
			env += coeff * (target - env);
			at[1] = env + vca * at[1];
		}
	}
	v.ampEnv = env;
	if (v.controls.v2) {
		const float level = v.v2Level;
		for (int32_t i = 0; i < n; i++) {
			here.amp[i] *= level;
		}
	}
	if (v.palm.moving) {
		palmLevels(v, here.amp, n);
	}
	// The declicker, a lowpass (b1 = 2 b0, b2 = b0)
	const float b0 = v.ampDeClicker.b0, a1 = v.ampDeClicker.a1, a2 = v.ampDeClicker.a2;
	float x1 = v.ampDeClicker.x1, pair = x1 + v.ampDeClicker.x2, y1 = v.ampDeClicker.y1, y2 = v.ampDeClicker.y2;
	float* at = here.amp;
	int32_t i = n;
	float x2 = v.ampDeClicker.x2;
	for (; i >= 2; i -= 2, at += 2) {
		x2 = at[0];
		const float with = x2 + x1;
		y2 = b0 * (with + pair) + a1 * y1 + a2 * y2;
		at[0] = y2;
		x1 = at[1];
		pair = x1 + x2;
		y1 = b0 * (pair + with) + a1 * y2 + a2 * y1;
		at[1] = y1;
	}
	if (i > 0) {
		x2 = x1;
		x1 = at[0];
		const float y = b0 * ((x1 + x2) + pair) + a1 * y1 + a2 * y2;
		y2 = y1, y1 = y;
		at[0] = y;
	}
	v.ampDeClicker.x1 = x1, v.ampDeClicker.x2 = x2, v.ampDeClicker.y1 = y1, v.ampDeClicker.y2 = y2;
	v.lastAmp = y1;
}
/// The oscillator and the input highpass
[[gnu::noinline]] void waveRun(Open303& v, int32_t n, int32_t os, bool sliding, FilterMode mode) {
	Parts& here = partsHere();
	const float blend = v.controls.waveform;
	const bool sawOnly = isZero(blend), squareOnly = floatBits(blend) == floatBits(1.f);
	const float inGain = inputGain(mode), scale = -inGain * v.highpass1.b0 * tb303_scale * (1.f / 32768.f);
	const float level = scale * (squareOnly ? 0.5f : 1.f - blend), level2 = scale * 0.5f * blend, a1 = v.highpass1.a1;
	float p = v.highpass1.x1 * (v.highpass1.b0 * inGain), y = v.highpass1.y1 * inGain;
	uint32_t ph = v.phase;
	const wavetables::Wave first = squareOnly ? wavetables::SQUARE : wavetables::SAW;
	const auto tableFor = [](uint32_t inc) {
		return std::clamp<int32_t>((31 - __builtin_clz(inc | 1)) - (32 - wavetables::kLengthMagnitude) + 1, 0, wavetables::kNumTables - 1);
	};
	const auto run = [&](float* w, int32_t count, uint32_t inc) __attribute__((always_inline)) {
		const int32_t t = tableFor(inc);
		const float heard = t < 10 ? 1.f : 0.f; // (the highest have no table: silence)
		return oscRun(w, count, ph, inc, wavetables::tables[first][t].at, wavetables::shorter(t), level * heard,
		              (sawOnly || squareOnly) ? nullptr : wavetables::tables[wavetables::SQUARE][t].at, level2 * heard, a1, p, y);
	};
	const bool shaped = Open303::kShapedSquare && v.controls.v2 && !sawOnly;
	const float sawLevel = scale * (1.f - blend), squareLevel = scale * 0.5f * blend;
	const uint32_t* inc = sliding ? here.inc : &v.phaseIncrement; // (all at one step, or each output sample at its own)
	const int32_t runs = sliding ? n : 1, count = sliding ? os : n * os;
	float* w = here.wave;
	if (shaped) {
		for (int32_t i = 0; i < runs; i++, inc++) {
			const uint32_t shape = v.shapeFor(*inc);
			if (shape != v.squareShape) {
				v.setSquare(shape);
			}
			w = oscRunV2(w, count, ph, *inc, wavetables::tables[wavetables::SAW][tableFor(*inc)].at, wavetables::shorter(tableFor(*inc)), tableFor(*inc) < 10 ? sawLevel : 0.f, tableFor(*inc) < 10 ? squareLevel : 0.f, v.squareHigh,
			             v.squareSag * (float)*inc, a1, p, y, v.sagLow);
		}
	}
	else {
		for (int32_t i = 0; i < runs; i++) {
			w = run(w, count, *inc++);
		}
	}
	v.phase = ph;
	v.highpass1.x1 = p / (v.highpass1.b0 * inGain);
	v.highpass1.y1 = y / inGain;
}
/// 303 V2: the decimator's halves together and the output's coupling, but when that's been (coupleRun())
template <int32_t os>
[[gnu::noinline]] void outRunV2(Open303& v, int32_t n, bool coupled) {
	Parts& here = partsHere();
	const float c = coupled ? 0.f : Open303::lowpassFor(v.couplingHz(), Open303::kSampleRate), b = coupled ? 0.f : Open303::lowpassFor(Open303::kBiteHz, Open303::kSampleRate),
	            bite = coupled ? 0.f : v.bite;
	float low = coupled ? 0.f : v.couplingLow, low2 = coupled ? 0.f : v.biteLow;
	const float* from = here.wave;
	for (float *at = here.out, *const end = at + n; at != end; at++) {
		const float in = os == 2 ? (from[0] + from[1]) * 0.5f : from[0];
		from += os;
		low += c * (in - low);
		low2 += b * (in - low2);
		*at = (in - low) + bite * (in - low2);
	}
	if (!coupled) {
		v.couplingLow = low, v.biteLow = low2;
	}
}
/// The decimator's halves together and the output's two highpasses
template <int32_t os>
[[gnu::noinline]] void outRun(Open303& v, int32_t n) {
	Parts& here = partsHere();
	const float ab = v.allpass.b0, hb = v.highpass2.b0, ha = v.highpass2.a1;
	float x1 = v.allpass.x1, y1 = v.allpass.y1, p = v.highpass2.x1 * hb, h = v.highpass2.y1;
	const float* from = here.wave;
	float* at = here.out;
	const auto next = [&]() __attribute__((always_inline)) {
		const float in = os == 2 ? (from[0] + from[1]) * 0.5f : from[0];
		from += os;
		return in;
	};
	int32_t i = n;
	for (; i >= 2; i -= 2, at += 2) {
		const float in = next();
		y1 = ab * (in - y1) + x1;
		const float q = y1 * hb;
		h = (q - p) + ha * h;
		at[0] = h;
		x1 = next();
		y1 = ab * (x1 - y1) + in;
		p = y1 * hb;
		h = (p - q) + ha * h;
		at[1] = h;
	}
	if (i > 0) {
		const float in = next();
		y1 = ab * (in - y1) + x1;
		x1 = in;
		const float q = y1 * hb;
		h = (q - p) + ha * h;
		p = q;
		at[0] = h;
	}
	v.allpass.x1 = x1, v.allpass.y1 = y1, v.highpass2.x1 = p / hb, v.highpass2.y1 = h;
}
/// The notch and the VCA (unity: it's been), added to the output
[[gnu::noinline]] void endRun(Open303& v, int32_t* to, int32_t n, float gain, bool unity) {
	Parts& here = partsHere();
	if (unity) {
		for (int32_t i = 0; i < n; i++) {
			here.amp[i] = 1.f;
		}
	}
	{
		const float b0 = v.notch.b0, a1 = v.notch.a1, a2 = v.notch.a2; // (b1 = -a1, b2 = b0)
		float x1 = v.notch.x1, x2 = v.notch.x2, y1 = v.notch.y1, y2 = v.notch.y2;
		const float *at = here.out, *amp = here.amp;
		int32_t i = n;
		for (; i >= 2; i -= 2, at += 2, amp += 2, to += 2) {
			const float in = at[0];
			y2 = b0 * (in + x2) + a1 * (y1 - x1) + a2 * y2;
			to[0] += (int32_t)(y2 * amp[0] * gain);
			x2 = in;
			const float in2 = at[1];
			y1 = b0 * (in2 + x1) + a1 * (y2 - x2) + a2 * y1;
			to[1] += (int32_t)(y1 * amp[1] * gain);
			x1 = in2;
		}
		if (i > 0) {
			const float in = at[0], y = b0 * (in + x2) + a1 * (y1 - x1) + a2 * y2;
			*to++ += (int32_t)(y * amp[0] * gain);
			x2 = x1, x1 = in, y2 = y1, y1 = y;
		}
		v.notch.x1 = x1, v.notch.x2 = x2, v.notch.y1 = y1, v.notch.y2 = y2;
		v.fmLast = y1 * here.amp[n - 1];
	}
}
} // namespace

/// 303 V2, for a cutoff and resonance (see the Deluge's open303.cpp)
[[gnu::noinline]] void Open303::setV2() {
	const float reso = held(0.01f * controls.resonance, 0.f, 1.f), open = 1.f - reso;
	sweepThrough = 0.394f * open;
	sweepCharge = 1.87e-4f - 7.83e-5f * open;
	sweepDrain = 1.905e-4f - 5.22e-5f * open;
	bite = 2.18f * reso;
	v2Level = controls.v2 ? 1.15f / (1.f + 1.7f * reso) * std::exp2(0.2f * held(9.7f - std::log2(controls.cutoff), 0.f, 4.f)) : 1.f;
}
/// V2's square goes by the pitch: high for two thirds of the cycle at the bottom, half at C2 and a third at the top
[[gnu::noinline]] void Open303::setSquare(uint32_t shape) {
	squareShape = shape;
	const float hz = 21.533203f * (float)(1 << (shape >> 2)) * (1.125f + 0.25f * (float)(shape & 3)); // (the middle of what has this one)
	const float note = __builtin_fminf(12.f * std::log2(hz * (1.f / 440.f)) + 69.f, 78.f), below = __builtin_fmaxf(31.f - note, 0.f);
	const float high = 0.5f - 0.0037f * (note - 41.f) + 0.00022f * below * below;
	squareHigh = (uint32_t)(int32_t)(high * (float)wavetables::kLength + 0.5f) << (32 - wavetables::kLengthMagnitude);
	squareSag = 1.f / (0.02f * hz * 4294967296.f); // (20 ms)
}

/// The buffer a part (up to 64 samples) at a time
void Open303::renderParts(int32_t* to, int32_t size, float gain) {
	Parts& here = partsHere();
	const float cutoffStep = (controls.cutoff - cutoffNow) / (float)size;
	const int32_t os = oversampling_ == 2 ? 2 : 1;
	const FilterMode mode = filter.mode();
	const bool v2 = controls.v2;
	enum : uint8_t { kSweepOff, kSweepNormal, kSweepHeld } sweepMode = !controls.accentSweep                       ? kSweepOff
	                                                                  : controls.sweepSpeed == SweepSpeed::NORMAL ? kSweepNormal
	                                                                                                              : kSweepHeld;
	const bool fast = controls.sweepSpeed == SweepSpeed::FAST;
	const bool accentOn = isPositive(accentGain);
	const float vca = ampNoteOn ? 0.45f + ((sweepMode != kSweepOff) ? 4.f * accentGain : 0.f) : 0.f;
	const bool tracking = !isZero(controls.tracking);
	const bool driven = isPositive(controls.drive), muffled = controls.muffler != Muffler::OFF;

	for (int32_t done = 0; done < size; done += kPart) {
		const int32_t n = std::min(kPart, size - done);

#ifdef TRIBE_PROF
		uint32_t lapAt = bribe_ticks();
#endif
		if (palm.moving) {
			movePalm(n);
		}
		// The pitch, through a slide. Once a step no longer moves it, it's there
		const bool sliding = floatBits(oscFreq + pitchSlewCoeff * (pitchSlew - oscFreq)) != floatBits(pitchSlew);
		float track[kPartBlocks];
		if (sliding) {
			slideRun(*this, n, 4294967296.f / (kSampleRate * (float)os), controls.tracking, track);
		}
		else if (isPositive(pitchSlew) && isBelow(pitchSlew, 20000.f)) {
			phaseIncrement = (uint32_t)(pitchSlew * (4294967296.f / (kSampleRate * (float)os)));
		}

		// The main envelope, the sweep behind it, and the filter's settings at each control block's last sample
		{
			const float trackHeld = (tracking && !sliding) ? controls.tracking * std::log2(pitchSlew * (1.f / 65.406f)) : 0.f;
			const float* const slid = (tracking && sliding) ? track : nullptr;
			if (sweepMode == kSweepHeld) {
				envRun<Sweep::HELD>(*this, n, cutoffStep, sweepAmount, fast ? sweepCoeffs.upFast : sweepCoeffs.upSlow, fast ? sweepCoeffs.downFast : sweepCoeffs.downSlow, trackHeld, slid);
			}
			else if (v2 && sweepMode == kSweepNormal) {
				envRun<Sweep::CIRCUIT>(*this, n, cutoffStep, kSweepOctaves, 0.f, 0.f, trackHeld, slid);
			}
			else { // (off: nothing taken, all held)
				const bool on = sweepMode == kSweepNormal;
				envRun<Sweep::TAKEN>(*this, n, cutoffStep, on ? accentGain : 0.f, (on && accentOn) ? 1.f - rc2Coeff : 0.f, on ? rc2Coeff : 1.f, trackHeld, slid);
			}
			if (isPositive(sweepFatigue)) {
				sweepFatigue = wornAfter(sweepFatigue, n);
			}
		}

		T303_LAP(0);
		// The VCA's level: the note's decay, or its release, and the envelope
		levelRun(*this, n, vca);

		T303_LAP(1);
		// The oscillator and the input highpass
		waveRun(*this, n, os, sliding, mode);

		T303_LAP(2);
		// The filter
		using Ladder = void (*)(TeeBeeFilter&, float*, const TeeBeeFilter::Coefficients*, int32_t);
		static constexpr Ladder kLadders[3][4] = {
		    {ladderRun<FilterMode::CLASSIC, false, 2>, ladderRun<FilterMode::CLASSIC, true, 2>, ladderRun<FilterMode::CLASSIC, false, 1>, ladderRun<FilterMode::CLASSIC, true, 1>},
		    {ladderRun<FilterMode::LP18, false, 2>, ladderRun<FilterMode::LP18, true, 2>, ladderRun<FilterMode::LP18, false, 1>, ladderRun<FilterMode::LP18, true, 1>},
		    {ladderRun<FilterMode::DIRT, false, 2>, ladderRun<FilterMode::DIRT, true, 2>, ladderRun<FilterMode::DIRT, false, 1>, ladderRun<FilterMode::DIRT, true, 1>}};
		static_assert((int)FilterMode::CLASSIC == 0 && (int)FilterMode::LP18 == 1 && (int)FilterMode::DIRT == 2);
		kLadders[(int)mode][(os == 2 ? 0 : 2) + (filter.hot_ ? 1 : 0)](filter, here.wave, here.coef, n);

		T303_LAP(3);
		// The drive (with the VCA before it), and the muffler
		const bool coupled = v2 && (driven || muffled);
		if (coupled) {
			coupleRun(*this, here.wave, n, os);
		}
		if (driven) {
			driveRun(*this, here.wave, n, os);
		}
		else if (muffled && !coupled) {
			float* w = here.wave;
			for (int32_t i = 0; i < n; i++) {
				*w++ *= here.amp[i];
				if (os == 2) {
					*w++ *= here.amp[i];
				}
			}
		}
		if (muffled) {
			mufflerRun(here.wave, n * os, 2.f * kPiF * 200.f / (kSampleRate * (float)os), controls.muffler == Muffler::HARD, mufflerLow);
		}

		T303_LAP(4);
		// Back to the output's rate
		if (os == 2) {
			halfbandRun(here.wave + 1, n, decimator, 0); // (the later sample of each pair)
			halfbandRun(here.wave, n, decimator, 1);
		}

		T303_LAP(5);
		// The highpasses, the notch and the VCA
		if (v2) {
			os == 2 ? outRunV2<2>(*this, n, coupled) : outRunV2<1>(*this, n, coupled);
		}
		else {
			os == 2 ? outRun<2>(*this, n) : outRun<1>(*this, n);
		}
		endRun(*this, to, n, gain, driven || muffled);
		to += n;
		T303_LAP(6);
	}
	cutoffNow = controls.cutoff;
}
