/*
 * Copyright © 2026 Synthstrom Audible Limited
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 *
 * Ported from Open303 by Robin Schmidt (https://github.com/RobinSchmidt/Open303), which is released under the MIT
 * license:
 *
 *   Copyright (c) 2009 Robin Schmidt (www.rs-met.com)
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
 *   documentation files (the "Software"), to deal in the Software without restriction, including without limitation
 *   the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
 *   to permit persons to whom the Software is furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all copies or substantial portions of
 *   the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
 *   THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 *   CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 *   IN THE SOFTWARE.
 */
#pragma once

#include "dsp/palm_feel.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <span>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

// A mono TB-303 voice: Open303's oscillator, filter, envelopes, accent and slide, in single precision. Notes that
// overlap slide, as on Open303 and the 303 itself; a note with velocity 100 or more is accented.
namespace deluge::dsp::tb303 {

// The render loop's arithmetic, without the Cortex-A9's slow paths. A float std::clamp is a compare whose flags go to
// the integer core (vcmp, vmrs), stalling until the compare finishes; a float divide takes 15 cycles. These give the
// same answers (the reciprocal to within a float's rounding) the quick way.

/// x held between lo and hi: NEON's min and max on one lane, as BROPHET does
[[gnu::always_inline]] inline float clampTo(float x, float lo, float hi) {
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	return vget_lane_f32(vmin_f32(vmax_f32(vdup_n_f32(x), vdup_n_f32(lo)), vdup_n_f32(hi)), 0);
#else
	return __builtin_fminf(__builtin_fmaxf(x, lo), hi);
#endif
}

/// 1 / d: NEON's 8 bit estimate and two Newton steps, which bring it to a float's precision
[[gnu::always_inline]] inline float reciprocal(float d) {
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	const float32x2_t v = vdup_n_f32(d);
	float32x2_t r = vrecpe_f32(v);
	r = vmul_f32(r, vrecps_f32(v, r));
	r = vmul_f32(r, vrecps_f32(v, r));
	return vget_lane_f32(r, 0);
#else
	return 1.f / d;
#endif
}

/// The soft clip the 303's clippers share: tanh-like, x (27 + x^2) / (27 + 9 x^2), flat at +-1 from +-3. x must be in
/// [-3, 3].
[[gnu::always_inline]] inline float rationalClip(float x) {
	const float x2 = x * x;
	return x * (27.f + x2) * reciprocal(27.f + 9.f * x2);
}

/// Float tests done on the bits, in the integer core. A flag from a float compare is a vcmp and vmrs that GCC does
/// again wherever the flag is used, inside the loops too; these it keeps in a register. Exact, NaN aside.
[[gnu::always_inline]] inline int32_t floatBits(float x) {
	return std::bit_cast<int32_t>(x);
}
/// x > 0
[[gnu::always_inline]] inline bool isPositive(float x) {
	return floatBits(x) > 0;
}
/// x == 0 (either sign)
[[gnu::always_inline]] inline bool isZero(float x) {
	return (std::bit_cast<uint32_t>(x) << 1) == 0;
}
/// x < limit, for limit > 0
[[gnu::always_inline]] inline bool isBelow(float x, float limit) {
	return floatBits(x) < floatBits(limit);
}

/// To int32, saturating, as the hardware's float to integer conversion does
[[gnu::always_inline]] inline int32_t toInt32Saturated(float x) {
#if defined(__arm__)
	asm("vcvt.s32.f32 %0, %0" : "+t"(x));
	return std::bit_cast<int32_t>(x);
#elif defined(__aarch64__)
	int32_t out;
	asm("fcvtzs %w0, %s1" : "=r"(out) : "w"(x));
	return out;
#else
	return (int32_t)std::clamp(x, -2147483520.f, 2147483520.f);
#endif
}

/// Band-limited 303 saw and square, one table per octave, shared by every 303 sound
namespace wavetables {
constexpr int32_t kLengthMagnitude = 11;
constexpr int32_t kLength = 1 << kLengthMagnitude;
constexpr int32_t kNumTables = 12;
enum Wave : uint8_t { SAW, SQUARE };
/// Builds the tables the first time (takes a few milliseconds). Call it from outside the audio routine.
void ensureBuilt();
bool built();
const float* get(Wave wave, int32_t table);
} // namespace wavetables

/// The filter models. DIRT is ours rather than Open303's: the TB-303 ladder with a saturating input stage.
enum class FilterMode : uint8_t { CLASSIC, LP18, DIRT };

/// Devil Fish: the accent sweep circuit's speed. NORMAL is the 303's (and Open303's).
enum class SweepSpeed : uint8_t { FAST, NORMAL, SLOW };
/// Devil Fish: the muffler, a clipper after the VCA that leaves the bass alone
enum class Muffler : uint8_t { OFF, SOFT, HARD };

/// The front panel, plus Devil Fish style extras. Times are in ms and amounts in percent, as on Open303.
struct Controls {
	float cutoff = 500.f;    // Hz, 314 to 2394 on the panel
	float resonance = 50.f;  // %
	float envMod = 25.f;     // %
	float decay = 400.f;     // ms, 200 to 2000 on the panel (about 30 to 2800 on the Deluge)
	float accent = 50.f;     // %
	float waveform = 0.f;    // 0 saw to 1 square
	float slideTime = 60.f;  // ms, the time constant of the glide, as Open303 sets it up
	float ampDecay = 1230.f; // ms
	float ampSustain = 0.f;  // 0 to 1
	float drive = 0.f;       // 0 to 1, an overdrive after the filter
	FilterMode filterMode = FilterMode::DIRT;

	// Robin Whittle's Devil Fish mods. Each default is the stock 303.
	float accentDecay = 200.f; // ms, the filter envelope's decay on accented notes
	float softAttack = 0.f;    // ms, the VCA's attack on plain notes (0 = instant)
	float tracking = 0.f;      // Filter key tracking, 1 = the cutoff follows the note an octave per octave
	float filterFm = 0.f;      // Octaves of cutoff per unit of VCA output, either sign
	SweepSpeed sweepSpeed = SweepSpeed::NORMAL;
	bool accentSweep = true;  // The accent sweep circuit in (filter and VCA lift on accents)
	bool hiResonance = false; // Feedback doubled, so the filter self-oscillates
	bool fishRange = false;   // Env mod from zero to 3x and fuller bass (the cutoff range is the caller's)
	Muffler muffler = Muffler::OFF;

	/// How many times over the oscillator, filter and drive run per output sample: 2 or 1 (Open303 ran 4)
	int32_t oversampling = 2;

	/// 303 V2: the same voice with the 303's own output coupling, accent circuit (on SweepSpeed::NORMAL) and square, and
	/// level made up as the cutoff closes
	bool v2 = false;
};

class OnePole {
public:
	enum Mode : uint8_t { HIGHPASS, ALLPASS };
	void setup(Mode mode, float cutoff, float sampleRate);
	[[gnu::always_inline]] inline float process(float in) {
		y1 = b0 * in + b1 * x1 + a1 * y1;
		x1 = in;
		return y1;
	}
	void reset() { x1 = y1 = 0.f; }

public: // (open303_fm1.h works on their states)
	float b0 = 1.f, b1 = 0.f, a1 = 0.f;
	float x1 = 0.f, y1 = 0.f;
};

class Biquad {
public:
	void setupLowpass(float frequency, float q, float sampleRate);
	void setupNotch(float frequency, float bandwidthOctaves, float sampleRate);
	[[gnu::always_inline]] inline float process(float in) {
		float y = b0 * in + b1 * x1 + b2 * x2 + a1 * y1 + a2 * y2;
		x2 = x1;
		x1 = in;
		y2 = y1;
		y1 = y;
		return y;
	}
	void reset() { x1 = x2 = y1 = y2 = 0.f; }

public: // (open303_fm1.h works on their states)
	float b0 = 1.f, b1 = 0.f, b2 = 0.f, a1 = 0.f, a2 = 0.f;
	float x1 = 0.f, x2 = 0.f, y1 = 0.f, y2 = 0.f;
};

/// The 2x decimator: a polyphase IIR halfband, two chains of four allpasses, one per oversampled phase (Laurent de
/// Soras' hiir design): flat to 18 kHz, -3 dB at 22.05 kHz, 103 dB down from 26.1 kHz. Replaced a 10th order elliptic
/// in Bribes CPU pass 3 at about a third of its cost (its phase near the top differs, and 18 to 22 kHz rolls off: not
/// heard in a blind A/B).
class HalfbandDecimator {
public:
	/// The two oversampled samples, the earlier first, in; one sample out
	[[gnu::always_inline]] inline float process(float x0, float x1) {
		// Each allpass as y = c (x - y1) + x1: one multiply, and an allpass's last output is the next one's last input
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

public: // (open303_fm1.h works on their states)
	static constexpr int32_t kNumStages = 4;
	// hiir's compute_coefs_spec_order_tbw(8, (26100 - 18000) / 2 / 88200), in pairs: the later sample's, the earlier's
	static constexpr float kCoefs[kNumStages][2] = {
	    {0.037626514021033682f, 0.14025808959464806f},
	    {0.28292026604941256f, 0.43826926324487847f},
	    {0.58653433161680857f, 0.71885551178769624f},
	    {0.83581470660382784f, 0.94476504906938996f},
	};
	float state[2][kNumStages + 1] = {}; ///< the later sample's chain, the earlier's: each allpass's last input, then the last output
};

/// Open303's TeeBeeFilter: a ladder with a highpass in its feedback path. Open303 leaves it linear (its saturation is
/// commented out, as a todo), so DIRT adds one.
class TeeBeeFilter {
public:
	struct Coefficients {
		float b0, a1, k, g;
	};

	void setSampleRate(float sampleRate);
	void setResonance(float percent);
	void setMode(FilterMode mode) { mode_ = mode; }
	/// Shikaka Piranha's high resonance (the Devil Fish's): extra feedback, up to twice as much at the top of the
	/// resonance knob, through its own limiter, so the filter whistles and self-oscillates from the middle frequencies
	/// up at a set level without swamping the note
	void setHot(bool hot) {
		hot_ = hot;
		hotAmount_ = hot ? resonancePos_ * resonancePos_ : 0.f;
	}
	/// A safety limiter in the CLASSIC and LP18 loops, which are linear: on with high resonance or filter FM, where
	/// the feedback could otherwise run away
	void setLimited(bool limited) { limited_ = limited; }
	/// The lowest cutoff the coefficients go to: Open303's 200 Hz, lower on the Devil Fish range
	void setLowestCutoff(float hz) { lowestCutoff_ = hz; }
	FilterMode mode() const { return mode_; }
	Coefficients coefficientsFor(float cutoff) const;

	/// Glides the coefficients from where they are to target over the next numSamples calls to step()
	[[gnu::always_inline]] inline void glideTo(Coefficients const& target, int32_t numSamples) {
		// 1 / numSamples. The control blocks are 4 samples or fewer, so it's from a table (the same values a divide
		// gives, as both round correctly), which saves the A9 a 15 cycle divide every block.
		static constexpr float kInverse[5] = {0.f, 1.f, 1.f / 2.f, 1.f / 3.f, 1.f / 4.f};
		float scale = (numSamples <= 4) ? kInverse[numSamples] : 1.f / (float)numSamples;
		step_ = {(target.b0 - now.b0) * scale, (target.a1 - now.a1) * scale, (target.k - now.k) * scale,
		         (target.g - now.g) * scale};
	}
	/// Like glideTo(), but the first step() lands on first rather than carrying on from where the coefficients are
	[[gnu::always_inline]] inline void jumpTo(Coefficients const& first, Coefficients const& target,
	                                          int32_t numSamples) {
		now = first;
		if (numSamples > 1) {
			glideTo(target, numSamples - 1);
		}
		else {
			step_ = {};
		}
		now = {now.b0 - step_.b0, now.a1 - step_.a1, now.k - step_.k, now.g - step_.g};
	}
	/// Once per output sample, before it's processed
	[[gnu::always_inline]] inline void step() {
		now = {now.b0 + step_.b0, now.a1 + step_.a1, now.k + step_.k, now.g + step_.g};
	}

	/// plain: the caller has checked hot_ and limited_ are both off, so the loop it's in has no branches
	template <FilterMode mode, bool plain = false>
	[[gnu::always_inline]] inline float process(float in) {
		if constexpr (mode == FilterMode::CLASSIC) {
			float feedback = feedbackHighpass.process(now.k * y4);
			if (!plain && hot_) {
				feedback += hotClip(hotAmount_ * feedback, 0.1f);
			}
			float y0 = in - feedback;
			if (!plain && limited_) {
				y0 = hotClip(y0, 2.f);
			}
			y1 += 2.f * now.b0 * (y0 - y1 + y2);
			y2 += now.b0 * (y1 - 2.f * y2 + y3);
			y3 += now.b0 * (y2 - 2.f * y3 + y4);
			y4 += now.b0 * (y3 - 2.f * y4);
			return 2.f * now.g * y4;
		}
		else if constexpr (mode == FilterMode::DIRT) {
			// The classic ladder, with the input and the resonance meeting in a saturating stage, as at a diode
			// ladder's input pair. A plain note sits in the soft part of the curve, and loud resonance squashes and
			// growls instead of ringing clean.
			float feedback = feedbackHighpass.process(now.k * y4);
			float y0 = dirt(0.5f * in - feedback);
			// The extra feedback goes round the saturating stage, so the whistle can't squash the note there
			if (!plain && hot_) {
				y0 -= hotClip(hotAmount_ * feedback, 0.05f);
			}
			y1 += 2.f * now.b0 * (y0 - y1 + y2);
			y2 += now.b0 * (y1 - 2.f * y2 + y3);
			y3 += now.b0 * (y2 - 2.f * y3 + y4);
			y4 += now.b0 * (y3 - 2.f * y4);
			return 4.f * now.g * y4;
		}
		else {
			float feedback = feedbackHighpass.process(now.k * y4);
			if (!plain && hot_) {
				feedback += hotClip(hotAmount_ * feedback, 0.008f);
			}
			float y0 = 0.125f * in - feedback;
			if (!plain && limited_) {
				y0 = hotClip(y0, 0.25f);
			}
			y1 = y0 + now.a1 * (y0 - y1);
			y2 = y1 + now.a1 * (y1 - y2);
			y3 = y2 + now.a1 * (y2 - y3);
			y4 = y3 + now.a1 * (y3 - y4);
			return 8.f * y3;
		}
	}
	void reset();

public: // (open303_fm1.h works on their states)
	/// Cubic soft clip, flat at +-1 from +-1.5, with a little offset for even harmonics (the offset's DC is taken back
	/// out, so silence stays silent)
	[[gnu::always_inline]] static inline float dirt(float x) {
		constexpr float kBias = 0.2f;
		constexpr float kBiasOut = kBias - (4.f / 27.f) * kBias * kBias * kBias;
		x = clampTo(x + kBias, -1.5f, 1.5f);
		return x - (4.f / 27.f) * x * x * x - kBiasOut;
	}

	/// Tanh-like, flat at +-limit from 3 times that. On the extra feedback, its limit sets how loud the
	/// self-oscillation gets: it settles where the limited extra makes up what the normal feedback lacks.
	[[gnu::always_inline]] static inline float hotClip(float x, float limit) {
		return limit * rationalClip(clampTo(x * (1.f / limit), -3.f, 3.f));
	}

	Coefficients now{0.f, 0.f, 0.f, 1.f};
	Coefficients step_{};
	float y1 = 0.f, y2 = 0.f, y3 = 0.f, y4 = 0.f;
	float resonanceSkewed = 0.f;
	float twoPiOverSampleRate = 0.f;
	FilterMode mode_ = FilterMode::DIRT;
	bool hot_ = false;
	bool limited_ = false;
	float hotAmount_ = 0.f;    // The extra feedback, as a share of the normal
	float resonancePos_ = 0.f; // The resonance knob, 0 to 1
	float lowestCutoff_ = 200.f;
	float highestCutoff_ = 20000.f;
	OnePole feedbackHighpass;
};

class Open303 {
public:
	static constexpr float kSampleRate = 44100.f;
	/// Output samples between filter coefficient updates. They glide in between, so the envelope doesn't zipper.
	static constexpr int32_t kControlInterval = 4;

	Open303();

	/// Picks up the latest controls. All act at once, except accent, which acts from the next note.
	void setControls(Controls const& controls);

	void noteOn(int32_t note, int32_t velocity);
	void noteOff(int32_t note);
	void allNotesOff();
	/// Stops dead and clears all state
	void reset();

	/// Semitones added to every note, for the sound's transpose
	/// A note already sounding follows a change, at the slide's speed
	void setPitchOffset(float semitones) {
		if (semitones != pitchOffset) {
			oscFreq *= std::exp(0.057762265046662109f * (semitones - pitchOffset));
			pitchOffset = semitones;
		}
	}

	/// PALM: how heavy the palm is on the string, 0 (off) to 1
	void setPalm(float weight);

	bool isSounding() const { return sounding; }
	bool isNoteHeld(int32_t note) const {
		for (int32_t i = 0; i < numNotes; i++) {
			if (noteList[i] == note) {
				return true;
			}
		}
		return false;
	}

	/// Adds the voice to a mono q31 buffer, with 1.0 at full scale scaled to gain
	void render(std::span<int32_t> buffer, float gain);

public: // (open303_fm1.h works on their states)
	/// plain: none of drive, clipper, high resonance, filter FM, soft attack or a saw/square blend, so the sample loop
	/// has no branches and the compiler can overlap its long chains of float maths. Same maths, same order.
	template <FilterMode mode, int32_t oversampling, bool plain>
	void renderVoice(std::span<int32_t> buffer, float gain);
	template <int32_t oversampling>
	void renderAt(std::span<int32_t> buffer, float gain);
	void renderParts(int32_t* to, int32_t size, float gain); ///< the FM-1's (open303_fm1.h)
	/// The rate the oscillator, filter and drive run at, from the oversampling setting
	void setOversampling(int32_t oversampling);
	float oversampledRate() const { return kSampleRate * (float)oversampling_; }
	/// setControls(), redoing only the coefficients whose controls changed (all of them if all)
	void applyControls(Controls const& newControls, bool all);
	void triggerNote(int32_t note, bool accent);
	void slideToNote(int32_t note, bool accent);
	void releaseNote();
	void setAccentState(bool accent);
	void calculateEnvModScalerAndOffset();
	void setDrive(float drive);
	/// A new note under the palm: picked, or slid to
	void pickPalm(bool slide);
	/// The palm as the note playing has it
	void feelPalm();
	struct PalmLines {
		float level = 1.f, levelStep = 0.f; ///< To multiply by, and how that moves each sample
		float pull = 0.f, pullStep = 0.f;
		float dark = 0.f, darkStep = 0.f;
		float dull = 0.f; ///< The cutoff it's pulled toward, in octaves from 1 Hz
		/// A cutoff (Hz) this many samples on
		float cutoff(float hz, int32_t at) const;
	};
	void movePalm(int32_t n); ///< into palmNow
	/// Whether there's anything for it to do: it's down, or it was and this note hasn't got over it
	bool palmed() const { return isPositive(palm.weight) || floatBits(palm.level) < 0 || isPositive(palm.pull); }
	void setV2(); ///< What V2 has that goes by the cutoff and resonance
	void setSquare(uint32_t shape); ///< V2's square, for a pitch
	/// The overdrive's clipper: a tanh-like soft clip, flat at +-1 from +-3, with an offset for even harmonics (the
	/// offset's DC is taken back out, so silence stays silent)
	[[gnu::always_inline]] static inline float overdrive(float x) {
		constexpr float kBias = 0.2f;
		constexpr float kBiasOut = kBias * (27.f + kBias * kBias) / (27.f + 9.f * kBias * kBias);
		return rationalClip(clampTo(x + kBias, -3.f, 3.f)) - kBiasOut;
	}
	/// The muffler's clipper, on what's left above its bass split. A plain note's top end peaks near 0.9 and an
	/// accent's near 2.8: SOFT rounds off from about 0.6, so it barely touches plain notes and squashes accents, and
	/// HARD squares off at 0.7 for the buzz.
	template <Muffler kind>
	[[gnu::always_inline]] static inline float muffle(float x) {
		if constexpr (kind == Muffler::HARD) {
			return clampTo(x, -0.7f, 0.7f);
		}
		else {
			constexpr float t = 1.2f;
			return t * rationalClip(clampTo(x * (1.f / t), -3.f, 3.f));
		}
	}
	void setBass(bool fish);
	float noteToFrequency(int32_t note) const;

	Controls controls;

	// Notes held, most recent first, for slides back to an earlier note
	static constexpr int32_t kMaxNotes = 16;
	std::array<int8_t, kMaxNotes> noteList{};
	int32_t numNotes = 0;
	int32_t currentNote = -1;

	float pitchOffset = 0.f;
	float oscFreq = 440.f;
	float cutoffNow = 500.f; // The cutoff, glided across each render
	float envScaler = 1.f;
	float envOffset = 0.f;
	float accentGain = 0.f;
	bool accented = false; // The note playing is accented
	bool sounding = false;
	bool filterJump = true; // The next coefficient update jumps rather than glides: a new note, accent or knob move

	// Oscillator: one phase for both waves, in fractions of a cycle
	uint32_t phase = 0;
	uint32_t phaseIncrement = 0;

	// Main envelope: a pure exponential decay
	float mainEnv = 0.f;
	float mainEnvCoeff = 1.f;

	// Amp envelope: Open303's AnalogEnvelope, which with no attack or hold jumps to 1, then decays to the sustain
	// level while the note is held
	float ampEnv = 0.f;
	float ampDecayCoeff = 0.f;
	float ampReleaseCoeff = 1.f;
	float lastAmp = 0.f; // After the declicker
	bool ampAttackPending = false;
	bool ampNoteOn = false;

	// Overdrive: gain in and out, the tone lowpass's coefficient, and the state of the low shelf around the clipper
	// and of the tone lowpass
	float driveIn = 1.f;
	float driveOut = 1.f;
	float driveToneCoeff = 1.f;
	float driveLowIn = 0.f;
	float driveLowOut = 0.f;
	float driveTone = 0.f;

	// Leaky integrators
	float pitchSlew = 440.f;
	float pitchSlewCoeff = 0.f;
	float rc2 = 0.f;
	float rc2Coeff = 0.f;

	// Devil Fish
	float attackRamp = 1.f;    // The soft attack's ramp, 0 to 1
	float attackStep = 0.f;    // Per sample
	float sweepFatigue = 0.f;  // FAST sweep: how worked up it is by recent accents, which makes the next one smaller
	float sweepAmount = 0.f;   // FAST / SLOW sweep: the accent knob at the last accent, so the sweep outlasts it
	float sweepKickNow = 2.f;  // FAST / SLOW sweep: how high this accent charges it
	float fmLast = 0.f;        // The VCA's last output, for the filter FM
	float mufflerLow = 0.f;    // The muffler's bass, which goes round the clipper
	bool fishBass = false;     // The input highpasses are set for the FISH range
	int32_t oversampling_ = 2; // 1 or 2

	// 303 V2
	static constexpr bool kShapedSquare = false; ///< (as the Deluge: tools/eng_fm1_303v2.py)
	static constexpr float kAccentFloor = 0.362f, kSweepOctaves = 11.92f;
	/// 1 - exp(-2 pi hz / rate), hz well under the rate
	static constexpr float lowpassFor(float hz, float rate) {
		const float x = 6.2831853f * hz / rate;
		return x * (1.f - x * (0.5f - x * (1.f / 6.f)));
	}
	float couplingHz() const { return fishBass ? 12.f : 62.5f; }
	static constexpr float kBiteHz = 162.3f;
	float accentReach = 0.f;   ///< How far the accent goes into the sweep circuit
	float sweepThrough = 0.f;  ///< How much of it passes the circuit's capacitor by
	float sweepCharge = 0.f;   ///< The capacitor's rates, per sample (it's rc2)
	float sweepDrain = 0.f;
	float v2Level = 1.f;       ///< Put back as the cutoff knob closes, and taken off as the bite comes in. 1 on a 303
	float bite = 0.f;          ///< How much of the coupling's second highpass
	float couplingLow = 0.f, biteLow = 0.f, sagLow = 0.f; ///< Lowpasses' states: what the three highpasses take off
	uint32_t squareShape = ~0u; ///< The pitch its square is for: an octave and a quarter of it
	uint32_t squareHigh = 0;   ///< How much of the cycle is high
	float squareSag = 0.f;     ///< The sag's speed, for a phase step of 1
	/// The shape for an oscillator step
	uint32_t shapeFor(uint32_t step) const {
		const uint32_t at = std::max<uint32_t>(oversampling_ == 2 ? step : step >> 1, 1u << 20); // 21.5 Hz
		const uint32_t top = 31 - __builtin_clz(at), octave = top - 20;
		return octave < 6 ? octave * 4 + ((at >> (top - 2)) & 3) : octave * 4;
	}
	void clearV2() { couplingLow = biteLow = sagLow = 0.f; }

	/// PALM, on top of the 303's own envelopes and knobs, which carry on beneath it: so a slide, which doesn't start
	/// the 303's again, can lift the palm and the note is there
	struct Palm {
		float weight = 0.f; ///< As asked for
		PalmFeel feel;      ///< As this note has it: accents and slides get less
		float level = 0.f;  ///< In octaves (6 dB): 0 at the pick, then down
		float pluck = 1.f;  ///< 1 at the pick, gone in about 20 ms
		float pull = 0.f;   ///< How much of the cutoff above dull is taken off, 0 to 1
		float dark = 0.f;   ///< And how far down it goes as the note dies, in octaves
		bool slid = false;
		bool lifting = false; ///< On its way back up for a slide
		bool moving = false;  ///< There may be something for it to do (movePalm() sees whether), and palmNow is how it goes
	} palm;
	PalmLines palmNow;

	TeeBeeFilter filter;
	Biquad ampDeClicker;
	OnePole highpass1, highpass2, allpass;
	Biquad notch;
	HalfbandDecimator decimator; ///< 2x only
};

} // namespace deluge::dsp::tb303
