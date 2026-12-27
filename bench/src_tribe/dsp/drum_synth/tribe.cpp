/*
 * TRIBE. See tribe.h for what it is.
 *
 * Copyright © 2026 thisisbribery.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "dsp/drum_synth/tribe.h"
#include "dsp/drum_synth/sine_q31.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

namespace deluge::dsp::drum_synth::tribe {

#ifdef TRIBE_TUNE
#define TRIBE_END
#else
#define TRIBE_END constexpr
#endif

namespace {

using sine_q31::sinef;

// How it's built ------------------------------------------------------------------------------------------------------
// Every voice has two ends, an 808 one and a 909 one: the same list of numbers (pitches, times, levels, filter
// frequencies, wave shapes) with the values each machine's circuit gives. MORPH blends every number between them
// (times and frequencies in log, levels in line), so a half way kick is half way in every respect and the sound moves
// smoothly. The knobs then scale those numbers around where MORPH put them: 64 leaves them be.
//
// The oscillators are integer phases, 2^32 to the cycle, read from the shared q31 sine table (sine_q31.h) or turned
// into squares and triangles with a shift. Everything after is float, sample by sample, with anything that doesn't
// change worked out once when the settings or the note change (prepare), and layers that have died away skipped,
// looked at once a 64 sample chunk counted from the start of the note, so it sounds the same at any host block size.

constexpr float kFullScale = 2147483520.f; ///< The largest float below 2^31, so clipping can't wrap
constexpr int32_t kChunk = 64;
constexpr float kEndLevel = 1e-3f;     ///< -60 dB: the voice fades out over a chunk and ends
constexpr float kGone = 3e-6f;         ///< A layer under this (-110 dB) is skipped
constexpr float kHoldKnob = 0.995f;    ///< Decay at or above this holds
constexpr float kSweepOver = 0x1p-20f; ///< A pitch envelope under this has finished

// Fast maths for working out the numbers when settings change, which can be every buffer when a knob is patched or
// automated. The library's powf, expf and tanf cost hundreds of cycles each on the Deluge's ARMv7, these a few tens.
// Errors are under a millionth: well inside what any of these numbers needs.

/// The larger of these as calls, not pasted in at every use: half the code, and flash is short on the FM-1
#define TRIBE_CALLED [[gnu::noinline]]
/// Loops of a few turns that the compiler would otherwise write out in full
#define TRIBE_ROLLED _Pragma("clang loop unroll(disable)")
/// Loops only a few settings need: from the flash on the FM-1, the RAM its code runs from is short too
#ifdef BRIBE_FM1
#define TRIBE_RARE __attribute__((noinline, section(".rare_text")))
#else
#define TRIBE_RARE [[gnu::noinline]]
#endif

/// 2^x, to a relative error under 2e-7
inline float fastExp2(float x) {
	x = std::clamp(x, -126.f, 126.f);
	int32_t i = static_cast<int32_t>(x);
	if (static_cast<float>(i) > x) {
		i--; // floor, without the library call
	}
	const float f = x - static_cast<float>(i);
	const float p =
	    1.f + f * (0.6931527483f + f * (0.2401531602f + f * (0.0558282898f + f * (0.0089888129f + f * 0.0018767084f))));
	return std::bit_cast<float>(std::bit_cast<int32_t>(p) + (i << 23));
}
/// log2(x) for x > 0, to under 1e-6
inline float fastLog2(float x) {
	const int32_t bits = std::bit_cast<int32_t>(x);
	const float e = static_cast<float>(((bits >> 23) & 0xFF) - 127);
	const float t = std::bit_cast<float>((bits & 0x007FFFFF) | 0x3F800000) - 1.f;
	return e
	       + t
	             * (1.4426592387f
	                + t
	                      * (-0.7204579717f
	                         + t
	                               * (0.4728909983f
	                                  + t
	                                        * (-0.324287262f
	                                           + t * (0.1922947482f + t * (-0.0783470272f + t * 0.0152479581f))))));
}
/// a^b for a > 0
TRIBE_CALLED float fastPow(float a, float b) {
	if (b == 0.f) {
		return 1.f; // just what the rest gives: a knob at its centre, or MORPH at the 808's end
	}
	return fastExp2(b * fastLog2(a));
}
TRIBE_CALLED float fastExp(float x) {
	return fastExp2(x * 1.44269504f);
}
/// sin(x) for x from 0 to pi/2
inline float fastSin(float x) {
	const float x2 = x * x;
	return x
	       * (0.999999982761f
	          + x2 * (-0.166666515053f + x2 * (0.008332963746f + x2 * (-0.000198047374f + x2 * 2.598072e-06f))));
}
/// tan(x) for x from 0 to just under pi/2
inline float fastTan(float x) {
	const float x2 = x * x;
	const float c = 0.999999967254f
	                + x2 * (-0.499999268411f + x2 * (0.041664089706f + x2 * (-0.001385740789f + x2 * 2.3237296e-05f)));
	return fastSin(x) / c;
}

/// The knob's distance from its centre (64), -1 at 0, 0 at 64, 1 at 127
TRIBE_CALLED float centred(float knob) {
	const float v = knob * 127.f;
	return (v < 64.f) ? (v - 64.f) / 64.f : (v - 64.f) / 63.f;
}
/// A level knob: 0 at 0, 1 at 64, `top` at 127
TRIBE_CALLED float amount(float knob, float top) {
	const float v = knob * 127.f;
	return (v <= 64.f) ? v / 64.f : 1.f + (v - 64.f) / 63.f * (top - 1.f);
}
/// A time or frequency knob: range^-1 at 0, 1 at 64, range at 127
TRIBE_CALLED float around(float knob, float range) {
	return fastPow(range, centred(knob));
}
/// Morph a time or frequency (in log) and a level (in line)
TRIBE_CALLED float geo(float a, float b, float m) {
	return a * fastPow(b / a, m);
}
inline float mix(float a, float b, float m) {
	return a + (b - a) * m;
}

/// Per sample multiplier falling 60 dB in t60 seconds
TRIBE_CALLED float decayFor(float t60, float sr) {
	return (t60 <= 0.f) ? 0.f : fastExp(-6.907755f / (t60 * sr));
}
/// Per sample multiplier with a time constant (falls to 1/e) of tau seconds
TRIBE_CALLED float tauFor(float tau, float sr) {
	return (tau <= 0.f) ? 0.f : fastExp(-1.f / (tau * sr));
}
/// One-pole low pass coefficient
TRIBE_CALLED float onePole(float hz, float sr) {
	return 1.f - fastExp(-6.2831853f * std::min(hz, 0.45f * sr) / sr);
}

TRIBE_CALLED uint32_t incFor(float hz, float sr) {
	return static_cast<uint32_t>(std::clamp(hz, 0.f, 0.45f * sr) * (4294967296.f / sr));
}

/// White noise, -1 to 1: a linear congruential generator, one multiply-add a sample (its top bits, all used here, are
/// plenty random for noise)
[[gnu::always_inline]] inline float noise(uint32_t& state) {
	state = state * 1664525u + 1013904223u;
	return static_cast<float>(static_cast<int32_t>(state)) * (1.f / 2147483648.f);
}

/// A triangle, -1 to 1, in phase with sine()
[[gnu::always_inline]] inline float triangle(uint32_t phase) {
	const int32_t p = static_cast<int32_t>(phase + 0x40000000u);
	return static_cast<float>(p < 0 ? -p : p) * (2.f / 2147483648.f) - 1.f;
}

/// Sine (shape 0) to triangle (shape 1). The 808's heads are resonators ringing as sines; the 909's are triangle
/// VCOs, rounded off by a shaper towards a sine but keeping the knock of their corners.
[[gnu::always_inline]] inline float head(uint32_t phase, float shape) {
	const float s = sinef(phase);
	return s + shape * (triangle(phase) - s);
}

/// A sine from a triangle by an odd quintic (harmonics under -80 dB, no table), and the same polynomial blended to a
/// straight line for the triangle itself. WaveShape holds its coefficients for a blend between the two, and a gain
/// ahead of a clamp that squares the triangle off into a trapezoid, on towards a square (with far less aliasing than a
/// switched one).
constexpr float kSin1 = 1.5703368f;
constexpr float kSin3 = -0.6421070f;
constexpr float kSin5 = 0.0717703f;
using WaveShape = Voice::Wave;
/// shape 0 = sine, 1 = triangle; square 0 to 1 squares it off
inline WaveShape waveShape(float shape, float square) {
	const float keep = 1.f - shape;
	return {1.f + 15.f * square * square, kSin1 + shape * (1.f - kSin1), kSin3 * keep, kSin5 * keep};
}


using SvfCoefs = Voice::SvfCoefs;

TRIBE_CALLED SvfCoefs svfCoefs(float hz, float q, float sr) {
	const float g = fastTan(3.14159265f * std::clamp(hz, 10.f, 0.45f * sr) / sr);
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

/// A TPT state variable filter, after Andrew Simper's
[[gnu::always_inline]] inline SvfOut svf(Voice::Svf& s, const SvfCoefs& c, float x) {
	const float v3 = x - s.ic2;
	const float v1 = c.a1 * s.ic1 + c.a2 * v3;
	const float v2 = s.ic2 + c.a2 * s.ic1 + c.a3 * v3;
	s.ic1 = 2.f * v1 - s.ic1;
	s.ic2 = 2.f * v2 - s.ic2;
	return {v2, v1, x - c.k * v1 - v2};
}

/// Soft clip with unity slope at zero, reaching +-1 at +-3 and flat beyond (the Cyc engines' drive curve):
/// x (27 + x^2) / (27 + 9 x^2), the division taken out in parts
[[gnu::always_inline]] inline float softClip(float x) {
	x = __builtin_fmaxf(__builtin_fminf(x, 3.f), -3.f);
	return x * ((1.f / 9.f) + (8.f / 3.f) / (3.f + x * x));
}

/// Round to the nearest whole number, cheaply: a truncating convert after adding a half away from zero (std::round is
/// a library call on the Deluge's ARMv7, with no rounding instruction)
[[gnu::always_inline]] inline float roundFast(float x) {
	return static_cast<float>(static_cast<int32_t>(x + ((x < 0.f) ? -0.5f : 0.5f)));
}

/// PolyBLEP correction for a step at phase t (cycles, 0 to 1) with increment dt
[[gnu::always_inline]] inline float blep(float t, float dt, float invDt) {
	if (t < dt) {
		t *= invDt;
		return t + t - t * t - 1.f;
	}
	if (t > 1.f - dt) {
		t = (t - 1.f) * invDt;
		return t * t + t + t + 1.f;
	}
	return 0.f;
}

/// A band limited square, -1 to 1
[[gnu::always_inline]] inline float blepSquare(uint32_t phase, float dt, float invDt) {
	constexpr float kToCycles = 1.f / 4294967296.f;
	const float t = static_cast<float>(phase) * kToCycles;
	const float t2 = static_cast<float>(phase + 0x80000000u) * kToCycles;
	return ((phase < 0x80000000u) ? 1.f : -1.f) + blep(t, dt, invDt) - blep(t2, dt, invDt);
}

/// The main decay knob: t60 at 64 is the machine's, 1/6 to 6 times it either way; the top holds
inline float mainT60(float machine, float knob) {
	return (knob >= kHoldKnob) ? 1000.f : machine * around(knob, 6.f);
}
TRIBE_CALLED float mainCoef(float machine, float knob, float sr, float range = 6.f) {
	return (knob >= kHoldKnob) ? 1.f : decayFor(machine * around(knob, range), sr);
}
/// The hats' decay runs further, from the 808's closed hat (about 8) through its open one (64) and past
constexpr float kHatRange = 16.f;

// The ends ------------------------------------------------------------------------------------------------------------
// The numbers below were fitted, by rendering and measuring, to recordings of a real TR-808 (Michael Fischer's 1994
// set, every knob at five positions) and a real TR-909 (Rob Roy Recordings' 1995 set), compared on their envelope,
// their spectrum over time and their pitch track. The recordings were only measured: nothing of them is in the
// firmware.

// KICK. The 808's is a bridged-T filter rung by a 1 ms trigger pulse. For the first 4 to 6 ms a transistor shorts
// part of the filter, so it rings at about twice its pitch with a higher Q, then drops onto the note: a step, not a
// sweep. After that a slow "sigh" of about half a semitone as the ring dies. The pulse leaks through as a soft knock
// that Tone (a one-pole low pass) darkens or brightens. The 909's is a triangle VCO rounded by a shaper towards a
// sine, swept down from three or four times its pitch (its TUNE knob is how long that sweep takes, not the pitch), with
// a click of a pulse and a low passed noise burst (Attack), its VCA held open a moment before it decays.
struct KickEnd {
	float d1, tau1;   ///< Fast pitch envelope: start ratio over the note, minus 1, and time constant
	float stepHold;   ///< How long the fast envelope holds at its start before it falls (the 808's step)
	float d2, tau2;   ///< Slow pitch envelope
	float shape;      ///< Sine (0) to triangle (1)
	float pulse;      ///< Click pulse level
	float pulseTau;   ///< Its length
	float clickNoise; ///< Noise in the click
	float noiseTau;
	float clickHz; ///< The click's low pass
	float t60;     ///< Amp decay at 64
	float hold;    ///< Seconds at full level before the decay
	float even;    ///< Second harmonic: the circuits aren't quite symmetric
};
// Fitted to recordings of a real 808 (tone and decay at 5) and a real 909 (attack 0, decay 7, tune 3 and 7)
TRIBE_END KickEnd kKick808{1.728f,  0.00081f, 0.0034f, 0.414f, 0.0307f, 0.f,    1.05f,
                           0.0012f, 0.f,      0.003f,  505.f,  1.66f,   0.011f, 0.12f};
TRIBE_END KickEnd kKick909{4.06f,    0.0131f, 0.0016f, 0.088f, 0.0443f, 0.764f,  0.31f,
                           0.00071f, 0.069f,  0.0136f, 2600.f, 0.49f,   0.0071f, 0.05f};

// SNARE. The 808's: two bridged-T heads (most units 173 and 336 Hz, Q 16 and 10: nearly an octave apart, the upper
// dying in 65 ms), and white noise through a high pass, its level the Snappy knob; Tone balances the heads. The 909's:
// two triangle VCOs 1.47 apart with a 7 ms pitch drop, and noise high passed at 10 times the pitch and low passed at
// 35 times, held 40 to 70 ms before it decays.
struct SnareEnd {
	float ratio;     ///< Upper head over the lower
	float a2;        ///< Upper head level against the lower
	float t1, t2;    ///< Their decays
	float d, tau;    ///< Pitch drop
	float shape;     ///< Sine to triangle
	float noise;     ///< Snappy at 64
	float hp, lp;    ///< Noise filters
	float noiseT60;  ///< Noise decay
	float noiseHold; ///< Seconds the noise holds before decaying (the 909's)
	float pulse;     ///< Stick click
	float even;      ///< Second harmonic of the heads, and their difference tone
	float gate;      ///< The noise VCA's turn-on: the 909's single transistor shuts the tail off at about -31 dB
};
// Fitted to recordings of a real 808 (tone and snappy across their range) and a real 909 (tune 3, tone and snappy 0 to
// 10). The 909's even harmonic is real: its heads meet before their diodes, and the recordings carry the difference
// tone.
TRIBE_END SnareEnd kSnare808{1.977f, 0.470f, 0.1785f, 0.0745f, 0.f,    0.014f, 0.f, 1.80f,
                             2874.f, 3305.f, 0.241f,  0.f,     0.536f, 0.f,    0.f};
TRIBE_END SnareEnd kSnare909{1.486f, 0.160f, 0.280f, 0.359f, 2.22f, 0.00584f, 0.80f,  0.219f,
                             2893.f, 7764.f, 0.508f, 0.098f, 0.f,   0.497f,   0.0256f};

// CLAP. Both machines: white noise through a band pass (the 808's marked 1 kHz, about 1.1 kHz at Q 2), struck by a
// train of sawtooth bursts about 10 ms apart, the last starting a longer "reverb" tail of the same noise on its own
// envelope. The 909's bursts come a little faster, its noise a little brighter.
struct ClapEnd {
	float bp, q;     ///< Band pass at middle C
	float spacing;   ///< Seconds between bursts
	float bursts;    ///< How many
	float burstTau;  ///< Each burst's fall
	float tail;      ///< Tail level
	float tailT60;   ///< Tail decay
	float tailRatio; ///< Tail band pass against the bursts'
	float t60;       ///< The whole clap's decay
};
TRIBE_END ClapEnd kClap808{1600.f, 6.f, 0.01202f, 4.f, 0.01218f, 0.184f, 2.33f, 0.682f, 2.30f};
TRIBE_END ClapEnd kClap909{1545.f, 5.71f, 0.01141f, 4.f, 0.00295f, 0.247f, 0.629f, 0.668f, 3.28f};

// TOM. The 808's: a bridged-T head (90, 135, 185 Hz low to high) that starts a few semitones sharp and droops as it
// rings down, with pink-ish noise decaying a little slower than the head for "ambience". The 909's: a triangle VCO
// swept down from nearly twice its pitch, with low passed noise and a sharper stick.
struct TomEnd {
	float d, tau;
	float shape;
	float t60;
	float noise, noiseHz, noiseT60;
	float pulse;
	float over, overRatio, overT60; ///< The second mode: the 909's tom rings one about 1.8 times up for its attack
	float track; ///< How the decay follows the pitch: a resonator of one Q rings shorter the higher it's tuned
};
TRIBE_END TomEnd kTom808{0.0186f, 0.189f, 0.f, 0.342f, 0.0022f, 3933.f, 1.29f, 0.787f, 0.f, 1.78f, 0.05f, 1.f};
TRIBE_END TomEnd kTom909{0.2375f, 0.0304f, 1.f, 0.92f, 0.547f, 300.f, 0.975f, 0.619f, 0.236f, 1.863f, 0.3f, 0.f};

// RIM. The 808's: two short resonant modes (455 and 1667 Hz), gated by a very short VCA, clipped and high passed. The
// 909's: three modes and a burst of high passed noise. CHARACTER blends both towards the 808's clave: one 2.5 kHz
// mode, ringing longer.
struct RimEnd {
	std::array<float, 3> hz; ///< Modes at middle C
	std::array<float, 3> amp;
	std::array<float, 3> t60;
	float noise;
	float clip; ///< Gain into the clipper
	float hp;
};
TRIBE_END RimEnd kRim808{
    {532.f, 1846.f, 1124.f}, {0.158f, 1.863f, 1.487f}, {0.00662f, 0.01295f, 0.01229f}, 0.f, 8.f, 155.f};
TRIBE_END RimEnd kRim909{
    {220.f, 487.f, 1024.f}, {0.538f, 1.106f, 1.138f}, {0.0746f, 0.0353f, 0.0176f}, 0.0127f, 4.54f, 117.f};
TRIBE_END RimEnd kClave{{2421.f, 2421.f, 2421.f}, {1.f, 0.f, 0.f}, {0.0518f, 0.0518f, 0.0518f}, 0.f, 0.344f, 2938.f};

// METAL (HAT and CYMBAL). The 808's six square oscillators (205.3, 304.4, 369.6, 522.7, 540, 800 Hz), summed, through
// band passes at 3.44 and 7.1 kHz. Hats: the 7.1 kHz band, a "swing" VCA that passes mostly the positive half (which
// is where its ringing edge comes from), then a high pass. Cymbal: a low band with its own shorter decay and a high
// band on the decay knob. The 909 played 6-bit samples of real cymbals at about 32 kHz through analog filters and
// VCAs; here its end is the same bank spread and ring modulated in pairs for a denser spectrum, with noise for the
// sample's hash, a linear VCA, and the samples' grit: the source requantised to 6 bits and held at 32 kHz.
TRIBE_END std::array<float, 6> kMetal808{205.3f, 304.4f, 369.6f, 522.7f, 540.f, 800.f};
TRIBE_END std::array<float, 6> kMetal909{263.f, 400.f, 421.f, 474.f, 587.f, 845.f};
struct MetalEnd {
	float ring;
	float noise;
	float bp, q, hp; ///< Hat: band pass and high pass. Cymbal: the low band and the high band's high pass.
	float t60;       ///< Hat: decay at 64. Cymbal: the high band's.
	float lowT60;    ///< Cymbal: the low band's
	float low, high; ///< Cymbal: their levels
	float pulse;     ///< Stick
	float gate;      ///< The VCA's turn-on: the level falls away faster and faster to nothing, as the 808's do
	float lowHp;     ///< Cymbal: the high pass after the low band
};
constexpr float kGritRate = 32000.f; ///< The 909's cymbal sample rate
TRIBE_END MetalEnd kHat808{0.f, 0.295f, 7701.f, 3.906f, 5124.f, 1.46f, 0.f, 0.f, 0.f, 0.f, 0.5835f, 1000.f};
TRIBE_END MetalEnd kHat909{0.534f, 2.8f, 5532.f, 0.464f, 260.f, 0.942f, 0.f, 0.f, 0.f, 4.48f, 0.f, 1000.f};
TRIBE_END MetalEnd kCym808{0.f, 0.f, 8343.f, 3.923f, 2263.f, 2.666f, 2.666f, 2.586f, 0.f, 0.1365f, 0.0207f, 6000.f};
TRIBE_END MetalEnd kCym909{
    0.8222f, 0.5029f, 5132.f, 0.9309f, 6237.f,  3.f,
    2.f,     3.995f,  0.401f, 0.1774f, 0.3413f, 200.f}; // decays set by ear: the recordings stop at 0.8 s

// COWBELL. The 808's: two squares (540 and 800 Hz) through a band pass, a sharp first drop then a longer ring. The 909
// had none: its end here is what one would be built its way, the squares rounded towards triangles, ring modulated
// for clang, a brighter band and a shorter, harder hit.
struct BellEnd {
	float hz1, hz2;
	float shape, ring;
	float bp, q;
	float fast, fastTau, t60;
	float pulse;
};
TRIBE_END BellEnd kBell808{557.f, 837.f, 0.f, 0.f, 902.f, 5.65f, 0.858f, 0.0078f, 0.686f, 0.858f};
TRIBE_END BellEnd kBell909{587.f, 845.f, 0.6f, 0.45f, 3400.f, 1.8f, 0.6f, 0.006f, 0.45f, 0.3f};

/// Each voice's output level at nine points along MORPH (0, 1/8 ... 1), so every MORPH peaks about 1.5 dB under full
/// scale at the voice's defaults, before drive (measured)
constexpr int32_t kTrimPoints = 9;
TRIBE_END std::array<std::array<float, kTrimPoints>, static_cast<size_t>(Kind::NUM_KINDS)> kTrim{{
    {0.553f, 0.578f, 0.603f, 0.627f, 0.651f, 0.668f, 0.693f, 0.72f, 0.735f},      // KICK
    {0.455f, 0.4f, 0.398f, 0.388f, 0.388f, 0.395f, 0.406f, 0.421f, 0.519f},       // SNARE
    {0.696f, 0.67f, 0.736f, 0.717f, 0.837f, 0.86f, 0.701f, 0.649f, 0.807f},       // CLAP
    {0.816f, 0.795f, 0.776f, 0.767f, 0.76f, 0.756f, 0.754f, 0.704f, 0.701f},      // TOM
    {0.694f, 0.681f, 0.669f, 0.658f, 0.646f, 0.643f, 0.624f, 0.652f, 0.562f},     // RIM
    {0.684f, 0.18f, 0.128f, 0.0915f, 0.085f, 0.0867f, 0.0838f, 0.0875f, 0.0969f}, // HAT
    {0.741f, 0.454f, 0.319f, 0.267f, 0.228f, 0.225f, 0.236f, 0.232f, 0.189f},     // CYMBAL
    {0.375f, 0.678f, 0.761f, 0.766f, 0.808f, 0.869f, 0.927f, 1.02f, 1.2f},        // COWBELL
}};

/// The trim at a MORPH, in log between the nearest two points
float trimFor(Kind kind, float m) {
	const auto& t = kTrim[static_cast<size_t>(kind)];
	const float x = std::clamp(m, 0.f, 1.f) * (kTrimPoints - 1);
	const int32_t i = std::min<int32_t>(static_cast<int32_t>(x), kTrimPoints - 2);
	return geo(t[i], t[i + 1], x - static_cast<float>(i));
}

// Prepare -------------------------------------------------------------------------------------------------------------

void prepareKick(Voice& v, float m, float sr) {
	auto& p = v.p_.v.kick;
	const auto& k = v.p_.settings.knob;
	const KickEnd& a = kKick808;
	const KickEnd& b = kKick909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	p.baseInc = static_cast<float>(v.p_.phaseIncrement);

	const float sweep = centred(k[SWEEP]);
	const float depthScale = (sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep;
	const float timeScale = around(k[SWEEP_TIME], 4.f);
	p.d1 = mix(a.d1, b.d1, m) * depthScale;
	p.d2 = mix(a.d2, b.d2, m) * depthScale;
	// The pitch moves every four samples
	p.c1 = tauFor(geo(a.tau1, b.tau1, m) * timeScale, sr * 0.25f);
	p.c2 = tauFor(geo(a.tau2, b.tau2, m) * timeScale, sr * 0.25f);
	p.stepHold = static_cast<int32_t>(mix(a.stepHold, b.stepHold, m) * timeScale * sr);

	// TONE: below 64 darker, the click dulled and the wave rounded to a sine; above it brighter, the wave pushed on
	// through a triangle to a square (the BD9's WAVE switch, as a knob)
	const float tone = centred(k[TONE]);
	const float shape =
	    mix(a.shape, b.shape, m) + ((tone < 0.f) ? tone : 2.f * tone * (1.f - mix(a.shape, b.shape, m)));
	p.wave = waveShape(std::clamp(shape, 0.f, 1.f), std::clamp(2.f * tone - 1.f, 0.f, 1.f));
	p.even = mix(a.even, b.even, m);
	const float attack = amount(k[ATTACK], 3.f);
	p.pulse = mix(a.pulse, b.pulse, m) * attack;
	p.pulseCoef = tauFor(geo(a.pulseTau, b.pulseTau, m), sr);
	p.clickNoise = mix(a.clickNoise, b.clickNoise, m) * attack;
	p.clickNoiseCoef = tauFor(geo(a.noiseTau, b.noiseTau, m), sr);
	p.clickLp = onePole(geo(a.clickHz, b.clickHz, m) * fastPow(4.f, tone), sr);
	p.clickLevel = 1.f;

	p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	p.ampCoef4 = {p.ampCoef, p.ampCoef * p.ampCoef, p.ampCoef * p.ampCoef * p.ampCoef,
	              p.ampCoef * p.ampCoef * p.ampCoef * p.ampCoef};
	// SPREAD on the kick is its hold: the 808 boom held open, the 909's punch stretched
	const float hold = centred(k[SPREAD]);
	const float holdSec =
	    (hold < 0.f) ? mix(a.hold, b.hold, m) * (1.f + hold) : mix(a.hold, b.hold, m) + 0.25f * hold * hold;
	p.holdSamples = static_cast<uint32_t>(holdSec * sr);

	// CHARACTER: a sine wavefolder
	p.fold = 1.f + 5.f * k[CHARACTER] * std::sqrt(k[CHARACTER]);
	p.foldMix = std::min(1.f, k[CHARACTER] * 5.f);

	// NOISE, NOISE TONE, NOISE DECAY are the BD9's sub oscillator: a square off the main oscillator, its level, its
	// low pass (dark, as the BD9 ships, to raw), and its octave (0, 1 or 2 below, in thirds of the knob)
	p.sub = 0.8f * k[NOISE] * k[NOISE];
	p.subLp = onePole(60.f * fastPow(200.f, k[NOISE_TONE]), sr);
	p.subShift = std::clamp<int32_t>(2 - static_cast<int32_t>(k[NOISE_DECAY] * 3.f), 0, 2);
	p.level = 1.f;
}

void prepareSnare(Voice& v, float m, float sr) {
	auto& p = v.p_.v.snare;
	const auto& k = v.p_.settings.knob;
	const SnareEnd& a = kSnare808;
	const SnareEnd& b = kSnare909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	const float hz = v.p_.hz;
	const float ratio = 1.f + (geo(a.ratio, b.ratio, m) - 1.f) * around(k[SPREAD], 2.f);
	p.inc1 = static_cast<float>(incFor(hz, sr));
	p.inc2 = static_cast<float>(incFor(hz * ratio, sr));

	const float sweep = centred(k[SWEEP]);
	p.d = mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 4.f * sweep) + ((sweep > 0.f) ? 0.4f * sweep : 0.f);
	p.pc = tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr * 0.25f);
	// TONE as each panel has it: the 808's balances its two heads, the 909's brightens its snappy
	const float tone = centred(k[TONE]);
	p.wave = waveShape(std::clamp(mix(a.shape, b.shape, m) + 0.3f * tone, 0.f, 1.f), 0.f);
	p.a1 = 1.f;
	p.a2 = mix(a.a2, b.a2, m) * fastPow(6.f, tone * mix(1.f, 0.3f, m));
	p.even = mix(a.even, b.even, m);
	const float decay = k[DECAY];
	p.c1 = mainCoef(geo(a.t1, b.t1, m), decay, sr);
	p.c2 = mainCoef(geo(a.t2, b.t2, m), decay, sr);
	for (int32_t i = 0; i < 4; i++) {
		p.c1x4[i] = (i == 0) ? p.c1 : p.c1x4[i - 1] * p.c1;
		p.c2x4[i] = (i == 0) ? p.c2 : p.c2x4[i - 1] * p.c2;
	}

	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 2.5f);
	p.noiseCoef =
	    (decay >= kHoldKnob) ? 1.f : decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	const float noiseTone = fastPow(3.f, centred(k[NOISE_TONE]) + mix(0.2f, 1.f, m) * tone);
	// CHARACTER: the Mutant Snare's snappy resonance. 0 is the stock high pass; up the knob the filter rings, and
	// its band pass comes in to sing at the cutoff
	const float res = k[CHARACTER];
	// The snappy's filters run at half the rate (its band sits well under that Nyquist), every other sample filled in
	p.noiseHp = svfCoefs(geo(a.hp, b.hp, m) * noiseTone, 0.7f + 40.f * res * res * res, sr * 0.5f);
	p.resBp = 1.5f * res;
	p.noiseLp = onePole(geo(a.lp, b.lp, m) * noiseTone, sr * 0.5f);
	p.noiseHold = static_cast<int32_t>(mix(a.noiseHold, b.noiseHold, m) * around(k[NOISE_DECAY], 4.f) * sr);
	const float gate = mix(a.gate, b.gate, m);
	p.gate = gate;
	p.gateNorm = 1.f / (1.f - gate);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0012f, sr);
	p.level = 1.f;
}

void prepareClap(Voice& v, float m, float sr) {
	auto& p = v.p_.v.clap;
	const auto& k = v.p_.settings.knob;
	const ClapEnd& a = kClap808;
	const ClapEnd& b = kClap909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float tone = centred(k[TONE]);
	const float bp = geo(a.bp, b.bp, m) * pitch * fastPow(3.f, tone);
	const float q = geo(a.q, b.q, m) * around(k[CHARACTER], 4.f);
	p.bp = svfCoefs(bp, q, sr * 0.5f);
	p.tailBp =
	    svfCoefs(bp * geo(a.tailRatio, b.tailRatio, m) * fastPow(3.f, centred(k[NOISE_TONE])), q * 0.8f, sr * 0.5f);
	p.spacing = std::max<int32_t>(1, static_cast<int32_t>(geo(a.spacing, b.spacing, m) * around(k[SWEEP], 3.f) * sr));
	const float bursts = mix(a.bursts, b.bursts, m) + 4.f * centred(k[SWEEP_TIME]);
	p.bursts = std::clamp<int32_t>(static_cast<int32_t>(bursts + 0.5f), 1, 8);
	p.jitter = static_cast<int32_t>(k[SPREAD] * k[SPREAD] * 0.6f * static_cast<float>(p.spacing));
	p.burstCoef = tauFor(geo(a.burstTau, b.burstTau, m) * std::max(0.3f, around(k[SWEEP], 2.f)), sr);
	p.burstLevel = amount(k[ATTACK], 2.5f);
	p.tail = mix(a.tail, b.tail, m) * amount(k[NOISE], 2.5f);
	p.tailCoef = decayFor(geo(a.tailT60, b.tailT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	for (int32_t i = 0; i < 4; i++) {
		p.burstx4[i] = (i == 0) ? p.burstCoef : p.burstx4[i - 1] * p.burstCoef;
		p.tailx4[i] = (i == 0) ? p.tailCoef : p.tailx4[i - 1] * p.tailCoef;
		p.ampx4[i] = (i == 0) ? p.ampCoef : p.ampx4[i - 1] * p.ampCoef;
	}
	// The band pass's gain at its peak is 1 whatever its Q: louder at high Q to make up the narrower band
	p.level = std::sqrt(q / geo(a.q, b.q, m));
}

void prepareTom(Voice& v, float m, float sr) {
	auto& p = v.p_.v.tom;
	const auto& k = v.p_.settings.knob;
	const TomEnd& a = kTom808;
	const TomEnd& b = kTom909;
	p.incPerHz = 4294967296.f / sr;
	p.maxInc = 0.45f * 4294967296.f;
	p.baseInc = static_cast<float>(v.p_.phaseIncrement);
	const float sweep = centred(k[SWEEP]);
	p.d = mix(a.d, b.d, m) * ((sweep < 0.f) ? 1.f + sweep : 1.f + 3.f * sweep);
	p.pc = tauFor(geo(a.tau, b.tau, m) * around(k[SWEEP_TIME], 4.f), sr);
	const float tone = centred(k[TONE]);
	p.shape = std::clamp(mix(a.shape, b.shape, m) + 0.55f * tone, 0.f, 1.f);
	p.ampCoef = mainCoef(geo(a.t60, b.t60, m) * fastPow(165.f / std::max(v.p_.hz, 20.f), mix(a.track, b.track, m)),
	                     k[DECAY], sr);
	// SPREAD: the overtone, a second mode of the head (the 909's rings for its attack), louder up the knob and its
	// ratio widening past 64, ringing longer the louder it is
	const float spread = centred(k[SPREAD]);
	p.overtone = mix(a.over, b.over, m) * amount(k[SPREAD], 2.f) + 0.4f * std::max(0.f, spread);
	p.overtoneRatio = geo(a.overRatio, b.overRatio, m) * (1.f + 0.4f * std::max(0.f, spread));
	p.overtoneCoef = decayFor(geo(a.overT60, b.overT60, m) * (1.f + 6.f * std::max(0.f, spread)), sr);
	// CHARACTER: a slow bend, down below 64 and up above it, a syndrum's sweep. 64 = none.
	const float bend = centred(k[CHARACTER]);
	p.bendSemis = 24.f * bend * std::abs(bend);
	p.bendPerChunk = static_cast<float>(kChunk) / (0.35f * sr);
	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 3.f);
	p.noiseCoef = decayFor(geo(a.noiseT60, b.noiseT60, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.noiseLp = onePole(geo(a.noiseHz, b.noiseHz, m) * fastPow(4.f, centred(k[NOISE_TONE])), sr);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0008f, sr);
	p.level = 1.f;
}

void prepareRim(Voice& v, float m, float sr) {
	auto& p = v.p_.v.rim;
	const auto& k = v.p_.settings.knob;
	const float pitch = v.p_.hz / kReferenceHz;
	const float clave = k[CHARACTER];
	const float spread = around(k[SPREAD], 2.f);
	const float decay = around(k[DECAY], 4.f);
	const bool hold = k[DECAY] >= kHoldKnob;
	for (int32_t i = 0; i < 3; i++) {
		float hz = geo(kRim808.hz[i], kRim909.hz[i], m);
		float amp = mix(kRim808.amp[i], kRim909.amp[i], m);
		float t60 = geo(kRim808.t60[i], kRim909.t60[i], m);
		hz = geo(hz, kClave.hz[i], clave);
		amp = mix(amp, kClave.amp[i], clave);
		t60 = geo(t60, kClave.t60[i], clave);
		// SPREAD moves the modes apart or together around the strongest
		hz = kRim808.hz[1] * fastPow(hz / kRim808.hz[1], spread);
		p.inc[i] = incFor(hz * pitch, sr);
		p.amp[i] = amp;
		p.coef[i] = hold ? 1.f : decayFor(t60 * decay, sr);
		for (int32_t j = 0; j < 4; j++) {
			p.coefx4[i][j] = (j == 0) ? p.coef[i] : p.coefx4[i][j - 1] * p.coef[i];
		}
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 2.f * sweep * sweep : 0.f;
	p.pc = tauFor(0.002f * around(k[SWEEP_TIME], 4.f), sr * 0.25f);
	p.clipGain = mix(mix(kRim808.clip, kRim909.clip, m), kClave.clip, clave) * around(k[ATTACK], 3.f);
	p.hp = onePole(geo(mix(kRim808.hp, kRim909.hp, m), kClave.hp, clave) * fastPow(4.f, centred(k[TONE])), sr);
	p.noise = mix(mix(kRim808.noise, kRim909.noise, m), 0.f, clave) * amount(k[NOISE], 3.f);
	p.noiseCoef4 = decayFor(0.02f * around(k[NOISE_DECAY], 4.f), sr * 0.25f); // stepped every four samples
	p.noiseHp = svfCoefs(4000.f * fastPow(3.f, centred(k[NOISE_TONE])), 0.7f, sr * 0.5f);
	// The clave barely touches the clipper: brought up after it to sit with the rim
	p.level = (1.f + 1.4f * clave) / std::max(0.3f, softClip(p.clipGain));
}

void prepareMetal(Voice& v, float m, float sr, bool cymbal) {
	auto& p = v.p_.v.metal;
	const auto& k = v.p_.settings.knob;
	const MetalEnd& a = cymbal ? kCym808 : kHat808;
	const MetalEnd& b = cymbal ? kCym909 : kHat909;
	const float pitch = v.p_.hz / kReferenceHz;
	// SPREAD: the six oscillators pulled together or pushed apart around their middle, in log frequency
	const float spread = around(k[SPREAD], 2.5f);
	constexpr float kMiddle = 420.f;
	for (int32_t i = 0; i < 6; i++) {
		const float hz = geo(kMetal808[i], kMetal909[i], m);
		p.inc[i] = incFor(kMiddle * fastPow(hz / kMiddle, spread) * pitch, sr);
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 1.5f * sweep * sweep : 0.f;
	p.pc = tauFor(0.004f * around(k[SWEEP_TIME], 4.f), sr);
	p.ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	// The 808's swing VCA: four times the gain on the positive half as the negative, the 909's even
	p.swingPos = mix(1.6f, 1.f, m);
	p.swingNeg = mix(0.1f, 1.f, m);
	p.grit = m * m;
	p.gritInc = incFor(kGritRate * pitch, sr);
	p.noise = mix(a.noise, b.noise, m) * amount(k[NOISE], 2.f) + 0.6f * std::max(0.f, centred(k[NOISE]));
	p.noiseLp = onePole(14000.f * fastPow(3.f, std::min(0.f, centred(k[NOISE_TONE]))), sr);
	const float tone = fastPow(2.f, centred(k[TONE]));
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.0015f, sr);
	p.gate = mix(a.gate, b.gate, m);
	p.gateNorm = 1.f / (1.f - p.gate);
	p.lowHp = onePole(geo(a.lowHp, b.lowHp, m) * tone, sr);
	if (!cymbal) {
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * tone, geo(a.q, b.q, m), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * tone, 0.7f, sr);
		p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr, kHatRange);
		// NOISE DECAY: the noise against the metal, shorter or longer
		p.noiseCoef = mainCoef(geo(a.t60, b.t60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr, kHatRange);
		p.lowCoef = 0.f;
		p.low = 0.f;
		p.high = 1.f;
	}
	else {
		// TONE: the balance of the low band against the high, and both a little brighter
		const float balance = centred(k[TONE]);
		p.bp = svfCoefs(geo(a.bp, b.bp, m) * fastPow(1.5f, balance), geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
		p.hp = svfCoefs(geo(a.hp, b.hp, m) * fastPow(1.5f, balance), 0.7f, sr);
		p.low = mix(a.low, b.low, m) * fastPow(2.f, -balance);
		p.high = mix(a.high, b.high, m) * fastPow(2.f, balance);
		p.ampCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
		p.lowCoef = mainCoef(geo(a.lowT60, b.lowT60, m) * around(k[NOISE_DECAY], 4.f), k[DECAY], sr);
		p.noiseCoef = p.ampCoef;
	}
	p.level = 1.f;
}

void prepareBell(Voice& v, float m, float sr) {
	auto& p = v.p_.v.bell;
	const auto& k = v.p_.settings.knob;
	const BellEnd& a = kBell808;
	const BellEnd& b = kBell909;
	const float pitch = v.p_.hz / kReferenceHz;
	const float spread = around(k[SPREAD], 2.f);
	const float hz1 = geo(a.hz1, b.hz1, m) * pitch;
	const float hz2 = hz1 * fastPow(geo(a.hz2, b.hz2, m) / geo(a.hz1, b.hz1, m), spread);
	const std::array<float, 2> hz{hz1, hz2};
	for (int32_t i = 0; i < 2; i++) {
		p.inc[i] = incFor(hz[i], sr);
		p.blep[i] = std::max(1e-6f, static_cast<float>(p.inc[i]) / 4294967296.f);
		p.invInc[i] = 1.f / p.blep[i];
	}
	const float sweep = centred(k[SWEEP]);
	p.d = (sweep > 0.f) ? 1.f * sweep * sweep : 0.f;
	p.pc = tauFor(0.01f * around(k[SWEEP_TIME], 4.f), sr);
	p.shape = mix(a.shape, b.shape, m);
	p.ring = std::clamp(mix(a.ring, b.ring, m) + centred(k[CHARACTER]), 0.f, 1.f);
	p.bp = svfCoefs(geo(a.bp, b.bp, m) * pitch * fastPow(2.f, centred(k[TONE])),
	                geo(a.q, b.q, m) * around(k[NOISE_TONE], 3.f), sr);
	p.fast = mix(a.fast, b.fast, m) * amount(k[NOISE], 1.6f);
	p.fast = std::min(p.fast, 0.95f);
	p.fastCoef = tauFor(geo(a.fastTau, b.fastTau, m) * around(k[NOISE_DECAY], 4.f), sr);
	p.slowCoef = mainCoef(geo(a.t60, b.t60, m), k[DECAY], sr);
	p.pulse = mix(a.pulse, b.pulse, m) * amount(k[ATTACK], 3.f);
	p.pulseCoef = tauFor(0.001f, sr);
	p.level = 1.f;
}

// Render --------------------------------------------------------------------------------------------------------------
// Each fills out[] with n samples (a multiple of four), envelopes applied, about -1 to 1, and returns the loudest of its
// envelopes (times their levels) as of the end, for when to end.
// Written for the FM-1: its maths runs one operation at a time with 16 registers for everything, and a turn of a loop
// costs as much as three multiplies. So loops go four samples to a turn, hold few enough numbers to keep them in
// registers, and have every constant gain folded into another.

/// What a loop does to four samples, one after another
template <typename F>
[[gnu::always_inline]] inline void inFours(int32_t n, F one) {
	for (int32_t left = n >> 2; left > 0; left--) {
		one();
		one();
		one();
		one();
	}
}
template <typename F>
[[gnu::always_inline]] inline void inPairs(int32_t n, F one) {
	for (int32_t left = n >> 1; left > 0; left--) {
		one();
		one();
	}
}
[[gnu::always_inline]] inline float least(float a, float b) {
	return __builtin_fminf(a, b);
}
[[gnu::always_inline]] inline float most(float a, float b) {
	return __builtin_fmaxf(a, b);
}
/// A level that something is divided by later: never nothing
[[gnu::always_inline]] inline float something(float level) {
	return __builtin_fmaxf(level, 1e-20f);
}
/// noise() before its scaling: a whole number, -2^31 to 2^31
constexpr float kNoiseScale = 1.f / 2147483648.f;
[[gnu::always_inline]] inline float rawNoise(uint32_t& state) {
	state = state * 1664525u + 1013904223u;
	return static_cast<float>(static_cast<int32_t>(state));
}

/// Twice the way from the bottom of a triangle, less its middle: -2^30 to 2^30, for a phase a quarter cycle on
[[gnu::always_inline]] inline int32_t folded(uint32_t phase) {
	const int32_t p = static_cast<int32_t>(phase);
	return static_cast<int32_t>((p < 0 ? 0u - phase : phase) - 0x40000000u);
}

/// svf() with its numbers scaled so a step takes two multiplies: everything in it is g (= tan(pi f / rate)) times what
/// it is there. Its input goes in times `in`; step() gives twice the band pass, true to scale; high() the high pass,
/// times g (so `back` undoes it).
struct ScaledSvf {
	float ic1, y;     ///< The state: ic1 as it is, ic2 times g
	float c, gg, h;   ///< 2 a1, g squared, and the band pass's share of the high pass
	float in, back;   ///< g and 1 / g
	/// mixBp: this much of the band pass on top of the high pass
	[[gnu::always_inline]] ScaledSvf(const Voice::Svf& s, const SvfCoefs& k, float mixBp = 0.f) {
		in = k.a2 / k.a1;
		back = k.a1 / k.a2;
		ic1 = s.ic1;
		y = s.ic2 * in;
		c = 2.f * k.a1;
		gg = in * in;
		h = 0.5f * in * (k.k + in - mixBp);
	}
	[[gnu::always_inline]] float step(float x) {
		const float m = c * (ic1 + (x - y));
		ic1 = m - ic1;
		y += gg * m;
		return m;
	}
	[[gnu::always_inline]] float high(float x) {
		const float d = x - y;
		const float m = c * (ic1 + d);
		ic1 = m - ic1;
		y += gg * m;
		return d - h * m;
	}
	[[gnu::always_inline]] void keep(Voice::Svf& s) const {
		s.ic1 = ic1;
		s.ic2 = y * back;
	}
};

/// A run of a shaped wave, one layer of a voice, times its level and its falling envelope. Its phase is stepped by
/// *incs, four samples to a number, moving on `next` numbers each time: 0 for a pitch that stands still.
/// kEven: with `even` of its own square on top (a second harmonic) ahead of the envelope. kClamp: squared off. kAdd: on
/// top of what is in out[].
template <bool kEven, bool kClamp, bool kAdd>
[[gnu::noinline]] void waveLoop(uint32_t& phase, const uint32_t* incs, int32_t next, int32_t n, const WaveShape& w,
                                float level, float* env, float coef, float* __restrict out) {
	uint32_t ph = phase + 0x40000000u;
	const float slope = w.gain * (1.f / 1073741824.f);
	// (the level goes into the polynomial's numbers, so it costs nothing; `level` is the even harmonic's with kEven)
	const float c1 = kEven ? w.c1 : w.c1 * level;
	const float c3 = kEven ? w.c3 : w.c3 * level;
	const float c5 = kEven ? w.c5 : w.c5 * level;
	float e = *env;
	for (int32_t left = n >> 2; left > 0; left--) {
		const uint32_t inc = *incs; // (four samples to a number)
		incs += next;
		const auto one = [&]() __attribute__((always_inline)) {
			ph += inc;
			// triangle(), folded and centred before it's a float
			float t = static_cast<float>(folded(ph)) * slope;
			if (kClamp) {
				t = most(least(t, 1.f), -1.f);
			}
			const float t2 = t * t;
			float x = t * (c1 + t2 * (c3 + t2 * c5));
			if (kEven) {
				x += level * x * x;
			}
			e *= coef;
			x *= e;
			*out = kAdd ? *out + x : x;
			out++;
		};
		one();
		one();
		one();
		one();
	}
	phase = ph - 0x40000000u;
	*env = e;
}
template <bool kEven, bool kAdd>
[[gnu::always_inline]] inline void waveRun(uint32_t& phase, const uint32_t* incs, bool moving, int32_t n,
                                           const WaveShape& w, float level, float* env, float coef, float* out) {
	if (w.gain != 1.f) {
		waveLoop<kEven, true, kAdd>(phase, incs, moving, n, w, level, env, coef, out);
	}
	else {
		waveLoop<kEven, false, kAdd>(phase, incs, moving, n, w, level, env, coef, out);
	}
}

float renderKick(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.kick;
	if (chunkStart) {
		if (s.pitchFast * p.d1 + s.pitchSlow * p.d2 < kSweepOver) {
			s.pitchFast = s.pitchSlow = 0.f;
		}
		if (s.click * p.pulse < kGone && s.env[2] * p.clickNoise < kGone && std::abs(s.lp[0]) < kGone) {
			s.click = 0.f;
			s.env[2] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f || s.pitchSlow != 0.f;
	const bool clicking = s.click != 0.f || s.env[2] != 0.f;
	const bool folded = p.foldMix != 0.f;
	const bool subbed = p.sub != 0.f;
	float amp = s.env[0];
	uint32_t inc = static_cast<uint32_t>(std::min(p.baseInc, p.maxInc));

	std::array<uint32_t, kChunk / 4> incs;
	incs[0] = inc;
	if (sweeping) {
		// The pitch envelopes move every four samples (counted from the note's start, as the chunks are)
		float fast = s.pitchFast;
		float slow = s.pitchSlow;
		int32_t step = s.toBurst;
		for (int32_t g = 0; g < n >> 2; g++) {
			incs[g] = static_cast<uint32_t>(
			    static_cast<int32_t>(least(p.baseInc * (1.f + p.d1 * fast + p.d2 * slow), p.maxInc)));
			if (step > 0) {
				step -= 4; // The 808's step holds
			}
			else {
				fast *= p.c1;
			}
			slow *= p.c2;
		}
		s.pitchFast = fast;
		s.pitchSlow = slow;
		s.toBurst = step;
	}
	const int32_t held = static_cast<int32_t>(std::min(s.hold, static_cast<uint32_t>(n)));
	s.hold -= static_cast<uint32_t>(held);
	uint32_t subPhase = s.phase[0];
	// The level goes in with the wave, unless something works on the wave before it or it turns a corner in this run
	const bool together = !folded && !subbed && (held == 0 || held == n);
	float whole = 1.f;
	waveRun<true, false>(s.phase[0], incs.data(), sweeping, n, p.wave, p.even, together ? &amp : &whole,
	                     (together && held == 0) ? p.ampCoef : 1.f, out);
	if (folded) {
		// A wavefolder: the wave read round a triangle, rounded by a cubic
		const float fold = p.fold * 1073741824.f;
		const float foldMix = p.foldMix;
		float* o = out;
		inPairs(n, [&]() __attribute__((always_inline)) {
			const float x = *o;
			float f = triangle(static_cast<uint32_t>(static_cast<int32_t>(x * fold)));
			f *= 1.5f - 0.5f * f * f;
			*o++ = x + foldMix * (f - x);
		});
	}
	if (subbed) {
		// The sub flips on every wrap of the main oscillator (0 below), every second or every fourth
		uint32_t wraps = static_cast<uint32_t>(s.burst);
		float lp = s.lp[1];
		const float subLp = p.subLp;
		const float sub = p.sub;
		const uint32_t shift = static_cast<uint32_t>(p.subShift - 1);
		float* o = out;
		for (int32_t g = 0; g < n >> 2; g++) {
			const uint32_t now = sweeping ? incs[g] : inc;
			TRIBE_ROLLED
			for (int32_t i = 0; i < 4; i++) {
				const uint32_t last = subPhase;
				subPhase += now;
				wraps += static_cast<uint32_t>(subPhase < last);
				const uint32_t bit = (p.subShift == 0) ? (subPhase >> 31) : (wraps >> shift) & 1u;
				lp += subLp * ((bit ? -1.f : 1.f) - lp);
				*o++ += sub * lp;
			}
		}
		s.lp[1] = lp;
		s.burst = static_cast<int32_t>(wraps);
	}
	if (!together) {
		const float ampCoef = p.ampCoef;
		for (int32_t i = 0; i < n; i++) {
			if (i >= held) {
				amp *= ampCoef;
			}
			out[i] *= amp;
		}
	}
	s.env[0] = amp;
	if (clicking) {
		const float pulse = something(p.pulse);
		float click = s.click * pulse;
		float noiseEnv = s.env[2] * p.clickNoise * kNoiseScale;
		const float clickLp = p.clickLp;
		const float pulseCoef = p.pulseCoef;
		const float noiseCoef = p.clickNoiseCoef;
		const bool noisy = p.clickNoise != 0.f;
		float lp = s.lp[0];
		uint32_t rng = s.rng;
		for (int32_t i = 0; i < n; i++) {
			float c = click;
			click *= pulseCoef;
			if (noisy) {
				c += noiseEnv * rawNoise(rng);
				noiseEnv *= noiseCoef;
			}
			lp += clickLp * (c - lp);
			out[i] += lp;
		}
		s.click = click / pulse;
		if (noisy) {
			s.env[2] = noiseEnv / (p.clickNoise * kNoiseScale);
		}
		s.lp[0] = lp;
		s.rng = rng;
	}
	return most(most(amp, s.click * p.pulse), s.env[2] * p.clickNoise);
}

/// The snare's noise over its body: the half rate noise times its envelope (falling by coef a sample, less what the VCA
/// is `shut` by), the samples between filled in along the line, and the body's own second harmonic
struct Snappy {
	float* out;
	const float* half;
	float even, last;
	[[gnu::noinline]] float over(int32_t n, float env, float coef, float shut) {
		float* __restrict o = out;
		const float* h = half;
		const float evenNow = even;
		float was = last;
		for (int32_t left = n >> 1; left > 0; left--) {
			const float here = *h++;
			const float a = o[0];
			env *= coef;
			o[0] = a + evenNow * a * a + most(0.f, env - shut) * (was + here) * 0.5f;
			const float b = o[1];
			env *= coef;
			o[1] = b + evenNow * b * b + most(0.f, env - shut) * here;
			o += 2;
			was = here;
		}
		out = o;
		half = h;
		last = was;
		return env;
	}
};

float renderSnare(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.snare;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[2] * p.noise < kGone) {
			s.env[2] = 0.f;
		}
		if (s.env[1] * p.a2 < kGone) {
			s.env[1] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[2] != 0.f;
	const bool upper = s.env[1] != 0.f;
	std::array<uint32_t, kChunk / 4> incs1;
	std::array<uint32_t, kChunk / 4> incs2;
	incs1[0] = static_cast<uint32_t>(std::min(p.inc1, p.maxInc));
	incs2[0] = static_cast<uint32_t>(std::min(p.inc2, p.maxInc));
	if (sweeping) {
		float fast = s.pitchFast;
		for (int32_t g = 0; g < n >> 2; g++) {
			const float f = 1.f + p.d * fast;
			fast *= p.pc;
			incs1[g] = static_cast<uint32_t>(static_cast<int32_t>(least(p.inc1 * f, p.maxInc)));
			incs2[g] = static_cast<uint32_t>(static_cast<int32_t>(least(p.inc2 * f, p.maxInc)));
		}
		s.pitchFast = fast;
	}
	// The heads, one over the other
	waveRun<false, false>(s.phase[0], incs1.data(), sweeping, n, p.wave, 1.f, &s.env[0], p.c1, out);
	if (upper) {
		waveRun<false, true>(s.phase[1], incs2.data(), sweeping, n, p.wave, p.a2, &s.env[1], p.c2, out);
	}
	const float even = p.even;
	const uint32_t rngWas = s.rng;
	if (!noisy) {
		if (even != 0.f) {
			for (int32_t i = 0; i < n; i++) {
				const float body = out[i];
				out[i] = body + even * body * body;
			}
		}
	}
	else {
		// The snappy at half the rate, high passed and then low passed by two poles (both machines fall away above
		// 8 kHz). The stick draws from the same noise, four samples of it after each two of the snappy's.
		std::array<float, kChunk / 2> half;
		float shut;
		float level;
		{
			ScaledSvf f(s.svf[0], p.noiseHp, p.resBp);
			const float in = f.in * kNoiseScale;
			const float noiseLp = p.noiseLp;
			uint32_t rng = s.rng;
			float lp1 = s.lp[0] * f.in;
			float lp2 = s.lp[2] * f.in;
			float* to = half.data();
			for (int32_t left = n >> 2; left > 0; left--) {
				const auto one = [&]() __attribute__((always_inline)) {
					lp1 += noiseLp * (f.high(rawNoise(rng) * in) - lp1);
					lp2 += noiseLp * (lp1 - lp2);
					*to++ = lp2;
				};
				one();
				one();
				if (clicking) {
					rng = rng * 158984081u + 2868466484u; // past the stick's four
				}
			}
			s.rng = rng;
			s.lp[0] = lp1 * f.back;
			s.lp[2] = lp2 * f.back;
			f.keep(s.svf[0]);
			// Its envelope: held (the 909's), then falling, through the VCA's turn-on
			level = something(1.4f * p.noise * p.gateNorm * f.back);
			shut = p.gate * level;
			Snappy snappy{out, half.data(), even, s.lp[1] * f.in};
			float env = s.env[2] * level;
			int32_t left = n;
			if (s.toBurst > 0) {
				// It waits, not through the gate, then falls: first in pairs, then an odd one by its two levels
				const float held = env / p.gateNorm;
				const int32_t waits = std::min(s.toBurst, n);
				s.toBurst -= waits;
				snappy.over(waits & ~1, held, 1.f, 0.f);
				left -= waits & ~1;
				if ((waits & 1) != 0) {
					env *= p.noiseCoef;
					const float fall = most(env - shut, held * 1e-9f) / held;
					snappy.over(2, held / fall, fall, 0.f);
					left -= 2;
				}
			}
			s.env[2] = snappy.over(left, env, p.noiseCoef, shut) / level;
			s.lp[1] = snappy.last * f.back;
		}
	}
	if (clicking) {
		// The stick
		uint32_t rng = rngWas;
		const float pulse = something(p.pulse);
		float click = s.click * pulse;
		const float coef = p.pulseCoef;
		for (int32_t i = 0; i < n; i++) {
			if (noisy && (i & 3) == 0) {
				rng = rng * 1664525u + 1013904223u; // past the snappy's two
				rng = rng * 1664525u + 1013904223u;
			}
			out[i] += click * (0.6f + (0.4f * kNoiseScale) * rawNoise(rng));
			click *= coef;
		}
		s.click = click / pulse;
		if (!noisy) {
			s.rng = rng;
		}
	}
	return most(most(most(s.env[0], s.env[1] * p.a2), s.env[2] * p.noise), s.click * p.pulse);
}

/// A band of the clap: noise at half the rate through a band pass, the samples between filled in along the line, under
/// a falling level. Every band of a clap hears the same noise.
template <bool kAdd>
[[gnu::noinline]] uint32_t clapBand(Voice::Svf& s, const SvfCoefs& k, uint32_t rng, float level, float coef,
                                    float& lastNow, float* __restrict out, int32_t n) {
	ScaledSvf f(s, k);
	const float in = f.in * kNoiseScale;
	float last = lastNow * 2.f;
	level *= 0.5f; // step() gives twice the band pass
	for (int32_t left = n >> 1; left > 0; left--) {
		const float here = f.step(rawNoise(rng) * in);
		level *= coef;
		const float a = level * (last + here) * 0.5f;
		out[0] = kAdd ? out[0] + a : a;
		level *= coef;
		const float b = level * here;
		out[1] = kAdd ? out[1] + b : b;
		out += 2;
		last = here;
	}
	lastNow = last * 0.5f;
	f.keep(s);
	return rng;
}

float renderClap(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.clap;
	// env[0]: the burst, env[1]: the tail, env[2]: the whole clap. The noise's band passes run at half the rate (its
	// band sits far under that Nyquist), every other sample filled in along the line; the envelopes run at full rate.
	// Rendered in stretches, each up to where the next burst starts or this one has gone.
	for (int32_t at = 0; at < n;) {
		int32_t end = n;
		if (s.burst < p.bursts) {
			s.toBurst -= 4;
			if (s.toBurst <= 0) {
				s.env[0] = 1.f;
				s.burst++;
				s.toBurst = p.spacing;
				if (p.jitter > 0) {
					s.toBurst +=
					    static_cast<int32_t>((s.jitter = s.jitter * 1664525u + 1013904223u) >> 16) % (2 * p.jitter + 1)
					    - p.jitter;
					s.toBurst = std::max<int32_t>(s.toBurst, 8);
				}
				if (s.burst == p.bursts) {
					s.env[1] = 1.f;
				}
			}
			if (s.burst < p.bursts) {
				// The groups of four before the one that starts the next
				const int32_t clear = (s.toBurst + 3) >> 2; // that many counts down to it
				end = std::min(n, at + 4 * clear);
				s.toBurst -= end - at - 4;
			}
		}
		const bool bursting = s.env[0] > 1e-4f; // under the tail by then
		const bool tailing = s.env[1] > kGone;
		// All three fall together, and the burst may go under on the way
		const float e2 = s.env[2] * p.level;
		const float e0 = s.env[0] * p.burstLevel * e2;
		const float e1 = s.env[1] * p.tail * e2;
		int32_t burstEnd = end;
		{
			float a = s.env[0];
			float b = s.env[1];
			float c = s.env[2];
			const float af = p.burstx4[3];
			const float bf = p.tailx4[3];
			const float cf = p.ampx4[3];
			for (int32_t g = at; g < end; g += 4) {
				if (bursting && a <= 1e-4f && burstEnd == end) {
					burstEnd = g;
				}
				a *= af;
				b *= bf;
				c *= cf;
			}
			s.env[0] = a;
			s.env[1] = b;
			s.env[2] = c;
		}
		uint32_t rng = s.rng;
		if (tailing) {
			rng = clapBand<false>(s.svf[1], p.tailBp, s.rng, e1, p.tailCoef * p.ampCoef, s.lp[1], out + at, end - at);
		}
		else {
			std::fill(out + at, out + end, 0.f);
			for (int32_t i = at; i < end; i += 2) {
				rawNoise(rng);
			}
			s.lp[1] = 0.f;
		}
		if (bursting) {
			clapBand<true>(s.svf[0], p.bp, s.rng, e0, p.burstCoef * p.ampCoef, s.lp[0], out + at, burstEnd - at);
		}
		if (!bursting || burstEnd < end) {
			s.lp[0] = 0.f;
		}
		s.rng = rng;
		at = end;
	}
	const bool more = s.burst < p.bursts;
	return more ? s.env[2] : s.env[2] * std::max(s.env[0] * p.burstLevel, s.env[1] * p.tail);
}

/// A sine on a moving pitch, under its envelope: base + over (falling by pc a sample) is its phase step. kShape: towards
/// a triangle by `shape`. kAdd: on top of out[]. Returns `over` as it left it.
constexpr float kFromQ31 = 1.f / 2147483648.f;
template <bool kShape, bool kAdd>
[[gnu::noinline]] float tone(uint32_t& phaseNow, float base, float over, float pc, float shape, float level,
                             float& envNow, float coef, float* __restrict out, int32_t n) {
	uint32_t phase = phaseNow;
	level = something(level) * kFromQ31;
	float env = envNow * level;
	inPairs(n, [&]() __attribute__((always_inline)) {
		phase += static_cast<uint32_t>(static_cast<int32_t>(base + over));
		over *= pc;
		float x = static_cast<float>(sine_q31::sine(phase));
		if (kShape) {
			x += shape * (static_cast<float>(folded(phase + 0x40000000u)) * 2.f - x);
		}
		x *= env;
		env *= coef;
		*out = kAdd ? *out + x : x;
		out++;
	});
	phaseNow = phase;
	envNow = env / level;
	return over;
}
/// The same on top of out[], its step also times a line, bend + bendStep a sample, and no higher than `highest`
TRIBE_RARE float toneBent(uint32_t& phaseNow, float base, float over, float pc, float highest, float shape, float bend,
                          float bendStep, float level, float& envNow, float coef, float* __restrict out, int32_t n) {
	uint32_t phase = phaseNow;
	float env = envNow;
	level *= kFromQ31;
	for (int32_t i = 0; i < n; i++) {
		phase += static_cast<uint32_t>(static_cast<int32_t>(least((base + over) * bend, highest)));
		over *= pc;
		bend += bendStep;
		float x = static_cast<float>(sine_q31::sine(phase));
		x += shape * (static_cast<float>(folded(phase + 0x40000000u)) * 2.f - x);
		out[i] += level * env * x;
		env *= coef;
	}
	phaseNow = phase;
	envNow = env;
	return over;
}

float renderTom(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.tom;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[1] * p.noise < kGone) {
			s.env[1] = 0.f;
		}
		if (s.env[2] * p.overtone < kGone) {
			s.env[2] = 0.f;
		}
		if (p.bendSemis == 0.f) {
			s.bend = std::min(1.f, s.bend + p.bendPerChunk);
			s.bendMul = 1.f;
			s.bendStep = 0.f;
		}
		else {
			// The bend eases along a quarter sine over its time, stepped in line across each whole chunk
			const float from = s.bend;
			const float to = std::min(1.f, from + p.bendPerChunk);
			s.bend = to;
			s.bendMul = fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * from));
			s.bendStep = (fastExp2(p.bendSemis / 12.f * fastSin(1.5707963f * to)) - s.bendMul) * (1.f / kChunk);
		}
	}
	const bool sweeping = s.pitchFast != 0.f || p.bendSemis != 0.f;
	const float bend = sweeping ? s.bendMul : 1.f;
	const float bendStep = sweeping ? s.bendStep : 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[1] != 0.f;
	const bool overtone = s.env[2] != 0.f;
	const float top = p.maxInc;
	float base = p.baseInc;
	float over = p.baseInc * p.d * s.pitchFast;
	float ratio = p.overtoneRatio;
	const float shape = p.shape;
	const float pc = p.pc;
	float after;
	const float start = something(over);
	if (bendStep != 0.f || (base + over) * bend > top || (overtone && (base + over) * bend * ratio > top)) {
		// A bend on its way, or a pitch up against the top, takes the longer way
		std::fill(out, out + n, 0.f);
		after = toneBent(s.phase[0], base, over, pc, top, shape, bend, bendStep, 1.f, s.env[0], p.ampCoef, out, n);
		if (overtone) {
			toneBent(s.phase[1], base, over, pc, top, 0.f, bend * ratio, bendStep * ratio, p.overtone, s.env[2],
			         p.overtoneCoef, out, n);
		}
	}
	else {
		base *= bend;
		over *= bend;
		after = (shape != 0.f ? tone<true, false> : tone<false, false>)(s.phase[0], base, over, pc, shape, 1.f,
		                                                                s.env[0], p.ampCoef, out, n)
		        / bend;
		if (overtone) {
			tone<false, true>(s.phase[1], base * ratio, over * ratio, pc, 0.f, p.overtone, s.env[2], p.overtoneCoef,
			                  out, n);
		}
	}
	s.pitchFast *= after / start;
	if (noisy || clicking) {
		uint32_t rng = s.rng;
		if (clicking) {
			// The stick, on the same noise
			uint32_t own = rng;
			float lp = s.lp[1];
			const float pulse = something(p.pulse);
			float click = s.click * pulse;
			const float coef = p.pulseCoef;
			for (int32_t i = 0; i < n; i++) {
				lp += 0.5f * (rawNoise(own) * kNoiseScale - lp);
				out[i] += click * (0.5f + 0.5f * lp);
				click *= coef;
			}
			s.lp[1] = lp;
			s.click = click / pulse;
			if (!noisy) {
				rng = own;
			}
		}
		if (noisy) {
			const float level = something(1.5f * p.noise);
			const float in = p.noiseLp * kNoiseScale;
			const float keep = 1.f - p.noiseLp;
			const float coef = p.noiseCoef;
			float env = s.env[1] * level;
			float lp = s.lp[0];
			float* o = out;
			inPairs(n, [&]() __attribute__((always_inline)) {
				lp = lp * keep + rawNoise(rng) * in;
				*o++ += env * lp;
				env *= coef;
			});
			s.lp[0] = lp;
			s.env[1] = env / level;
		}
		s.rng = rng;
	}
	s.bendMul += static_cast<float>(n) * bendStep;
	return most(most(most(s.env[0], s.env[1] * p.noise), s.env[2] * p.overtone), s.click * p.pulse);
}

float renderRim(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.rim;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		for (int32_t j = 0; j < 3; j++) {
			if (s.env[j] * p.amp[j] < kGone) {
				s.env[j] = 0.f;
			}
		}
		if (s.env[3] * p.noise < kGone) {
			s.env[3] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool noisy = s.env[3] != 0.f;
	const float clipGain = p.clipGain; // (into the clipper: goes in with each layer's level)
	static constexpr Voice::Wave kSine{1.f, kSin1, kSin3, kSin5};
	std::array<float, kChunk / 4> bends;
	std::array<uint32_t, kChunk / 4> incs;
	if (sweeping) {
		float fast = s.pitchFast;
		for (int32_t g = 0; g < n >> 2; g++) {
			bends[g] = 1.f + p.d * fast;
			fast *= p.pc;
		}
		s.pitchFast = fast;
	}
	for (int32_t j = 0; j < 3; j++) {
		if (j != 0 && s.env[j] == 0.f) {
			continue;
		}
		const uint32_t* step = &p.inc[j];
		if (sweeping) {
			const float inc = static_cast<float>(p.inc[j]);
			for (int32_t g = 0; g < n >> 2; g++) {
				incs[g] = static_cast<uint32_t>(inc * bends[g]);
			}
			step = incs.data();
		}
		(j == 0 ? waveLoop<false, false, false> : waveLoop<false, false, true>)(
		    s.phase[j], step, sweeping, n, kSine, p.amp[j] * clipGain, &s.env[j], p.coef[j], out);
	}
	if (noisy) {
		ScaledSvf f(s.svf[0], p.noiseHp);
		const float in = f.in * kNoiseScale;
		const float gain = something(p.noise * clipGain * f.back);
		uint32_t rng = s.rng;
		float env = s.env[3] * gain;
		const float coef4 = p.noiseCoef4;
		float now = 0.f;
		float* o = out;
		for (int32_t left = n >> 2; left > 0; left--) {
			const auto two = [&]() __attribute__((always_inline)) {
				f.step(rawNoise(rng) * in);
				now = f.high(rawNoise(rng) * in);
				const float x = env * now;
				o[0] += x;
				o[1] += x;
				o += 2;
			};
			two();
			two();
			env *= coef4;
		}
		s.env[3] = env / gain;
		s.lp[1] = now * f.back;
		f.keep(s.svf[0]);
		s.rng = rng;
	}
	// The 808's swing VCA clips the rim hard, then a high pass takes the thump out
	const float hp = p.hp;
	const float level = p.level;
	float lp = s.lp[0];
	float* o = out;
	inPairs(n, [&]() __attribute__((always_inline)) {
		const float x = softClip(*o);
		lp += hp * (x - lp);
		*o++ = (x - lp) * level;
	});
	s.lp[0] = lp;
	return most(most(most(s.env[0] * p.amp[0], s.env[1] * p.amp[1]), s.env[2] * p.amp[2]), s.env[3] * p.noise);
}

/// The six squares, summed (ring 0) or ring modulated in pairs (ring 1), -1 to 1. A bit of `low` per oscillator, set in
/// the low half of its cycle.
struct MetalSum {
	int8_t sum;   ///< Of the six, -6 to 6
	int8_t rings; ///< Of the three pairs, each multiplied, -3 to 3
};
constexpr std::array<MetalSum, 64> makeMetalSums() {
	std::array<MetalSum, 64> t{};
	for (int32_t i = 0; i < 64; i++) {
		int32_t sum = 6;
		int32_t rings = -3;
		for (int32_t j = 0; j < 6; j++) {
			sum -= 2 * ((i >> j) & 1);
		}
		for (int32_t j = 0; j < 6; j += 2) {
			rings += 2 * (1 - (((i >> j) ^ (i >> (j + 1))) & 1));
		}
		t[i].sum = static_cast<int8_t>(sum);
		t[i].rings = static_cast<int8_t>(rings);
	}
	return t;
}
constexpr std::array<MetalSum, 64> kMetalSums = makeMetalSums();
[[gnu::always_inline]] inline float metalOf(uint32_t low, float ring) {
	const MetalSum m = kMetalSums[low];
	return static_cast<float>(m.sum) * (1.f / 6.f) * (1.f - ring) + static_cast<float>(m.rings) * (1.f / 3.f) * ring;
}

/// The bank, sample by sample: as its pitch moves, or where the squares turn over too often to be worth finding
TRIBE_RARE void metalBank(Voice::State& s, const Voice::MetalP& p, float* __restrict out, int32_t n, bool sweeping) {
	for (int32_t i = 0; i < n; i++) {
		float f = 1.f;
		if (sweeping) {
			f = 1.f + p.d * s.pitchFast;
			s.pitchFast *= p.pc;
		}
		uint32_t low = 0;
		for (int32_t j = 5; j >= 0; j--) {
			s.phase[j] += sweeping ? static_cast<uint32_t>(static_cast<float>(p.inc[j]) * f) : p.inc[j];
			low = low + low + (s.phase[j] >> 31);
		}
		out[i] = metalOf(low, p.ring);
	}
}

/// The bank at a steady pitch: each square turns over once in tens of samples, so find where they do (a divide each)
/// and hold the sum between, four samples at a time where none does. The same samples as metalBank(). (The FM-1 divides
/// in hardware, the Deluge doesn't.)
void metalBankSteady(Voice::State& s, const Voice::MetalP& p, float* __restrict out, int32_t n) {
	uint32_t fours[kChunk / 4]{}; // a byte a sample: which squares turn over there
	auto* const turns = reinterpret_cast<uint8_t*>(fours);
	uint32_t low = 0;
	for (int32_t j = 0; j < 6; j++) {
		const uint32_t inc = p.inc[j];
		const uint32_t bit = 1u << j;
		uint32_t left = ~s.phase[j] & 0x7FFFFFFFu; // the way to go before it turns over
		low |= (s.phase[j] >> 31) << j;
		uint32_t steps = left / inc;
		for (uint32_t at = steps; at < static_cast<uint32_t>(n);) {
			turns[at] ^= bit;
			left = left - steps * inc + (0x80000000u - inc);
			steps = left / inc;
			at += steps + 1;
		}
		s.phase[j] += static_cast<uint32_t>(n) * inc;
	}
	const float ring = p.ring;
	float metal = metalOf(low, ring);
	const uint32_t* at = fours;
	for (int32_t left = n >> 2; left > 0; left--) {
		uint32_t four = *at++;
		if (four == 0) {
			*out++ = metal;
			*out++ = metal;
			*out++ = metal;
			*out++ = metal;
			continue;
		}
		TRIBE_ROLLED
		for (int32_t i = 0; i < 4; i++) {
			const uint32_t turned = four & 0xFFu;
			four >>= 8;
			if (turned != 0) {
				low ^= turned;
				metal = metalOf(low, ring);
			}
			*out++ = metal;
		}
	}
}

/// The hats and the cymbal, a layer at a time over the whole chunk, so each loop's numbers stay in registers. out[] is
/// still to be multiplied by `scale`.
float renderMetal(Voice& v, float* __restrict out, int32_t n, bool chunkStart, bool cymbal, float& scale) {
	auto& s = v.s_;
	const auto& p = v.p_.v.metal;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
		if (s.env[1] * p.noise < kGone) {
			s.env[1] = 0.f;
		}
		if (s.env[2] * p.low < kGone) {
			s.env[2] = 0.f;
		}
	}
	const bool sweeping = s.pitchFast != 0.f;
	const bool clicking = s.click != 0.f;
	const bool noisy = s.env[1] != 0.f;
	const bool low = s.env[2] != 0.f;

	// The six squares
	bool steady = !sweeping && n >= 16;
	for (int32_t j = 0; j < 6; j++) {
		steady = steady && p.inc[j] - 1u < 0x10000000u; // at least eight samples between turns (and never none)
	}
	if (steady) {
		metalBankSteady(s, p, out, n);
	}
	else {
		metalBank(s, p, out, n, sweeping);
	}
	if (p.grit != 0.f) {
		// The 909's samples: 6 bits, held at 32 kHz
		const float grit = p.grit;
		const float dry = 1.f - grit;
		const uint32_t inc = p.gritInc;
		uint32_t phase = s.jitter;
		float held = s.lp[2] * grit;
		float was = 2.f; // (the metal never is)
		float rounded = 0.f;
		float* o = out;
		inPairs(n, [&]() __attribute__((always_inline)) {
			const float metal = *o;
			const uint32_t before = phase;
			phase += inc;
			if (phase < before) {
				if (metal != was) {
					was = metal;
					rounded = roundFast(metal * 31.f) * (1.f / 31.f) * grit;
				}
				held = rounded;
			}
			*o++ = metal * dry + held;
		});
		s.jitter = phase;
		s.lp[2] = held / grit;
	}

	// The strike and the noise. The hat's go through its VCA with the metal, the cymbal's ahead of its filters.
	const uint32_t rngWas = s.rng;
	if (clicking) {
		uint32_t rng = rngWas;
		const float pulse = something(p.pulse * 4.f * kNoiseScale);
		float click = s.click * pulse;
		const float coef = p.pulseCoef;
		for (int32_t i = 0; i < n; i++) {
			out[i] += click * rawNoise(rng);
			click *= coef;
		}
		s.click = click / pulse;
	}
	const float swing = p.swingPos - p.swingNeg;
	const float ampCoef = p.ampCoef;
	if (!cymbal) {
		// Into the band pass
		ScaledSvf band(s.svf[0], p.bp);
		{
			// The VCA: past its turn-on the level falls away to nothing
			const float level = p.gateNorm * band.in;
			const float shut = p.gate * level;
			float env = s.env[0] * level;
			float* o = out;
			if (noisy || clicking) {
				uint32_t rng = rngWas;
				float lp = s.lp[0];
				// (the low pass runs on the noise unscaled; its level goes in with the envelope)
				const float in = p.noiseLp * kNoiseScale;
				lp /= in;
				const float keep = 1.f - p.noiseLp;
				const float noiseLevel = something(2.f * p.noise * band.in * in);
				float noiseEnv = s.env[1] * noiseLevel;
				const float noiseCoef = p.noiseCoef;
				inPairs(n, [&]() __attribute__((always_inline)) {
					lp = lp * keep + rawNoise(rng);
					*o = *o * most(0.f, env - shut) + noiseEnv * lp;
					o++;
					env *= ampCoef;
					noiseEnv *= noiseCoef;
				});
				s.rng = rng;
				s.lp[0] = lp * in;
				s.env[1] = noiseEnv / noiseLevel;
			}
			else {
				inFours(n, [&]() __attribute__((always_inline)) {
					*o++ *= most(0.f, env - shut);
					env *= ampCoef;
				});
			}
			s.env[0] = env / level;
		}
		// The band pass, the swing VCA's gain for each half of the wave (its middle, and half the way between them by the
		// size of the wave) and the high pass, its numbers `times` over so that what goes in needs no gain. The gain
		// comes at the end instead, in with the trim.
		ScaledSvf high(s.svf[1], p.hp);
		scale = 0.25f * (p.swingPos + p.swingNeg); // (half: step() gives twice the band pass)
		const float lean = 0.25f * swing / scale;
		const float times = high.back / scale;
		high.ic1 *= times;
		high.y *= times;
		float* o = out;
		inPairs(n, [&]() __attribute__((always_inline)) {
			const float b = band.step(*o);
			*o++ = high.high(b + __builtin_fabsf(b) * lean);
		});
		high.back /= times;
		high.ic1 /= times;
		band.keep(s.svf[0]);
		high.keep(s.svf[1]);
	}
	else {
		if (noisy || clicking) {
			uint32_t rng = rngWas;
			float lp = s.lp[0];
			const float in = p.noiseLp * kNoiseScale;
			const float keep = 1.f - p.noiseLp;
			const float noiseLevel = noisy ? 2.f * p.noise : 0.f;
			float noiseEnv = s.env[1];
			const float noiseCoef = p.noiseCoef;
			float* o = out;
			inPairs(n, [&]() __attribute__((always_inline)) {
				lp = lp * keep + rawNoise(rng) * in;
				*o++ += noiseLevel * lp;
				noiseEnv *= noiseCoef;
			});
			s.rng = rng;
			s.lp[0] = lp;
			s.env[1] = noiseEnv;
		}
		std::array<float, kChunk> lows;
		if (low) {
			// The low band, then its own high pass (one pole, in the third filter's state)
			ScaledSvf band(s.svf[0], p.bp);
			const float in = band.in;
			float hp = s.svf[2].ic1 * 2.f; // step() gives twice the band pass
			const float level = something(p.low * 0.5f);
			float env = s.env[2] * level;
			const float coef = p.lowHp;
			const float lowCoef = p.lowCoef;
			const float* from = out;
			float* to = lows.data();
			inPairs(n, [&]() __attribute__((always_inline)) {
				const float b = band.step(*from++ * in);
				hp += coef * (b - hp);
				*to++ = env * (b - hp);
				env *= lowCoef;
			});
			band.keep(s.svf[0]);
			s.svf[2].ic1 = hp * 0.5f;
			s.env[2] = env / level;
		}
		else {
			lows.fill(0.f);
		}
		ScaledSvf high(s.svf[1], p.hp);
		const float in = high.in;
		const float highLevel = most(p.high, 1e-6f); // (at no level its DC blocker still runs)
		const float level = p.gateNorm * high.back * highLevel;
		const float shut = p.gate * level;
		float env = s.env[0] * level;
		// The swing VCA (its middle, and half the way between its halves' gains by the size of the wave), then a DC blocker
		// for what its lopsided gain leaves behind; an even one leaves nothing
		const bool swinging = p.swingNeg != 1.f;
		const float middle = 0.5f * (p.swingPos + p.swingNeg);
		const float lean = 0.5f * swing;
		const float block = swinging ? 0.01f : 0.f;
		float dc = swinging ? s.lp[1] * highLevel : 0.f;
		const float* l = lows.data();
		for (int32_t i = 0; i < n; i++) {
			float hi = most(0.f, env - shut) * high.high(out[i] * in);
			env *= ampCoef;
			hi = hi * middle + __builtin_fabsf(hi) * lean;
			dc += block * (hi - dc);
			out[i] = hi - dc + *l++;
		}
		if (swinging) {
			s.lp[1] = dc / highLevel;
		}
		high.keep(s.svf[1]);
		s.env[0] = env / level;
	}
	// The high band (with the noise in it) at its level, the low band at its
	return most(most(most(s.env[0] * (cymbal ? p.high : 1.f), s.env[1] * p.noise), s.env[2] * p.low), s.click * p.pulse);
}

/// One of the cowbell's squares. Between its edges (which take a little smoothing) it stands still, so it goes four
/// samples at a time there.
[[gnu::noinline]] void bellSquare(uint32_t& phaseNow, uint32_t inc, float dt, float invDt, float shape,
                                  float* __restrict to, int32_t n) {
	uint32_t phase = phaseNow;
	// Further than a step (and the rounding to float) from either edge a square needs no smoothing
	const uint32_t near = std::max<uint32_t>(inc, 4296u) + 512u;
	const uint32_t three = 3u * inc;
	const uint32_t clear = three < 0x40000000u ? 0x80000000u - three : 0u;
	const float square = 1.f - shape;
	const float slope = shape * (2.f / 2147483648.f);
	for (int32_t left = n >> 2; left > 0; left--) {
		const uint32_t from = (phase + inc + near) & 0x7FFFFFFFu; // the first of the four, from near an edge on
		if (from >= 2u * near && from < clear) {
			float a = (static_cast<int32_t>(phase + inc) >= 0) ? square : -square;
			if (shape == 0.f) {
				phase += inc + three;
				*to++ = a;
				*to++ = a;
				*to++ = a;
				*to++ = a;
			}
			else {
				a -= shape;
				const auto one = [&]() __attribute__((always_inline)) {
					phase += inc;
					*to++ =
					    a + slope * __builtin_fabsf(static_cast<float>(static_cast<int32_t>(phase + 0x40000000u)));
				};
				one();
				one();
				one();
				one();
			}
			continue;
		}
		TRIBE_ROLLED
		for (int32_t i = 0; i < 4; i++) {
			phase += inc;
			float a = (phase < 0x80000000u) ? 1.f : -1.f;
			if (((phase + near) & 0x7FFFFFFFu) < 2u * near) {
				a = blepSquare(phase, dt, invDt);
			}
			*to++ = a + shape * (triangle(phase) - a);
		}
	}
	phaseNow = phase;
}

/// The same with its pitch falling, `over` its own above it
TRIBE_RARE void bellSquareFalling(uint32_t& phase, uint32_t inc, float dt, float invDt, float shape, float over,
                                  float pc, float* __restrict to, int32_t n) {
	const uint32_t near = std::max<uint32_t>(inc, 4296u) + 512u;
	for (int32_t i = 0; i < n; i++) {
		phase += static_cast<uint32_t>(static_cast<float>(inc) * (1.f + over));
		over *= pc;
		float a = (phase < 0x80000000u) ? 1.f : -1.f;
		if (((phase + near) & 0x7FFFFFFFu) < 2u * near) {
			a = blepSquare(phase, dt, invDt);
		}
		to[i] = a + shape * (triangle(phase) - a);
	}
}

float renderBell(Voice& v, float* __restrict out, int32_t n, bool chunkStart) {
	auto& s = v.s_;
	const auto& p = v.p_.v.bell;
	if (chunkStart) {
		if (s.pitchFast * p.d < kSweepOver) {
			s.pitchFast = 0.f;
		}
		if (s.click * p.pulse < kGone) {
			s.click = 0.f;
		}
	}
	std::array<float, kChunk> other;
	const float over = p.d * s.pitchFast;
	for (int32_t j = 0; j < 2; j++) {
		float* const to = (j == 0) ? out : other.data();
		if (over == 0.f) {
			bellSquare(s.phase[j], p.inc[j], p.blep[j], p.invInc[j], p.shape, to, n);
		}
		else {
			bellSquareFalling(s.phase[j], p.inc[j], p.blep[j], p.invInc[j], p.shape, over, p.pc, to, n);
		}
	}
	if (s.pitchFast != 0.f) {
		TRIBE_ROLLED
		for (int32_t i = 0; i < n; i++) {
			s.pitchFast *= p.pc;
		}
	}
	const bool mixed = s.click != 0.f;
	if (mixed) {
		// The strike, onto both squares alike (before their mix halves the pair)
		uint32_t rng = s.rng;
		const float pulse = something(p.pulse * 3.f * kNoiseScale);
		float click = s.click * pulse;
		for (int32_t i = 0; i < n; i++) {
			const float a = out[i];
			const float b = other[i];
			const float x = 0.5f * (a + b);
			// (what the mix below makes of these two is x with the strike on it)
			out[i] = x + p.ring * (a * b - x) + click * rawNoise(rng);
			click *= p.pulseCoef;
		}
		s.click = click / pulse;
		s.rng = rng;
		other.fill(0.f);
	}
	{
		// The mix (ring modulated by `ring`), the band pass and the two-stage decay
		ScaledSvf band(s.svf[0], p.bp);
		const float half = mixed ? band.in : 0.5f * (1.f - p.ring) * band.in;
		const float ring = mixed ? 0.f : p.ring * band.in;
		const float fastLevel = something(p.fast * 0.5f); // step() gives twice the band pass
		const float slowLevel = something((1.f - p.fast) * 0.5f);
		const float slowCoef = p.slowCoef;
		const float fastCoef = p.fastCoef;
		float slowEnv = s.env[0] * slowLevel;
		float fastEnv = s.env[1] * fastLevel;
		float* o = out;
		const float* b = other.data();
		if (ring == 0.f) {
			inPairs(n, [&]() __attribute__((always_inline)) {
				*o = (fastEnv + slowEnv) * band.step((*o + *b++) * half);
				o++;
				slowEnv *= slowCoef;
				fastEnv *= fastCoef;
			});
		}
		else {
			inPairs(n, [&]() __attribute__((always_inline)) {
				const float x = *o;
				const float y = *b++;
				*o++ = (fastEnv + slowEnv) * band.step((x + y) * half + x * y * ring);
				slowEnv *= slowCoef;
				fastEnv *= fastCoef;
			});
		}
		band.keep(s.svf[0]);
		s.env[0] = slowEnv / slowLevel;
		s.env[1] = fastEnv / fastLevel;
	}
	return std::max(p.fast * s.env[1] + (1.f - p.fast) * s.env[0], s.click * p.pulse);
}

/// What the output stage does to a chunk: the level trim, Punch (a soft clipper driven up to three times over at the
/// start, easing back to clean, made up so a full scale peak stays full scale), then the drive. Punch moves in steps of
/// four samples, which its slow ease can't hear, so it costs one divide per four.
struct OutStage {
	float trim;
	float gain;
	bool driven;
	bool punching;
	float punchEnv;   ///< Running: the punch envelope
	float punchCoef4; ///< Its fall over four samples
};

/// Level trim, then drive after the envelopes, so the tail cleans up as it dies away, then the crush
void output(const float* __restrict in, int32_t* __restrict out, int32_t n, OutStage& o) {
	constexpr float kTop = kFullScale;
	if (!o.punching && !o.driven) {
		const float level = o.trim * kFullScale;
		inFours(n, [&]() __attribute__((always_inline)) {
			*out++ = static_cast<int32_t>(most(least(*in++ * level, kTop), -kTop));
		});
		return;
	}
	const float trim = o.trim;
	const float gain = o.gain;
	float drive = trim;
	float whole = 1.f;
	for (int32_t left = n >> 2; left > 0; left--) {
		if (o.punching) {
			drive = 1.f + 2.f * o.punchEnv;
			whole = 1.f / softClip(drive);
			drive *= trim;
			o.punchEnv *= o.punchCoef4;
		}
		TRIBE_ROLLED
		for (int32_t i = 0; i < 4; i++) {
			float x = *in++ * drive;
			if (o.punching) {
				x = softClip(x) * whole;
			}
			if (o.driven) {
				x = softClip(x * gain);
			}
			*out++ = static_cast<int32_t>(most(least(x, 1.f), -1.f) * kFullScale);
		}
	}
}

} // namespace

#ifdef TRIBE_TUNE
/// Offline tuning: the ends as float arrays by name, for the fitting tools
float* tuneTable(const char* name, int* count) {
	struct Entry {
		const char* name;
		float* p;
		int n;
	};
	static const Entry kEntries[] = {
	    {"kTrim", reinterpret_cast<float*>(&kTrim), static_cast<int>(sizeof(kTrim) / sizeof(float))},
	    {"kKick808", reinterpret_cast<float*>(&kKick808), static_cast<int>(sizeof(kKick808) / sizeof(float))},
	    {"kKick909", reinterpret_cast<float*>(&kKick909), static_cast<int>(sizeof(kKick909) / sizeof(float))},
	    {"kSnare808", reinterpret_cast<float*>(&kSnare808), static_cast<int>(sizeof(kSnare808) / sizeof(float))},
	    {"kSnare909", reinterpret_cast<float*>(&kSnare909), static_cast<int>(sizeof(kSnare909) / sizeof(float))},
	    {"kClap808", reinterpret_cast<float*>(&kClap808), static_cast<int>(sizeof(kClap808) / sizeof(float))},
	    {"kClap909", reinterpret_cast<float*>(&kClap909), static_cast<int>(sizeof(kClap909) / sizeof(float))},
	    {"kTom808", reinterpret_cast<float*>(&kTom808), static_cast<int>(sizeof(kTom808) / sizeof(float))},
	    {"kTom909", reinterpret_cast<float*>(&kTom909), static_cast<int>(sizeof(kTom909) / sizeof(float))},
	    {"kRim808", reinterpret_cast<float*>(&kRim808), static_cast<int>(sizeof(kRim808) / sizeof(float))},
	    {"kRim909", reinterpret_cast<float*>(&kRim909), static_cast<int>(sizeof(kRim909) / sizeof(float))},
	    {"kClave", reinterpret_cast<float*>(&kClave), static_cast<int>(sizeof(kClave) / sizeof(float))},
	    {"kMetal808", reinterpret_cast<float*>(&kMetal808), static_cast<int>(sizeof(kMetal808) / sizeof(float))},
	    {"kMetal909", reinterpret_cast<float*>(&kMetal909), static_cast<int>(sizeof(kMetal909) / sizeof(float))},
	    {"kHat808", reinterpret_cast<float*>(&kHat808), static_cast<int>(sizeof(kHat808) / sizeof(float))},
	    {"kHat909", reinterpret_cast<float*>(&kHat909), static_cast<int>(sizeof(kHat909) / sizeof(float))},
	    {"kCym808", reinterpret_cast<float*>(&kCym808), static_cast<int>(sizeof(kCym808) / sizeof(float))},
	    {"kCym909", reinterpret_cast<float*>(&kCym909), static_cast<int>(sizeof(kCym909) / sizeof(float))},
	    {"kBell808", reinterpret_cast<float*>(&kBell808), static_cast<int>(sizeof(kBell808) / sizeof(float))},
	    {"kBell909", reinterpret_cast<float*>(&kBell909), static_cast<int>(sizeof(kBell909) / sizeof(float))},
	};
	for (const auto& e : kEntries) {
		if (std::strcmp(e.name, name) == 0) {
			*count = e.n;
			return e.p;
		}
	}
	return nullptr;
}
#endif

TRIBE_RARE float decaySeconds(Kind kind, const Settings& settings) {
	const auto& k = settings.knob;
	const float m = k[MORPH];
	if (k[DECAY] >= kHoldKnob) {
		return 1000.f;
	}
	const float d = around(k[DECAY], 6.f);
	switch (kind) {
	case Kind::KICK:
		return geo(kKick808.t60, kKick909.t60, m) * d + geo(kKick808.hold, kKick909.hold, m);
	case Kind::SNARE:
		return std::max(geo(kSnare808.t1, kSnare909.t1, m) * d,
		                geo(kSnare808.noiseT60, kSnare909.noiseT60, m) * around(k[NOISE_DECAY], 4.f));
	case Kind::CLAP:
		return std::min(geo(kClap808.t60, kClap909.t60, m) * d,
		                0.05f + geo(kClap808.tailT60, kClap909.tailT60, m) * around(k[NOISE_DECAY], 4.f));
	case Kind::TOM:
		return geo(kTom808.t60, kTom909.t60, m) * d;
	case Kind::RIM:
		return 0.08f * around(k[DECAY], 4.f);
	case Kind::HAT:
		return geo(kHat808.t60, kHat909.t60, m) * around(k[DECAY], kHatRange);
	case Kind::CYMBAL:
		return geo(kCym808.t60, kCym909.t60, m) * d;
	case Kind::COWBELL:
		return geo(kBell808.t60, kBell909.t60, m) * d;
	default:
		return 1.f;
	}
}

void Voice::reset() {
	*this = Voice{};
	kind_ = Kind::NUM_KINDS;
	pendingTrigger_ = false;
	finished_ = true;
	prepared_ = false;
	level_ = 0.f;
}

#ifdef TRIBE_PROF
} // namespace deluge::dsp::drum_synth::tribe
extern "C" uint32_t bribe_ticks(void);
extern "C" uint32_t tribe_prof_prepare[2]; ///< (FM-1 speed work) ticks in prepare, and how many
uint32_t tribe_prof_prepare[2];
namespace deluge::dsp::drum_synth::tribe {
struct PrepareTimer {
	uint32_t at = bribe_ticks();
	~PrepareTimer() { tribe_prof_prepare[0] += bribe_ticks() - at, tribe_prof_prepare[1]++; }
};
#endif
void Voice::prepare(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
#ifdef TRIBE_PROF
	const PrepareTimer timer;
#endif
	p_.settings = settings;
	p_.phaseIncrement = phaseIncrement;
	p_.sampleRate = sampleRate;
	p_.kind = kind;
	prepared_ = true;
	p_.hz = static_cast<float>(phaseIncrement) * (1.f / 4294967296.f) * sampleRate;
	p_.driveGain = fastPow(10.f, 0.75f * settings.knob[DRIVE] * settings.knob[DRIVE]);
	p_.trim = trimFor(kind, settings.knob[MORPH]);
	p_.punchCoef4 = decayFor(0.18f, sampleRate * 0.25f);
	p_.crushing = settings.crush > 0.f;
	if (p_.crushing) {
		// Down to a sixth of the rate and 5 bits at the top, the 909's cymbal ROMs and worse
		const float c = settings.crush;
		const float every = 1.f + 5.f * c * c; // samples per held value
		// At the full rate the phase steps a whole turn less one, so it wraps on every sample
		p_.crushInc = (every < 1.001f) ? 0xFFFFFFFFu : static_cast<uint32_t>(4294967296.f / every);
		p_.crushStep = fastExp2(-(15.f - 10.f * c));
		p_.crushInvStep = 1.f / p_.crushStep;
	}
	const float m = settings.knob[MORPH];
	switch (kind) {
	case Kind::KICK:
		prepareKick(*this, m, sampleRate);
		break;
	case Kind::SNARE:
		prepareSnare(*this, m, sampleRate);
		break;
	case Kind::CLAP:
		prepareClap(*this, m, sampleRate);
		break;
	case Kind::TOM:
		prepareTom(*this, m, sampleRate);
		break;
	case Kind::RIM:
		prepareRim(*this, m, sampleRate);
		break;
	case Kind::HAT:
		prepareMetal(*this, m, sampleRate, false);
		break;
	case Kind::CYMBAL:
		prepareMetal(*this, m, sampleRate, true);
		break;
	case Kind::COWBELL:
		prepareBell(*this, m, sampleRate);
		break;
	case Kind::NUM_KINDS:
		break;
	}
}

void Voice::start(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate) {
	kind_ = kind;
	const uint32_t seed = s_.rng;
	s_ = State{};
	s_.rng = (seed != 0) ? seed : 0x2545F491u;
	s_.jitter = 0x9E3779B9u;
	s_.pitchFast = s_.pitchSlow = 1.f;
	s_.env[0] = s_.env[1] = s_.env[2] = s_.env[3] = 1.f;
	s_.click = 1.f;
	s_.punchEnv = 1.f;
	s_.crushPhase = 0xFFFFFFFFu; // so the crush takes its first sample at once
	s_.toBurst = 1;
	if (kind == Kind::CLAP) {
		s_.env[0] = s_.env[1] = 0.f; // The bursts and tail start when they're struck
	}
	if (!prepared_ || p_.kind != kind || !(p_.settings == settings) || p_.phaseIncrement != phaseIncrement
	    || p_.sampleRate != sampleRate) {
		prepare(kind, settings, phaseIncrement, sampleRate);
	}
	if (kind == Kind::KICK) {
		s_.hold = p_.v.kick.holdSamples;
		s_.toBurst = p_.v.kick.stepHold;
	}
	else if (kind == Kind::SNARE) {
		s_.toBurst = p_.v.snare.noiseHold;
	}
	pos_ = 0;
	level_ = 1.f;
	ending_ = false;
	finished_ = false;
}

void Voice::render(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                   int32_t numSamples) {
	if (pendingTrigger_ || kind != kind_) {
		const bool trigger = pendingTrigger_;
		pendingTrigger_ = false;
		carried_ = 0; // what's left of the last note's group goes
		if (!trigger && kind_ == Kind::NUM_KINDS) {
			std::fill(out, out + numSamples, 0);
			return;
		}
		start(kind, settings, phaseIncrement, sampleRate);
	}
	// The voice runs in groups of four samples counted from the note's start, so its envelopes can step and its
	// oscillators run four at a time, and sound the same at any host block size: a group split by the host's blocks is
	// rendered whole and the rest carried to the next call.
	if (carried_ > 0) {
		const int32_t take = std::min(numSamples, carried_);
		std::copy(carry_.begin() + (4 - carried_), carry_.begin() + (4 - carried_) + take, out);
		carried_ -= take;
		out += take;
		numSamples -= take;
	}
	const int32_t whole = numSamples & ~3;
	if (whole > 0) {
		renderGroups(kind, settings, phaseIncrement, sampleRate, out, whole);
	}
	const int32_t rest = numSamples - whole;
	if (rest > 0) {
		renderGroups(kind, settings, phaseIncrement, sampleRate, carry_.data(), 4);
		std::copy(carry_.begin(), carry_.begin() + rest, out + whole);
		carried_ = 4 - rest;
	}
}

void Voice::renderGroups(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,
                         int32_t numSamples) {
	if (finished_) {
		std::fill(out, out + numSamples, 0);
		return;
	}
	if (!(p_.settings == settings) || p_.phaseIncrement != phaseIncrement || p_.sampleRate != sampleRate) {
		prepare(kind, settings, phaseIncrement, sampleRate);
	}

	OutStage stage{p_.trim, p_.driveGain, settings.knob[DRIVE] > 0.f, false, 0.f, p_.punchCoef4};
	float buf[kChunk];
	while (numSamples > 0) {
		const int32_t offset = static_cast<int32_t>(pos_ % kChunk);
		const int32_t n = std::min(numSamples, kChunk - offset);
		const bool chunkStart = offset == 0;
		if (chunkStart && level_ < kEndLevel) {
			ending_ = true;
		}

		float level;
		float scale = 1.f; // what buf still needs
		switch (kind) {
		case Kind::KICK:
			level = renderKick(*this, buf, n, chunkStart);
			break;
		case Kind::SNARE:
			level = renderSnare(*this, buf, n, chunkStart);
			break;
		case Kind::CLAP:
			level = renderClap(*this, buf, n, chunkStart);
			break;
		case Kind::TOM:
			level = renderTom(*this, buf, n, chunkStart);
			break;
		case Kind::RIM:
			level = renderRim(*this, buf, n, chunkStart);
			break;
		case Kind::HAT:
			level = renderMetal(*this, buf, n, chunkStart, false, scale);
			break;
		case Kind::CYMBAL:
			level = renderMetal(*this, buf, n, chunkStart, true, scale);
			break;
		case Kind::COWBELL:
			level = renderBell(*this, buf, n, chunkStart);
			break;
		default:
			std::fill(buf, buf + n, 0.f);
			level = 0.f;
			break;
		}

		if (p_.crushing) {
			// Held for a number of samples, and its bits cut
			uint32_t phase = s_.crushPhase;
			float held = s_.crushHeld;
			const float crushIn = p_.crushInvStep * scale;
			scale = 1.f;
			for (int32_t i = 0; i < n; i++) {
				const uint32_t before = phase;
				phase += p_.crushInc;
				if (phase < before) {
					held = roundFast(buf[i] * crushIn) * p_.crushStep;
				}
				buf[i] = held;
			}
			s_.crushPhase = phase;
			s_.crushHeld = held;
		}
		if (ending_) {
			for (int32_t i = 0; i < n; i++) {
				buf[i] *= static_cast<float>(kChunk - offset - i) * (1.f / kChunk);
			}
		}
		// Punch eases off to nothing in about a fifth of a second, then costs nothing
		stage.punching = settings.punch && s_.punchEnv > 1e-3f;
		stage.punchEnv = s_.punchEnv;
		stage.trim = p_.trim * scale;
		output(buf, out, n, stage);
		s_.punchEnv = stage.punching ? stage.punchEnv : 0.f;
		pos_ += n;
		out += n;
		numSamples -= n;

		if (!ending_) {
			level_ = level;
		}
		else if (pos_ % kChunk != 0) {
			level_ = level * static_cast<float>(kChunk - offset - n) * (1.f / kChunk);
		}
		else {
			std::fill(out, out + numSamples, 0);
			finished_ = true;
			level_ = 0.f;
			return;
		}
	}
}

} // namespace deluge::dsp::drum_synth::tribe
