// SPDX-License-Identifier: GPL-3.0-or-later
// The Deluge's effects on the FM-1, for a track, a kit row or a kit: BRUNO106's HPF, the kit's saturation and filters, crush,
// bass and treble, the soft ceiling, the reverb send and volume, and both compressors. In that order, as Sound::render() and
// GlobalEffectableForClip::renderOutput() have them there. What a knob comes to is worked out on the Deluge, which sends the
// numbers used here, a word each (FxWord), so none of that is here
#pragma once
#include <stdint.h>
namespace fm1 {
enum FxWord : uint8_t {
	FX_FLAGS, ///< What's on: FxFlag
	FX_OWN,   ///< Which stages are done here, not on the Deluge: FxStage. (A row's all are)
	FX_CRUSH_A, FX_CRUSH_B, FX_CRUSH_C, ///< The step (ULAW: in a segment; DECAY: the amount; CLASSIC: bits off), the period (CLASSIC: 2^22 in, an integer), the pole (ULAW: the bias; CLASSIC: 2^22 out)
	FX_BASS, FX_TREBLE, FX_BASS_FREQ, FX_TREBLE_FREQ,
	FX_THRESHOLD, FX_RATIO, FX_ATTACK, FX_RELEASE, FX_BLEND, FX_SIDE_HPF, ///< CLASSIC: 1 - 0.8 x the knob, the fraction, ms, ms, wet, its HPF. BR-OTT: the amount, the upward lift, ms, ms, wet
	FX_LOUD,                         ///< log of the volume, for CLASSIC's makeup
	FX_VOL_L, FX_VOL_R, FX_SEND,     ///< What a sample's multiplied by
	FX_CLIP,                         ///< The soft ceiling's 1
	FX_DRIVE, FX_FILTERS,            ///< The saturation's knob, then the filters': LPF frequency, resonance, morph, HPF's (integers)
	FX_SEED = FX_FILTERS + 6,        ///< Three: where the Deluge's compressor is as it hands over. CLASSIC: its state, makeup and level. BR-OTT: its envelopes
	FX_WORDS = FX_SEED + 3
};
constexpr int kFxWords = FX_WORDS;
enum FxFlag : uint32_t {
	FXF_HPF = 3,                     ///< BRUNO106's slider
	FXF_CRUSH = 4, FXF_DECIMATE = 8, ///< and at 4, three bits: CrushType
	FXF_BASS = 128, FXF_TREBLE = 256, FXF_COMP = 512, FXF_OTT = 1024, FXF_CEILING = 2048,
	FXF_KIT = 1u << 27, ///< A kit's levels: four times a sound's. At 12, three bits: SaturationType, plus one. At 15 and 20, five each: the filters' modes. At 25, two: their route. At 28, three: whose memory those have here
	FXF_HERE = 1u << 31, ///< Always
};
enum FxStage : uint8_t { FXS_CRUSH = 1, FXS_EQ = 2, FXS_LEVEL = 4, FXS_DRIVE = 8, FXS_FILTERS = 16, FXS_ALL = 31 };

struct Fx {
	union { uint32_t w[kFxWords]; float f[kFxWords]; };
	struct Side { float held, lp, lp2, svf1, svf2, peak; };
	struct Event { uint32_t countdown, flicker; float sagDepth, target, env; uint8_t state, chops; bool sag; };
	struct Clock { float countdown; uint32_t rng; Event event; };
	struct Rate { int32_t last, grabbed, lastGrabbed; };
	union {
		struct { Side side[2]; Clock clock; } crusher;
		struct { Rate side[2]; uint32_t low, high; } rate;
	};
	float hpf[2], treble[2], bass[2], vol[2], send, ceiling;
	uint8_t crushWas; ///< The type it ran as, plus one. 0 off
	uint8_t eqWas, hpfWas, moving; ///< moving: frames until the levels are there
	bool begun;       ///< Any of it has ever been done here (FX_OWN): until then it all runs along, unheard (fxAlong())
	bool levelled;    ///< It has levels: until then the first ones count at once
	uint8_t compWas; ///< 0 off, 1 CLASSIC, 2 BR-OTT
	union {
		struct { float state, er, rms, mean, vol, hpf[2]; uint32_t was[2]; } classic;
		struct { float a[2][2], b[2][2], upper[2], low[2], in[2], envelope[3], gain[3], attack[3], release[3], attackMs, releaseMs; bool running; } ott;
	};
	uint8_t sidesWere;
	bool seeded;     ///< The compressor starts from FX_SEED
	uint32_t quiet;  ///< Frames since there was last a sound in it
	/// Whether its compressor is still letting go after the last sound (Sound and GlobalEffectableForClip::reassessRenderSkippingStatus() there)
	bool rests(int32_t n) {
		quiet += n;
		return on(FXF_COMP) && (float)quiet < f[FX_RELEASE] * (on(FXF_KIT) ? 220.f : 44.f);
	}
	void clear(); ///< Its memory, not its settings
	void two(); ///< It's been one side: the other's memory is the same
	bool on(uint32_t flags) const { return w[FX_FLAGS] & flags; }
};
/// n frames (a multiple of 4 up to 64), one side or two (r null: one). work: room for 256 floats. stages: FxStage, what's to be done.
/// A block's as loud as it'll be on the Deluge after its last stage. send gets the reverb's, if that's not null
void fxCrush(Fx& fx, float* const* x, int sides, int32_t n);
void fxEq(Fx& fx, float* const* x, int sides, int32_t n);
void fxEqFollows(Fx& fx, const int32_t* const* x, int sides, int32_t n);
void fxLevel(Fx& fx, float* const* x, int sides, int32_t n, int32_t* send, float* work);
void fxCompress(Fx& fx, float* const* x, int sides, int32_t n, float* work);
float fxLoud(int32_t volume); ///< FX_LOUD, from the Deluge's postFXVolume
}
