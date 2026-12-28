// SPDX-License-Identifier: GPL-3.0-only
// BRIBERING on the FM-1: the Deluge's port (dsp/drum_synth/rings.cpp there) of Mutable Instruments Rings (MIT, Emilie
// Gillet: see rings.cpp), written again for a processor with no vectors and little memory: a sample at a time, its
// strings in 16 bits, each just as long as its note needs
#pragma once
#include <cstdint>
namespace fm1 {
struct RingsSettings {
	float structure, brightness, damping, position, bow, drive; ///< 0 to 1
	uint8_t model, strings;                                     ///< Rings::Model; 2 or 4 a voice (SYMPATHETIC, CHORD)
};
/// A voice. The strings' lines come after it in its memory
struct Rings {
	enum Model : uint8_t { MODAL, SYMPATHETIC, STRING, FM, CHORD, MODELS };
	enum { kModes = 24, kStrings = 4, kComb = 256 };
	struct LowPass { ///< y = gain * (x + 2 x' + x'') + one * y' + two * y''
		float gain, one, two, x1, x2, y1, y2;
		void set(float g, float r);
		float run(float x);
	};
	struct Line { ///< A delay line: size samples at at, and the first three again after them
		uint16_t at, size, to;
		float err; ///< what rounding the last sample left out goes into the next
	};
	struct String {
		LowPass damp;
		Line line;
		float freq, now, pickup;       ///< its pitch, gliding; its delay and its pickup's, on their way
		float ratio, bright, damping, glide; ///< (glide: log2 of what's left of the way after a sample. 0 at once)
		float key, delay, less, going; ///< what the damping was worked out at; the whole delay, what the filters take, what's left for the line
		float outer, middle, s1, s2;   ///< the damping's FIR
		float lfo;
		bool octaveUp;                 ///< there's no room for a line this long
	};
	struct Mode { float y, d, a2, k, b0, gain, partial, q; };
	union {
		Mode mode[kModes];
		String string[kStrings];
		struct {
			uint32_t carrier, modulator;
			float prev, last;
			float amp, bright, level, amount, ampKeep, brightKeep, ratio, follow, centroid, keyDamping, keyStructure;
		} fm;
	};
	LowPass exciter, plucker;
	RingsSettings was;
	float f0, tunedTo, tunedBright, cutoff;
	float modesAt, in1, in2, position; ///< MODAL: the note its modes are at, its input before, and where its pickup is
	float pluckPeriod, pluckGain, pluckDc, struck;
	float acLow, bent, wander, limiter, level, heard;
	Line stretch;
	uint32_t rng;
	int32_t pluckLeft, holdoff, heardFor;
	uint16_t pluckAt;
	uint8_t model, chord, modes;
	bool known, strikes, plucks, fresh, silent, ended;
	int16_t* room() { return (int16_t*)(this + 1); }
	void reset(uint32_t seed);
	void strike() { strikes = true; }
	/// n (up to 64) samples into out, 1 full scale. f0, lowest: cycles a sample now, and the lowest the note goes to.
	/// samples: how much memory for its strings comes after it. False when it has died away
	bool render(const RingsSettings& s, float* out, int n, float f0, float lowest, int samples);

private:
	float noise();
	void begin(int model);
	void tuneExciter(const RingsSettings& s);
	bool excite(float level, float pulse, float* x, int n);
	void modal(const RingsSettings& s, bool strike, float* out, int n);
	void strings(const RingsSettings& s, bool strike, float lowest, int samples, float* out, int n);
	void tuneString(String& g);
	void layOut(float lowest, int samples, int count);
	void fmVoice(const RingsSettings& s, bool strike, float* out, int n);
	void finish(const RingsSettings& s, float* out, int n);
};
} // namespace fm1
