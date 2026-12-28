// SPDX-License-Identifier: GPL-3.0-only
// The Deluge's own oscillators (dsp/oscillators/oscillator.cpp there: SINE, TRIANGLE, SQUARE, ANALOG SQUARE, SAW, ANALOG
// SAW, with WIDTH and osc sync) for a processor with no NEON and no room for their 140 KB of tables. A wave is a straight
// line, one or two jumps a cycle, and what's smooth in it: the lines and jumps of any number of oscillators are one running
// sum (SawSums, BRIBERSAW's too), a jump spread over 8 samples so that it doesn't alias; only the smooth ones (sine,
// triangle, and the little that an analog wave isn't jumps) take their own time every sample. All of it comes 3.5 samples
// late, so two oscillators stay in step with each other.
#pragma once
#include "saws.h"
#include <cstdint>
namespace fm1 {
enum class Wave : uint8_t { SINE, TRIANGLE, SQUARE, ANALOG_SQUARE, SAW, ANALOG_SAW };
struct StockSettings {
	Wave wave;
	uint32_t increment;
	int32_t width;         ///< the Deluge's pulse width: 0 none. All but SQUARE restart themselves with it
	uint32_t retrig;       ///< where a restart goes: the sound's retrigger phase
	bool sync;             ///< to the master, which is at masterPhase before the block
	uint32_t masterPhase, masterIncrement;
	float left = 1.f, right = 1.f; ///< unison's pan
};
/// Where the smooth ones are added. any: something's in there already
struct SmoothOut { float *l, *r; bool any; };
struct StockOsc {
	uint32_t phase;   ///< the Deluge's oscPos
	float tail[7];    ///< what's still to come of the last block's jumps
	float carry[3];   ///< and of a synced one's smooth part
	bool tailed, carried;
	void start(uint32_t at) { phase = at; }
	/// A block (up to 64) at a steady level: a saw is amp from bottom to top
	void add(SawSums& sums, SmoothOut& smooth, int n, const StockSettings& s, float amp);
};
/// FM's operators, in the Deluge's own whole numbers. Two modulators, two carriers
struct FmOp { uint32_t phase, increment; int32_t feedback, last, level, step; bool on; }; ///< level moves by step before each sample
void fmSine(FmOp& o, int32_t* to, int n, bool add);
void fmThrough(FmOp& o, int32_t* io, int n);
void fmAdd(FmOp& o, const int32_t* by, int32_t* to, int n);
/// The wavefolder (dsp/util.hpp's foldBufferPolyApproximation)
void fold(float* x, int n, int32_t level);
/// White noise, its peak at half of amp
void noiseAdd(float* x, int n, float amp);
void seedNoise(uint32_t seed);
/// What a sum comes to: x = (x if any) + the sum
void sumOut(const SawSums::Side& s, float* x, int n, bool any);
} // namespace fm1
