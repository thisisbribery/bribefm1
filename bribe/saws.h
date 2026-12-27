// SPDX-License-Identifier: GPL-3.0-only
// BRIBERSAW (the Deluge's dsp/oscillators/bribersaw.cpp) for a processor with no NEON. Same sound, by another way:
// between wraps a DPW saw is a straight line, (x - increment / 2), and on the sample where it wraps it's that plus
// 2^32 (1 - u / increment), u being how far past it is. So a whole stack is one running sum with one slope, and only a
// wrap (or a SHIFT restart) needs work: a saw at 440 Hz wraps once in 100 samples.
#pragma once
#include <cmath>
#include <cstdint>
namespace fm1 {
constexpr int kMaxSaws = 9;
struct SawSettings { uint32_t phaseIncrement; int32_t waveIndex; uint32_t pulseWidth; int32_t shift, density, width, subLevel; bool subSquare; float left = 1.f, right = 1.f; }; ///< left, right: unison's pan
/// A block of any number of stacks as one running sum a side: where it starts, its slope, and what each sample's step has on top
struct SawSums {
	struct Side { float at, slope, d[66]; } side[2]; ///< sample i (from 0) is at + slope (i + 1) + d[1] + ... + d[i + 1]
	bool stereo;
	void clear(bool two, int n); ///< n up to 64
	void out(float* l, float* r, int n, float amp, float step) const; ///< Added to l (and r if stereo) at amp, which moves by step before each sample
};
class Saws {
public:
	uint32_t phase[kMaxSaws], subPhase;
	void start(uint32_t retrig); ///< Every saw at retrig, or (0xFFFFFFFF) each anywhere
	void start(const uint32_t* p, uint32_t sub) { for (int i = 0; i < kMaxSaws; i++) phase[i] = p[i]; subPhase = sub; saws_ = 0; }
	/// Adds to outL and outR (null: one channel), at the Deluge's q31 level
	void add(SawSums& sums, int n, const SawSettings& s, float amp); ///< A block (up to 64) into sums, at a steady level
	void render(float* outL, float* outR, int n, const SawSettings& s, int32_t amplitude, int32_t step);
private:
	void settle(const SawSettings& s, int saws);
	int saws_ = 0; ///< 0 nothing worked out yet
	int32_t wave_ = 0, shift_ = 0, width_ = -1;
	float ratio_ = 1.f, weight_ = 1.f, near_ = 1.f, far_ = 1.f, pitch_[kMaxSaws];
};
} // namespace fm1
