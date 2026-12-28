// SPDX-License-Identifier: GPL-3.0-only
// CHIP (the Deluge's dsp/oscillators/chip.cpp) for the FM-1: the same whole-number loops, without NEON and without its
// 196 KB of tables (tools/chip_tables.py). Its chips and waves are described there.
#pragma once
#include <cstdint>
namespace fm1 {
class Chip {
public:
	enum Model : uint8_t { COMBO, STEP, WAVE, POLY, BUZZ, MODELS };
	static constexpr int kMacros = 13, kMaxSpeed = 50;
	struct Settings { uint32_t increment; int32_t waveIndex; uint32_t pulseWidth; int32_t sync; uint8_t model, macro, speed; };
	void start(uint32_t phase); ///< The noise, the macro and the volume steps start over
	void render(int32_t* out, int32_t n, const Settings& s); ///< Writes it, a full wave +-2^29
	void back(uint32_t by) { phase -= by; }
	/// VOL STEPS: whether a frame ends in the next n samples (or none has started); a level to the nearest 1.5 dB
	bool frameEndsWithin(int32_t n) const { return frameLeft <= n; }
	static int32_t stepLevel(int32_t level);
private:
	uint32_t phase, lfsr, poly17, clockFrac;
	uint16_t noiseValue, frameLeft, pos4, pos5, pos9;
	uint8_t step, pokeyOut;
	struct Plan { ///< What the settings come to, worked out when one of them (or the macro's step) moves
		uint32_t phaseIncrement, pulseWidth;
		int32_t waveIndex, sync;
		uint32_t mode;
		uint8_t kind, param;
		float transpose;
		uint32_t wantedRatio, pulseStart;
		int32_t middle;
		uint32_t increment, synced, ratio16, reciprocal, scale, clocks;
		uint16_t d4, d5, d9;
	} plan;
	void planWave(const Settings& s, uint32_t mode);
	void planPitch(uint32_t increment);
	void renderNoise(int32_t* y, int32_t n);
	uint32_t clockPoly(uint32_t kind);
};
} // namespace fm1
