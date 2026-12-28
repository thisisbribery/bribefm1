// SPDX-License-Identifier: GPL-3.0-only
// The Deluge's DX7 (dsp/dx there: Dexed's and msfa's, Apache 2.0) on the FM-1: a voice's six operators with their
// envelopes, both its engines (MODERN and MARK I), the same sums in room for the small memory here
#pragma once
#include <cstdint>
namespace fm1 {
/// A sound's patch: the cartridge's 145 numbers, then OP switches, ENGINE MODE, RANDOM DETUNE
struct DxPatch {
	enum { BYTES = 148, ALGORITHM = 134, FEEDBACK = 135, SYNC = 136, RATE = 137, DELAY = 138, PITCH_DEPTH = 139, AMP_DEPTH = 140, KEY_SYNC = 141, WAVE = 142, PITCH_SENSE = 143, SWITCHES = 145, MODE = 146, RANDOM = 147 };
	uint8_t p[BYTES];
	uint32_t lfoPhase;
	uint8_t edition; ///< It's another when the numbers change: playing notes take them up
	/// The LFO goes on: once a block, before the voices
	void run(int32_t n);
	int32_t lfo() const;
};
struct Dx {
	struct Op {
		int32_t level, target, rate, still, base, gain;
		uint32_t phase;
		int16_t most, detune; ///< the level it can come to; its own random detune
		int8_t scaling;
		uint8_t stage;
		bool rising;
	} op[6];
	int32_t pitch, pitchTarget, pitchRate;
	uint32_t delay;
	int32_t last[2];
	uint8_t pitchStage, edition, note, velocity;
	bool pitchRising, down;
	/// chance: its noise, a number at each call
	void start(DxPatch& patch, int note, int velocity, int32_t (*chance)());
	void release(const DxPatch& patch);
	/// n (up to 64) samples into out, and room for 2 * n more. ampMod: WIDTH's param >> 13. False when it has died away
	bool render(const DxPatch& patch, int32_t* out, int32_t* room, int32_t n, uint32_t increment, int32_t ampMod);
private:
	void stageOf(const DxPatch& patch, int k, int stage);
	void pitchStageOf(const DxPatch& patch, int stage);
	void tune(const DxPatch& patch);
	void levels(const DxPatch& patch, int k);
	void update(const DxPatch& patch);
};
} // namespace fm1
