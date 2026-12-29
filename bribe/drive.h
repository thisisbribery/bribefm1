// SPDX-License-Identifier: GPL-3.0-or-later
// A sound's saturation, on each of its voices after their level, as the Deluge has it (Voice::render() there)
#pragma once
#include "saturator.h"
namespace fm1 {
struct Drive { ///< A sound's
	deluge::dsp::Saturator curve;
	int32_t value;   ///< The knob curve is set for
	uint8_t type;    ///< SaturationType
	bool known;
	uint8_t classic; ///< The old one's amount
};
struct DriveState { ///< A voice's
	deluge::dsp::Saturator::Channel side[2];
	uint32_t last[2];
	void clear();
};
/// n frames, the two sides interleaved if wide
void drive(Drive& d, int32_t knob, DriveState& s, float* x, int32_t n, bool wide);
/// A whole kit's, two sides (GlobalEffectableForClip::renderOutput() there)
void driveKit(Drive& d, int32_t knob, DriveState& s, float* const* x, int32_t n);
}
