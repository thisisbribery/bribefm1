// SPDX-License-Identifier: GPL-3.0-or-later
#include "drive.h"
#include "util/functions.h"
namespace fm1 {
using deluge::dsp::SaturationSettings;
using deluge::dsp::SaturationType;
void DriveState::clear() {
	side[0] = side[1] = {};
	last[0] = last[1] = 2147483648u;
}
void drive(Drive& d, int32_t knob, DriveState& s, float* x, int32_t n, bool wide) {
	if (!d.known || d.value != knob) {
		d.known = true, d.value = knob;
		SaturationSettings now;
		now.type = (SaturationType)d.type, now.drive = SaturationSettings::driveFromParam(knob);
		d.curve.configure(now, deluge::dsp::Saturator::kVoiceUnit);
		const int32_t whole = (int32_t)now.drive;
		d.classic = SaturationSettings::legacyFromDrive(whole + ((float)whole < now.drive));
	}
	if ((SaturationType)d.type != SaturationType::CLASSIC) {
		if (wide)
			d.curve.processStereo(x, n, s.side[0], s.side[1]);
		else
			d.curve.process(x, n, s.side[0]);
		return;
	}
	const int32_t up = d.classic >= 2 ? d.classic - 2 : 0;
	for (int32_t i = 0; i < (wide ? 2 * n : n); i++)
		x[i] = (float)(int32_t)((uint32_t)getTanHAntialiased((int32_t)x[i], &s.last[wide ? i & 1 : 0], 5u + d.classic) << up);
}
}
