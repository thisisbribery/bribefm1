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
static __attribute__((noinline)) void set(Drive& d, int32_t knob, float unit) {
	d.known = true, d.value = knob;
	SaturationSettings now;
	now.type = (SaturationType)d.type, now.drive = SaturationSettings::driveFromParam(knob);
	d.curve.configure(now, unit);
	const int32_t whole = (int32_t)now.drive;
	d.classic = SaturationSettings::legacyFromDrive(whole + ((float)whole < now.drive));
}
void driveKit(Drive& d, int32_t knob, DriveState& s, float* const* x, int32_t n) {
	if (!d.known || d.value != knob)
		set(d, knob, deluge::dsp::Saturator::kClipUnit);
	const int32_t up = d.classic >= 3 ? d.classic - 3 : 0;
	for (int c = 0; c < 2; c++) {
		if ((SaturationType)d.type != SaturationType::CLASSIC) {
			d.curve.process(x[c], n, s.side[c]);
			continue;
		}
		for (int32_t i = 0; i < n; i++)
			x[c][i] = (float)(int32_t)((uint32_t)getTanHAntialiased((int32_t)x[c][i], &s.last[c], 3u + d.classic) << up);
	}
}
void drive(Drive& d, int32_t knob, DriveState& s, float* x, int32_t n, bool wide) {
	if (!d.known || d.value != knob)
		set(d, knob, deluge::dsp::Saturator::kVoiceUnit);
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
