#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_raws.py: what a note's first block costs. A synth engine's voice doesn't work out the LXR's settings, which
# it never reads, and a voice played again keeps the settings it had (Voice::again(), called by bribe_voice.cpp): they're
# the same bytes and controls, or updateSettings() sees that they aren't.
from pathlib import Path
R = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth"
def sub(f, a, b, n=1):
    p = R / f; s = p.read_text(); assert s.count(a) == n, (f, a, s.count(a)); p.write_text(s.replace(a, b))
sub("drum_synth.cpp", """	Settings& s = settings_;
	s.engine = engine;
	s.oscWave =""", """	Settings& s = settings_;
	s.engine = engine;
	if (isBrophet(engine) || isBruno106(engine) || isBroog(engine) || isBrash101(engine)) {
		return;
	}
	s.oscWave =""")
sub("drum_synth.h", """	void trigger(const Patch& patch);
""", """	void trigger(const Patch& patch);
	/// A synth engine's voice for another note: as one newly built, but for the settings it worked out for its last
	void again() {
		brophetReady_ = bruno106Ready_ = broogReady_ = brash101Ready_ = false;
		pendingTrigger_ = pitchKnown_ = xiaFinished_ = false;
		polyModEnvelope_ = INT32_MIN;
	}
""")
