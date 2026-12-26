#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_paths.py: what Bribeluge 1.80 does on the Deluge, on the engines as they are here. A voice's settings are
# worked out when a knob (or a cable to one) has moved, not every block, and so are BROPHET's pitches and its filter's
# coefficients. The same sound to the bit. The patch's own bytes only change with a setup: eng_epoch says when (0: always).
from pathlib import Path
R = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp"
def sub(f, a, b, n=1):
    p = R / f; s = p.read_text(); assert s.count(a) == n, (f, a, s.count(a)); p.write_text(s.replace(a, b))
H, C = "drum_synth/drum_synth.h", "drum_synth/drum_synth.cpp"
sub(H, "	// The patch and controls settingsFrom_ came from, so an unchanged buffer skips working the bytes out again\n	std::array<uint8_t, Patch::NUM_PARAMS> rawPatch_{};\n",
    """	uint32_t epochWas_ = 0; ///< eng_epoch when the patch's bytes were last looked at
	bool stale_ = true;     ///< A knob or the patch has moved since made_ was
	/// The engine's own settings, made when stale_ (one engine plays at a time, and another one means another patch)
	alignas(4) uint8_t made_[72] = {};
	template <class T, class F> const T& made(F&& work) {
		static_assert(sizeof(T) <= sizeof made_ && alignof(T) <= 4);
		T& t = *reinterpret_cast<T*>(made_);
		if (stale_) {
			t = work();
			stale_ = false;
			pitchKnown_ = false;
		}
		return t;
	}
	bool pitchKnown_ = false; ///< brophetPitch_ is for pitchFor_ and these settings, and this note's drift
	uint32_t pitchFor_ = 0;
	float brophetPitch_[2] = {};
	// The controls settingsFrom_ came from, so an unchanged buffer skips working the bytes out again
""")
sub(C, """	if (settingsValid_ && patch.bytes() == rawPatch_ && controls.values == rawControls_) {
		return;
	}
	rawPatch_ = patch.bytes();
	rawControls_ = controls.values;
""", """	if (settingsValid_ && eng_epoch && eng_epoch == epochWas_ && controls.values == rawControls_) {
		return;
	}
	epochWas_ = eng_epoch;
	stale_ = true;
	rawControls_ = controls.values;
""")
s = (R / C).read_text(); at = s.index("\nnamespace deluge::dsp::drum_synth {"); (R / C).write_text(s[:at] + "\nextern uint32_t eng_epoch;" + s[at:])
sub(C, "	const brophet::Settings s = brophetSettings(p, controls);\n",
    "	const brophet::Settings& s = made<brophet::Settings>([&] { return brophetSettings(p, controls); });\n")
sub(C, "		brophet::trigger(xia_.brophet, ringsKnob(controls, DrumControls::BROPHET_ANALOG), seed);\n",
    "		brophet::trigger(xia_.brophet, ringsKnob(controls, DrumControls::BROPHET_ANALOG), seed);\n		pitchKnown_ = false;\n")
sub(C, "	const brophet::Pitch pitch = brophet::pitchFor(xia_.brophet, s, basePhaseIncrement);\n",
    """	if (!pitchKnown_ || pitchFor_ != basePhaseIncrement) {
		const brophet::Pitch now = brophet::pitchFor(xia_.brophet, s, basePhaseIncrement);
		brophetPitch_[0] = now.a, brophetPitch_[1] = now.b;
		pitchFor_ = basePhaseIncrement;
		pitchKnown_ = true;
	}
	const brophet::Pitch pitch{brophetPitch_[0], brophetPitch_[1]};
""")
sub(C, "	const broog::Settings s = broogSettings(p, controls);\n",
    "	const broog::Settings& s = made<broog::Settings>([&] { return broogSettings(p, controls); });\n")
sub(C, "	const brash101::Settings s = brash101Settings(p, controls);\n",
    "	const brash101::Settings& s = made<brash101::Settings>([&] { return brash101Settings(p, controls); });\n")
sub(C, "	const ultrakik::Settings s = ultrakikSettings(p, controls);\n",
    "	const ultrakik::Settings& s = made<ultrakik::Settings>([&] { return ultrakikSettings(p, controls); });\n")
# Cyc's and GIN's are worked out in their render
sub(C, "	cyc::Settings settings;\n	auto knob = [&](int32_t slot) {", "	const cyc::Settings& settings = made<cyc::Settings>([&] {\n	cyc::Settings settings;\n	auto knob = [&](int32_t slot) {")
sub(C, "	settings.punch = p[Patch::XIA_PUNCH] != 0;\n\n	// Like the XIA", "	settings.punch = p[Patch::XIA_PUNCH] != 0;\n	return settings;\n	});\n\n	// Like the XIA")
s = (R / C).read_text(); at = s.index("void Voice::renderGin("); a = s.index("	auto knob = [&]", at); z = "	s.level = gin::levelGain(p[Patch::GIN_LEVEL] / 127.f);\n"; b = s.index(z, a) + len(z)
(R / C).write_text(s[:a] + "	const gin::Settings& s = made<gin::Settings>([&] {\n" + s[a:b] + "	return s;\n	});\n" + s[b:])
# BROPHET's filter: the same knobs give the same coefficients (BROOG's already looks)
F = "filter/brophet"
sub(F + ".h", "	bool primed_;   ///< w_ holds", "	q31_t knobsWere_[3]; ///< What the coefficients are for, once primed_\n	bool primed_;   ///< w_ holds")
sub(F + ".cpp", "	(void)mode;\n	// The Deluge's cutoff as tan(pi fc / fs)", """	(void)mode;
	if (primed_ && knobsWere_[0] == frequency && knobsWere_[1] == resonance && knobsWere_[2] == morph) {
		return filterGain;
	}
	knobsWere_[0] = frequency, knobsWere_[1] = resonance, knobsWere_[2] = morph;
	// The Deluge's cutoff as tan(pi fc / fs)""")
