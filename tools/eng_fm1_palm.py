#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_303v2.py: PALM on the 303, the Deluge's (bribes-1.81-palm's dsp/tb303, its feel in dsp/palm_feel.h). What
# a pick does and how the palm moves are its own code; the render has it a part at a time (bench/eng/open303_fm1.h).
from pathlib import Path
D = Path("bench/src_eng/dsp/tb303")
def patch(name, *subs):
    s = (D / name).read_text()
    for a, b in subs:
        assert s.count(a) == 1, (name, a, s.count(a))
        s = s.replace(a, b)
    (D / name).write_text(s)
patch("open303.h",
      ("class Open303 {\npublic:\n", """#include_PALM
class Open303 {
public:
"""),
      ("	bool isSounding() const { return sounding; }\n", """	/// PALM: how heavy the palm is on the string, 0 (off) to 1
	void setPalm(float weight);

	bool isSounding() const { return sounding; }
"""),
      ("	void setDrive(float drive);\n", """	void setDrive(float drive);
	/// A new note under the palm: picked, or slid to
	void pickPalm(bool slide);
	/// The palm as the note playing has it
	void feelPalm();
	struct PalmLines {
		float level = 1.f, levelStep = 0.f; ///< To multiply by, and how that moves each sample
		float pull = 0.f, pullStep = 0.f;
		float dark = 0.f, darkStep = 0.f;
		float dull = 0.f; ///< The cutoff it's pulled toward, in octaves from 1 Hz
		/// A cutoff (Hz) this many samples on
		float cutoff(float hz, int32_t at) const;
	};
	void movePalm(int32_t n); ///< into palmNow
	/// Whether there's anything for it to do: it's down, or it was and this note hasn't got over it
	bool palmed() const { return isPositive(palm.weight) || floatBits(palm.level) < 0 || isPositive(palm.pull); }
"""),
      ("	void clearV2() { couplingLow = biteLow = sagLow = 0.f; }\n", """	void clearV2() { couplingLow = biteLow = sagLow = 0.f; }

	/// PALM, on top of the 303's own envelopes and knobs, which carry on beneath it: so a slide, which doesn't start
	/// the 303's again, can lift the palm and the note is there
	struct Palm {
		float weight = 0.f; ///< As asked for
		PalmFeel feel;      ///< As this note has it: accents and slides get less
		float level = 0.f;  ///< In octaves (6 dB): 0 at the pick, then down
		float pluck = 1.f;  ///< 1 at the pick, gone in about 20 ms
		float pull = 0.f;   ///< How much of the cutoff above dull is taken off, 0 to 1
		float dark = 0.f;   ///< And how far down it goes as the note dies, in octaves
		bool slid = false;
		bool lifting = false; ///< On its way back up for a slide
		bool moving = false;  ///< There may be something for it to do (movePalm() sees whether), and palmNow is how it goes
	} palm;
	PalmLines palmNow;
"""))
s = (D / "open303.h").read_text()
s = s.replace("#include_PALM\n", "")
i = s.index("#include <")
s = s[:i] + '#include "dsp/palm_feel.h"\n' + s[i:]
(D / "open303.h").write_text(s)
patch("open303.cpp",
      ("	pitchSlew = oscFreq;\n	mainEnv = 1.f / mainEnvCoeff;\n", "	pitchSlew = oscFreq;\n	pickPalm(false);\n	mainEnv = 1.f / mainEnvCoeff;\n"),
      ("""	oscFreq = noteToFrequency(note);
	setAccentState(accent);
	sounding = true;
}
""", """	oscFreq = noteToFrequency(note);
	setAccentState(accent);
	pickPalm(true);
	sounding = true;
}

namespace {
constexpr float kPalmAccent = 0.25f; ///< (the Deluge's open303.cpp says what each is)
constexpr float kPalmSlide = 0.7f;
constexpr float kPalmLift = 0.05f;
constexpr float kPalmFloor = -16.f;
constexpr float kPalmDull = 8.813781f;
constexpr float kPalmDullOverNote = 2.f;
constexpr int32_t kPalmStep = 32; ///< The Deluge moves it on by this much, so a pick's snap is as long here
/// log2(x), x above 0 (quadratic fit, within 0.01 octave)
inline float palmLog2(float x) {
	const uint32_t bits = std::bit_cast<uint32_t>(x);
	const float m = std::bit_cast<float>((bits & 0x007FFFFFu) | 0x3F800000u);
	return (float)((int32_t)(bits >> 23) - 127) + (-0.33582878f * m + 2.f) * m - 1.65871022f;
}
} // namespace

[[gnu::noinline]] void Open303::setPalm(float weight) {
	palm.weight = weight;
	palm.moving = true;
	feelPalm();
}

[[gnu::noinline]] void Open303::feelPalm() {
	// Accents poke through, by as much as the accent knob has them, and a slid note rings on
	const float lighter = (1.f - kPalmAccent * accentGain) * (palm.slid ? kPalmSlide : 1.f);
	palm.feel = isPositive(palm.weight) ? PalmFeel::of(palm.weight * lighter) : PalmFeel{};
}

[[gnu::noinline]] void Open303::pickPalm(bool slide) {
	palm.slid = slide;
	palm.lifting = slide;
	feelPalm();
	if (!slide) {
		palm.level = 0.f;
		palm.dark = 0.f;
		palm.pluck = 1.f;
		palm.pull = palm.feel.weight * (1.f - palm.feel.pluck);
	}
}

/// Moves the palm on by the next n samples. Its level and its pull on the cutoff go in straight lines across them
[[gnu::noinline]] void Open303::movePalm(int32_t n) {
	PalmLines& lines = palmNow;
	lines = PalmLines{};
	if (!palmed()) {
		palm.moving = false;
		return;
	}
	const float samples = (float)n;
	const float perSample = 1.f / samples;
	lines.level = palmPow2(palm.level), lines.pull = palm.pull, lines.dark = palm.dark;
	if (palm.lifting) {
		palm.level += samples * kPalmLift;
		if (floatBits(palm.level) >= 0) {
			palm.level = 0.f;
			palm.lifting = false;
		}
	}
	else if (!isBelow(attackRamp, 1.f)) { // It only starts to die once it's swelled in
		palm.level = std::max(palm.level - samples * palm.feel.rate, kPalmFloor);
	}
	const float dark = palm.level * palm.feel.weight * PalmFeel::kDarkening;
	for (int32_t left = n; left > 0; left -= kPalmStep) {
		const float some = (float)std::min(left, kPalmStep);
		palm.pluck -= palm.pluck * (some * PalmFeel::kPluckFade);
		const float pull = palm.feel.weight * (1.f - palm.feel.pluck * palm.pluck);
		palm.pull += (pull - palm.pull) * (some * PalmFeel::kSmoothing);
		palm.dark += (dark - palm.dark) * (some * PalmFeel::kSmoothing);
	}
	if (!isPositive(palm.weight) && isBelow(palm.pull, 0.001f)) {
		palm.pull = 0.f; // Off the string
	}
	lines.levelStep = (palmPow2(palm.level) - lines.level) * perSample;
	lines.pullStep = (palm.pull - lines.pull) * perSample;
	lines.darkStep = (palm.dark - lines.dark) * perSample;
	lines.dull = std::max(kPalmDull, palmLog2(oscFreq) + kPalmDullOverNote);
}

[[gnu::noinline]] float Open303::PalmLines::cutoff(float hz, int32_t at) const {
	const float above = std::max(palmLog2(hz) - dull, 0.f);
	return hz * palmPow2((dark + darkStep * (float)at) - above * (pull + pullStep * (float)at));
}
"""),
      ("	numNotes = kept;\n	currentNote = numNotes ? noteList[0] : -1;\n", """	numNotes = kept;
	if (numNotes != 0 && noteList[0] != currentNote) {
		pickPalm(true); // A pull-off sounds the string as a slide does
	}
	currentNote = numNotes ? noteList[0] : -1;
"""),
      ("	sweepFatigue = 0.f;\n	sweepAmount = 0.f;\n}\n", "	sweepFatigue = 0.f;\n	sweepAmount = 0.f;\n	palm.level = palm.dark = palm.pull = 0.f;\n}\n"),
      # the filter FM's own loop
      ("	const float cutoffStep = (controls.cutoff - cutoffNow) / (float)size;\n\n	// Drive:", """	const float cutoffStep = (controls.cutoff - cutoffNow) / (float)size;
	if (palm.moving) {
		movePalm(size);
	}
	const bool palming = palm.moving;

	// Drive:"""),
      ("			if (fmOn) {\n				cutoffs[i] = cutoffNow * fastExp2(exponent);\n", """			if (fmOn) {
				cutoffs[i] = cutoffNow * fastExp2(exponent);
				if (palming) {
					cutoffs[i] = palmNow.cutoff(cutoffs[i], done + i + 1);
				}
"""),
      ("				amp = ampDeClicker.process(amp * v2Level);\n", """				if (palming) {
					amp *= palmNow.level + palmNow.levelStep * (float)(done - n + i + 1);
				}
				amp = ampDeClicker.process(amp * v2Level);
"""))
p = Path("bench/eng/open303_fm1.h"); s = p.read_text()
for a, b in (("/// The main envelope into Parts::amp,", """/// PALM's pull on the cutoffs (one a control block), and on the jump's. And its level, into the VCA's
[[gnu::noinline]] void palmCutoffs(const Open303& v, float* cutoffs, const float* cut, int32_t n, float& jumpFrom) {
	int32_t at = 0;
	jumpFrom = v.palmNow.cutoff(jumpFrom, 1);
	for (float* c = cutoffs; c != cut; c++) {
		at = std::min(at + Open303::kControlInterval, n);
		*c = v.palmNow.cutoff(*c, at);
	}
}
[[gnu::noinline]] void palmLevels(const Open303& v, float* amp, int32_t n) {
	float level = v.palmNow.level;
	const float step = v.palmNow.levelStep;
	for (int32_t i = 0; i < n; i++) {
		level += step;
		amp[i] *= level;
	}
}
/// The main envelope into Parts::amp,"""),
             ("	settingsRun(v.filter, cutoffs, cut);\n	if (v.filterJump) {\n		jumpRun(v, jumpFrom, n);\n	}\n}\n", "	settingsRunOn(v, cutoffs, cut, n, jumpFrom);\n}\n"),
             ("/// The main envelope into Parts::amp,", """/// The end of envRun(), whichever it was
[[gnu::noinline]] void settingsRunOn(Open303& v, float* cutoffs, const float* cut, int32_t n, float jumpFrom) {
	if (v.palm.moving) {
		palmCutoffs(v, cutoffs, cut, n, jumpFrom);
	}
	settingsRun(v.filter, cutoffs, cut);
	if (v.filterJump) {
		jumpRun(v, jumpFrom, n);
	}
}
/// The main envelope into Parts::amp,"""),
             ("	// The declicker, a lowpass (b1 = 2 b0, b2 = b0)\n", "	if (v.palm.moving) {\n		palmLevels(v, here.amp, n);\n	}\n	// The declicker, a lowpass (b1 = 2 b0, b2 = b0)\n"),
             ("		// The pitch, through a slide. Once", "		if (palm.moving) {\n			movePalm(n);\n		}\n		// The pitch, through a slide. Once")):
    assert s.count(a) == 1, a
    s = s.replace(a, b)
p.write_text(s)
