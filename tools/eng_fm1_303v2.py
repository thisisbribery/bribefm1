#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_303.py: 303 V2, the Deluge's second 303 (Controls::v2), put into this older engine. Its sums are the
# Deluge's (bribes-1.81-303v2's dsp/tb303). The rest of it is in bench/eng/open303_fm1.h.
# kShapedSquare: V2's square by pitch, which the Deluge has 491 KB of tables for, made as it plays from two reads of the
# saw and a slow highpass. Off, as the Deluge makes those tables but plays the first 303's square (1.81-beta1).
from pathlib import Path
D = Path("bench/src_eng/dsp/tb303")
def patch(name, *subs):
    s = (D / name).read_text()
    for a, b in subs:
        assert s.count(a) == 1, (name, a, s.count(a))
        s = s.replace(a, b)
    (D / name).write_text(s)
patch("open303.h",
      ("	int32_t oversampling = 2;\n};\n", """	int32_t oversampling = 2;

	/// 303 V2: the same voice with the 303's own output coupling, accent circuit (on SweepSpeed::NORMAL) and square, and
	/// level made up as the cutoff closes
	bool v2 = false;
};
"""),
      ("	void setDrive(float drive);\n", "	void setDrive(float drive);\n	void setV2(); ///< What V2 has that goes by the cutoff and resonance\n	void setSquare(uint32_t shape); ///< V2's square, for a pitch\n"),
      ("	int32_t oversampling_ = 2; // 1 or 2\n", """	int32_t oversampling_ = 2; // 1 or 2

	// 303 V2
	static constexpr bool kShapedSquare = false; ///< (as the Deluge: tools/eng_fm1_303v2.py)
	static constexpr float kAccentFloor = 0.362f, kSweepOctaves = 11.92f;
	/// 1 - exp(-2 pi hz / rate), hz well under the rate
	static constexpr float lowpassFor(float hz, float rate) {
		const float x = 6.2831853f * hz / rate;
		return x * (1.f - x * (0.5f - x * (1.f / 6.f)));
	}
	float couplingHz() const { return fishBass ? 12.f : 62.5f; }
	static constexpr float kBiteHz = 162.3f;
	float accentReach = 0.f;   ///< How far the accent goes into the sweep circuit
	float sweepThrough = 0.f;  ///< How much of it passes the circuit's capacitor by
	float sweepCharge = 0.f;   ///< The capacitor's rates, per sample (it's rc2)
	float sweepDrain = 0.f;
	float v2Level = 1.f;       ///< Put back as the cutoff knob closes, and taken off as the bite comes in. 1 on a 303
	float bite = 0.f;          ///< How much of the coupling's second highpass
	float couplingLow = 0.f, biteLow = 0.f, sagLow = 0.f; ///< Lowpasses' states: what the three highpasses take off
	uint32_t squareShape = 0;  ///< The pitch its square is for: an octave and a quarter of it
	uint32_t squareHigh = 0;   ///< How much of the cycle is high
	float squareSag = 0.f;     ///< The sag's speed, for a phase step of 1
	/// The shape for an oscillator step
	uint32_t shapeFor(uint32_t step) const {
		const uint32_t at = std::max<uint32_t>(oversampling_ == 2 ? step : step >> 1, 1u << 20); // 21.5 Hz
		const uint32_t top = 31 - __builtin_clz(at), octave = top - 20;
		return octave < 6 ? octave * 4 + ((at >> (top - 2)) & 3) : octave * 4;
	}
	void clearV2() { couplingLow = biteLow = sagLow = 0.f; }
"""))
s = (D / "open303.h").read_text() # (the shape 0 is one too)
s = s.replace("	uint32_t squareShape = 0;  ", "	uint32_t squareShape = ~0u; "); (D / "open303.h").write_text(s)
patch("open303.cpp",
      ("	bool resonanceChanged = changed(newControls.resonance, controls.resonance);\n", """	bool resonanceChanged = changed(newControls.resonance, controls.resonance);
	const bool v2Changed = newControls.v2 != controls.v2;
	const bool v2Moved = all || v2Changed || resonanceChanged || changed(newControls.cutoff, controls.cutoff);
	if (v2Changed) {
		rc2 = 0.f; // (it's another thing on the other one)
		clearV2();
		filterJump = true;
	}
"""),
      ("	if (envModChanged) {\n		calculateEnvModScalerAndOffset();\n	}\n}\n", "	if (envModChanged) {\n		calculateEnvModScalerAndOffset();\n	}\n	if (v2Moved) {\n		setV2();\n	}\n}\n"),
      ("	accentGain = accent ? 0.01f * controls.accent : 0.f;\n", "	accentGain = accent ? 0.01f * controls.accent : 0.f;\n	accentReach = accent ? kAccentFloor + (1.f - kAccentFloor) * accentGain : 0.f;\n"),
      ("	if (!sounding) {\n		filter.reset();\n", "	if (!sounding) {\n		clearV2();\n		filter.reset();\n"),
      ("	phase = 0;\n	filter.reset();\n", "	phase = 0;\n	clearV2();\n	filter.reset();\n"),
      # The filter FM's loop, a sample at a time
      ("	const float blend = controls.waveform;\n	const bool sawOnly = isZero(blend);\n", """	const float blend = controls.waveform;
	const bool v2 = controls.v2;
	const bool coupledFirst = v2 && (driven || controls.muffler != Muffler::OFF); // (else after the decimator)
	const float coupleCoeff = coupledFirst ? 2.f * kPiF * couplingHz() / oversampledRate() : lowpassFor(couplingHz(), kSampleRate);
	const float biteCoeff = coupledFirst ? 2.f * kPiF * kBiteHz / oversampledRate() : lowpassFor(kBiteHz, kSampleRate);
	const auto couple = [&](float x) __attribute__((always_inline)) {
		couplingLow += coupleCoeff * (x - couplingLow);
		biteLow += biteCoeff * (x - biteLow);
		return (x - couplingLow) + bite * (x - biteLow);
	};
	const bool sawOnly = isZero(blend);
"""),
      ("			if (sweepMode == kSweepNormal) {\n				rc2 =", """			if (v2 && sweepMode == kSweepNormal) {
				const float over = __builtin_fmaxf(mainEnv * accentReach - (kAccentFloor + rc2), 0.f);
				sweep = kSweepOctaves * (rc2 + over * sweepThrough);
				if (i == n - 1) {
					rc2 += (float)n * (sweepCharge * over - sweepDrain * rc2);
				}
			}
			else if (sweepMode == kSweepNormal) {
				rc2 ="""),
      ("				amp = ampDeClicker.process(amp);\n", "				amp = ampDeClicker.process(amp * v2Level);\n"),
      ("					phaseNow += increment;\n					if (sawOnly) {\n						out = readTable(saw, index, frac);\n					}\n", """					if (kShapedSquare && v2 && !sawOnly) {
						if (shapeFor(increment) != squareShape) {
							setSquare(shapeFor(increment));
						}
						const uint32_t other = phaseNow + squareHigh;
						const float a = readTable(saw, index, frac);
						const float wave = a - readTable(saw, other >> fracBits, (float)(other & ((1u << fracBits) - 1)) * (1.f / (1u << fracBits)));
						sagLow += squareSag * (float)increment * (wave - sagLow);
						out = sawLevel * a + squareLevel * (wave - sagLow);
					}
					else if (sawOnly) {
						out = readTable(saw, index, frac);
					}
"""),
      ("					else if (squareOnly) {\n						out = 0.5f * readTable(square, index, frac);\n					}\n					else {\n						out = sawLevel * readTable(saw, index, frac) + squareLevel * readTable(square, index, frac);\n					}\n",
       "					else if (squareOnly) {\n						out = 0.5f * readTable(square, index, frac);\n					}\n					else {\n						out = sawLevel * readTable(saw, index, frac) + squareLevel * readTable(square, index, frac);\n					}\n					phaseNow += increment;\n"),
      ("					out = ladder.process<mode>(out);\n					if (driven) {\n						float x = out * amp * drivePre;\n", """					out = ladder.process<mode>(out);
					const float level = coupledFirst ? 1.f : amp;
					if (coupledFirst) {
						out = couple(out * amp);
					}
					if (driven) {
						float x = out * level * drivePre;
"""),
      ("					else if (muffled) {\n						out *= amp;\n					}\n", "					else if (muffled) {\n						out *= level;\n					}\n"),
      ("				out = allpass.process(out);\n				out = highpass2.process(out);\n", """				if (!v2) {
					out = allpass.process(out);
					out = highpass2.process(out);
				}
				else if (!coupledFirst) {
					out = couple(out);
				}
"""))
