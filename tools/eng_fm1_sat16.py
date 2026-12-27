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
# Where the caller wants an engine's own samples is the voice's (raw_), not everyone's: both cores play engines at once, and
# one took the other's (38 blocks a second went astray with BROPHET beside an LXR kit)
C = "drum_synth.cpp"; s = (R / C).read_text(); assert s.count("eng_raw") == 17, s.count("eng_raw")
s = s.replace("extern float* eng_raw; ///< the caller takes the next block as it comes from the engine (set to null once it's there)\n", "")
s = s.replace("eng_raw", "raw_")
a = "	xia_.cyc.renderAdd(cycKind(engine), settings, basePhaseIncrement, static_cast<float>(kSampleRate), buffer,\n	                   numSamples, amplitude, amplitudeIncrement);\n"
assert s.count(a) == 1
s = s.replace(a, a.replace("amplitudeIncrement);", "amplitudeIncrement, raw_);") + "	raw_ = nullptr;\n"); (R / C).write_text(s)
sub("drum_synth.h", "	/// A synth engine's voice for another note", "	/// The next block (64 at most) goes to `to` as it comes from the engine, before its level\n	void rawTo(float* to) { raw_ = to; }\n	/// A synth engine's voice for another note")
sub("drum_synth.h", "	uint32_t epochWas_ = 0;", "	float* raw_ = nullptr;\n	uint32_t epochWas_ = 0;")
s = (R / "cyc.cpp").read_text(); s = s.replace("extern float* eng_raw; ///< the caller takes the next block as it comes from the engine (set to null once it's there)\n", "")
for a, b in (("int32_t numSamples, int32_t& amplitude, int32_t amplitudeIncrement) {\n	if (eng_raw != nullptr) {", "int32_t numSamples, int32_t& amplitude, int32_t amplitudeIncrement, float* raw) {\n	if (raw != nullptr) {"),
             ("sampleRate, eng_raw, numSamples);\n		eng_raw = nullptr;\n", "sampleRate, raw, numSamples);\n")):
    assert s.count(a) == 1, a; s = s.replace(a, b)
i = s.index("renderAdd("); j = s.index(");", i); s = s[:j] + ", nullptr" + s[j:] # (render()'s own way in)
assert "eng_raw" not in s; (R / "cyc.cpp").write_text(s)
sub("cyc.h", "	void renderAdd(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,\n	               int32_t numSamples, int32_t& amplitude, int32_t amplitudeIncrement);",
    "	/// raw: there instead, before the level\n	void renderAdd(Kind kind, const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out,\n	               int32_t numSamples, int32_t& amplitude, int32_t amplitudeIncrement, float* raw);")
# What the Deluge's filters work a block out in, and FILTER MOD's octaves, are each core's own (bribe/this_core.h): a kit's
# row and a synth's voice used the same buffers at once. (64 frames each, in stereo: a block's never longer here)
S = R.parent.parent.parent / "src_filter" / "dsp" / "filter"
def both(p, a, b): # (src_filter isn't copied afresh each time)
    s = p.read_text()
    if b not in s: assert s.count(a) == 1, (p, a, s.count(a)); p.write_text(s.replace(a, b))
for p in (R.parent / "filter" / "filter.h", S / "filter.h"):
    both(p, "extern q31_t blendBuffer[SSI_TX_BUFFER_NUM_SAMPLES * 2];", "extern q31_t blendBuffers[2][SSI_TX_BUFFER_NUM_SAMPLES];\n#define blendBuffer blendBuffers[fm1::thisCore()]")
    both(p, "#pragma once\n", '#pragma once\n#include "this_core.h"\n')
both(S / "filter_set.cpp", "q31_t tempRenderBuffer[SSI_TX_BUFFER_NUM_SAMPLES * 2];", "q31_t tempRenderBuffers[2][SSI_TX_BUFFER_NUM_SAMPLES];\n#define tempRenderBuffer tempRenderBuffers[fm1::thisCore()]\n")
sub("broog.h", "extern FilterFm filterFm;", "extern FilterFm filterFms[2]; ///< a core's own\ninline FilterFm& filterFmHere() { return filterFms[fm1::thisCore()]; }")
sub("broog.h", "kMaxSamples = 128;", "kMaxSamples = 64;")
sub("drum_synth.cpp", "auto& fm = broog::filterFm;", "auto& fm = broog::filterFmHere();")
sub("../filter/broog.cpp", "auto& fm = drum_synth::broog::filterFm;", "auto& fm = drum_synth::broog::filterFmHere();")
sub("broog.h", "#pragma once\n", '#pragma once\n#include "this_core.h"\n')
sub("broog.cpp", "FilterFm filterFm{};", "FilterFm filterFms[2]{};")
