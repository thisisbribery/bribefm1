#!/usr/bin/env python3
"""GIN, ULTRAKIK, DXIA and DIIA hand their floats straight to a caller that asks for them (eng_raw, as cyc.cpp does) and
make whole numbers only for one that doesn't; DXIA and DIIA's settings and pitch are worked out when they move, and their
blocks of 32 go straight to where they're wanted when they line up with the caller's. Run after eng_fm1_gin.py,
eng_fm1_ultrakik.py and eng_fm1_xia.py, once."""
from pathlib import Path

D = Path('bench/src_eng/dsp/drum_synth')


def swap(s, a, b, n=1):
    assert s.count(a) == n, (s.count(a), a)
    return s.replace(a, b)


h = (D / 'drum_synth.h').read_text()
if 'std::array<float, xia::kBlockSize>' in h:
    raise SystemExit('drum_synth.h: done already')
h = swap(h, 'std::array<int32_t, xia::kBlockSize> xiaBlock_{};', 'std::array<float, xia::kBlockSize> xiaBlock_{};')
(D / 'drum_synth.h').write_text(h)

s = (D / 'drum_synth.cpp').read_text()
s = swap(s, '''void Voice::renderXia(''', '''namespace {
/// An engine's floats into the buffer at the Deluge's amplitude (a quarter: render() has it up two bits)
void addRaw(int32_t* out, const float* own, int32_t n, int32_t& amplitude, int32_t amplitudeIncrement) {
	for (int32_t i = 0; i < n; i++) {
		amplitude += amplitudeIncrement;
		const float x = own[i] * 0.25f * static_cast<float>(amplitude);
		out[i] += static_cast<int32_t>(__builtin_fmaxf(__builtin_fminf(x, 2147483520.f), -2147483520.f));
	}
}
} // namespace

void Voice::renderXia(''')
a = s.index('	int32_t* out = buffer;\n	int32_t remaining = numSamples;\n	while (remaining > 0) {\n		if (xiaBlockPos_ >= xia::kBlockSize) {')
b = s.index('// Cyc engines ------')
s = s[:a] + r'''	const auto block = [&](float* to) {
		// The settings when a knob has moved, their pitch when the note has
		const auto withPitch = [&](auto& t) {
			if (!pitchKnown_ || pitchFor_ != basePhaseIncrement) {
				t.pitch = xiaPitch(basePhaseIncrement);
				pitchFor_ = basePhaseIncrement;
				pitchKnown_ = true;
			}
		};
		if (engine == Engine::TIA) {
			auto& t = const_cast<xia::TiaSettings&>(made<xia::TiaSettings>([&] {
				return xia::TiaSettings{
				    .variant = p[Patch::XIA_VARIANT],
				    .freq = {knob(DrumControls::TIA_FREQ1), knob(DrumControls::TIA_FREQ2),
				             knob(DrumControls::TIA_FREQ3)},
				    .blendex = {fullKnob(knob(DrumControls::TIA_BLENDEX1)), fullKnob(knob(DrumControls::TIA_BLENDEX2)),
				                fullKnob(knob(DrumControls::TIA_BLENDEX3))},
				    .lowPass = kLowPassOff,
				    .drive = knob(DrumControls::DRIVE),
				    .decay = knob(DrumControls::ENGINE_DECAY),
				    .pitch = 0,
				    .punch = p[Patch::XIA_PUNCH],
				    .gate = 0,
				    .release = 0,
				};
			}));
			withPitch(t);
			xia::render(xia_.tia, t, xiaTrigger_, false, to);
			xiaFinished_ = !xia_.tia.active;
		}
		else {
			auto& t = const_cast<xia::IiaSettings&>(made<xia::IiaSettings>([&] {
				return xia::IiaSettings{
				    .variant = p[Patch::XIA_VARIANT],
				    .weight = knob(DrumControls::IIA_WEIGHT),
				    .alloy = knob(DrumControls::IIA_ALLOY),
				    .lowPass = kLowPassOff,
				    .drive = knob(DrumControls::DRIVE),
				    .shape = knob(DrumControls::IIA_SHAPE),
				    .decay = knob(DrumControls::ENGINE_DECAY),
				    .attack = iiaAttackForStrike(knob(DrumControls::IIA_STRIKE)),
				    .pitch = 0,
				    .punch = p[Patch::XIA_PUNCH],
				    .gate = 0,
				    .release = 0,
				};
			}));
			withPitch(t);
			xia::render(xia_.iia, t, xiaTrigger_, false, to);
			xiaFinished_ = !xia_.iia.active;
		}
		xiaTrigger_ = false;
	};

	float own[64];
	while (numSamples > 0) {
		const int32_t some = std::min<int32_t>(numSamples, 64);
		float* const raw = (numSamples <= 64) ? eng_raw : nullptr;
		eng_raw = nullptr;
		float* const to = (raw != nullptr) ? raw : own;
		for (int32_t at = 0; at < some;) {
			if (xiaBlockPos_ >= xia::kBlockSize && some - at >= xia::kBlockSize) {
				block(to + at);
				at += xia::kBlockSize;
				continue;
			}
			if (xiaBlockPos_ >= xia::kBlockSize) {
				block(xiaBlock_.data());
				xiaBlockPos_ = 0;
			}
			const int32_t n = std::min(some - at, xia::kBlockSize - xiaBlockPos_);
			std::copy_n(&xiaBlock_[xiaBlockPos_], n, to + at);
			xiaBlockPos_ += n;
			at += n;
		}
		if (raw == nullptr) {
			addRaw(buffer, own, some, amplitude, amplitudeIncrement);
		}
		buffer += some;
		numSamples -= some;
	}
}

''' + s[b:]
OUT = '''	constexpr int32_t kChunk = 64;
	std::array<int32_t, kChunk> chunk;
	int32_t* out = buffer;
	int32_t remaining = numSamples;
	while (remaining > 0) {
		const int32_t n = std::min(remaining, kChunk);
		%s
'''
for voice, args in (('gin', 's, basePhaseIncrement'),
                    ('ultrakik', 's, basePhaseIncrement, static_cast<float>(kSampleRate)')):
    a = s.index(OUT % ('xia_.%s.render(%s, chunk.data(), n);' % (voice, args)))
    b = s.index('	xiaFinished_ = xia_.%s.finished();\n' % voice)
    assert a < b
    s = s[:a] + '''	if (eng_raw != nullptr && numSamples <= 64) {
		xia_.VOICE.renderRaw(ARGS, eng_raw, numSamples);
		eng_raw = nullptr;
		numSamples = 0;
	}
	while (numSamples > 0) {
		float own[64];
		const int32_t n = std::min<int32_t>(numSamples, 64);
		xia_.VOICE.renderRaw(ARGS, own, n);
		addRaw(buffer, own, n, amplitude, amplitudeIncrement);
		buffer += n;
		numSamples -= n;
	}
'''.replace('VOICE', voice).replace('ARGS', args) + s[b:]
(D / 'drum_synth.cpp').write_text(s)
