#!/usr/bin/env python3
"""ULTRAKIK for the FM-1: its samples as floats (renderRaw), what no setting needs left out of each pass (the sine under a
wave that isn't one with no SUB, the sweep's sums once it's over), constant gains folded into one another, four samples to
a turn of each loop. The same maths, so the same sound to rounding. Run at the end of sync_engines.sh, once."""
from pathlib import Path

D = Path('bench/src_eng/dsp/drum_synth')


def swap(s, a, b, n=1):
    assert s.count(a) == n, (s.count(a), a)
    return s.replace(a, b)


h = (D / 'ultrakik.h').read_text()
if 'renderRaw' in h:
    raise SystemExit('ultrakik.h: done already')
h = swap(h, '''	void render(const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples);
''', '''	void render(const Settings& settings, uint32_t phaseIncrement, float sampleRate, int32_t* out, int32_t numSamples) {
		float own[64];
		while (numSamples > 0) {
			const int32_t n = numSamples < 64 ? numSamples : 64;
			renderRaw(settings, phaseIncrement, sampleRate, own, n);
			for (int32_t i = 0; i < n; i++) {
				out[i] = static_cast<int32_t>(own[i] * (2147483648.f / kFull));
			}
			out += n;
			numSamples -= n;
		}
	}
	/// The same as floats, to just under kFull: the scale the FM-1's voices take them at
	static constexpr float kFull = 4.f;
	void renderRaw(const Settings& settings, uint32_t phaseIncrement, float sampleRate, float* out, int32_t numSamples);
''')
(D / 'ultrakik.h').write_text(h)

s = (D / 'ultrakik.cpp').read_text()
s = swap(s, 'void Voice::render(const Settings& s, uint32_t phaseIncrement, float sr, int32_t* out, int32_t numSamples) {',
         'void Voice::renderRaw(const Settings& s, uint32_t phaseIncrement, float sr, float* out, int32_t numSamples) {')
s = swap(s, '		std::fill(out, out + numSamples, 0);\n		return;\n', '		std::fill(out, out + numSamples, 0.f);\n		return;\n')
s = swap(s, '			std::fill(out, out + numSamples, 0);\n			finished_ = true;', '			std::fill(out, out + numSamples, 0.f);\n			finished_ = true;')
s = swap(s, '''void Voice::renderRaw(''', '''namespace {

[[gnu::always_inline]] inline float least(float a, float b) {
	return __builtin_fminf(a, b);
}
[[gnu::always_inline]] inline float most(float a, float b) {
	return __builtin_fmaxf(a, b);
}
template <typename F>
[[gnu::always_inline]] inline void inFours(int32_t n, F one) {
	for (int32_t left = n >> 2; left > 0; left--) {
		one();
		one();
		one();
		one();
	}
	for (int32_t left = n & 3; left > 0; left--) {
		one();
	}
}
/// x times itself n times over
inline float power(float x, int32_t n) {
	float y = 1.f;
	for (; n > 0; n >>= 1) {
		if ((n & 1) != 0) {
			y *= x;
		}
		x *= x;
	}
	return y;
}
constexpr float kFromQ31 = 1.f / 2147483648.f;

/// sine_q31's sine but for its last bit: the high half of the product as it comes
[[gnu::always_inline]] inline int32_t wholeSine(uint32_t phase) {
	const int32_t* const at = &sine_q31::kTable[phase >> (32 - sine_q31::kBits)];
	const int32_t a = at[0];
	const int32_t way = static_cast<int32_t>((phase << sine_q31::kBits) >> 1);
	return a + static_cast<int32_t>((static_cast<int64_t>((at[1] - a) * 2) * way) >> 32);
}

/// The sine at each phase times the amp envelope, with kTwo in both places
template <bool kTwo>
[[gnu::noinline]] float sines(const uint32_t* phases, float* __restrict out, float* __restrict also, int32_t n,
                              float amp, float coef) {
	amp *= kFromQ31;
	inFours(n, [&]() __attribute__((always_inline)) {
		amp *= coef;
		const float x = static_cast<float>(wholeSine(*phases++)) * amp;
		*out++ = x;
		if (kTwo) {
			*also++ = x;
		}
	});
	return amp * 2147483648.f;
}
/// A triangle, or one rounded towards a sine
template <bool kRound>
[[gnu::noinline]] float triangles(const uint32_t* phases, float* __restrict out, int32_t n, float amp, float coef) {
	inFours(n, [&]() __attribute__((always_inline)) {
		amp *= coef;
		const uint32_t q = *phases++ - 0x40000000u;
		const uint32_t up = (static_cast<int32_t>(q) < 0) ? 0u - q : q;
		const float t = static_cast<float>(static_cast<int32_t>(0x40000000u - up)) * (1.f / 1073741824.f);
		*out++ = kRound ? t * (1.35f - 0.35f * t * t) * amp : t * amp;
	});
	return amp;
}
/// A saw, rising through zero at the start of the cycle, the jump half way, smoothed by a polyBLEP. before: the phase
/// ahead of the first
[[gnu::noinline]] float saws(uint32_t before, const uint32_t* phases, float* __restrict out, int32_t n, float amp,
                             float coef) {
	for (int32_t i = 0; i < n; i++) {
		const uint32_t phase = phases[i];
		const uint32_t inc = phase - before;
		before = phase;
		float y = static_cast<float>(static_cast<int32_t>(phase)) * kFromQ31;
		const uint32_t h = phase + 0x80000000u; // 0 at the jump
		if (h + inc < 2u * inc) {
			const float dt = static_cast<float>(inc) * (1.f / 4294967296.f);
			const float t = static_cast<float>(h) * (1.f / 4294967296.f);
			if (t < dt) {
				const float u = t / dt;
				y -= u + u - u * u - 1.f;
			}
			else if (t > 1.f - dt) {
				const float u = (t - 1.f) / dt;
				y -= u * u + u + u + 1.f;
			}
		}
		amp *= coef;
		out[i] = y * amp;
	}
	return amp;
}

} // namespace

void Voice::renderRaw(''')
a = s.index('		// Each stage runs over the chunk in its own pass:')
b = s.index('		// The click goes in after the drive, so it stays sharp')
s = s[:a] + r'''		// Each stage runs over the chunk in its own pass, its state and numbers in registers
		float body[kChunk];
		float sub[kChunk];
		float amp = amp_;
		uint32_t rng = rng_;
		const bool subbed = p.sub != 0.f;

		// Pitch: the phase at each sample
		uint32_t phases[kChunk];
		const uint32_t phaseWas = phase_;
		{
			uint32_t phase = phase_;
			uint32_t* to = phases;
			if (sweeping || bendStep != 0.f) {
				// The note, bent, swept down from above (the sums in the same order as ever: a sweep's rounding adds up in
				// the phase)
				float pitchEnv = pitchEnv_;
				float punchEnv = punchEnv_;
				const float base = p.baseInc;
				const float depth = p.depth;
				const float punchDepth = p.punchDepth;
				const float pitchCoef = p.pitchCoef;
				const float punchCoef = p.punchCoef;
				const float highest = p.maxInc;
				if (punchDepth * punchEnv > 2e-8f) {
					for (int32_t i = 0; i < n; i++) {
						phase += static_cast<uint32_t>(static_cast<int32_t>(
						    least(base * bendMul * (1.f + depth * pitchEnv) * (1.f + punchDepth * punchEnv), highest)));
						*to++ = phase;
						pitchEnv *= pitchCoef;
						punchEnv *= punchCoef;
						bendMul += bendStep;
					}
				}
				else {
					inFours(n, [&]() __attribute__((always_inline)) {
						phase += static_cast<uint32_t>(
						    static_cast<int32_t>(least(base * bendMul * (1.f + depth * pitchEnv), highest)));
						*to++ = phase;
						pitchEnv *= pitchCoef;
						bendMul += bendStep;
					});
					punchEnv *= power(punchCoef, n);
				}
				pitchEnv_ = pitchEnv;
				punchEnv_ = punchEnv;
				bendMul_ = bendMul;
			}
			else {
				const uint32_t step = static_cast<uint32_t>(static_cast<int32_t>(least(p.baseInc * bendMul, p.maxInc)));
				inFours(n, [&]() __attribute__((always_inline)) {
					phase += step;
					*to++ = phase;
				});
			}
			phase_ = phase;
		}
		// Oscillator and amp envelope: hold, then the decay. It sits before the folder and the drive, as a VCA into a
		// pedal: the more drive, the longer the body stays full
		{
			const int32_t held = static_cast<int32_t>(std::min(holdLeft_, static_cast<uint32_t>(n)));
			holdLeft_ -= static_cast<uint32_t>(held);
			for (int32_t part = 0; part < 2; part++) {
				const int32_t at = (part == 0) ? 0 : held;
				const int32_t count = (part == 0) ? held : n - held;
				const float coef = (part == 0) ? 1.f : p.ampCoef;
				if (count == 0) {
					continue;
				}
				const float ampWas = amp;
				switch (wave) {
				case Wave::ROUND:
					amp = triangles<true>(phases + at, body + at, count, ampWas, coef);
					break;
				case Wave::TRI:
					amp = triangles<false>(phases + at, body + at, count, ampWas, coef);
					break;
				case Wave::SAW:
					amp = saws((at == 0) ? phaseWas : phases[at - 1], phases + at, body + at, count, ampWas, coef);
					break;
				default:
					amp = (subbed ? sines<true> : sines<false>)(phases + at, body + at, sub + at, count, ampWas, coef);
					break;
				}
				if (subbed && wave != Wave::SINE) {
					sines<false>(phases + at, sub + at, nullptr, count, ampWas, coef);
				}
			}
		}

		if (folding) {
			const float gain = p.foldGain * 268435456.f;
			const float wet = p.foldMix * kFromQ31;
			const float dry = 1.f - p.foldMix;
			float* o = body;
			inFours(n, [&]() __attribute__((always_inline)) {
				const float x = *o;
				const uint32_t at = static_cast<uint32_t>(static_cast<int32_t>(x * gain)) << 4;
				*o++ = x * dry + wet * static_cast<float>(wholeSine(at));
			});
		}

		if (driven) {
			const float g = p.driveGain;
			const float wet = p.driveNorm * driveMix;
			const float dry = 1.f - driveMix;
			const float half = 0.5f * wet;
			const float most1 = 1.5f * wet;
			float* o = body;
			// cubicClip(), its level in its numbers
			const auto clipped = [&](float x) __attribute__((always_inline)) {
				x = most(least(x, 1.f), -1.f);
				return x * (most1 - half * x * x);
			};
			switch (driveType) {
			case DriveType::HARD:
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *o;
					*o++ = x * dry + most(least(x * g, 1.f), -1.f) * wet;
				});
				break;
			case DriveType::TUBE: {
				const float bias = p.tubeBias;
				const float offset = p.tubeOffset * wet;
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *o;
					*o++ = x * dry + clipped(x * g + bias) - offset;
				});
				break;
			}
			case DriveType::FUZZ:
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *o;
					const float u = x * g;
					*o++ = x * dry + most(least(u + 0.8f * __builtin_fabsf(u) - 0.4f, 1.f), -1.f) * wet;
				});
				break;
			default:
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *o;
					*o++ = x * dry + clipped(x * g);
				});
				break;
			}
		}

		if (gritty) {
			// Darkened noise riding on the driven body's peaks: the louder the body, the more it rattles, like a
			// speaker pushed past what it can take
			float gritLp = gritLp_ * p.grit;
			const float in = 0.6f * p.grit * kFromQ31;
			for (int32_t i = 0; i < n; i++) {
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				gritLp = gritLp * 0.4f + static_cast<float>(static_cast<int32_t>(rng)) * in;
				const float x = body[i];
				body[i] = x + gritLp * x * x;
			}
			gritLp_ = gritLp / p.grit;
		}

''' + s[b:]
# the click: its level in with its envelope
s = swap(s, '			float clickEnv = clickEnv_;\n', '			float clickEnv = clickEnv_ * p.clickLevel; // (clicking: the level isn\'t nothing)\n			const float clickCoef = p.clickCoef;\n')
s = swap(s, 'body[i] += p.clickLevel * clickEnv', 'body[i] += clickEnv', 4)
s = swap(s, 'clickEnv *= p.clickCoef;', 'clickEnv *= clickCoef;', 4)
s = swap(s, '			clickEnv_ = clickEnv;\n', '			clickEnv_ = clickEnv / p.clickLevel;\n')
s = swap(s, 'lp += p.clickLp * (noise(clickRng) - lp);', 'lp += clickLp * (noise(clickRng) - lp);')
s = swap(s, '				float lp = clickLpState_;\n', '				float lp = clickLpState_;\n				const float clickLp = p.clickLp;\n')
s = swap(s, 'hp += p.clickHp * (nz - hp);', 'hp += clickHp * (nz - hp);')
s = swap(s, '				float hp = clickHpState_;\n', '				float hp = clickHpState_;\n				const float clickHp = p.clickHp;\n')
# the last pass
a = s.index('			float dcIn = dcIn_;\n')
b = s.index('		amp_ = amp;\n\n		if (ending_) {')
s = s[:a] + r'''			const float bodyGain = p.bodyMix * p.outGain * kFull; // (never nothing)
			const float subGain = subbed ? p.sub * p.outGain * kFull : 0.f;
			const float coef = p.dcCoef;
			float dcIn = dcIn_ * bodyGain;
			float dcOut = dcOut_ * bodyGain;
			const float* in = body;
			float* to = out;
			const auto knee = [&](float y) __attribute__((always_inline)) {
				if (__builtin_expect(__builtin_fabsf(y) > kLevel * kFull, 0)) {
					const float z = (__builtin_fabsf(y) - kLevel * kFull) * (1.f / ((1.f - kLevel) * kFull));
					y = std::copysign(kLevel * kFull + (1.f - kLevel) * kFull * z / (1.f + z), y);
				}
				return least(y, 0.99999994f * kFull);
			};
			if (subbed) {
				const float* under = sub;
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *in++ * bodyGain;
					dcOut = x - dcIn + coef * dcOut;
					dcIn = x;
					*to++ = knee(dcOut + subGain * *under++);
				});
			}
			else {
				inFours(n, [&]() __attribute__((always_inline)) {
					const float x = *in++ * bodyGain;
					dcOut = x - dcIn + coef * dcOut;
					dcIn = x;
					*to++ = knee(dcOut);
				});
			}
			dcIn_ = dcIn / bodyGain;
			dcOut_ = dcOut / bodyGain;
		}
''' + s[b:]
s = swap(s, 'out[i] = static_cast<int32_t>(static_cast<float>(out[i]) * f);', 'out[i] *= f;')
s = s.replace('most1', 'whole')
(D / 'ultrakik.cpp').write_text(s)
