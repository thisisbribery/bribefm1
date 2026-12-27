#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_settings.py: fewer passes over a synth engine's block. eng_raw: where the caller wants an engine's own
# samples (floats, before their level), so that the level, the filter and the mix go in one loop there instead of through
# q31 and back twice. And BROPHET's filter as such a loop (BrophetFilter::into). The same sums in another order.
from pathlib import Path
R = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp"
def sub(f, a, b, n=1):
    p = R / f; s = p.read_text(); assert s.count(a) == n, (f, a, s.count(a)); p.write_text(s.replace(a, b))
C, H = "drum_synth/drum_synth.cpp", "filter/brophet.h"
sub(C, "extern bool eng_reseed;\n", "extern bool eng_reseed;\nextern float* eng_raw; ///< the caller takes the next block as it comes from the engine (set to null once it's there)\n")
sub(C, "void addFloatChunk(int32_t* out, const float* chunk, int32_t n, int32_t& amplitude, int32_t amplitudeIncrement) {\n	int32_t i = 0;\n",
    """void addFloatChunk(int32_t* out, const float* chunk, int32_t n, int32_t& amplitude, int32_t amplitudeIncrement) {
	int32_t i = 0;
	for (; i + 4 <= n; i += 4, out += 4, chunk += 4) { // (one at a time here, four to a turn of the loop)
		for (int32_t k = 0; k < 4; k++) {
			amplitude += amplitudeIncrement;
			out[k] = add_saturate(out[k], (int32_t)(chunk[k] * static_cast<float>(amplitude)));
		}
	}
	for (; i < n; i++) {
		amplitude += amplitudeIncrement;
		*out = add_saturate(*out, (int32_t)(*chunk++ * static_cast<float>(amplitude)));
		out++;
	}
	return;
""")
raw = "	if (float* const to = eng_raw; to != nullptr && numSamples <= 64) {\n		eng_raw = nullptr;\n		%s\n		return;\n	}\n"
def before(at, mark, call):
    p = R / C; s = p.read_text(); a = s.index(at); b = s.index(mark, a); p.write_text(s[:b] + raw % call + s[b:])
loop = "	while (remaining > 0) {\n"
before("void Voice::renderBrophet(", loop, "brophet::render(xia_.brophet, s, pitch, env, to, numSamples);")
before("void Voice::renderBroog(", loop, "broog::render(xia_.broog, s, basePhaseIncrement, to, numSamples, fmOut);\n		if (fmOut != nullptr) {\n			fm.numSamples = numSamples;\n		}")
before("void Voice::renderBrash101(", loop, "brash101::render(xia_.brash101, s, basePhaseIncrement, to, numSamples);")
sub(H, "	/// Coefficients for one sample: the stages'", """	/// Whether into() can take a block: no drive, and no fade in from another filter
	[[nodiscard]] bool plain() const { return !(wet_ > 0.f) && dryFade < 0.001f; }
	/// A block of an engine's floats through their level, tick() and the voice's level into the mix, in one pass. OUT: 1 l
	/// only, 2 both alike, 3 by gl and gr. level and amp move by their steps every sample, before it (full scale: 2^31)
	template <int OUT>
	void into(const float* s, int32_t n, float level, float levelStep, float amp, float ampStep, float gl, float gr, int32_t* outL,
	          int32_t* outR) {
		const Coefs from = coefsForNoFlags(w_), to = coefsForNoFlags(wTarget_);
		const float stepF = (to.f - from.f) / static_cast<float>(n), d = d_, scale = outGain_ * 2147483648.f;
		const int32_t len = stepF != 0.f ? 8 : n; // (kRun)
		level *= inGain_, levelStep *= inGain_, amp *= scale, ampStep *= scale;
		float bpf = l.bpf, lpf = l.lpf, nbpf = l.nbpf, nlpf = l.nlpf, sat = l.sat, dc = l.dc;
		for (int32_t done = 0; done < n; done += len) {
			int32_t m = n - done < len ? n - done : len;
			const float f = from.f + stepF * (static_cast<float>(done) + 0.5f * static_cast<float>(m + 1));
			const auto one = [&](int32_t i) __attribute__((always_inline)) {
				level += levelStep;
				bpf += ((s[i] * level - sat) - (bpf * d + lpf)) * f;
				lpf += bpf * f + 1.0e-7f;
				nbpf += ((lpf - nbpf) * d - nlpf) * f;
				nlpf += nbpf * f;
				const float yc = __builtin_fmaxf(__builtin_fminf(nlpf, 4.f), -4.f);
				sat = yc * (0.13335f - (0.13335f * 0.125f) * __builtin_fabsf(yc));
				const float y = nlpf - dc;
				dc += y * kDcCoef;
				amp += ampStep;
				const float v = y * amp;
				if (OUT == 3) {
					outL[i] += static_cast<int32_t>(v * gl);
					outR[i] += static_cast<int32_t>(v * gr);
				}
				else {
					const int32_t x = static_cast<int32_t>(v);
					outL[i] += x;
					if (OUT == 2) {
						outR[i] += x;
					}
				}
			};
			for (; m >= 2; m -= 2, s += 2, outL += 2, outR += 2) {
				one(0);
				one(1);
			}
			if (m > 0) {
				one(0);
				s++, outL++, outR++;
			}
		}
		l = {bpf, lpf, nbpf, nlpf, sat, dc};
		w_ = wTarget_;
	}

	/// Coefficients for one sample: the stages'""")
