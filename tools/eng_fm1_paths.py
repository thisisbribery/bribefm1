#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After sync_engines.sh: the FM-1's own ways through BROPHET and BROOG, chosen at run time (eng_alt) so one build times
# both. The FM-1 runs an instruction at a time, so the fewest instructions win, not the A9's short dependency chains.
# eng_alt: 1 BROPHET filter, stage after stage (tick)   2 BROOG filter, the same   4 BROPHET oscillators edge to edge
from pathlib import Path
R = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp"
def sub(f, a, b, n=1):
    p = R / f; s = p.read_text(); assert s.count(a) == n, (f, a, s.count(a)); p.write_text(s.replace(a, b))
sub("filter/brophet.cpp", "namespace deluge::dsp::filter {\n", "constexpr uint32_t eng_alt = 15; ///< (all of them: the others are gone from the build)\nnamespace deluge::dsp::filter {\n")
sub("filter/brophet.cpp", """	const float d = d_, inGain = inGain_, outGain = outGain_, ceil = ceil_, invCeil = invCeil_, wet = wet_;
	State st = l;
	Par p;
""", """	const float d = d_, inGain = inGain_, outGain = outGain_, ceil = ceil_, invCeil = invCeil_, wet = wet_;
	if (eng_alt & 1u) { // tick()'s own steps, the frequency held for a run as above
		float bpf = l.bpf, lpf = l.lpf, nbpf = l.nbpf, nlpf = l.nlpf, sat = l.sat, dc = l.dc;
		q31_t* s = startSample;
		for (int32_t done = 0; done < n; done += len) {
			const int32_t m = std::min(len, n - done);
			const float f = coefsAt(from, stepF, stepFn, done, m).f;
			for (int32_t i = 0; i < m; i++, s += sampleIncrement) {
				float in = static_cast<float>(*s) * inGain;
				if constexpr (kDrive) {
					in = driveIn(in, ceil, invCeil, wet);
				}
				bpf += ((in - sat) - (bpf * d + lpf)) * f;
				lpf += bpf * f + 1.0e-7f;
				nbpf += ((lpf - nbpf) * d - nlpf) * f;
				nlpf += nbpf * f;
				const float yc = nlpf < -4.f ? -4.f : nlpf > 4.f ? 4.f : nlpf;
				sat = yc * (0.13335f - (0.13335f * 0.125f) * __builtin_fabsf(yc));
				const float out = nlpf - dc;
				dc += out * kDcCoef;
				*s = q31_from_float(out * outGain);
			}
		}
		l = {bpf, lpf, nbpf, nlpf, sat, dc};
		w_ = wTarget_;
		return;
	}
	State st = l;
	Par p;
""")
sub("filter/broog.cpp", "namespace deluge::dsp::filter {\n", "constexpr uint32_t eng_alt = 15; ///< (all of them: the others are gone from the build)\nnamespace deluge::dsp::filter {\n")
sub("filter/broog.cpp", """	if (run.fm == nullptr) {
		plainScalar(""", """	if (run.fm == nullptr && (eng_alt & 2u)) { // tick()'s own steps, the coefficients held for a run
		const int32_t len = moving(run) ? kRun : n;
		const float inGain = run.inGain, outGain = run.outGain, top = run.pair.top, invTop = run.pair.invTop,
		            restBias = run.pair.restBias;
		float u = st.u, s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
		q31_t* s = startSample;
		for (int32_t done = 0; done < n; done += len) {
			const int32_t m = std::min(len, n - done);
			const float mid = static_cast<float>(done) + 0.5f * static_cast<float>(m + 1);
			const float g = run.c.g + run.d.g * mid, k = run.c.k + run.d.k * mid, inv = run.c.inv + run.d.inv * mid;
			const float kh = k * (1.f - g) * invTop, q = k * (g * g) * (g * g) * invTop, off = kBias * invTop,
			            xGain = inGain * invTop, keep = 1.f - inv, tGain = inv * top, tOff = -inv * restBias;
			for (int32_t i = 0; i < m; i++, s += sampleIncrement) {
				float a = (static_cast<float>(*s) * xGain + off) - kh * (g * (g * (g * s0 + s1) + s2) + s3) - q * u;
				a = a < -3.f ? -3.f : a > 3.f ? 3.f : a;
				const float a2 = a * a;
				u = (keep * u + tOff) + tGain * (a * (27.f + a2) / (27.f + 9.f * a2));
				float e = (u - s0) * g, o = e + s0;
				s0 = o + e;
				e = (o - s1) * g, o = e + s1, s1 = o + e;
				e = (o - s2) * g, o = e + s2, s2 = o + e;
				e = (o - s3) * g, o = e + s3, s3 = o + e;
				*s = q31_from_float(o * outGain);
			}
		}
		st.u = u, st.s[0] = s0, st.s[1] = s1, st.s[2] = s2, st.s[3] = s3;
	}
	else if (run.fm == nullptr) {
		plainScalar(""")
f = "drum_synth/brophet.cpp"
sub(f, "namespace deluge::dsp::drum_synth::brophet {\n", "constexpr uint32_t eng_alt = 15; ///< (all of them: the others are gone from the build)\nnamespace deluge::dsp::drum_synth::brophet {\n")
sub(f, """	int32_t i = 0;
	while (true) {
		if (quad && i + 4 <= n) {""", """	int32_t i = 0;
	const bool segments = (eng_alt & 4u) && !fmPerSample && !pwPerSample && incAHeld < 0x80000000u && !ramps && dPwB == 0;
	while (segments && i < n) {
		// No edge for the next k samples: every part is then a straight line in the two phases
		uint32_t k = (nonZero(sawAA2A) || nonZero(pulseAA2A) || nonZero(sawAA2B) || nonZero(pulseAA2B)) ? 0u : static_cast<uint32_t>(n - i);
		auto until = [&](uint32_t distance, uint32_t inc) __attribute__((always_inline)) {
			if (k != 0u && distance < k * inc) { // (k inc: at most 128 steps, each below half a cycle: tested wide below)
				k = distance / inc;
			}
		};
		if (k != 0u) {
			const uint32_t most = std::max(incAHeld, runB ? incB : 0u);
			k = std::min(k, 0xFFFFFFFFu / most);
			until(0x7FFFFFFFu - pA, incAHeld);
			if (pulseA) {
				until(pwAHeld - pA - 1u, incAHeld);
			}
			if (runB) {
				until(0x7FFFFFFFu - pB, incB);
				if (pulseB) {
					until(pwBI - pB - 1u, incB);
				}
				if (triB) {
					until(0u - pB - 1u, incB);
				}
			}
		}
		if (k < 2u) {
			step1(i++);
			continue;
		}
		constexpr float kToF = 1.f / 2147483648.f;
		float c0 = pulseA ? mixA * kSignF[notBelow(pA, pwAHeld)] : 0.f, cB = 0.f;
		const float cA = sawLevelA * kToF;
		if (runB) {
			float b0 = sawB, b1 = sawB;
			if (pulseB) {
				b0 -= 0.5f - 0.5f * kSignF[notBelow(pB, pwBI)];
			}
			if (triB) {
				const float sign = kSignF[static_cast<int32_t>(pB) >= 0];
				b0 -= 0.5f + sign * halfFB;
				b1 += sign;
			}
			c0 += mixerB * b0;
			cB = mixerB * b1 * kToF;
		}
		float* to = out + i;
		float* const end = to + k;
		float last = eqLast;
		if (cB != 0.f) {
			do {
				pA += incAHeld, pB += incB;
				const float eq = (c0 + static_cast<float>(static_cast<int32_t>(pA)) * cA) + static_cast<float>(static_cast<int32_t>(pB)) * cB;
				*to++ = (eq + -0.171f * last) - dc;
				last = eq;
			} while (to != end);
		}
		else {
			do {
				pA += incAHeld;
				const float eq = c0 + static_cast<float>(static_cast<int32_t>(pA)) * cA;
				*to++ = (eq + -0.171f * last) - dc;
				last = eq;
			} while (to != end);
			if (runB) {
				pB += k * incB;
			}
		}
		eqLast = last;
		if (noiseOn) {
			for (to = out + i; to != end; to++) {
				noise = nextNoise(noise);
				*to += mixerNoise * (-0.5f + static_cast<float>(noise & 1u));
			}
		}
		i += static_cast<int32_t>(k);
	}
	while (true) {
		if (quad && i + 4 <= n) {""")
# every sound check starts from the same random numbers, here and on the Mac
import re
p = R / "drum_synth/drum_synth.cpp"; s = p.read_text()
s, n = re.subn(r"static uint32_t seed = (0x[0-9A-F]+);", r"static uint32_t seed = \1;\n\t\tif (eng_reseed) {\n\t\t\tseed = \1;\n\t\t}", s); assert n == 4
s = s.replace("extern const int16_t sineWaveSmall[];", "extern bool eng_reseed;\nextern const int16_t sineWaveSmall[];", 1); p.write_text(s)
# eng_alt 8: with Poly Mod (or a pulse width on the move) the straight stretches a sample at a time; an edge goes to step1
sub(f, """	while (true) {
		if (quad && i + 4 <= n) {""", """	const bool lean = (eng_alt & 8u) && !segments && !ramps && dPwB == 0 && runB && incAHeld < 0x80000000u;
	while (lean && i < n) {
		if (nonZero(sawAA2A) || nonZero(pulseAA2A) || nonZero(sawAA2B) || nonZero(pulseAA2B)) {
			step1(i++);
			continue;
		}
		constexpr float kToF = 1.f / 2147483648.f;
		const float cA = sawLevelA * kToF;
		uint32_t a = pA, b = pB, inc = incAHeld, pw = pwAHeld;
		float last = eqLast;
		const int32_t start = i;
		for (; i < n; i++) {
			const uint32_t nb = b + incB;
			if (static_cast<int32_t>(nb) < static_cast<int32_t>(b)) {
				break;
			}
			const float ph = static_cast<float>(static_cast<int32_t>(nb)) * kToF;
			const float saw = sawB * (ph + 1.f);
			float pt = 0.f;
			if (pulseB) {
				if (nb - pwBI - 1u < incB - 1u) {
					break;
				}
				pt = static_cast<int32_t>(nb) >= static_cast<int32_t>(pwBI) ? 0.f : 1.f;
			}
			if (triB) {
				if (nb - 1u < incB - 1u) {
					break;
				}
				const float t = halfFB - ph;
				pt += static_cast<int32_t>(nb) >= 0 ? 0.5f + t : 0.5f - t;
			}
			const float pm = polymodB * (saw + pt) + polymodEnv;
			if (fmPerSample) {
				float fr = v.oscillatorA_F * (1.f + fmPm * pm);
				fr = fr < 0.f ? 0.f : fr;
				if (fr >= 1.f) {
					break;
				}
				inc = static_cast<uint32_t>(static_cast<int32_t>(fr * 2147483648.f));
				inc = inc ? inc : 1u;
			}
			const uint32_t na = a + inc;
			if (static_cast<int32_t>(na) < static_cast<int32_t>(a)) {
				break;
			}
			float eq = 0.f;
			if (pulseA) {
				if (pwPerSample) {
					float w = pwA + pwPm * pm;
					w = w < -1.f ? -1.f : w > 0.99999994f ? 0.99999994f : w;
					pw = static_cast<uint32_t>(static_cast<int32_t>(w * 2147483648.f));
				}
				if (na - pw - 1u < inc - 1u) {
					break;
				}
				eq = static_cast<int32_t>(na) >= static_cast<int32_t>(pw) ? mixA : -mixA;
			}
			eq = (eq + static_cast<float>(static_cast<int32_t>(na)) * cA) + mixerB * (saw - pt);
			out[i] = (eq + -0.171f * last) - dc;
			last = eq, a = na, b = nb;
		}
		pA = a, pB = b, eqLast = last;
		if (noiseOn) {
			for (int32_t k = start; k < i; k++) {
				noise = nextNoise(noise);
				out[k] += mixerNoise * (-0.5f + static_cast<float>(noise & 1u));
			}
		}
		if (i < n) {
			step1(i++);
		}
	}
	while (true) {
		if (quad && i + 4 <= n) {""")
