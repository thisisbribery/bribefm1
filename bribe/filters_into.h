// SPDX-License-Identifier: GPL-3.0-or-later
// The BROOG and BRUNO106 / BRASH101 filters (dsp/filter/broog, bruno106; the circuits' laws, their settings and their
// credits are there) as one pass on this machine: an engine's own floats through their level, the ladder, the voice's
// level and into the mix. The same sums, folded until few are left; two samples to a turn of the loop. After
// bribe_float_filter.h, which opens the filters' settings to read.
#pragma once
#include "dsp/drum_synth/broog.h"

namespace bribe_filter {

/// OUT: 1 l only, 2 both alike, 3 by gl and gr
template <int OUT>
[[gnu::always_inline]] inline void mixOut(int32_t* l, int32_t* r, int32_t i, float y, float gl, float gr) {
	if (OUT == 3) {
		l[i] += (int32_t)(y * gl);
		r[i] += (int32_t)(y * gr);
	}
	else {
		const int32_t v = (int32_t)y;
		l[i] += v;
		if (OUT == 2)
			r[i] += v;
	}
}

/// Whether broogInto() can take a block: not fading in from another filter
inline bool broogFits(const FilterSet& fs) { return fs.LPFOn && !fs.HPFOn && fs.lpfMode_ == FilterMode::BROOG && fs.lpfilter.broog.dryFade < 0.001f; }
inline bool sh101Fits(const FilterSet& fs) {
	return fs.LPFOn && !fs.HPFOn && fs.lpfMode_ == FilterMode::BRASH101 && fs.lpfilter.bruno106.dryFade < 0.001f;
}

/// A block through BROOG's ladder. s: the engine's samples (changed); level and amp move by their steps before every sample
/// (full scale: 2^31). FILTER MOD's octaves (drum_synth::broog::filterFm) are taken if this voice's engine left any
template <int OUT>
__attribute__((noinline)) void broogInto(BroogFilter& f, float* s, int32_t n, float level, float levelStep, float amp, float ampStep,
                                         float gl, float gr, int32_t* l, int32_t* r) {
	const float inv = 1.f / (float)n, top = f.top_, invTop = f.invTop_, off = 0.10f * invTop; // (kBias)
	const float dg = (f.to_.g - f.from_.g) * inv, dk = (f.to_.k - f.from_.k) * inv, di = (f.to_.inv - f.from_.inv) * inv;
	auto& mod = deluge::dsp::drum_synth::broog::filterFmHere();
	const float* const fm = mod.numSamples >= n ? mod.octaves.data() : nullptr;
	mod.numSamples = 0;
	if (levelStep != 0.f) { // (seldom)
		for (int32_t i = 0; i < n; i++)
			s[i] *= level += levelStep;
		level = 1.f;
	}
	level *= f.inGain_ * invTop, amp *= f.outGain_ * 2147483648.f, ampStep *= f.outGain_ * 2147483648.f;
	float u = f.l.u, s0 = f.l.s[0], s1 = f.l.s[1], s2 = f.l.s[2], s3 = f.l.s[3];
	{ // the mixer's hiss, on the first sample
		uint32_t& seed = f.seed_;
		seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
		const float kick = (float)(int32_t)seed * (2e-4f / 2147483648.f) * invTop;
		if (level > 0.f)
			s[0] += kick / level;
		else {
			for (int32_t i = 1; i < n; i++)
				s[i] = 0.f;
			s[0] = kick, level = 1.f;
		}
	}
	if (fm) { // the corner moves every sample: its gain and the Newton step's share one divide (modulated())
		float k = f.from_.k;
		const float w = f.w_;
		for (int32_t i = 0; i < n; i++) {
			k += dk;
			float e = fm[i];
			e = __builtin_fmaxf(__builtin_fminf(e, 15.f), -15.f);
			const int32_t whole = (int32_t)(e + 16.f) - 16;
			const float part = e - (float)whole;
			union {
				float f;
				int32_t i;
			} two{1.f + part * (0.69314718f + part * (0.2402265f + part * (0.05550411f + part * 0.009618129f)))};
			two.i += whole << 23;
			const float x = __builtin_fminf(w * two.f, 1.4f), x2 = x * x;
			const float num = x * (15.f - x2), den = (15.f - 6.f * x2) + num;
			const float num2 = num * num, den2 = den * den, den4 = den2 * den2, sum = den4 + k * (num2 * num2);
			const float one = 1.f / (den * sum), g = num * sum * one, step = den4 * den * one, g2 = g * g;
			const float fed = ((((s0 * g + s1) * g + s2) * g + s3) * (1.f - g) + g2 * g2 * u) * (k * invTop);
			const float a = __builtin_fmaxf(__builtin_fminf(s[i] * level + off - fed, 3.f), -3.f);
			const float t = a * ((1.f / 9.f) + (8.f / 3.f) / (3.f + a * a));
			u += (top * t - f.restBias_ - u) * step;
			float d = (u - s0) * g, o = d + s0;
			s0 = o + d;
			d = (o - s1) * g, o = d + s1, s1 = o + d;
			d = (o - s2) * g, o = d + s2, s2 = o + d;
			d = (o - s3) * g, o = d + s3, s3 = o + d;
			amp += ampStep;
			mixOut<OUT>(l, r, i, o * amp, gl, gr);
		}
	}
	else {
		const int32_t len = dg != 0.f || dk != 0.f || di != 0.f ? 8 : n;
		for (int32_t done = 0; done < n; done += len) {
			int32_t m = n - done < len ? n - done : len;
			const float mid = (float)done + 0.5f * (float)(m + 1);
			const float g = f.from_.g + dg * mid, k = f.from_.k + dk * mid, step = f.from_.inv + di * mid;
			const float h = 1.f - g, fed = k * h * invTop, gu = g / h; // (k g^4 u, inside the same nest)
			const float keep = 1.f - step, soft = step * top * (1.f / 9.f), knee = step * top * (8.f / 3.f), rest = step * f.restBias_;
			const auto one = [&](int32_t i) __attribute__((always_inline)) {
				const float a = __builtin_fmaxf(
				    __builtin_fminf(s[i] * level + off - ((((u * gu + s0) * g + s1) * g + s2) * g + s3) * fed, 3.f), -3.f);
				u = u * keep - rest + a * (soft + knee / (3.f + a * a));
				const float d0 = (u - s0) * g, y1 = d0 + s0;
				s0 = y1 + d0;
				const float d1 = (y1 - s1) * g, y2 = d1 + s1;
				s1 = y2 + d1;
				const float d2 = (y2 - s2) * g, y3 = d2 + s2;
				s2 = y3 + d2;
				const float d3 = (y3 - s3) * g, y4 = d3 + s3;
				s3 = y4 + d3;
				amp += ampStep;
				mixOut<OUT>(l, r, i, y4 * amp, gl, gr);
			};
			for (; m >= 2; m -= 2, s += 2, l += 2, r += 2) {
				one(0);
				one(1);
			}
			if (m)
				one(0), s++, l++, r++;
		}
	}
	f.l = {{s0, s1, s2, s3}, u};
	f.from_ = f.to_;
}

/// A block through BRASH101's filter (the IR3109 with the SH-101's loop: only what's fed back meets the clipper)
template <int OUT>
__attribute__((noinline)) void sh101Into(Bruno106Filter& f, float* s, int32_t n, float level, float levelStep, float amp,
                                         float ampStep, float gl, float gr, int32_t* l, int32_t* r) {
	const float inv = 1.f / (float)n, dg = (f.g1Target_ - f.g1_) * inv, dd = (f.invDenTarget_ - f.invDen_) * inv;
	const float out = f.outGain_ * bruno106::kOutGain * f.makeup_ * 2147483648.f;
	if (levelStep != 0.f) {
		for (int32_t i = 0; i < n; i++)
			s[i] *= level += levelStep;
		level = 1.f;
	}
	level *= f.inGain_ * bruno106::kDirectGain, amp *= out, ampStep *= out;
	const float noise = f.fixed_.noise * bruno106::kDirectGain * (1.f / 2147483648.f), kFb = f.fixed_.kFb;
	float s0 = f.l.s0 + 1e-20f, s1 = f.l.s1, s2 = f.l.s2, s3 = f.l.s3;
	uint32_t seed = f.l.seed ^ 0x80000000u; // (the same run of numbers, read as signed: -1 to 1 with no sum)
	const int32_t len = dg != 0.f || dd != 0.f ? bruno106::kParRun : n;
	for (int32_t done = 0; done < n; done += len) {
		int32_t m = n - done < len ? n - done : len;
		const float mid = (float)done + 0.5f * (float)(m + 1);
		const float g = f.g1_ + dg * mid, invDen = f.invDen_ + dd * mid, feed = (g - 1.f) * kFb;
		const float ota = f.fixed_.k * f.fixed_.invKFb * invDen, soft = ota * (1.f / 9.f), knee = ota * (8.f / 3.f);
		const float in = level * invDen, hiss = noise * invDen;
		const auto one = [&](int32_t i) __attribute__((always_inline)) {
			seed = seed * 196314165u + 907633515u;
			const float a = __builtin_fmaxf(__builtin_fminf((((s0 * g + s1) * g + s2) * g + s3) * feed, 3.f), -3.f);
			const float u = s[i] * in + (float)(int32_t)seed * hiss + a * (soft + knee / (3.f + a * a));
			const float d0 = (u - s0) * g, y1 = d0 + s0;
			s0 = y1 + d0;
			const float d1 = (y1 - s1) * g, y2 = d1 + s1;
			s1 = y2 + d1;
			const float d2 = (y2 - s2) * g, y3 = d2 + s2;
			s2 = y3 + d2;
			const float d3 = (y3 - s3) * g, y4 = d3 + s3;
			s3 = y4 + d3;
			amp += ampStep;
			mixOut<OUT>(l, r, i, y4 * amp, gl, gr);
		};
		for (; m >= 2; m -= 2, s += 2, l += 2, r += 2) {
			one(0);
			one(1);
		}
		if (m)
			one(0), s++, l++, r++;
	}
	f.l.s0 = s0, f.l.s1 = s1, f.l.s2 = s2, f.l.s3 = s3;
	f.l.seed = seed ^ 0x80000000u;
	f.g1_ = f.g1Target_, f.invDen_ = f.invDenTarget_;
}

/// coldLadder() for this set (coldLpf()), on into the mix through the voice's level: amp (moving by step before every
/// sample) of full scale. The same sums and the same drift of the cutoff
template <bool k24, bool kSat>
__attribute__((noinline)) void coldInto(LpLadderFilter& f, State& st, const float* in, int32_t n, float amp, float step, int32_t* out) {
	const float* const tt = tanhTable2();
	const float m = (float)f.moveability * k2m31;
	const float pr = (float)f.processedResonance * (1.f / 536870912.f);
	const float dtm = (float)f.divideByTotalMoveabilityAndProcessedResonance * (1.f / 1073741824.f), back = 4.f * k2m32 * pr * dtm;
	const float gain = f.morph > 0 ? dtm * (1.f + (float)f.morph * (2.f * k2m32) / dtm) : dtm;
	const float f1 = (float)f.lpf1Feedback * back, f2 = (float)f.lpf2Feedback * back,
	            f3 = (float)(k24 ? f.lpf3Feedback : f.divideBy1PlusTannedFrequency) * back,
	            f4 = (float)f.divideBy1PlusTannedFrequency * back;
	float s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
	float drift = (float)st.noise * k2m32;
	uint32_t j = jcong;
	amp *= 2.f, step *= 2.f; // (the ladder's << 1)
	for (; n > 0; n -= 8) {
		j = 69069u * j + 1234567u;
		drift += ((float)((int32_t)j >> 2) * (0.349f * k2m32) - drift) * (1.f / 16.f);
		const float nm = m + m * drift;
		const auto one = [&](int32_t i) __attribute__((always_inline)) {
			float t = k24 ? in[i] * gain - (s0 * f1 + s1 * f2 + s2 * f3 + s3 * f4) : in[i] * gain - (s0 * f1 + s1 * f2 + s2 * f3);
			if (kSat)
				t = tanh2(tt, t);
			float a = (t - s0) * nm, o = a + s0;
			s0 = o + a;
			a = (o - s1) * nm, o = a + s1;
			s1 = o + a;
			if (k24) {
				a = (o - s2) * nm, o = a + s2;
				s2 = o + a;
				a = (o - s3) * nm, o = a + s3;
				s3 = o + a;
			}
			else {
				a = (o - s2) * nm;
				const float b = a + s2;
				s2 = a + b;
				o = b * 2.f - o;
			}
			amp += step;
			out[i] += (int32_t)(o * amp);
		};
		int32_t left = n > 8 ? 8 : n;
		for (; left >= 2; left -= 2, in += 2, out += 2) {
			one(0);
			one(1);
		}
		if (left > 0)
			one(0);
	}
	jcong = j;
	st.noise = (int32_t)(drift * 4294967296.f);
	st.s[0] = s0, st.s[1] = s1, st.s[2] = s2, st.s[3] = s3;
}
inline void ladderInto(FilterSet& fs, State& st, const float* in, int32_t n, float amp, float step, int32_t* out) {
	LpLadderFilter& f = fs.lpfilter.ladder;
	const bool sat = f.morph > 0 || f.processedResonance > 510000000;
	if (fs.lpfMode_ == FilterMode::TRANSISTOR_24DB)
		sat ? coldInto<true, true>(f, st, in, n, amp, step, out) : coldInto<true, false>(f, st, in, n, amp, step, out);
	else
		sat ? coldInto<false, true>(f, st, in, n, amp, step, out) : coldInto<false, false>(f, st, in, n, amp, step, out);
}
/// A running sum (fm1::SawSums) through leanHpf()'s highpass, into x
__attribute__((noinline)) inline void sumHpf(HpLadderFilter& f, State& st, float v, float slope, const float* d, float* x, int32_t n) {
	const float m = (float)f.fc * k2m31;
	const float dtm = (float)f.divideByTotalMoveability * (32.f * k2m32);
	const float f3 = (float)f.hpfHPF3Feedback * (4.f * k2m32) * dtm, f1 = (float)f.hpfLPF1Feedback * (4.f * k2m32) * dtm;
	const float norm = (float)f.hpfDivideByProcessedResonance * (128.f * k2m32);
	float h1 = st.h[0], l1 = st.h[1], h3 = st.h[2], a = 0.f;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		v += slope, v += d[i];
		a = dtm * (v - lp(h1, v, m)) + (h3 * f3 + l1 * f1);
		lp(l1, a - lp(h3, a, m), m);
		x[i] = a * norm;
	};
	for (; n >= 2; n -= 2, d += 2, x += 2) {
		one(0);
		one(1);
	}
	if (n > 0)
		one(0);
	st.h[0] = h1, st.h[1] = l1, st.h[2] = h3;
	a = a > 2147483520.f ? 2147483520.f : a < -2147483648.f ? -2147483648.f : a;
	st.hpLast = (uint32_t)lshiftAndSaturate<2>((int32_t)a) + 2147483648u;
}
} // namespace bribe_filter
