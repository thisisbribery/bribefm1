// SPDX-License-Identifier: GPL-3.0-only
// The Deluge's row filters (dsp/filter: the transistor ladders 12 / 24 / 24 DRIVE, the SVF band / notch, the HP ladder)
// with their per-sample loops in float, for a kit row voice on the FM-1. Their configuration is the Deluge's own
// (FilterSet::setConfig, run as is on the q31 values once a block): only the sample loops are rewritten, the same
// sums in the same order, at the same scale (a q31's value as a float). The analog noise on the ladder's cutoff and the
// tanh tables stay integer and the same, so a render matches the Deluge's but for float rounding
// (harness/fm1filter/null.cpp measures how close).
#pragma once
#define private public // (the Deluge's filters keep their coefficients private; nothing here changes them)
#include "dsp/filter/filter_set.h"
#undef private

#if defined(BRIBE_FM1) && !defined(__APPLE__)
#define BRIBE_FILTER_BIG __attribute__((section(".pool"))) // (the FM-1's spare RAM, as bribe_voice.cpp's BIG)
#else
#define BRIBE_FILTER_BIG
#endif

namespace bribe_filter {
using namespace deluge::dsp::filter;

constexpr float k2m31 = 1.f / 2147483648.f;
constexpr float k2m32 = 1.f / 4294967296.f;

/// A float filter's memory, per voice (all zeroes is its reset state, as the Deluge's)
struct State {
	float s[4];      ///< ladder stages (LP), or HPF1, LPF1, HPF3 (HP)
	int32_t noise;   ///< the ladder's lowpassed noise, as the Deluge's noiseLastValue
	float low, band; ///< SVF
	float h[3];      ///< HP ladder: HPF1, LPF1, HPF3
	uint32_t hpLast; ///< HP ladder's anti-aliased tanh memory
};

[[gnu::always_inline]] inline float tanhU(float x, uint32_t s) { // getTanHUnknown, through the integer table
	const float c = x > 2147483520.f ? 2147483520.f : x < -2147483648.f ? -2147483648.f : x;
	return (float)getTanHUnknown((int32_t)c, s);
}
[[gnu::always_inline]] inline float lp(float& mem, float x, float m) { // BasicFilterComponent::doFilter
	const float a = (x - mem) * m;
	const float b = a + mem;
	mem = b + a;
	return b;
}
[[gnu::always_inline]] inline float apf(float& mem, float x, float m) { // BasicFilterComponent::doAPF
	const float a = (x - mem) * m;
	const float b = a + mem;
	mem = a + b;
	return b * 2.f - x;
}
[[gnu::always_inline]] inline float noisyM(int32_t& nlv, float m) { // the ladder's cutoff with its slow noise
	const int32_t noise = getNoise() >> 2;
	nlv += (noise - nlv) >> 7;
	return m + m * ((float)nlv * k2m32);
}

/// The low-pass ladder. x: a block, in place
inline void ladder(LpLadderFilter& f, State& st, float* x, int32_t n) {
	const float m = (float)f.moveability * k2m31;
	const float pr = (float)f.processedResonance * (1.f / 536870912.f); // (fs * pr) >> 32 << 3
	const float dtm = (float)f.divideByTotalMoveabilityAndProcessedResonance * (1.f / 1073741824.f); // >> 32 << 2
	const float morph2 = (float)f.morph * (2.f * k2m32);
	const bool sat = f.morph > 0 || f.processedResonance > 510000000;
	float s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
	int32_t nlv = st.noise;
	if (f.lpfMode == FilterMode::TRANSISTOR_12DB) {
		const float f1 = (float)f.lpf1Feedback * (4.f * k2m32), f2 = (float)f.lpf2Feedback * (4.f * k2m32),
		            f3 = (float)f.divideBy1PlusTannedFrequency * (4.f * k2m32);
		for (int32_t i = 0; i < n; i++) {
			const float nm = noisyM(nlv, m);
			const float fs = s0 * f1 + s1 * f2 + s2 * f3;
			float t = (x[i] - fs * pr) * dtm;
			if (sat)
				t = tanhU(t + x[i] * morph2, 2);
			x[i] = apf(s2, lp(s1, lp(s0, t, nm), nm), nm) * 2.f;
		}
	}
	else {
		const float f1 = (float)f.lpf1Feedback * (4.f * k2m32), f2 = (float)f.lpf2Feedback * (4.f * k2m32),
		            f3 = (float)f.lpf3Feedback * (4.f * k2m32),
		            f4 = (float)f.divideBy1PlusTannedFrequency * (4.f * k2m32);
		if (f.lpfMode == FilterMode::TRANSISTOR_24DB) {
			for (int32_t i = 0; i < n; i++) {
				const float nm = noisyM(nlv, m);
				const float fs = s0 * f1 + s1 * f2 + s2 * f3 + s3 * f4;
				float t = (x[i] - fs * pr) * dtm;
				if (sat)
					t = tanhU(t + x[i] * morph2, 2);
				x[i] = lp(s3, lp(s2, lp(s1, lp(s0, t, nm), nm), nm), nm) * 2.f;
			}
		}
		else { // 24 DRIVE: saturated feedback, the output through tanh, and twice a sample when oversampling
			const int passes = f.doOversampling ? 2 : 1;
			for (int32_t i = 0; i < n; i++) {
				float d = 0;
				for (int p = 0; p < passes; p++) {
					const float nm = noisyM(nlv, m);
					const float fs = tanhU(s0 * f1 + s1 * f2 + s2 * f3 + s3 * f4, 7);
					float t = (x[i] - fs * pr) * dtm;
					if (sat)
						t = tanhU(t + x[i] * morph2, 2);
					d = lp(s3, lp(s2, lp(s1, lp(s0, t, nm), nm), nm), nm) * 2.f;
				}
				x[i] = tanhU(d, 4);
			}
		}
	}
	st.s[0] = s0, st.s[1] = s1, st.s[2] = s2, st.s[3] = s3;
	st.noise = nlv;
}

/// The cold ladders (12 / 24 dB, no saturation: resonance <= 510000000 and no morph, which is nearly always), fused
/// with the voice's level ramp on its input: in (the oscillator, q31) * (amp += step) -> out.
/// The analog noise on the cutoff moves every 8 samples here, by 1/16 of a noise scaled to 0.349: the same depth
/// (variance) and the same speed (128 samples) as the Deluge's every-sample 1/128, so the same drift; only its
/// sample-to-sample fine grain (which the lowpass removes) differs. Returns false when it can't (then use ladder())
/// getTanHUnknown(x, 2) with the same table, in float: x a q31's value; the same result to float rounding
inline const float* tanhTable2() {
	BRIBE_FILTER_BIG static float t[258];
	static bool made;
	if (!made) {
		for (int i = 0; i < 257; i++)
			t[i] = (float)tanHSmall[i] * 4096.f; // (table x 65536 >> (2 + 2))
		t[257] = t[256];
		made = true;
	}
	return t;
}
[[gnu::always_inline]] inline float tanh2(const float* t, float x) {
	float pos = x * (1.f / 4194304.f) + 128.f; // (x << 2) + 2^31, its top 8 bits and the 16 under them
	pos = __builtin_fmaxf(__builtin_fminf(pos, 255.99998f), 0.f);
	const int32_t i = (int32_t)pos;
	const float frac = pos - (float)i;
	return t[i] + (t[i + 1] - t[i]) * frac;
}

/// (Everything into the first stage has dtm multiplied in already. Two samples to a turn: a turn costs 7 cycles)
template <bool k24, bool kSat, int kStride>
__attribute__((noinline)) void coldLadder(LpLadderFilter& f, State& st, const float* in, float* out, int32_t n, float amp, float step) {
	const float* const tt = tanhTable2();
	const float m = (float)f.moveability * k2m31;
	const float pr = (float)f.processedResonance * (1.f / 536870912.f);
	const float dtm = (float)f.divideByTotalMoveabilityAndProcessedResonance * (1.f / 1073741824.f), back = 4.f * k2m32 * pr * dtm;
	const float morph = f.morph > 0 ? 1.f + (float)f.morph * (2.f * k2m32) / dtm : 1.f; // (x * dtm + x * morph)
	const float f1 = (float)f.lpf1Feedback * back, f2 = (float)f.lpf2Feedback * back,
	            f3 = (float)(k24 ? f.lpf3Feedback : f.divideBy1PlusTannedFrequency) * back,
	            f4 = (float)f.divideBy1PlusTannedFrequency * back;
	float s0 = st.s[0], s1 = st.s[1], s2 = st.s[2], s3 = st.s[3];
	float drift = (float)st.noise * k2m32; // (the noise as a fraction, here)
	uint32_t j = jcong;
	amp *= dtm * morph, step *= dtm * morph;
	for (; n > 0; n -= 8) {
		j = 69069u * j + 1234567u;
		drift += ((float)((int32_t)j >> 2) * (0.349f * k2m32) - drift) * (1.f / 16.f);
		const float nm = m + m * drift;
		const auto one = [&](int32_t i) __attribute__((always_inline)) {
			amp += step;
			float t = k24 ? in[i] * amp - (s0 * f1 + s1 * f2 + s2 * f3 + s3 * f4) : in[i] * amp - (s0 * f1 + s1 * f2 + s2 * f3);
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
			else { // the third stage is an all-pass
				a = (o - s2) * nm;
				const float b = a + s2;
				s2 = a + b;
				o = b * 2.f - o;
			}
			out[i * kStride] = o + o; // (the ladder's << 1)
		};
		int32_t left = n > 8 ? 8 : n;
		for (; left >= 2; left -= 2, in += 2, out += 2 * kStride) {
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
/// Whether coldLadder() does this filter set as it is (LPF a cold ladder, no HPF, not fading in)
inline bool coldLpf(const FilterSet& fs) {
	return fs.LPFOn && (fs.lpfMode_ == FilterMode::TRANSISTOR_24DB || fs.lpfMode_ == FilterMode::TRANSISTOR_12DB)
	       && fs.lpfilter.ladder.dryFade < 0.001f;
}
inline bool coldLadderFits(const FilterSet& fs) { return !fs.HPFOn && coldLpf(fs); }
/// coldLadder() for this set (coldLadderFits)
template <int kStride = 1>
inline void leanLadder(FilterSet& fs, State& st, const float* in, float* out, int32_t n, float amp, float step) {
	LpLadderFilter& f = fs.lpfilter.ladder;
	const bool sat = f.morph > 0 || f.processedResonance > 510000000;
	if (fs.lpfMode_ == FilterMode::TRANSISTOR_24DB)
		sat ? coldLadder<true, true, kStride>(f, st, in, out, n, amp, step) : coldLadder<true, false, kStride>(f, st, in, out, n, amp, step);
	else
		sat ? coldLadder<false, true, kStride>(f, st, in, out, n, amp, step) : coldLadder<false, false, kStride>(f, st, in, out, n, amp, step);
}

/// The SVF (band / notch: the morph's mix of low, band and high)
inline void svf(SVFilter& f, float& lowS, float& bandS, float* x, int32_t n) {
	const float fc2 = (float)f.fc * (2.f * k2m32), q2 = (float)f.q * (2.f * k2m32), in = (float)f.in * k2m32;
	const float cl = (float)f.c_low * (3.f * k2m32), ch = (float)f.c_high * (3.f * k2m32),
	            cb = f.band_mode ? (float)f.c_band * (3.f * k2m32) : 0.f;
	float low = lowS, band = bandS;
	for (int32_t i = 0; i < n; i++) {
		const float input = x[i] * in;
		low = low + band * fc2;
		float high = input - low - band * q2;
		band = high * fc2 + band;
		band = tanhU(band, 3);
		const float lowi = low, highi = high, bandi = band;
		low = low + band * fc2;
		high = input - low - band * q2;
		band = high * fc2 + band;
		x[i] = (lowi + low) * cl + (highi + high) * ch + (bandi + band) * cb;
		band = tanhU(band, 3);
	}
	lowS = low, bandS = band;
}

/// The HP ladder
inline void hpLadder(HpLadderFilter& f, State& st, float* x, int32_t n) {
	const float fc = (float)f.fc * k2m31; // (lp: (x - mem) * fc >> 32 << 1)
	const float morph16 = (float)f.morph_ * (16.f * k2m32) * k2m31; // (temp_fc = fc + (input << 4) * morph >> 32)
	const float lowerLimit = -(float)(ONE_Q31 >> 8) * k2m31;
	const float f3 = (float)f.hpfHPF3Feedback * (4.f * k2m32), f1 = (float)f.hpfLPF1Feedback * (4.f * k2m32);
	const float dtm = (float)f.divideByTotalMoveability * (32.f * k2m32);
	const float norm = (float)f.hpfDivideByProcessedResonance * (128.f * k2m32);
	const int32_t pr = f.hpfProcessedResonance;
	float h1 = st.h[0], l1 = st.h[1], h3 = st.h[2];
	uint32_t last = st.hpLast;
	for (int32_t i = 0; i < n; i++) {
		const float input = x[i];
		float m = fc + input * morph16;
		m = m < lowerLimit ? lowerLimit : m;
		const float first = input - lp(h1, input, m);
		const float fb = h3 * f3 + l1 * f1;
		float a = dtm * (first + fb);
		if (pr > 900000000) {
			const float c = a > 2147483520.f ? 2147483520.f : a < -2147483648.f ? -2147483648.f : a;
			a = (float)getTanHAntialiased((int32_t)c, &last, 1);
		}
		else {
			const float c = a > 2147483520.f ? 2147483520.f : a < -2147483648.f ? -2147483648.f : a;
			last = (uint32_t)lshiftAndSaturate<2>((int32_t)c) + 2147483648u;
			if (pr > 750000000)
				a = tanhU(a, 2);
		}
		lp(l1, a - lp(h3, a, m), m);
		x[i] = a * norm;
	}
	st.h[0] = h1, st.h[1] = l1, st.h[2] = h3;
	st.hpLast = last;
}

/// hpLadder() with none of its rare parts: resonance <= 750000000 (no tanh), no morph. The same sums
inline bool leanHpfFitsHere(const FilterSet& fs) {
	const HpLadderFilter& f = fs.hpfilter.ladder;
	return fs.hpfMode_ == FilterMode::HPLADDER && f.dryFade < 0.001f && f.hpfProcessedResonance <= 750000000 && f.morph_ == 0;
}
inline bool leanHpfFits(const FilterSet& fs) { return fs.routing_ == FilterRoute::HIGH_TO_LOW && leanHpfFitsHere(fs); }
__attribute__((noinline)) inline void leanHpf(HpLadderFilter& f, State& st, float* x, int32_t n) {
	const float m = (float)f.fc * k2m31;
	const float dtm = (float)f.divideByTotalMoveability * (32.f * k2m32);
	const float f3 = (float)f.hpfHPF3Feedback * (4.f * k2m32) * dtm, f1 = (float)f.hpfLPF1Feedback * (4.f * k2m32) * dtm;
	const float norm = (float)f.hpfDivideByProcessedResonance * (128.f * k2m32);
	float h1 = st.h[0], l1 = st.h[1], h3 = st.h[2], a = 0.f;
	for (int32_t i = 0; i < n; i++) {
		const float input = x[i];
		a = dtm * (input - lp(h1, input, m)) + (h3 * f3 + l1 * f1);
		lp(l1, a - lp(h3, a, m), m);
		x[i] = a * norm;
	}
	st.h[0] = h1, st.h[1] = l1, st.h[2] = h3;
	a = a > 2147483520.f ? 2147483520.f : a < -2147483648.f ? -2147483648.f : a;
	st.hpLast = (uint32_t)lshiftAndSaturate<2>((int32_t)a) + 2147483648u;
}

/// A filter turned on fades in from dry over ~500 samples (Filter::filterMono, updateBlend: its own dryFade)
template <class F, class R> inline void faded(F& filter, float* x, int32_t n, float* dry, R run) {
	if (filter.dryFade < 0.001f) {
		run(x);
		return;
	}
	for (int32_t i = 0; i < n; i++)
		dry[i] = x[i];
	run(x);
	float fade = filter.dryFade;
	for (int32_t i = 0; i < n; i++) {
		x[i] = x[i] * (1.f - fade) + dry[i] * fade;
		fade *= 0.99f;
	}
	filter.dryFade = fade;
}

/// FilterSet::renderLong for one mono voice, after its setConfig, on floats. No voice FEEDBACK loop (a kit row has none
/// on the FM-1). Routing: HPF then LPF, LPF then HPF, or both in parallel
inline void render(FilterSet& fs, State& st, float* x, int32_t n, float* scratch, float* dry) {
	auto lpf = [&](float* b) {
		if (!fs.LPFOn)
			return;
		if (coldLpf(fs)) {
			leanLadder(fs, st, b, b, n, 1.f, 0.f);
			return;
		}
		if (fs.lpfMode_ == FilterMode::SVF_BAND || fs.lpfMode_ == FilterMode::SVF_NOTCH)
			faded(fs.lpfilter.svf, b, n, dry, [&](float* y) { svf(fs.lpfilter.svf, st.low, st.band, y, n); });
		else if (fs.lpfMode_ <= FilterMode::TRANSISTOR_24DB_DRIVE) // (the engine filters are not here)
			faded(fs.lpfilter.ladder, b, n, dry, [&](float* y) { ladder(fs.lpfilter.ladder, st, y, n); });
	};
	auto hpf = [&](float* b) {
		if (!fs.HPFOn)
			return;
		if (leanHpfFitsHere(fs)) {
			leanHpf(fs.hpfilter.ladder, st, b, n);
			return;
		}
		if (fs.hpfMode_ == FilterMode::HPLADDER)
			faded(fs.hpfilter.ladder, b, n, dry, [&](float* y) { hpLadder(fs.hpfilter.ladder, st, y, n); });
		else if (fs.hpfMode_ == FilterMode::SVF_BAND || fs.hpfMode_ == FilterMode::SVF_NOTCH)
			faded(fs.hpfilter.svf, b, n, dry, [&](float* y) { svf(fs.hpfilter.svf, st.h[0], st.h[1], y, n); });
	};
	switch (fs.routing_) {
	case FilterRoute::HIGH_TO_LOW:
		hpf(x);
		lpf(x);
		break;
	case FilterRoute::LOW_TO_HIGH:
		lpf(x);
		hpf(x);
		break;
	case FilterRoute::PARALLEL:
		for (int32_t i = 0; i < n; i++)
			scratch[i] = x[i];
		hpf(scratch);
		lpf(x);
		for (int32_t i = 0; i < n; i++)
			x[i] += scratch[i];
		break;
	}
}
} // namespace bribe_filter
