// SPDX-License-Identifier: GPL-3.0-only
// Sawtooths and rectangles as what they're made of: one slope for all of them together, and a few numbers at each edge.
// Away from its edges a sawtooth is a straight line and a rectangle is flat, so a block of any number of them is one
// running sum; an edge is its jump and the band-limiting (the polyBLEP) of the two samples either side of it, written as
// differences into d[]. So a sample costs the same for three oscillators as for one, and an edge costs about 100 cycles
// where the test for one cost every sample of every oscillator that. The same sums as the engines' own, in another order.
#pragma once
#include <cstdint>

namespace fm1 {

constexpr float kCycle = 1.f / 4294967296.f;

struct Edges {
	static constexpr int32_t kMax = 64, kBefore = 1, kAfter = 4;
	float d[kBefore + kMax + kAfter]; ///< d[kBefore + i]: what the sum moves by at sample i, on top of the slope
	float at;                         ///< the sum at the sample before the block
	float slope;
	[[gnu::always_inline]] inline void clear(int32_t n) {
		for (int32_t i = 0; i < kBefore + n + kAfter; i++) {
			d[i] = 0.f;
		}
		at = slope = 0.f;
	}

	/// Every edge in reach of the block: f(i, a), i the first sample after it (-1 the one before the block), a how far past
	/// it that is, in samples (0 to 1). q: the phase since the edge, at the sample before the block. inc below 2^29
	template <class F>
	[[gnu::always_inline]] static inline void each(uint32_t q, uint32_t inc, float invInc, int32_t n, F f) {
		int32_t i = -1;
		if (q < inc) {
			f(i, static_cast<float>(q) * invInc);
			q += inc;
			i = 0;
		}
		for (;;) {
			const uint32_t rem = 0u - q; // to go
			float k = static_cast<float>(rem) * invInc;
			k = __builtin_fminf(k, 1000.f);
			int32_t whole = static_cast<int32_t>(k); // (may be out by one from its rounding: put right below)
			if (i + whole > n + 1) {
				return;
			}
			int32_t left = static_cast<int32_t>(rem - static_cast<uint32_t>(whole) * inc);
			if (left > static_cast<int32_t>(inc)) {
				left -= static_cast<int32_t>(inc);
				whole++;
			}
			if (left > 0) {
				left -= static_cast<int32_t>(inc);
				whole++;
			}
			i += whole;
			if (i > n + 1) {
				return;
			}
			q = static_cast<uint32_t>(-left);
			f(i, static_cast<float>(-left) * invInc);
			q += inc;
			i++;
		}
	}
	/// An edge: a jump, and the band-limiting of a step of h (KR-106's 4th order polyBLEP, a unit step's)
	[[gnu::always_inline]] inline void step(int32_t i, float a, float jump, float h) {
		const float b = 1.f - a, a2 = a * a, b2 = b * b;
		const float far0 = (h * 0.04166667f) * (a2 * a2), far1 = (h * -0.04166667f) * (b2 * b2);
		const float near0 = h * (0.5f - b * (0.66666667f + b2 * (0.125f * b - 0.33333333f)));
		const float near1 = h * (a * (0.66666667f + a2 * (0.125f * a - 0.33333333f)) - 0.5f);
		put(i, far0, near0, near1, far1, jump);
	}
	/// step() for an edge that moves itself: r, how far the phase since it gets a sample, against the oscillator's own
	[[gnu::always_inline]] inline void stepMoving(int32_t i, float a, float r, float jump, float h) {
		const float u1 = __builtin_fmaxf(2.f - a - r, 0.f), u0 = __builtin_fmaxf(2.f + a - 2.f * r, 0.f), b = r - a;
		const float a2 = a * a, b2 = b * b, u12 = u1 * u1, u02 = u0 * u0;
		put(i, h * 0.04166667f * (u02 * u02), h * (0.5f - b * (0.66666667f + b2 * (0.125f * b - 0.33333333f))),
		    h * (a * (0.66666667f + a2 * (0.125f * a - 0.33333333f)) - 0.5f), h * -0.04166667f * (u12 * u12), jump);
	}
	/// What the two samples before and the two from i on get on their own, and a jump for good from i on
	[[gnu::always_inline]] inline void put(int32_t i, float m2, float m1, float p0, float p1, float jump) {
		float* const at_ = d + kBefore + i;
		if (i < 0) { // (its jump was in the last block, and so were three of the four)
			at_[1] += p1;
			at_[2] -= p1;
			return;
		}
		if (i >= 2) {
			at_[-2] += m2;
			at_[-1] += m1 - m2;
		}
		else if (i == 1) { // (sample -1 isn't here)
			at_[-1] += m1;
		}
		else {
			m1 = 0.f;
		}
		at_[0] += p0 - m1 + jump;
		at_[1] += p1 - p0;
		at_[2] -= p1;
	}
	/// A corner: a pulse of m1 on the sample before it and p0 on the one after
	[[gnu::always_inline]] inline void corner(int32_t i, float m1, float p0) {
		if (i < 0) {
			return;
		}
		float* const at_ = d + kBefore + i;
		if (i > 0) {
			at_[-1] += m1;
			at_[0] -= m1;
		}
		at_[0] += p0;
		at_[1] -= p0;
	}

	/// The sum out, with what's in out already added to it if asked, through the engines' coupling: lp += g2 (x - lp), out =
	/// x - lp (their (1 - g) on the way out is taken with the levels on the way in, lp's too)
	template <bool kAdd>
	[[gnu::always_inline]] inline void run(float* out, int32_t n, float& hp, float g2) {
		float v = at, lp = hp;
		const float s = slope;
		const float* e = d + kBefore;
		const auto one = [&](int32_t i) __attribute__((always_inline)) {
			v += s;
			v += e[i];
			const float x = kAdd ? v + out[i] : v;
			const float y = x - lp;
			lp += y * g2;
			out[i] = y;
		};
		for (; n >= 2; n -= 2, e += 2, out += 2) {
			one(0);
			one(1);
		}
		if (n) {
			one(0);
		}
		hp = lp;
	}
};

} // namespace fm1
