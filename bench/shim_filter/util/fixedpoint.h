/* SPDX-License-Identifier: GPL-3.0-only
 * Stands in for the Deluge's util/fixedpoint.h: its portable path, as is (tools/sync_deluge_filters.sh copies the filters
 * that use it). */
#pragma once
#include <cstdint>
extern "C" void* memset(void*, int, __SIZE_TYPE__);
extern "C" void* memcpy(void*, const void*, __SIZE_TYPE__);
#include <algorithm>
#include <cmath>
// signed 31 fractional bits (e.g. one would be 1<<31 but can't be represented)
using q31_t = int32_t;

constexpr q31_t ONE_Q31{2147483647};
constexpr float ONE_Q31f{2147483647.0f};
constexpr q31_t ONE_Q15{65536};
constexpr q31_t NEGATIVE_ONE_Q31{-2147483648};
constexpr q31_t ONE_OVER_SQRT2_Q31{1518500250};

// This converts the range -2^31 to 2^31 to the range 0-2^31

static inline q31_t multiply_32x32_rshift32(q31_t a, q31_t b) {
	return (int32_t)(((int64_t)a * b) >> 32);
}

// This multiplies two numbers in signed Q31 fixed point and rounds the result
static inline q31_t multiply_32x32_rshift32_rounded(q31_t a, q31_t b) {
	return (int32_t)(((int64_t)a * b + 0x80000000) >> 32);
}

// This multiplies two numbers in signed Q31 fixed point, returning the result in q31. Matches the ARM
// `smmul`-then-`* 2` of the hardware path (smmul = multiply_32x32_rshift32).
static inline q31_t q31_mult(q31_t a, q31_t b) {
	return multiply_32x32_rshift32(a, b) * 2;
}

// This multiplies a number in q31 by a number in q32, returning a scaled value. The ARM path is `smmul`
// (a signed multiply) even though proportion is unsigned, so match that by treating proportion as signed.
static inline q31_t q31tRescale(q31_t a, uint32_t proportion) {
	return multiply_32x32_rshift32(a, (q31_t)proportion);
}

// Multiplies A and B, adds to sum, and returns output.
// NB: keep the 64-bit product term separate and add `sum` last. The old form shifted sum<<32 first
// (~2^63) then added a*b (~2^62), overflowing int64 (UB) for Q31-scale operands — it diverged from the
// ARM smmla (which wraps in 32-bit) and, at -O2, the UB corrupted neighbouring code. Mathematically the
// non-overflowing forms below are identical to the originals: floor((sum<<32 ± a*b)/2^32) = sum ± (a*b>>32).
static inline q31_t multiply_accumulate_32x32_rshift32(q31_t sum, q31_t a, q31_t b) {
	return (q31_t)(sum + (((int64_t)a * b) >> 32));
}

// Multiplies A and B, adds to sum, and returns output, rounding
static inline q31_t multiply_accumulate_32x32_rshift32_rounded(q31_t sum, q31_t a, q31_t b) {
	return (q31_t)(sum + (((int64_t)a * b + 0x80000000) >> 32));
}

// Multiplies A and B, subtracts from sum, and returns output
static inline q31_t multiply_subtract_32x32_rshift32(q31_t sum, q31_t a, q31_t b) {
	return (q31_t)(sum + ((-((int64_t)a * b)) >> 32));
}

// Multiplies A and B, subtracts from sum, and returns output, rounding
static inline q31_t multiply_subtract_32x32_rshift32_rounded(q31_t sum, q31_t a, q31_t b) {
	return (q31_t)(sum + ((0x80000000LL - (int64_t)a * b) >> 32));
}

// Matches ARM `ssat %0, %1, #bits`: clamp to the signed range representable in `bits` bits,
// i.e. [-2^(bits-1), 2^(bits-1)-1]. (The old host stub `std::min(val, 1<<bits)` clamped only the
// upper bound, to the wrong value, with no lower bound — silently wrong saturation in the DSP.)
template <uint8_t bits>
static inline int32_t signed_saturate(int32_t val) {
	constexpr int32_t hi = static_cast<int32_t>((static_cast<uint32_t>(1) << (bits - 1)) - 1);
	constexpr int32_t lo = -hi - 1;
	return val > hi ? hi : (val < lo ? lo : val);
}

// Matches ARM `qadd`: saturating add, clamped to the signed 32-bit range (the old host stub
// `a + b` wrapped on overflow — a ramp past INT32_MAX flipped to negative instead of pinning).
static inline int32_t add_saturate(int32_t a, int32_t b) __attribute__((always_inline, unused));
static inline int32_t add_saturate(int32_t a, int32_t b) {
	int64_t r = static_cast<int64_t>(a) + b;
	return r > INT32_MAX ? INT32_MAX : (r < INT32_MIN ? INT32_MIN : static_cast<int32_t>(r));
}

// Matches ARM `qsub`: saturating subtract, clamped to the signed 32-bit range.
static inline int32_t subtract_saturate(int32_t a, int32_t b) __attribute__((always_inline, unused));
static inline int32_t subtract_saturate(int32_t a, int32_t b) {
	int64_t r = static_cast<int64_t>(a) - b;
	return r > INT32_MAX ? INT32_MAX : (r < INT32_MIN ? INT32_MIN : static_cast<int32_t>(r));
}

inline int32_t clz(uint32_t input) {
	// ARM `clz` returns 32 for 0; __builtin_clz(0) is UB. Match the hardware.
	return input ? __builtin_clz(input) : 32;
}


