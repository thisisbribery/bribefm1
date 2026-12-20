/* SPDX-License-Identifier: GPL-3.0-only */
/* Step 0 primitives, shared by the FM-1 bench and the host check (expected checksums). Each runs n iterations of
 * 8 dependent operations and returns its result, so nothing folds away. */
#include <stdint.h>
#define BP_NOINL __attribute__((noinline))
BP_NOINL static uint32_t bp_add(uint32_t n, uint32_t x, uint32_t y)
{
    while (n--) { x += y; y ^= x; x += y; y ^= x; x += y; y ^= x; x += y; y ^= x; }
    return x ^ y;
}
BP_NOINL static uint32_t bp_mul32(uint32_t n, int32_t x, int32_t y)
{
    while (n--) { x = x * y + 7; x = x * y + 7; x = x * y + 7; x = x * y + 7;
                  x = x * y + 7; x = x * y + 7; x = x * y + 7; x = x * y + 7; }
    return (uint32_t)x;
}
#define Q31M(a, b) ((int32_t)(((int64_t)(a) * (b)) >> 31))
BP_NOINL static uint32_t bp_mulq31(uint32_t n, int32_t x, int32_t y)
{
    while (n--) { x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345;
                  x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345; x = Q31M(x, y) + 12345; }
    return (uint32_t)x;
}
BP_NOINL static uint32_t bp_fmac(uint32_t n, float x, float y)
{
    while (n--) { x = x * y + 0.25f; x = x * y + 0.25f; x = x * y + 0.25f; x = x * y + 0.25f;
                  x = x * y + 0.25f; x = x * y + 0.25f; x = x * y + 0.25f; x = x * y + 0.25f; }
    union { float f; uint32_t u; } c = { x };
    return c.u;
}
BP_NOINL static uint32_t bp_fdiv(uint32_t n, float x, float y)
{
    while (n--) { x = y / (x + 1.5f); x = y / (x + 1.5f); x = y / (x + 1.5f); x = y / (x + 1.5f);
                  x = y / (x + 1.5f); x = y / (x + 1.5f); x = y / (x + 1.5f); x = y / (x + 1.5f); }
    union { float f; uint32_t u; } c = { x };
    return c.u;
}
