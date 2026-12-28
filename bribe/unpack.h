/* SPDX-License-Identifier: GPL-3.0-only
 * The RAM's code and data, unpacked at boot: LZMA (after Igor Pavlov's public domain specification), as tools/build.py packs
 * them: {packed bytes, unpacked bytes} and the raw stream (no header, no end mark; lc 2, lp 1, pb 1, the dictionary the
 * output itself). 184 KB of code is 111 KB in the flash. Runs once, before anything else, from the flash: work is 15 KB
 * of the pool, which is cleared after. */
#pragma once
#include <stdint.h>
#define UNPACK_LC 2u
#define UNPACK_LP 1u
#define UNPACK_PB 1u
#define UNPACK_PROBS (1846u + (0x300u << (UNPACK_LC + UNPACK_LP)))
typedef struct { const uint8_t *in; uint32_t range, code; } unpack_rc;
#define RC_NEXT(rc) do { if ((rc)->range < (1u << 24)) { (rc)->range <<= 8; (rc)->code = ((rc)->code << 8) | *(rc)->in++; } } while (0)
static uint32_t unpack_bit(unpack_rc *rc, uint16_t *p)
{
    uint32_t v = *p, bound;
    RC_NEXT(rc);
    bound = (rc->range >> 11) * v;
    if (rc->code < bound) {
        rc->range = bound;
        *p = (uint16_t)(v + ((2048u - v) >> 5));
        return 0;
    }
    rc->range -= bound;
    rc->code -= bound;
    *p = (uint16_t)(v - (v >> 5));
    return 1;
}
static uint32_t unpack_tree(unpack_rc *rc, uint16_t *p, uint32_t bits)
{
    uint32_t m = 1, i;
    for (i = 0; i < bits; i++)
        m = (m << 1) | unpack_bit(rc, p + m);
    return m - (1u << bits);
}
static uint32_t unpack_back(unpack_rc *rc, uint16_t *p, uint32_t bits)
{
    uint32_t m = 1, i, s = 0;
    for (i = 0; i < bits; i++) {
        uint32_t b = unpack_bit(rc, p + m);
        m = (m << 1) | b;
        s |= b << i;
    }
    return s;
}
static uint32_t unpack_length(unpack_rc *rc, uint16_t *p, uint32_t pos)   /* p: choices 2, low 16 x 8, mid 16 x 8, high 256 */
{
    if (!unpack_bit(rc, p))
        return unpack_tree(rc, p + 2 + (pos << 3), 3);
    if (!unpack_bit(rc, p + 1))
        return 8u + unpack_tree(rc, p + 130 + (pos << 3), 3);
    return 16u + unpack_tree(rc, p + 258, 8);
}
/* Returns what follows it */
static const uint32_t *unpack(const uint32_t *from, uint8_t *out, uint16_t *probs)
{
    enum { MATCH = 0, REP = 192, REP0 = 204, REP1 = 216, REP2 = 228, REP0L = 240, SLOT = 432, SPEC = 688, ALIGN = 803 - 1,
           LEN = 818, REPLEN = 1332, LIT = 1846 };
    const uint32_t packed = from[0], size = from[1];
    unpack_rc rc = {(const uint8_t *)(from + 2) + 1, 0xFFFFFFFFu, 0};
    uint32_t i, at = 0, state = 0, r0 = 0, r1 = 0, r2 = 0, r3 = 0;
    for (i = 0; i < UNPACK_PROBS; i++)
        probs[i] = 1024;
    for (i = 0; i < 4u; i++)
        rc.code = (rc.code << 8) | *rc.in++;
    while (at < size) {
        const uint32_t pos = at & ((1u << UNPACK_PB) - 1u);
        uint32_t len, slot;
        if (!unpack_bit(&rc, probs + MATCH + (state << 4) + pos)) {
            const uint32_t prev = at ? out[at - 1u] : 0u;
            uint16_t *p = probs + LIT + 0x300u * (((at & ((1u << UNPACK_LP) - 1u)) << UNPACK_LC) + (prev >> (8u - UNPACK_LC)));
            uint32_t sym = 1;
            if (state >= 7u) {
                uint32_t m = out[at - r0 - 1u];
                do {
                    const uint32_t mb = (m >> 7) & 1u, b = unpack_bit(&rc, p + ((1u + mb) << 8) + sym);
                    m <<= 1;
                    sym = (sym << 1) | b;
                    if (mb != b)
                        break;
                } while (sym < 0x100u);
            }
            while (sym < 0x100u)
                sym = (sym << 1) | unpack_bit(&rc, p + sym);
            out[at++] = (uint8_t)sym;
            state = state < 4u ? 0u : state < 10u ? state - 3u : state - 6u;
            continue;
        }
        if (unpack_bit(&rc, probs + REP + state)) {
            if (!unpack_bit(&rc, probs + REP0 + state)) {
                if (!unpack_bit(&rc, probs + REP0L + (state << 4) + pos)) {
                    state = state < 7u ? 9u : 11u;
                    out[at] = out[at - r0 - 1u];
                    at++;
                    continue;
                }
            }
            else {
                uint32_t d;
                if (!unpack_bit(&rc, probs + REP1 + state))
                    d = r1;
                else {
                    if (!unpack_bit(&rc, probs + REP2 + state))
                        d = r2;
                    else
                        d = r3, r3 = r2;
                    r2 = r1;
                }
                r1 = r0;
                r0 = d;
            }
            len = unpack_length(&rc, probs + REPLEN, pos);
            state = state < 7u ? 8u : 11u;
        }
        else {
            r3 = r2, r2 = r1, r1 = r0;
            len = unpack_length(&rc, probs + LEN, pos);
            state = state < 7u ? 7u : 10u;
            slot = unpack_tree(&rc, probs + SLOT + ((len < 4u ? len : 3u) << 6), 6);
            if (slot < 4u)
                r0 = slot;
            else {
                const uint32_t direct = (slot >> 1) - 1u;
                r0 = (2u | (slot & 1u)) << direct;
                if (slot < 14u)
                    r0 += unpack_back(&rc, probs + SPEC + r0 - slot, direct);
                else {
                    uint32_t v = 0;
                    for (i = 0; i < direct - 4u; i++) {
                        RC_NEXT(&rc);
                        rc.range >>= 1;
                        v <<= 1;
                        if (rc.code >= rc.range)
                            rc.code -= rc.range, v |= 1u;
                    }
                    r0 += (v << 4) + unpack_back(&rc, probs + ALIGN, 4);
                }
            }
        }
        for (len += 2u; len && at < size; len--, at++)
            out[at] = out[at - r0 - 1u];
    }
    return from + 2 + ((packed + 3u) >> 2);
}
