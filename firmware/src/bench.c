/* Bribe Link SAT test build: fmini_app.c fa_init sets the two parts up for the Deluge bench song */
#ifndef BRIBE_SAT_TEST
#define BRIBE_SAT_TEST 1
#endif
/* SPDX-License-Identifier: GPL-3.0-only */
/* Bribeluge satellite step 0 bench (console: bench, poly). Not part of fmini-1: a measurement build only.
 * Times run in windows of about 0.3 ms (under the 2.9 ms audio period) and the fastest of 15 is kept, so the audio
 * interrupt mostly stays out of the numbers. TIMER4 counts 24 MHz. */
#include "../../bench/bench_prims.h"
void bench_bruno_init(int all);
uint32_t bench_bruno_block(int part);
uint32_t bench_bruno_chord(void);
uint32_t bench_bruno_hash(int all);
int32_t bench_bruno_sample(int i);
uint32_t bench_hard_fmac(uint32_t n);
uint32_t bench_hard_fdiv(uint32_t n);
static volatile uint32_t bench_sink;
static volatile uint32_t bench_in[4] = {1u, 3u, 1103515245u, 0x40000000u};

typedef uint32_t (*bench_fn)(uint32_t n);
static uint32_t bf_add(uint32_t n) { return bp_add(n, bench_in[0], bench_in[1]); }
static uint32_t bf_mul32(uint32_t n) { return bp_mul32(n, (int32_t)bench_in[1], (int32_t)bench_in[2]); }
static uint32_t bf_mulq31(uint32_t n) { return bp_mulq31(n, (int32_t)bench_in[3], 0x7A000000); }
static uint32_t bf_fmac(uint32_t n) { volatile float a = 0.1f, b = 0.7f; return bp_fmac(n, a, b); }
static uint32_t bf_fdiv(uint32_t n) { volatile float a = 0.1f, b = 0.9f; return bp_fdiv(n, a, b); }
static int bench_part;
static uint32_t bf_bruno(uint32_t n) { uint32_t c = 0; while (n--) c ^= bench_bruno_block(bench_part); return c; }

static uint32_t bf_chord(uint32_t n) { uint32_t c = 0; while (n--) c ^= bench_bruno_chord(); return c; }

/* ticks for n iterations: the fastest of 15 windows, n grown until a window takes ~0.3 ms */
static uint32_t bench_time(bench_fn f, uint32_t *n_out)
{
    uint32_t n = 1, t, best = 0xFFFFFFFFu, k;
    for (;;) {
        t = fm1_ticks();
        bench_sink = f(n);
        t = fm1_ticks() - t;
        if (t > 7200u || n >= (1u << 20))
            break;
        n <<= 1;
    }
    for (k = 0; k < 15u; k++) {
        t = fm1_ticks();
        bench_sink = f(n);
        t = fm1_ticks() - t;
        if (t < best)
            best = t;
    }
    *n_out = n;
    return best;
}

/* prints ps per unit (n x per units), i.e. ticks x 41667 / (n x per) */
static void bench_line(const char *name, bench_fn f, uint32_t per)
{
    uint32_t n, t = bench_time(f, &n);
    uint32_t units = n * per;
    uint32_t ps = (uint32_t)(((uint64_t)t * 125000u / 3u) / units);   /* 1 tick = 41666.7 ps */
    con_puts(name);
    con_puts(" ps=");
    con_dec((int32_t)ps);
    con_puts(" ticks=");
    con_dec((int32_t)t);
    con_puts(" n=");
    con_dec((int32_t)n);
    con_puts("\r\n");
}

static void con_bench(void)
{
    con_puts("bench: checks (expect add bc5bd313 mul32 ae43e543 mulq31 000404c0 fmac 3f555554 fdiv 3eeb2e6f)\r\n");
    con_puts("add ");  con_hex(bp_add(1000, bench_in[0], bench_in[1]), 8);
    con_puts(" mul32 "); con_hex(bp_mul32(1000, (int32_t)bench_in[1], (int32_t)bench_in[2]), 8);
    con_puts(" mulq31 "); con_hex(bp_mulq31(1000, (int32_t)bench_in[3], 0x7A000000), 8);
    con_puts(" fmac "); con_hex(bf_fmac(1000), 8);
    con_puts(" fdiv "); con_hex(bf_fdiv(1000), 8);
    con_puts("\r\n");
    bench_line("add_step(2ops)", bf_add, 4u);
    bench_line("int32_mac", bf_mul32, 8u);
    bench_line("q31_mul_add", bf_mulq31, 8u);
    bench_line("soft_float_mac", bf_fmac, 8u);
    bench_line("soft_float_div_add", bf_fdiv, 8u);
    con_puts("hard fmac "); con_hex(bench_hard_fmac(1000), 8);
    con_puts(" fdiv "); con_hex(bench_hard_fdiv(1000), 8);
    con_puts("\r\n");
    bench_line("hard_float_mac", bench_hard_fmac, 8u);
    bench_line("hard_float_div_add", bench_hard_fdiv, 8u);
    for (int all = 0; all < 2; all++) {
        con_puts(all ? "BRUNO saw+pulse+sub+noise\r\n" : "BRUNO saw only\r\n");
        con_puts("hash "); con_hex(bench_bruno_hash(all), 8);
        con_puts(" last "); con_dec(bench_bruno_sample(63)); con_puts("\r\n");
        bench_bruno_init(all);
        bench_part = 1; bench_line("osc_per_sample", bf_bruno, 64u);
        bench_part = 2; bench_line("filter_per_sample", bf_bruno, 64u);
        bench_part = 3; bench_line("voice_per_sample", bf_bruno, 64u);
        bench_bruno_init(all);
        bench_line("4_voices_per_voice_sample", bf_chord, 256u);
    }
    con_puts("budget per sample at 44.1k = 22675737 ps\r\nbench done\r\n");
}

static void con_poly(void)
{
    trk[0].p[P_VOICE] = V_POLY;
    con_puts("track 1 POLY\r\n");
}

/* 2nd core test (the FMini-1 UI has no 2ND CORE row): cpu2on / cpu2off save the setting, reboot restarts the chip,
 * dual unmutes track 2 in POLY with MIDI IN CH1-4 so voices can sit on two parts (the 2nd core takes whole parts) */
static void con_cpu2(int on)
{
    if (on)
        ui_prefs2 |= (uint8_t)(PREF_CPU2_ON >> 16);
    else
        ui_prefs2 &= (uint8_t)~(PREF_CPU2_ON >> 16);
    settings_save();
    con_puts(on ? "2nd core ON from the next power-on (saved)\r\n" : "2nd core OFF (saved)\r\n");
}
static void con_dual(void)
{
    trk[0].p[P_VOICE] = V_POLY;
    trk[1].p[P_VOICE] = V_POLY;
    trk[1].p[P_MUTE] = 0;
    song.g[G_ROUTE] = 0;
    bench_dual = 1;
    con_puts("tracks 1+2 POLY, MIDI IN CH1-4 (ch1 -> track 1, ch2 -> track 2)\r\n");
}
static void con_reboot(void)
{
    con_puts("rebooting\r\n");
    fm1_reboot();
}
