/* Bribe Link SAT test build: fmini_app.c fa_init sets the two parts up for the Deluge bench song */
#ifndef BRIBE_SAT_TEST
#define BRIBE_SAT_TEST 1
#endif
/* SPDX-License-Identifier: GPL-3.0-only */
/* Bribeluge satellite step 0 bench (console: bench, poly). Not part of fmini-1: a measurement build only.
 * Times run in windows of about 0.3 ms (under the 2.9 ms audio period) and the fastest of 15 is kept, so the audio
 * interrupt mostly stays out of the numbers. TIMER4 counts 24 MHz. */
#include "../../bench/bench_prims.h"
static volatile uint32_t bench_sink;
static volatile uint32_t bench_in[4] = {1u, 3u, 1103515245u, 0x40000000u};

typedef uint32_t (*bench_fn)(uint32_t n);
static uint32_t bf_add(uint32_t n) { return bp_add(n, bench_in[0], bench_in[1]); }
static uint32_t bf_mul32(uint32_t n) { return bp_mul32(n, (int32_t)bench_in[1], (int32_t)bench_in[2]); }
static uint32_t bf_mulq31(uint32_t n) { return bp_mulq31(n, (int32_t)bench_in[3], 0x7A000000); }
static uint32_t bf_fmac(uint32_t n) { volatile float a = 0.1f, b = 0.7f; return bp_fmac(n, a, b); }
static uint32_t bf_fdiv(uint32_t n) { volatile float a = 0.1f, b = 0.9f; return bp_fdiv(n, a, b); }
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

#ifdef OSC_BENCH
/* osct FROM TO: BRIBERSAW and the DX7 (bench/osc): ns the note's start, ps a sample the mean and the worst half; oscs I HALF: the sound */
static void osc_feed(void) { fm1_wdt_feed(); }
static int con_osc(const char **pp)
{
    const char *p = *pp;
    int ok = 1;
    uint32_t i, to, k, o[3];
    static int booted;
    if (con_word(&p, "osct")) {
        if (!booted)
            osc_boot(), booted = 1;
        i = con_num(&p, &ok);
        to = con_num(&p, &ok);
        for (; i < to && i < (uint32_t)osc_count(); i++) {
            osc_time((int)i, o, osc_feed);
            con_puts("o "); con_dec((int32_t)i); con_puts(" "); con_puts(osc_name((int)i));
            con_puts(" "); con_dec((int32_t)(o[0] * 125u / 3u));
            for (k = 1; k < 3u; k++) {
                con_puts(" "); con_dec((int32_t)((uint64_t)o[k] * 125000u / 3u / 64u));
            }
            con_puts("\r\n");
        }
    } else if (con_word(&p, "oscs")) {
        const int32_t *x;
        if (!booted)
            osc_boot(), booted = 1;
        i = con_num(&p, &ok);
        x = osc_sound((int)i, (int)con_num(&p, &ok));
        con_puts("s ");
        for (k = 0; k < 64u; k++)
            con_hex((uint32_t)x[k], 8);
        con_puts("\r\n");
    } else
        return 0;
    con_puts("bench done\r\n");
    *pp = p;
    return 1;
}
#endif
#ifdef TRIBE_BENCH
static uint32_t tb_late, tb_shed, tb_under;
static void con_tribeclear(void)                         /* the counts from here on */
{
    fm1_irq_off();
    tribe_stat_clear();
    tribe_wait_most = tribe_lost = 0;
    uac.fill_lo = 0xFFFFFFFFu;
    uac.fill_hi = 0;
    felucca_dbg.max_us = 0;
    fm1_irq_on();
    tb_late = felucca_dbg.late;
    tb_shed = shed_count;
    tb_under = uac.underruns + uac.missed;
    con_puts("cleared\r\n");
}
static void con_tribe(const char *p)                     /* tribe KIT PATTERN CORE MOVING */
{
    int ok = 1;
    uint32_t i, v[4];
    for (i = 0; i < 4u; i++)
        v[i] = con_num(&p, &ok);
    fm1_irq_off();
    for (i = 0; i < 4u; i++)
        tribe_cfg[i] = v[i];
    tribe_set = 1;
    fm1_irq_on();
    con_puts(ok ? "tribe set\r\n" : "tribe ?\r\n");
}
static void con_tribestat(void)
{
    con_kv("t_halves", (int32_t)tribe_stat(0));
    con_kv("t_kit_us", (int32_t)(tribe_stat(1) / 24u));
    con_kv("t_kit_most_us", (int32_t)(tribe_stat(2) / 24u));
    con_kv("t_wait_most_us", (int32_t)(tribe_wait_most / 24u));
    con_kv("t_half_most_us", (int32_t)felucca_dbg.max_us);
    con_kv("t_cpu", (int32_t)(song.cpu_q8 * 100u / 256u));
    con_kv("t_late", (int32_t)(felucca_dbg.late - tb_late));
    con_kv("t_shed", (int32_t)(shed_count - tb_shed));
    con_kv("t_under", (int32_t)(uac.underruns + uac.missed - tb_under));
    con_kv("fill_lo", (int32_t)uac.fill_lo);
    con_kv("fill_hi", (int32_t)uac.fill_hi);
    con_kv("t_lost", (int32_t)tribe_lost);
#if FELUCCA_CPU2
    con_kv("t_core1", fm1_c1_on);
    con_kv("t_core1_gave_up", fm1_c1_gave_up);
    con_kv("t_core1_stack", (int32_t)fm1_cpu1_stack_used());
#endif
    con_kv("t_bribe_voices", bribe_voices());
    con_puts("t_hash "); con_hex(tribe_stat(3), 8); con_puts("\r\n");
    con_kv("t_hashed", (int32_t)tribe_stat(4));
}
/* per row, ps a sample: ringing, its first half (start and prepare), and ns for a moved knob's prepare + 4 samples */
static void con_tribebench(const char *p)
{
    int ok = 1, row, kit = (int)con_num(&p, &ok);
    if (kit < tribe_kits())
        for (row = 0; row < 8; row++) {
            uint32_t a = tribe_time(kit, row, 1), b = tribe_time(kit, row, 0), c = tribe_time(kit, row, 2);
            con_puts("v "); con_puts(tribe_name(kit)); con_puts(" "); con_dec(row);
            con_puts(" "); con_dec((int32_t)((uint64_t)a * 125000u / 3u / 256u));
            con_puts(" "); con_dec((int32_t)((uint64_t)b * 125000u / 3u / 128u));
            con_puts(" "); con_dec((int32_t)((uint64_t)c * 125u / 3u));
            con_puts("\r\n");
            fm1_wdt_feed();
        }
    con_puts("bench done\r\n");
}
#ifdef ENGINE_BENCH
/* engt SET FROM TO HALVES MOVING: per voice, ns a sample: first half, mean, worst after it, the engine alone, halves
 * engs SET I HALF: that half's 128 samples; engram 0|1: the 303's tables; eng (12 numbers): a layout; engstat, engclear */
static void eng_feed(void) { fm1_wdt_feed(); }
static uint32_t eng_ns(uint32_t t) { return (uint32_t)((uint64_t)t * 125000u / 3u / 128u); }   /* ps a sample */
static int con_eng(const char **pp)
{
    const char *p = *pp;
    int ok = 1;
    uint32_t v[12], i, k, o[5];
    if (con_word(&p, "engt")) {
        for (i = 0; i < 5u; i++)
            v[i] = con_num(&p, &ok);
        for (i = v[1]; i < v[2] && i < (uint32_t)eng_count((int)v[0]); i++) {
            eng_time((int)v[0], (int)i, (int)v[3], (int)v[4], o, eng_feed);
            con_puts("e "); con_puts(eng_name((int)v[0], (int)i));
            for (k = 0; k < 4u; k++) {
                con_puts(" "); con_dec((int32_t)eng_ns(o[k]));
            }
            con_puts(" "); con_dec((int32_t)o[4]);
            con_puts("\r\n");
        }
        con_puts("bench done\r\n");
    } else if (con_word(&p, "engs")) {
        const int32_t *x;
        for (i = 0; i < 3u; i++)
            v[i] = con_num(&p, &ok);
        x = eng_sound((int)v[0], (int)v[1], (int)v[2]);
        con_puts("s ");
        for (i = 0; i < 128u; i++)
            con_hex((uint32_t)x[i], 8);
        con_puts("\r\nbench done\r\n");
    } else if (con_word(&p, "engram")) {
        eng_tables((int)con_num(&p, &ok));
        con_puts("bench done\r\n");
    } else if (con_word(&p, "engalt")) {
        eng_set_alt((uint32_t)con_num(&p, &ok));
        con_puts("bench done\r\n");
    } else if (con_word(&p, "engsize")) {
        for (i = 0; i < 3u; i++)
            con_kv("size", (int32_t)eng_size((int)i));
        con_puts("bench done\r\n");
    } else if (con_word(&p, "engstat")) {
        for (i = 0; i < 2u; i++) {
            con_kv(i ? "e1_halves" : "e0_halves", (int32_t)eng_stat((int)i, 0));
            con_kv(i ? "e1_us" : "e0_us", (int32_t)(eng_stat((int)i, 1) / 24u));
            con_kv(i ? "e1_most_us" : "e0_most_us", (int32_t)(eng_stat((int)i, 2) / 24u));
        }
        con_tribestat();
        con_puts("bench done\r\n");
    } else if (con_word(&p, "engclear")) {
        fm1_irq_off();
        eng_stat_clear();
        fm1_irq_on();
        con_tribeclear();
        con_puts("bench done\r\n");
    } else if (con_word(&p, "eng")) {
        for (i = 0; i < 12u; i++)
            v[i] = con_num(&p, &ok);
        fm1_irq_off();
        for (i = 0; i < 12u; i++)
            eng_cfg[i] = v[i];
        tribe_set = 1;
        fm1_irq_on();
        con_puts(ok ? "eng set\r\nbench done\r\n" : "eng ?\r\nbench done\r\n");
    } else
        return 0;
    return 1;
}
#endif
#endif
