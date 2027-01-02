/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* Serial console on the CDC-ACM function (FELUCCA_CDC=1): read-only
 * diagnostics. Runs in the main loop (cdc_task); usb_poll moves the bytes.
 * The baud rate is ignored. Nothing here writes memory or flash; `uboot`
 * does what the SysEx soft key does. */
#define CON_LINE 64u

static struct {
    char line[CON_LINE];
    uint32_t len;
    uint8_t dtr_seen, stalled;   /* stalled: the host stopped reading, drop the rest of this reply */
} con;

static void con_putc(char c)
{
    uint32_t t0 = fm1_ms;
    while (co_w - co_r >= CO_N) {                      /* full: wait for usb_poll, briefly */
        if (!cdc.dtr || con.stalled || fm1_ms - t0 > 20u) {
            con.stalled = 1;
            return;
        }
        fm1_wdt_feed();
    }
    cdc_out[co_w % CO_N] = (uint8_t)c;
    RING_PUBLISH();
    co_w++;
}

static void con_puts(const char *s)
{
    while (*s)
        con_putc(*s++);
}

static void con_hex(uint32_t v, uint32_t digits)
{
    while (digits--)
        con_putc("0123456789ABCDEF"[(v >> (digits * 4u)) & 15u]);
}

static void con_dec(int32_t v)
{
    char b[12];
    uint32_t n = 0, u = v < 0 ? (uint32_t)-v : (uint32_t)v;
    if (v < 0)
        con_putc('-');
    do
        b[n++] = (char)('0' + u % 10u);
    while ((u /= 10u) != 0 && n < sizeof b);
    while (n)
        con_putc(b[--n]);
}

static void con_kv(const char *k, int32_t v)            /* "key value\r\n" */
{
    con_puts(k);
    con_putc(' ');
    con_dec(v);
    con_puts("\r\n");
}

static void con_kx(const char *k, uint32_t v)
{
    con_puts(k);
    con_puts(" 0x");
    con_hex(v, 8);
    con_puts("\r\n");
}

static uint32_t con_num(const char **p, int *ok)        /* decimal or 0x hex */
{
    const char *s = *p;
    uint32_t v = 0, base = 10, d, n = 0;
    while (*s == ' ')
        s++;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
        s += 2, base = 16;
    for (;; s++, n++) {
        char c = *s;
        if (c >= '0' && c <= '9')
            d = (uint32_t)(c - '0');
        else if (base == 16 && c >= 'a' && c <= 'f')
            d = (uint32_t)(c - 'a' + 10);
        else if (base == 16 && c >= 'A' && c <= 'F')
            d = (uint32_t)(c - 'A' + 10);
        else
            break;
        v = v * base + d;
    }
    *ok = n > 0;
    *p = s;
    return v;
}

static int con_word(const char **p, const char *w)       /* match a whole word */
{
    const char *s = *p;
    while (*s == ' ')
        s++;
    while (*w && *s == *w)
        s++, w++;
    if (*w || (*s && *s != ' '))
        return 0;
    *p = s;
    return 1;
}

static void con_memr(const char *p)
{
    int ok, ok2;
    uint32_t a = con_num(&p, &ok), n = con_num(&p, &ok2), i;
    if (!ok) {
        con_puts("usage: memr ADDR [LEN<=256]\r\n");
        return;
    }
    if (!ok2 || !n)
        n = 64;
    if (n > 256u)
        n = 256;
    if (!fm1_mem_readable(a, n)) {
        con_puts("only RAM 01C00000-01C80000 and XIP 02000000-02100000\r\n");
        return;
    }
    for (i = 0; i < n; i++) {
        if (i % 16u == 0) {
            con_hex(a + i, 8);
            con_putc(':');
        }
        con_putc(' ');
        con_hex(fm1_peek8(a + i), 2);
        if (i % 16u == 15u || i + 1u == n)
            con_puts("\r\n");
    }
}

#if FELUCCA_FLASH
static void con_flr(const char *p)                  /* flash read over SPI (no XIP decryption) */
{
    static uint8_t b[256];
    int ok, ok2;
    uint32_t a = con_num(&p, &ok), n = con_num(&p, &ok2), i;
#if BOARD_SMK37
    if (!ok || a < 0x9D000u || a >= 0x100000u) {
        con_puts("usage: flr OFFSET [LEN<=256]   (0x9D000..0xFFFFF)\r\n");
#else
    if (!ok || a < 0x93000u || a >= 0x100000u) {
        con_puts("usage: flr OFFSET [LEN<=256]   (0x93000..0xFFFFF)\r\n");
#endif
        return;
    }
    if (!ok2 || !n)
        n = 64;
    if (n > 256u)
        n = 256;
    if (a + n > 0x100000u)
        n = 0x100000u - a;
    if (!flash_ok || st_read(a, b, n)) {
        con_puts("flash not available\r\n");
        return;
    }
    for (i = 0; i < n; i++) {
        if (i % 16u == 0) {
            con_hex(a + i, 6);
            con_putc(':');
        }
        con_putc(' ');
        con_hex(b[i], 2);
        if (i % 16u == 15u || i + 1u == n)
            con_puts("\r\n");
    }
}
#endif

#if FELUCCA_UAC
static void con_uac(void)                              /* USB audio input: stream state and glitches */
{
    uint32_t p = uac.pkts, base = uac.r48 ? 48u : 44u;
    con_kv("uac_alt", uac.alt);
    con_kv("uac_hz", uac.r48 ? 48000 : 44100);      /* the rate the host set (SET_CUR; 44100 until it does) */
    con_kv("uac_rate_sets", (int32_t)uac.rate_sets);
    con_kv("uac_starts", (int32_t)uac.starts);
    con_kv("uac_pkts", (int32_t)p);
    con_kv("uac_rate_hz", p ? (int32_t)base * 1000 + (int32_t)(uac.frames - base * p) * 1000 / (int32_t)p : 0);   /* < 5 h */
    con_kv("uac_underruns", (int32_t)uac.underruns);
    con_kv("uac_pack_mean_x100us", uac_timed ? (int32_t)(uac_pack_sum / uac_timed * 100u / 24u) : 0);
    con_kv("uac_pack_most_us", (int32_t)(uac_pack_most / 24u));
    con_kv("uac_send_mean_x100us", uac_timed ? (int32_t)(uac_send_sum / uac_timed * 100u / 24u) : 0);
    con_kv("uac_send_most_us", (int32_t)(uac_send_most / 24u));
    con_kv("uac_overruns", (int32_t)uac.overruns);
    con_kv("uac_missed", (int32_t)uac.missed);
    con_kv("uac_stalls", (int32_t)uac.stalls);
    con_kv("uac_adj_up", (int32_t)uac.adj_up);
    con_kv("uac_adj_down", (int32_t)uac.adj_down);
    con_kv("uac_fill", (int32_t)uac.fill_min);
    con_kv("uac_fill_lo", uac.fill_lo == 0xFFFFFFFFu ? -1 : (int32_t)uac.fill_lo);
    con_kv("uac_fill_hi", (int32_t)uac.fill_hi);
}
#endif

#if BRIBE_KIT && !defined(TRIBE_BENCH)
/* The Deluge's kit rows on the second core (audio.c kit_run): their job's time a half, kitclear to begin again */
extern volatile uint32_t kit_job_most, kit_job_sum, kit_job_halves, kit_half_most, kit_lost, kit_wait_most;
static void con_kitstat(void)
{
    con_kv("kit_halves", (int32_t)kit_job_halves);
    con_kv("kit_job_mean_us", kit_job_halves ? (int32_t)(kit_job_sum / kit_job_halves / 24u) : 0);
    con_kv("kit_job_most_us", (int32_t)(kit_job_most / 24u));
    con_kv("syn_job_mean_us", kit_job_halves ? (int32_t)(syn_job_sum / kit_job_halves / 24u) : 0);
    con_kv("syn_job_most_us", (int32_t)(syn_job_most / 24u));
    con_kv("half_most_us", (int32_t)felucca_dbg.max_us);
    con_kv("slips", (int32_t)(uac.underruns + uac.missed + uac.overruns));
    con_kv("fill_lo", (int32_t)uac.fill_lo);
    con_kv("fill_hi", (int32_t)uac.fill_hi);
    con_kv("kit_wait_most_us", (int32_t)(kit_wait_most / 24u));
    con_kv("kit_half_most_us", (int32_t)kit_half_most);
    con_kv("kit_lost", (int32_t)kit_lost);
    con_kv("kit_late_notes", (int32_t)bribe_kit_late());
    con_kv("kit_voices", bribe_kit_voices());
    {
        extern uint32_t bribe_kit_worst[5];
        con_kv("worst_job_us", (int32_t)(bribe_kit_worst[0] / 24u));
        con_kv("worst_starts", (int32_t)bribe_kit_worst[1]);
        con_kv("worst_prepares", (int32_t)bribe_kit_worst[2]);
        con_kv("worst_voices", (int32_t)bribe_kit_worst[3]);
        con_kv("worst_row_blocks", (int32_t)bribe_kit_worst[4]);
    }
#if BRIBE_ONLY
    {
        extern uint32_t bribe_syn_worst[6];
        extern uint32_t bm_shown;
        con_kv("load_pc", (int32_t)bm_shown);
        con_kv("mirror", mir_want);
        con_kv("jack_lag", bribe_jack_state[0]);
        con_kv("jack_peak", bribe_jack_state[1]);
        con_kv("jack_tracks", bribe_jack_state[2]);
        con_kv("jack_us", bribe_jack_state[3] / 24);
        con_kv("master", (int32_t)song.master_q12);
        bribe_jack_state[1] = 0;
        con_kv("mirror_pieces", (int32_t)mir_pieces);
        con_kv("mirror_bad", (int32_t)mir_bad);
        extern uint32_t bribe_share_worst;
        con_kv("share_worst_us", (int32_t)(bribe_share_worst / 24u));
        con_kv("syn_worst_us", (int32_t)(bribe_syn_worst[0] / 24u));
        con_kv("syn_worst_events_us", (int32_t)(bribe_syn_worst[1] / 24u));
        con_kv("syn_worst_starts", (int32_t)bribe_syn_worst[2]);
        con_kv("syn_worst_voice_blocks", (int32_t)bribe_syn_worst[3]);
        con_kv("syn_worst_row_blocks", (int32_t)bribe_syn_worst[4]);
        con_kv("syn_worst_voices", (int32_t)bribe_syn_worst[5]);
#ifdef SYN_PROF
        {
            extern uint32_t bribe_syn_prof[20];
            static const char *const name[20] = {"sp_t16", "sp_t32", "sp_t48", "sp_t64", "sp_tfirst", "sp_n16", "sp_n32", "sp_n48", "sp_n64", "sp_nfirst", "sp_held", "sp_gone", "sp_toff", "sp_ton", "sp_tknob", "sp_tset", "sp_noff", "sp_non", "sp_nknob", "sp_nset"};
            uint32_t i;
            for (i = 0; i < 20u; i++)
                con_kv(name[i], (int32_t)bribe_syn_prof[i]);
        }
#endif
#if BRIBE_NANLOG
        {
            extern uint32_t bribe_nan[28];
            uint32_t i;
            for (i = 0; i < 28u; i++)
                con_kx("nan", bribe_nan[i]);
        }
#endif
    }
#endif
    con_kv("audio_late", (int32_t)felucca_dbg.late);
#if FELUCCA_CPU2
    con_kv("cpu2_stack", (int32_t)fm1_cpu1_stack_used());
#endif
}
static void con_kitclear(void)
{
    syn_job_sum = syn_job_most = 0;
    uac.fill_lo = 0xFFFFFFFFu;
    uac.fill_hi = 0;
    uac.underruns = uac.missed = uac.overruns = 0;
    felucca_dbg.max_us = 0;
    kit_job_most = kit_job_sum = kit_job_halves = kit_half_most = kit_wait_most = 0;
    {
        extern uint32_t bribe_kit_worst[5];
#if BRIBE_ONLY
        extern uint32_t bribe_syn_worst[6];
        extern uint32_t bribe_share_worst;
        bribe_share_worst = 0;
        bribe_syn_worst[0] = 0;
#endif
        bribe_kit_worst[0] = bribe_kit_worst[1] = bribe_kit_worst[2] = bribe_kit_worst[3] = bribe_kit_worst[4] = 0;
    }
    con_puts("ok\r\n");
}
#endif

static void con_status(void)
{
#if !BRIBE_ONLY
    const engine_t *e = ENGINES[TSEL->eng_req % NENGINES];
#endif
    con_puts("felucca ");
    con_puts(FELUCCA_VERSION);
    con_puts("\r\n");
    con_kv("uptime_ms", (int32_t)fm1_ms);
    con_kv("cpu_pct", (int32_t)(song.cpu_q8 * 100u / 256u));
    con_kv("audio_max_us", (int32_t)felucca_dbg.max_us);
    con_kv("audio_late", (int32_t)felucca_dbg.late);
    con_kv("voices_shed", (int32_t)shed_count);
#if FELUCCA_CPU2
    con_kv("supply_was_vdc14", fm1_supply_was[0]);         /* steps: hal/fm1_cpu1.h fm1_supply */
    con_kv("supply_was_sysvdd", fm1_supply_was[1]);
    con_kv("supply_vdc14", fm1_supply_is[0]);
    con_kv("supply_sysvdd", fm1_supply_is[1]);
#if BRIBE_ONLY
    con_kv("clock_was", fm1_clock_was);                 /* 6 = 360 MHz, 2 = 320 (hal/fm1_clock.h) */
    con_kv("clock_set", fm1_clock_did);
#endif
    con_kv("cpu2_set", (ui_prefs2 & (PREF_CPU2_ON >> 16)) != 0u);   /* MENU > 2ND CORE: 1 ON (from power-on), 0 OFF */
    con_kv("cpu2", fm1_c1_on);                          /* the second core renders parts (hal/fm1_cpu1.h) */
    con_kv("cpu2_gave_up", fm1_c1_gave_up);             /* 1: it misread a job, 2: one timed out (then one core) */
    con_kv("cpu2_bad", (int32_t)fm1_c1_mb.bad);
#if !BRIBE_ONLY
    con_kv("cpu2_blocks", (int32_t)c1_blocks);          /* blocks it took parts of (fx.c mix_block) */
#endif
    con_kv("cpu2_wait_max_us", (int32_t)(fm1_c1_wait_max / 24u));
    con_kv("cpu2_stack", (int32_t)fm1_cpu1_stack_used());
#endif
#if !BRIBE_ONLY
    con_kv("voices_given_up", (int32_t)voice_kills);
    con_kv("track", (int32_t)song.sel + 1);
    con_kv("batt_raw", song.batt_raw);
    con_puts("engine ");
    con_puts(e->name);
    con_puts("\r\n");
    con_puts("preset ");
    con_puts(TSEL->preset < e->npresets ? e->presets[TSEL->preset].name : "-");
    con_puts("\r\n");
    con_kv("bpm", song.g[G_BPM]);
    con_kv("playing", song.playing);
#endif
    con_kv("boots", (int32_t)felucca_dbg.boots);
    con_kv("usb_resets", (int32_t)usb.resets);
    con_kv("usb_sof", (int32_t)usb.sof_seen);
    con_kv("usb_suspends", (int32_t)usb.suspends);
    con_kv("usb_retries", (int32_t)usb.retries);
    con_kv("usb_frame", (int32_t)usb.frame);
    con_kv("usb_frame_stalls", (int32_t)usb.frame_stalls);
    con_kv("usb_max_gap_polls", (int32_t)usb.max_gap);
    con_kv("midi_rx_pkts", (int32_t)usb.rx_pkts);
    con_kv("midi_tx_pkts", (int32_t)usb.tx_pkts);
#if FELUCCA_UAC
    con_uac();
#endif
#if FELUCCA_UAC_STEMS
    {
        uint32_t worst;
        con_kv("bribe_generation", (int32_t)bribe_generation());
        con_kv("bribe_voices", bribe_voices());
        con_kv("bribe_messages", (int32_t)bribe_messages());
        con_kv("bribe_late", (int32_t)bribe_late(&worst));
        con_kv("bribe_late_worst", (int32_t)worst);
        con_kv("bribe_margin", bribe_margin());
        con_kv("bribe_cut", (int32_t)bribe_cut());
        con_kv("cut_kit", (int32_t)bribe_cut_kit());
        con_kv("bribe_most_voices", bribe_most());
#if BRIBE_PROFILE
        con_kv("most_event_ns", (int32_t)bribe_spent(6));
        con_kv("most_half_ns", (int32_t)bribe_spent(7));
        con_kv("ps_patching", (int32_t)bribe_spent(0));
        con_kv("ps_settings", (int32_t)bribe_spent(1));
        con_kv("ps_osc", (int32_t)bribe_spent(2));
        con_kv("ps_osc_level", (int32_t)bribe_spent(3));
        con_kv("ps_filter", (int32_t)bribe_spent(4));
        con_kv("ps_mix", (int32_t)bribe_spent(5));
        {
            extern uint32_t bribe_on_spent(int k), bribe_sizes(int k);
            static const char* const on[6] = {"on_find_ns", "on_lfo_filters_ns", "on_cables_ns", "on_env_ns", "on_pitch_ns", "on_engine_ns"};
            for (int k = 0; k < 6; k++)
                con_kv(on[k], (int32_t)bribe_on_spent(k));
            for (int k = 0; k < 3; k++)
                con_kv("size", (int32_t)bribe_sizes(k));
        }
#endif
    }
#endif
    con_kv("uart_enabled", FELUCCA_UART);
#if FELUCCA_UART
    con_kv("uart_rx_bytes", (int32_t)um.bytes);
    con_kv("uart_rx_msgs", (int32_t)um.msgs);
    con_kv("uart_rx_drops", (int32_t)um.drops);
#endif
#if FELUCCA_FLASH
    con_kv("flash", flash_ok);
#endif
}

static void con_dbg(void)
{
    const uint32_t *w = (const uint32_t *)&felucca_dbg;
    static const char *const NAMES[] = {"magic", "halves", "max_us", "nested", "in_audio", "late",
                                        "timer_irqs", "ui_frames", "last_us", "cpu_q8", "boots",
                                        "stage", "page", "home", "prev_stage", "prev_page",
                                        "prev_home", "prev_rst", "prev_frames"};
    uint32_t i;
    for (i = 0; i < sizeof NAMES / sizeof NAMES[0] && i < sizeof felucca_dbg / 4u; i++)
        con_kx(NAMES[i], w[i]);
#if FELUCCA_UAC
    con_uac();
#endif
}

/* input scan (hal/fm1_input.h fm1_in_stat) since the last `inp`, then cleared: tick gaps (= LED
 * on-time of a column), per-column LED share in 1/1000, the tick cost, the dim pulse (its average width and the
 * bits of the 595 shift it spans), encoder transitions */
static void con_inp(void)
{
#if BOARD_SMK37
    con_kv("timer_irqs", (int32_t)felucca_dbg.timer_irqs);      /* (SMK-37 Pro: no scan statistics; `smk`) */
    con_kv("nested", (int32_t)felucca_dbg.nested);
#else
    static uint32_t t_last;
    uint32_t now = fm1_ticks(), win = now - t_last, i, k;
    uint32_t win_us = win / FM1_TICKS_PER_US;
    t_last = now;
    con_kv("window_ms", (int32_t)(win_us / 1000u));
    con_kv("ticks_per_s", (int32_t)(win_us >= 1000u ? fm1_in_stat.ticks * 1000u / (win_us / 1000u) : 0u));
    con_kv("gap_max_us", (int32_t)(fm1_in_stat.gap_max / FM1_TICKS_PER_US));
    con_puts("gap_hist <.15 .3 .6 1.2 2.4 4.8 9.6 more ms:");
    for (i = 0; i < FM1_GAP_BINS; i++) {
        con_putc(' ');
        con_dec((int32_t)fm1_in_stat.gap_hist[i]);
    }
    con_puts("\r\n");
    con_kv("tick_cost_avg_ns", (int32_t)(fm1_in_stat.ticks ? fm1_in_stat.cost_sum / fm1_in_stat.ticks * 1000u / FM1_TICKS_PER_US : 0u));
    con_kv("tick_cost_max_us", (int32_t)(fm1_in_stat.cost_max / FM1_TICKS_PER_US));
    con_kv("tick_cpu_permille", (int32_t)(win >= 1000u ? fm1_in_stat.cost_sum / (win / 1000u) : 0u));
    con_kv("dim_pulse_ns", (int32_t)(fm1_in_stat.dim_n ? fm1_in_stat.dim_sum / fm1_in_stat.dim_n * 1000u / FM1_TICKS_PER_US : 0u));
    con_kv("dim_bits", (int32_t)fm1__dim_k);
    con_puts("led_on_permille:");
    for (i = 0; i < FM1_NCOL; i++) {
        con_putc(' ');
        con_dec((int32_t)(win >= 1000u ? fm1_in_stat.on[i] / (win / 1000u) : 0u));
    }
    con_puts("\r\nled_on_max_us:");
    for (i = 0; i < FM1_NCOL; i++) {
        con_putc(' ');
        con_dec((int32_t)(fm1_in_stat.on_max[i] / FM1_TICKS_PER_US));
    }
    con_puts("\r\nenc moves/lost/detent state:");
    for (k = 0; k < FM1_NENC; k++) {
        con_putc(' ');
        con_dec((int32_t)fm1_in_stat.enc_moves[k]);
        con_putc('/');
        con_dec((int32_t)fm1_in_stat.enc_lost[k]);
        con_putc('/');
        con_dec(fm1_in.enc_rest[k]);
    }
    con_puts("\r\n");
    {   /* note keys, from the first scan that saw the contact (us): debounced press, note-on, DAC out */
        uint32_t n = fm1_in_stat.press_n, m = fm1_in_stat.kb_n;
        con_kv("key_presses", (int32_t)n);
        con_kv("key_press_avg_us", (int32_t)(n ? fm1_in_stat.press_sum / n / FM1_TICKS_PER_US : 0u));
        con_kv("key_press_max_us", (int32_t)(fm1_in_stat.press_max / FM1_TICKS_PER_US));
        con_kv("key_notes", (int32_t)m);
        con_kv("key_noteon_avg_us", (int32_t)(m ? fm1_in_stat.kb_sum / m / FM1_TICKS_PER_US : 0u));
        con_kv("key_noteon_max_us", (int32_t)(fm1_in_stat.kb_max / FM1_TICKS_PER_US));
        con_kv("key_dac_avg_us", (int32_t)(m ? fm1_in_stat.dac_sum / m / FM1_TICKS_PER_US : 0u));
        con_kv("key_dac_max_us", (int32_t)(fm1_in_stat.dac_max / FM1_TICKS_PER_US));
    }
    con_kv("timer_irqs", (int32_t)felucca_dbg.timer_irqs);
    con_kv("nested", (int32_t)felucca_dbg.nested);
    {
        uint32_t k2 = fm1__lock();
        memset((void *)&fm1_in_stat.gap_max, 0, sizeof fm1_in_stat - sizeof fm1_in_stat.last);
        fm1__unlock(k2);
    }
#endif
}

static void con_crash(void)
{
#if BRIBE_ONLY
    {                                                      /* freezes and starts (hal/fm1_beat.h) */
        uint32_t i, k = fm1_hang.starts < 8u ? fm1_hang.starts : 8u;
        con_kv("hang", (int32_t)fm1_hang.count);
        con_kv("batt", (int32_t)fm1_hang.batt_now);
        con_kv("batt_min", (int32_t)fm1_hang.batt_min);
        con_kv("starts", (int32_t)fm1_hang.starts);
        for (i = fm1_hang.starts - k; i != fm1_hang.starts; i++) {
            con_kx("start_why", fm1_hang.was[i & 7u].rst);
            con_kv("before_ran_ms", (int32_t)fm1_hang.was[i & 7u].ran_ms);
            con_kv("before_batt", (int32_t)fm1_hang.was[i & 7u].batt);
        }
        if (fm1_hang.count) {
            con_kv("hang_ms", (int32_t)fm1_hang.uptime_ms);
            con_kv("hang_batt", (int32_t)fm1_hang.batt);
            con_kv("hang_ticks", (int32_t)(fm1_hang.ticks[1] - fm1_hang.ticks[0]));
            con_kv("hang_halves", (int32_t)(fm1_hang.halves[1] - fm1_hang.halves[0]));
            for (i = 0; i < 8u; i++) {
                con_kx("hang_pc", fm1_hang.pc[i]);
                con_kx("hang_rets", fm1_hang.rets[i]);
            }
            for (i = 0; i < 48u; i++)
                con_kx("s", fm1_hang.stack[i]);
        }
    }
#endif
#if BRIBE_HOT
    if (fm1_again.magic == FM1_AGAIN_MAGIC) {              /* faults it got over (hal/fm1_irq.h) */
        uint32_t i;
        con_kv("again", (int32_t)fm1_again.count);
        con_kx("again_pc", fm1_again.pc);
        con_kv("again_ms", (int32_t)fm1_again.uptime_ms);
        con_kv("again_differs", (int32_t)fm1_again.differs);
        for (i = 0; i < 16u; i++)
            con_kx("r", fm1_again.regs[i]);
        for (i = 0; i < 4u; i++)
            con_kx("code", fm1_again.code[i]);
    }
#endif
    if (fm1_crash.magic != FM1_CRASH_MAGIC) {
        con_puts("no crash record\r\n");
        return;
    }
    con_kv("count", (int32_t)fm1_crash.count);
    con_kx("vec", fm1_crash.vec);
    con_kx("pc", fm1_crash.pc);
    con_kx("rets", fm1_crash.rets);
    con_kx("emu", fm1_crash.emu);
    con_kx("sp", fm1_crash.sp);
    con_kx("psr", fm1_crash.psr);
    con_kv("uptime_ms", (int32_t)fm1_crash.uptime_ms);
    con_kv("early", (int32_t)fm1_crash.early);
}

static void con_params(void)
{
    uint32_t i;
    for (i = 0; i < P_COUNT; i++) {
        con_dec((int32_t)i);
        con_putc('=');
        con_dec(TSEL->p[i]);
        con_puts(i % 8u == 7u || i + 1u == P_COUNT ? "\r\n" : " ");
    }
}

#if BOARD_SMK37
static void con_smk(void)                               /* the SMK-37 Pro inputs (smk_input.h) */
{
    uint32_t i;
    con_kv("adc_ok", (int32_t)fm1_in.adc_ok);
    con_kv("adc_miss", (int32_t)fm1_in.adc_miss);
    con_kv("frames", (int32_t)fm1_in.frames);
    con_puts("pad raw ");
    for (i = 0; i < SMK_NPAD; i++) { con_dec(fm1_in.pad_raw[i]); con_putc(' '); }
    con_puts("\r\npad base ");
    for (i = 0; i < SMK_NPAD; i++) { con_dec(fm1_in.pad_base[i]); con_putc(' '); }
    con_puts("\r\npad st ");
    for (i = 0; i < SMK_NPAD; i++) { con_dec(fm1_in.pad_st[i]); con_putc(' '); }
    con_puts("\r\nfader raw ");
    for (i = 0; i < 4u; i++) { con_dec(fm1_in.fad_raw[i]); con_putc(' '); }
    con_puts("\r\nfader ");
    for (i = 0; i < 4u; i++) { con_dec(fm1_in.fader[i]); con_putc(' '); }
    con_puts("\r\n");
    con_kv("wheel0", fm1_in.wheel[0]);
    con_kv("wheel1", fm1_in.wheel[1]);
    con_kv("bend", smk_bend14);
    con_kv("modw", smk_modw);
    con_kv("pedal", fm1_in.pedal);
    con_kv("batt", fm1_in.batt);
    con_kx("buttons", fm1_in.buttons);
    con_kx("notes", fm1_in.notes);
    for (i = 0; i < FM1_NENC; i++) {
        con_puts("enc");
        con_dec((int32_t)i);
        con_putc('=');
        con_dec(fm1_in.enc_steps[i]);
        con_putc(i + 1u == FM1_NENC ? '\r' : ' ');
    }
    con_puts("\r\n");
}

/* what the firmware sends the pads: GRB words by hardware pad (0..7 top row, 8..15 bottom row) */
static void con_leds(void)
{
    uint32_t i;
    for (i = 0; i < SMK_NPAD; i++) {
        con_puts("pad");
        con_dec((int32_t)i);
        con_puts(" grb ");
        con_hex(padled_rgb[i], 6);
        con_puts(i % 4u == 3u ? "\r\n" : "  ");
    }
}

/* the pad LEDs' colour order: hardware pad 8 (bottom left) red, 9 green, 10 blue, 11 white, for 20 s */
static void con_padtest(void)
{
    uint32_t i;
    for (i = 0; i < SMK_NPAD; i++)
        padled_set(i, 0, 0, 0);
    padled_set(8, 40, 0, 0);
    padled_set(9, 0, 40, 0);
    padled_set(10, 0, 0, 40);
    padled_set(11, 40, 40, 40);
    padled_hold_until = fm1_ms + 20000u;
    con_puts("top row from the left: red green blue white\r\n");
}
#endif

static void con_bench(void);
#if BLE_TEST                 /* the Bluetooth speed test (bribe/ble/ble_test.c) */
#include "../../bribe/ble/ble_test.h"
#include "fm1_power.h"
/* pwr: the supply's registers. pwr stock: M-VAVE's own power set-up first (the 1.3 V supply on its DC-DC, hal/fm1_power.h) */
#if !GLASS                   /* (their room is the screens') */
static void con_pwr(const char *p)
{
    uint32_t i, f;
    if (con_word(&p, "stock")) {
        f = irq_save();
        i = (uint32_t)fm1_power_stock();
        irq_restore(f);
        con_kv("pwr_moved", (int32_t)i);
    }
    for (i = 0; i < sizeof FM1_POWER_REGS; i++) {
        f = irq_save();
        con_hex(FM1_POWER_REGS[i], 2);
        con_puts("=");
        con_hex(fm1_p33_read(FM1_POWER_REGS[i]), 2);
        irq_restore(f);
        con_puts(" ");
    }
    con_puts("\r\nble_end 1\r\n");
}
/* the second core held (0) or started again (1) */
static void con_core1(int on)
{
    uint32_t f = irq_save();                              /* (so no job is out) */
    if (!on)
        fm1_cpu1_hold();
    else {
        fm1_guard_unlock_top();
        fm1_guard_pc_open();
        fm1_cpu1_start();
        fm1_guard_enable(FM1_GUARD_PC);
        fm1_guard_lock_top();
    }
    irq_restore(f);
}
#endif
static uint8_t con_ble_up;
static void con_ble_stat(void)
{
    const struct bt_stats *s = bt_look();
    con_kv("ble_up", con_ble_up);
    con_kv("ble_start_us", (int32_t)s->start_us);
    con_kv("ble_cal", (int32_t)s->cal);
    con_kv("ble_connected", (int32_t)s->connected);
    con_kv("ble_listening", (int32_t)s->listening);
    con_kv("ble_interval", (int32_t)s->interval);         /* x 1.25 ms */
    con_kv("ble_said", (int32_t)s->said);
    con_kv("ble_mtu", (int32_t)s->mtu);
    con_kv("ble_octets", (int32_t)s->octets);
    con_kv("ble_bytes", (int32_t)s->bytes);
    con_kv("ble_frames", (int32_t)s->frames);
    con_kv("ble_late_most_ms", (int32_t)s->late_most_ms);
    con_kv("ble_behind", (int32_t)s->behind);
    con_kv("ble_in", (int32_t)s->in);
    con_kv("ble_changes", (int32_t)s->changes);
    con_kv("ble_events", (int32_t)s->events);
    con_kv("ble_rx", (int32_t)s->rx);
    con_kv("ble_rx_bad", (int32_t)s->rx_bad);
    con_kv("ble_tx", (int32_t)s->tx);
    con_kv("ble_acked", (int32_t)s->acked);
    con_kv("ble_irqs", (int32_t)s->irqs);
    con_kv("ble_irq_us", (int32_t)(s->irq_ticks / 24u));
    con_kv("ble_irq_rx_most_us", (int32_t)(s->irq_most[0] / 24u));
    con_kv("ble_irq_ev_most_us", (int32_t)(s->irq_most[1] / 24u));
    con_kv("ble_end", 1);
}
static void con_ble_start(void)
{
    uint32_t f = irq_save();
    fm1_guard_unlock_top();                               /* the vectors, for the radio's two */
    bt_attach();
    fm1_guard_lock_top();
    irq_restore(f);
    con_ble_up = (uint8_t)bt_start(&fm1_ms);
    bt_clear();
}
#if GLASS
/* the main loop (bribe_only.c). The radio needs the DC-DC's supply, at every start: on the weak regulator, with both cores at
 * 360 MHz, its calibration crashed core 0. Once: not after a failed start, so a radio that crashes it can't keep it from playing */
static uint8_t glass_tried;
static void glass_service(void)
{
    if (glass_wanted() && !glass_tried && !con_ble_up && !bootguard.failed) {
        glass_tried = 1;
        fm1_power_stock();
        con_ble_start();
    }
    glass_idle(con_ble_up);
}
#endif
/* ble on | off | clear | stat | send BYTES EVERY_US (0: as fast as it goes) | stop */
static void con_ble(const char *p)
{
    int a, b;
    (void)a, (void)b;
#if !GLASS
    if (con_word(&p, "crumb")) {                          /* where the radio's start-up had got to (kept over a restart) */
        const volatile uint32_t *c = bt_crumb();
        for (a = 0; a < 6; a++) {
            con_hex(c[a], 8);
            con_puts(" ");
        }
        con_puts("\r\nble_end 1\r\n");
        return;
    }
    if (con_word(&p, "core1")) {                          /* ble core1 0 | 1 */
        con_core1(con_num(&p, &a) != 0);
        con_kv("core1", fm1_c1_on);
        con_puts("ble_end 1\r\n");
        return;
    }
#endif
    if (con_word(&p, "on")) {
        if (!con_ble_up) {
            con_ble_start();
        } else
            bt_enable(1);
    } else if (!con_ble_up)
        con_puts("ble on first\r\n");
    else if (con_word(&p, "off"))
        bt_enable(0);
    else if (con_word(&p, "clear"))
        bt_clear();
#if !GLASS
    else if (con_word(&p, "ask")) {                       /* ble ask LO HI TIMEOUT */
        uint32_t lo = con_num(&p, &a), hi = con_num(&p, &a);
        bt_ask(lo, hi, con_num(&p, &a));
    }
    else if (con_word(&p, "per"))
        bt_per(con_num(&p, &a));
    else if (con_word(&p, "stop"))
        bt_send(0, 0, 0);
    else if (con_word(&p, "send")) {
        uint32_t size = con_num(&p, &a), every = con_num(&p, &b);
        if (a && b)
            bt_send(size, every, 1);
        else
            con_puts("ble send BYTES EVERY_US\r\n");
    }
#endif
    con_ble_stat();
}
#endif
#ifdef OSC_BENCH             /* BRIBERSAW and the DX7, a speed test (bench/osc) */
int osc_count(void);
const char *osc_name(int i);
void osc_boot(void);
void osc_time(int i, uint32_t *out, void (*feed)(void));
const int32_t *osc_sound(int i, int h);
static int con_osc(const char **p);
#endif
#ifdef TRIBE_BENCH
static void con_tribebench(const char *p);
static void con_tribestat(void);
static void con_tribeclear(void);
static void con_tribe(const char *p);
#ifdef ENGINE_BENCH
static int con_eng(const char **p);
#endif
#endif
static void con_poly(void);
static void con_cpu2(int on);
static void con_dual(void);
static void con_reboot(void);
static void con_exec(const char *p)
{
    if (con_word(&p, "help") || con_word(&p, "?"))
        con_puts("status  dbg  inp  crash  params  memr ADDR [LEN]  flr OFF [LEN]  uboot yes\r\n");
    else if (con_word(&p, "status"))
        con_status();
    else if (con_word(&p, "bench"))
        con_bench();
#if BLE_TEST
    else if (con_word(&p, "ble"))
        con_ble(p);
#if !GLASS
    else if (con_word(&p, "pwr"))
        con_pwr(p);
#endif
#endif
#if BRIBE_KIT && !defined(TRIBE_BENCH)
    else if (con_word(&p, "kitstat"))
        con_kitstat();
    else if (con_word(&p, "kitclear"))
        con_kitclear();
#if BRIBE_ONLY
    else if (con_word(&p, "glo"))                       /* (as the buttons do) */
        mir_want = 1;
    else if (con_word(&p, "sel"))
        mir_want = 2;
    else if (con_word(&p, "buttons"))                   /* which are down: a bit each, by matrix number */
        con_kv("buttons", (int32_t)fm1_in.buttons);
    else if (con_word(&p, "home"))
        mir_want = 0;
#endif
    else if (con_word(&p, "share")) {                   /* which tracks the second core plays: nothing, as it sees fit (from power-on), else a number: a bit each, 1024 all the kits' rows on the first, 2048 every other one */
        extern int bribe_share;
        while (*p == ' ')
            p++;
        bribe_share = *p >= '0' && *p <= '9' ? 0 : -1;
        while (*p >= '0' && *p <= '9')
            bribe_share = bribe_share * 10 + (*p++ - '0');
        con_kv("share", bribe_share);
    }
#endif
#ifdef TRIBE_PROF
    else if (con_word(&p, "tribeprof")) {   /* where a running kit's time goes: render per kind, prepare, whole block (us, samples) */
        extern uint32_t tribe_prof[8][2], tribe_prof_prepare[2], tribe_prof_block[2], tribe_prof_sound[2], tribe_prof_mix;
        static const char* const ku[8] = {"kick_us", "snare_us", "clap_us", "tom_us", "rim_us", "hat_us", "cymbal_us", "bell_us"};
        static const char* const ks[8] = {"kick_n", "snare_n", "clap_n", "tom_n", "rim_n", "hat_n", "cymbal_n", "bell_n"};
        for (int k = 0; k < 8; k++) {
            if (!tribe_prof[k][1])
                continue;
            con_kv(ku[k], (int32_t)(tribe_prof[k][0] / 24u));
            con_kv(ks[k], (int32_t)tribe_prof[k][1]);
            tribe_prof[k][0] = tribe_prof[k][1] = 0;
        }
        {   /* what one timer read costs (the laps carry it) */
            extern uint32_t bribe_ticks(void);
            uint32_t t0 = bribe_ticks(), t1;
            for (int k = 0; k < 100; k++)
                (void)bribe_ticks();
            t1 = bribe_ticks();
            con_kv("ticks_read_ns", (int32_t)((t1 - t0) * 125u / 3u / 101u));
        }
        con_kv("prepare_us", (int32_t)(tribe_prof_prepare[0] / 24u));
        con_kv("prepares", (int32_t)tribe_prof_prepare[1]);
        con_kv("block_us", (int32_t)(tribe_prof_block[0] / 24u));
        con_kv("block_samples", (int32_t)tribe_prof_block[1]);
        con_kv("kit_job_us", (int32_t)(kit_job_sum / 24u));
        con_kv("kit_halves", (int32_t)kit_job_halves);
        con_kv("sound_us", (int32_t)(tribe_prof_sound[0] / 24u));
        con_kv("row_blocks", (int32_t)tribe_prof_sound[1]);
        con_kv("mix_us", (int32_t)(tribe_prof_mix / 24u));
        {
            extern uint32_t tribe_lap[6];
            static const char* const kl[6] = {"lap_env_us", "lap_levels_us", "lap_osc_us", "lap_osclevel_us", "lap_filter_us", "lap_out_us"};
            for (int k = 0; k < 6; k++)
                con_kv(kl[k], (int32_t)(tribe_lap[k] / 24u)), tribe_lap[k] = 0;
        }
        {
            extern uint32_t tribe_prof_event[3][3];
            static const char* const ke[3][3] = {{"on_us", "ons", "on_most_us"}, {"off_us", "offs", "off_most_us"}, {"other_us", "others", "other_most_us"}};
            for (int k = 0; k < 3; k++) {
                con_kv(ke[k][0], (int32_t)(tribe_prof_event[k][0] / 24u));
                con_kv(ke[k][1], (int32_t)tribe_prof_event[k][1]);
                con_kv(ke[k][2], (int32_t)(tribe_prof_event[k][2] / 24u));
                tribe_prof_event[k][0] = tribe_prof_event[k][1] = tribe_prof_event[k][2] = 0;
            }
        }
        {
            extern uint32_t tribe_prof_loop[3];
            con_kv("loop_events_us", (int32_t)(tribe_prof_loop[0] / 24u));
            con_kv("loop_rows_us", (int32_t)(tribe_prof_loop[1] / 24u));
            con_kv("loop_start_us", (int32_t)(tribe_prof_loop[2] / 24u));
            tribe_prof_loop[0] = tribe_prof_loop[1] = tribe_prof_loop[2] = 0;
        }
        {
            extern uint32_t tribe_prof_knob[3];
            con_kv("knob_cold_ns", tribe_prof_knob[2] ? (int32_t)(tribe_prof_knob[0] * 125u / 3u / tribe_prof_knob[2]) : 0);
            con_kv("knob_warm_ns", tribe_prof_knob[2] ? (int32_t)(tribe_prof_knob[1] * 125u / 3u / tribe_prof_knob[2]) : 0);
            tribe_prof_knob[0] = tribe_prof_knob[1] = tribe_prof_knob[2] = 0;
        }
        { extern uint32_t tribe_prof_on[6]; static const char *const kn[5] = {"on_pre_ns", "on_lfo_ns", "on_patch_ns", "on_env_ns", "on_pitch_ns"};
          for (int i = 0; i < 5; i++) { con_kv(kn[i], (int32_t)(tribe_prof_on[i] * 125u / 3u)); tribe_prof_on[i] = 0; } }
        { extern uint32_t tribe_prof_upkeep[2]; con_kv("upkeep_us", (int32_t)(tribe_prof_upkeep[0] / 24u)); con_kv("zero_us", (int32_t)(tribe_prof_upkeep[1] / 24u)); tribe_prof_upkeep[0] = tribe_prof_upkeep[1] = 0; }
        { extern uint32_t tribe_prof_voice; con_kv("voice_us", (int32_t)(tribe_prof_voice / 24u)); tribe_prof_voice = 0; }
        tribe_prof_sound[0] = tribe_prof_sound[1] = tribe_prof_mix = 0;
        tribe_prof_prepare[0] = tribe_prof_prepare[1] = tribe_prof_block[0] = tribe_prof_block[1] = 0;
    }
#endif
#ifdef OSC_BENCH
    else if (con_osc(&p))
        ;
#endif
#ifdef TRIBE_BENCH
#ifdef ENGINE_BENCH
    else if (con_eng(&p))
        ;
#endif
    else if (con_word(&p, "tribebench"))
        con_tribebench(p);
    else if (con_word(&p, "tribestat"))
        con_tribestat();
    else if (con_word(&p, "tribeclear"))
        con_tribeclear();
    else if (con_word(&p, "tribe"))
        con_tribe(p);
#endif
#if !BRIBE_ONLY
    else if (con_word(&p, "poly"))
        con_poly();
    else if (con_word(&p, "cpu2on"))
        con_cpu2(1);
    else if (con_word(&p, "cpu2off"))
        con_cpu2(0);
    else if (con_word(&p, "dual"))
        con_dual();
#endif
    else if (con_word(&p, "reboot"))
        con_reboot();
    else if (con_word(&p, "dbg"))
        con_dbg();
#if BRIBE_ONLY
    else if (con_word(&p, "freeze"))                       /* a test of the freeze record: the main loop stops */
        for (;;) ;
#endif
    else if (con_word(&p, "clk")) {         /* the clock registers, and the core's speed by the 24 MHz timer */
        uint32_t i, t0, t1, t2;
        for (i = 0; i < 8u; i++)
            con_kx("clk", fm1_clk_reg(i));
#if BRIBE_ONLY
        {
            extern uint32_t bribe_maths(int which, uint32_t n);
            static const char *const NAME[5] = {"m_none_ns", "m_exp2f_ns", "m_expf_ns", "m_powf_ns", "m_ddiv_ns"};
            for (i = 0; i < 5u; i++)
                con_kv(NAME[i], (int32_t)(bribe_maths((int)i, 64u) * 1000u / 24u / 64u));
        }
#endif
        t2 = 0xFFFFFFFFu;                   /* the best of short runs is the clock; a long one, what is left of it */
        for (i = 0; i < 400u; i++) {
            t0 = fm1_ticks();
            fm1_nops(30u);
            t1 = fm1_ticks() - t0;
            if (i > 3u && t1 < t2)
                t2 = t1;
        }
        con_kv("best_3000_ticks", (int32_t)t2);
        {   /* where the time goes: a histogram of 3000-nop runs, in ticks over the best */
            uint32_t h[8] = {0}, lost = 0;
            for (i = 0; i < 4000u; i++) {
                uint32_t o;
                t0 = fm1_ticks();
                fm1_nops(30u);
                o = fm1_ticks() - t0 - t2;
                lost += o;
                h[o < 4u ? 0 : o < 24u ? 1 : o < 72u ? 2 : o < 144u ? 3 : o < 288u ? 4 : o < 720u ? 5 : o < 2400u ? 6 : 7]++;
            }
            for (i = 0; i < 8u; i++)
                con_kv("runs", (int32_t)h[i]);
            con_kv("lost_permille", (int32_t)(lost * 10u / (4u * (t2 * 10u + lost / 400u) / 1u)));
            con_kv("lost_ticks", (int32_t)lost);
        }
    }
    else if (con_word(&p, "crash"))
        con_crash();
    else if (con_word(&p, "inp"))
        con_inp();
#if !BRIBE_ONLY
    else if (con_word(&p, "params"))
        con_params();
#endif
#if BOARD_SMK37
    else if (con_word(&p, "smk"))
        con_smk();
    else if (con_word(&p, "padtest"))
        con_padtest();
    else if (con_word(&p, "leds"))
        con_leds();
#endif
    else if (con_word(&p, "memr"))
        con_memr(p);
#if FELUCCA_FLASH
    else if (con_word(&p, "flr"))
        con_flr(p);
#endif
    else if (con_word(&p, "uboot")) {
        if (con_word(&p, "yes")) {
            con_puts("entering UBOOT\r\n");
            usb.uboot_req = 1;                         /* main loop: same path as the SysEx key */
        } else {
            con_puts("type 'uboot yes'\r\n");
        }
    } else if (*p)
        con_puts("? (help)\r\n");
}

static void cdc_task(void)                              /* main loop */
{
    if (cdc.dtr && !con.dtr_seen) {
        con_puts("\r\nFelucca ");
        con_puts(FELUCCA_VERSION);
        con_puts(" console - 'help'\r\n> ");
    }
    con.dtr_seen = cdc.dtr;
    while (ci_r != ci_w) {
        char c;
        RING_PUBLISH();                                /* usb_poll (producer) can preempt us */
        c = (char)cdc_in[ci_r % CI_N];
        RING_PUBLISH();
        ci_r++;
        if (c == '\r' || c == '\n') {
            if (c == '\n' && con.len == 0)
                continue;                              /* the LF of a CR LF */
            con_puts("\r\n");
            con.line[con.len] = 0;
            con.stalled = 0;
            con_exec(con.line);
            con.len = 0;
            con_puts("> ");
        } else if (c == 0x7F || c == 0x08) {
            if (con.len) {
                con.len--;
                con_puts("\b \b");
            }
        } else if (c >= ' ' && c < 0x7F && con.len + 1u < CON_LINE) {
            con.line[con.len++] = c;
            con_putc(c);
        }
    }
}
