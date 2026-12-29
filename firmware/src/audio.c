/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* I2S output (ALNK0 -> external codec) and the
 * audio ISR: per half buffer, blocks of CTL samples: mix_block (fx.c: events ->
 * each synth part -> dist -> level / pan -> sends -> buses -> master) -> USB audio (uac_tap) -> the metronome's
 * click (click.c, the DAC only) -> 24-bit stereo. */
/* registers: hal/fm1_audio.h */
#define HALF_WORDS (HALF_FRAMES * 2u)
#define DAC_TICKS 544u            /* TIMER4 ticks per I2S frame (24 MHz / 44,117.6 Hz) */
#define CPU_AVG (4096u / HALF_FRAMES)   /* halves the load meter averages: ~93 ms whatever the half */
#define OUT_SHIFT 7               /* Q15 -> 24-bit, -6 dBFS ceiling (M0f ran clean at -18 dBFS) */

static int32_t abuf[2u * HALF_WORDS] __attribute__((aligned(4)));

/* diagnostics, kept across resets and UBOOT entry: read with `fm1t memr` */
#define DBG_MAGIC 0x44424731u                       /* "DBG1" */
struct felucca_dbg {
    uint32_t magic, halves, max_us, nested, in_audio, late, timer_irqs, ui_frames;
    uint32_t last_us, cpu_q8, boots;
    uint32_t stage, page, home;           /* where the main loop is (breadcrumbs) */
    uint32_t prev_stage, prev_page, prev_home, prev_rst, prev_frames;   /* as found at boot */
} felucca_dbg __attribute__((section(".noinit")));
static volatile uint32_t audio_halves, audio_max_us;
static volatile uint32_t t5_nested_ticks;              /* TIMER4 ticks TIMER5 spent nested in this ISR (main.c) */
static uint32_t audio_cpu_rem;                         /* keep the fractional IIR step: no low-load bias */

#if BRIBE_ONLY
static void audio_block(int32_t *out, uint32_t n)       /* the USB stream, and our own output */
{
    mi_r = mi_w;                                        /* (MIDI notes in: nobody plays them, and a full ring stops EP1) */
    (void)out;                                          /* (bribe_halves filled it) */
    (void)n;                                            /* (the stream had the whole half at its start: bribe_halves) */
}
#else
static void audio_block(int32_t *out, uint32_t n)       /* mix (fx.c), then Q15 -> 24 bit */
{
    uint32_t i;
    mix_block(out, n);
#if FELUCCA_UAC
    uac_tap(out, n);                                    /* the USB audio input: the same master output */
#endif
    if (fx_usb_fixed)                                   /* USB LEVEL FIXED: USB took the full level, the DAC */
        usb_fixed_dac(out, n);                          /* (speaker, headphones) gets MASTER's (fx.c) */
    if (!scope_mix)                                     /* the HOME scope (SCOPE OUT): the music, before the click */
        for (i = 1; i < n; i += 2u)                     /* (MIX: fx.c mix_block took it) */
            scope_buf[scope_w++ & (SCOPE_N - 1u)] = (int16_t)out[2u * i];
#if FELUCCA_UAC_OUT
    usb_play_mix(out, n, (int32_t)song.master_q12);      /* the USB playback (EP3), at MASTER; not in the USB input */
#endif
    click_render(out, n);                               /* the metronome (click.c): the DAC only, not USB */
    for (i = 0; i < n; i++) {
        out[2u * i] *= 1 << OUT_SHIFT;
        out[2u * i + 1u] *= 1 << OUT_SHIFT;
    }
}

#endif

/* Overload: two halves in a row above 93 % (the render plus TIMER5 nested in it), fade one voice over the
 * next block, and one more each half while it lasts. Keep each part's
 * lowest POLY note and MONO / LEGATO / UNISON lead, as the shared budget does. */
#if BRIBE_ONLY
static uint32_t half_due;                              /* when this half's interrupt was due */
#endif
static volatile uint8_t shed_req;
volatile uint32_t cpu_crit;                            /* overloads seen (shed_check): the FMINI pop-up "Warning: CPU High" (fmini_app.c) */
static uint8_t shed_over;                              /* bit k: the half k halves ago was over 93 % */
#define SHED_TICKS ((HALF_FRAMES * 1000000u / FS) * 93u / 100u * FM1_TICKS_PER_US)   /* 93 % of a half */
static uint32_t shed_count;

/* end of a half: all = its ticks, TIMER5 nested in it included -> the render alone in us. The deadline sees
 * both; shed after 2 overloaded halves in a row (out of line: keeps the ISR's render loops as they were) */
static __attribute__((noinline)) uint32_t shed_check(uint32_t all)
{
#if BRIBE_ONLY                                          /* (how late the next half is, against what the ring has spare) */
    shed_over = (int32_t)(fm1_ticks() - half_due - HALF_FRAMES * 544u) > (int32_t)(BRIBE_DEEP * 544u * 85u / 100u) ? 3u : 0u;
#else
    shed_over = (uint8_t)(shed_over << 1 | (all > SHED_TICKS));
#endif
    if ((shed_over & 3u) == 3u) {
        shed_req = 1;
        cpu_crit++;
    }
    return (all - t5_nested_ticks) / FM1_TICKS_PER_US;
}

#if !BRIBE_ONLY
static void shed_voice(void)
{
    uint32_t p, i;
    voice_t *best = 0;
    for (p = 0; p < NPART; p++)
        for (i = 0; i < NVOICE; i++) {
            voice_t *v = &trk[p].v[i];
            if (v->active && !v->gate && v->stage != 4u && (!best || v->env < best->env))
                best = v;
        }
    if (best) {
        voice_kill(best);
        shed_count++;
        return;
    }
    for (p = 0; p < NPART; p++) {
        const track_t *t = &trk[p];
        uint32_t mode = trk_vmode(t), low = mode == V_POLY ? lowest_held(t) : 0u;
        for (i = 0; i < NVOICE; i++) {
            voice_t *v = &trk[p].v[i];
            if (v->active && v->gate && v->stage != 4u &&
                ((mode == V_POLY && i != low) || (mode != V_POLY && i > 0u))) {
                if (!best || v->age < best->age)
                    best = v;
            }
        }
    }
    if (best) {
        voice_kill(best);
        shed_count++;
    }
}

#endif

#if FELUCCA_UAC_STEMS && !BRIBE_ONLY
static uint8_t bribe_turn;
/* Bribe Link: the next half of the Deluge's track (bribe/bribe_voice.cpp), while its audio is being read */
static __attribute__((noinline)) void bribe_half(uint8_t feed)
{
    if (feed)
        bribe_on = (uint8_t)bribe_render(bribe_out[0], bribe_out[1], HALF_FRAMES);
    else if (bribe_on || bribe_generation()) {
        bribe_on = 0;
        bribe_reset(0);
    }
}
#endif

#if BRIBE_KIT && !defined(TRIBE_BENCH)
/* Bribe Link: the Deluge's kit rows (bribe_kit_job), on the second core while this one plays its track. Not while the
 * host isn't reading: bribe_half() may clear everything then */
static uint8_t kit_other, kit_job, kit_back;
#if !BRIBE_ONLY
static uint8_t kit_made;
#endif
volatile uint32_t kit_lost, kit_wait_most;
/* console kitstat: the job's own time (ticks of 1/24 us), its sum and halves for the mean, the worst; kitclear */
volatile uint32_t kit_job_most, kit_job_sum, kit_job_halves, kit_half_most;
volatile uint32_t syn_job_sum, syn_job_most;            /* the same for the synth tracks, on this core */
static volatile uint32_t kit_job_last;
#if BRIBE_ONLY
/* The screen's load meter (bribe_face.c): the busiest 16 halves in a row (23 ms) of either core since last asked, in
 * thousandths of what they have. Measured: notes begin to be let go when this passes 780 to 830, whatever the mean says */
#define LOAD_RUN 16u
static volatile uint32_t load_most, load_said;           /* since the screen asked, since the Deluge was told (bribe_fm1.c) */
static void load_half(uint32_t first, uint32_t second)
{
    static uint32_t ring[2][LOAD_RUN], sum[2], at;
    sum[0] += first - ring[0][at];
    sum[1] += second - ring[1][at];
    ring[0][at] = first;
    ring[1][at] = second;
    at = (at + 1u) % LOAD_RUN;
    first = sum[0] > sum[1] ? sum[0] : sum[1];
    load_most = first > load_most ? first : load_most;
    load_said = first > load_said ? first : load_said;
}
#endif
static void kit_run(uint32_t n)
{
    const uint32_t t = fm1_ticks();
    bribe_kit_job(n);
    const uint32_t d = fm1_ticks() - t;
    kit_job_sum += d;
    kit_job_last = d;
    kit_job_halves++;
    kit_job_most = d > kit_job_most ? d : kit_job_most;
}
#if BRIBE_ONLY
_Static_assert(BRIBE_HALF == HALF_FRAMES, "bribe.h, core.h");
#define DUE_TICKS (HALF_FRAMES * 544u)              /* a half: the output's clock and TIMER4 come from the same crystal */
uint32_t bribe_behind;
/* The interrupt is on time, or late by what the halves before it took too long. Its request is one bit: two that came
 * during one long half are one, so the clock says how many are owed. 0: nothing is */
static int half_begin(uint32_t now)
{
    static uint8_t set;
    const int32_t late = (int32_t)(now - half_due);
    if (!set || late > (int32_t)(6u * DUE_TICKS) || late < -(int32_t)(2u * DUE_TICKS)) {
        set = 1;
        half_due = now;
    } else if (late < -(int32_t)(DUE_TICKS / 2u))
        return 0;                                   /* made already (half_more) */
    else if (late < 0)
        half_due = now;                             /* the earliest it has come: that's on time */
    half_late = now - half_due;
    return 1;
}
static int half_more(void)                          /* after a half: is one owed that no request is left for? */
{
    const int32_t late = (int32_t)(fm1_ticks() - half_due);     /* (already the next one's) */
    return late >= (int32_t)DUE_TICKS || (late > 240 && !(fm1_audio_pending() & FM1_AUDIO_HALF));
}
/* Every voice runs a half ahead: what both cores made last half goes into the USB stream now, at a steady moment however
 * long this half's render is (usb.c UA_LO), and this half's work has the whole half on both cores. */
static __attribute__((noinline)) void bribe_halves(int32_t *out)   /* out: the half our own output plays next */
{
    const int32_t *ch[BRIBE_CHANNELS];
    uint32_t c, t;
#if FELUCCA_CPU2
    if (kit_other) {                                /* last half's job: done by now */
        t = fm1_ticks();
        if (C1_WAIT())
            kit_lost++;
        t = fm1_ticks() - t;
        kit_wait_most = t > kit_wait_most ? t : kit_wait_most;
    }
#endif
    kit_other = 0;
    t = fm1_ticks() - half_due;                     /* (after the wait: both cores begin now) */
    bribe_behind = (int32_t)t > 0 ? t : 0u;
    if (bribe_behind > BRIBE_DEEP * 544u)
        felucca_dbg.late++;                         /* past what the ring has spare */
    bribe_kit_sum();
    for (c = 0; c < BRIBE_CHANNELS; c++)
        ch[c] = kit_job && (bribe_used[kit_back] >> c & 1u) ? bribe_out[kit_back][c] : 0;
    kit_back ^= 1u;
    kit_job = uac.feed != 0;
    if (!kit_job) {                                 /* nobody reads: forget everything (the other core is idle) */
        if (bribe_on || bribe_generation() || bribe_kit_generation())
            bribe_reset(0);
        bribe_on = 0;
        memset(out, 0, HALF_WORDS * sizeof *out);
        return;
    }
    bribe_kit_start(kit_back);
#if FELUCCA_CPU2
    if (C1_RUN(kit_run, HALF_FRAMES))
        kit_other = 1;
#endif
    uac_tap_half(ch, bribe_mark[kit_back ^ 1u]);
    bribe_jack(out, ua_wide, UA_N, ua_w, (uint32_t)song.master_q12);    /* (now, before the voices: a half that's long mustn't make it late) */
    bribe_on = 1;
    t = fm1_ticks();
    bribe_render(0, 0, HALF_FRAMES);
    t = fm1_ticks() - t;
    syn_job_sum += t;
    syn_job_most = t > syn_job_most ? t : syn_job_most;
    if (!kit_other)
        kit_run(HALF_FRAMES);
}
#else
/* The kit runs a half ahead: the job started here has the whole half on the other core, and goes out in the next one
 * (the Deluge waits 128 frames more for it). This core never waits for it but at the start of the next half. */
static void kit_half_start(void)
{
#if FELUCCA_CPU2
    if (kit_other) {                                /* last half's job: done by now */
        uint32_t t = fm1_ticks();
        if (C1_WAIT())
            kit_lost++;
        t = fm1_ticks() - t;
        kit_wait_most = t > kit_wait_most ? t : kit_wait_most;
    }
#endif
    kit_other = 0;
    kit_front = kit_back;                           /* what was made last half goes out in this one */
    kit_on = kit_made;
    kit_back ^= 1u;
    kit_job = uac.feed != 0;
    kit_made = kit_job && bribe_kit_generation() != 0u;
    if (!kit_job)
        return;
    bribe_kit_start(kit_back);
#if FELUCCA_CPU2
    if (C1_RUN(kit_run, HALF_FRAMES))
        kit_other = 1;
    else
#endif
        kit_run(HALF_FRAMES);
}
#endif
#endif
#ifdef TRIBE_BENCH
/* Speed test: a TRIBE kit in every half, on this core or the other */
static uint8_t tribe_other;                         /* the second core has it */
static uint32_t tribe_wait, tribe_wait_most, tribe_whole, tribe_whole_most;
#ifdef ENGINE_BENCH
/* The five engines: each core its own parts, side by side, a half ahead (as bribe_halves()) */
static uint8_t eng_back, eng_made;
static void tribe_half_start(void)
{
    const int32_t *ch[7];
    uint32_t c;
    if (tribe_other && C1_WAIT())
        tribe_lost++;
    for (c = 0; c < 7u; c++)
        ch[c] = !eng_made || c < 2u ? 0 : c < 4u ? eng_out0[eng_back][c - 2u] : tribe_out[eng_back][c - 4u];
    uac_tap_half(ch, 0);
    eng_back ^= 1u;
    eng_buffers(eng_back);
    if (tribe_set) {
        tribe_set = 0;
        tribe_on = eng_cfg[1] || eng_cfg[3] || eng_cfg[7] || eng_cfg[9];
        eng_start((const uint32_t *)eng_cfg);
    }
    tribe_other = 0;
    eng_made = tribe_on;
    if (!tribe_on)
        return;
    if (C1_RUN(eng_job, 1))
        tribe_other = 1;
    else
        tribe_lost++;
    eng_job(0);
}
#else
static void tribe_half_start(void)
{
    if (tribe_set) {                                /* from the console: begin again */
        tribe_set = 0;
        tribe_on = tribe_cfg[1] != 0u;
        tribe_start(tribe_cfg[0], tribe_cfg[1], tribe_cfg[3]);
    }
    tribe_other = 0;
    if (!tribe_on)
        return;
#if FELUCCA_CPU2
    if (tribe_cfg[2] && C1_RUN(tribe_job, 0))
        tribe_other = 1;
    else
#endif
        tribe_job(0);
}
#endif
static void tribe_half_end(void)
{
#if FELUCCA_CPU2 && !defined(ENGINE_BENCH)
    if (tribe_other) {
        uint32_t t = fm1_ticks();
        if (C1_WAIT())
            tribe_lost++;
        t = fm1_ticks() - t;
        tribe_wait_most = t > tribe_wait_most ? t : tribe_wait_most;
    }
#endif
}
#endif
void fm1_alnk0_irq(void)                       /* via isr_alnk0 (hal/fm1_isr.S) */
{
    uint8_t p;
    uint32_t t0;
    felucca_dbg.in_audio = 1;                   /* first: TIMER5 nests from here on (main.c) */
    p = fm1_audio_pending();
    t0 = fm1_ticks();
    t5_nested_ticks = 0;
    fm1_audio_ack_aux(p);
#if BRIBE_ONLY
    if (p & FM1_AUDIO_HALF)
        fm1_audio_ack_half();
    if ((p & FM1_AUDIO_HALF) && half_begin(t0)) {
more:;
#else
    if (p & FM1_AUDIO_HALF) {
#endif
        uint32_t half = fm1_audio_free_half(), b, us;
        int32_t *o = &abuf[half * HALF_WORDS];
#if BRIBE_ONLY
                                                        /* (acknowledged) now: a render that runs over is then followed by the next half at
                                                         * once. Acknowledged at the end, the next half's request went too and
                                                         * its 64 frames were never made */
#endif
        if (shed_req) {
            shed_req = 0;
#if FELUCCA_UAC_STEMS
#if BRIBE_ONLY
            bribe_shed();
#else
            if (bribe_voices() > 1 && (bribe_turn ^= 1u))
                bribe_shed();                           /* take turns: the Deluge's track, our own voices */
            else
#endif
#endif
#if !BRIBE_ONLY
            shed_voice();
#endif
        }
#if FELUCCA_UAC
        uac_render_start();
#endif
#if FELUCCA_UAC_STEMS
#ifdef TRIBE_BENCH
        tribe_half_start();
#if !BRIBE_ONLY
        bribe_half(uac.feed);
#endif
        tribe_half_end();
#elif BRIBE_ONLY
        bribe_halves(o);
#elif BRIBE_KIT
        kit_half_start();
        bribe_half(kit_job);                            /* (as the kit saw it: never a reset under its job) */
#else
        bribe_half(uac.feed);
#endif
#endif
        for (b = 0; b < HALF_FRAMES; b += CTL) {
#if FELUCCA_UAC_STEMS
            bribe_at = b;
#endif
#ifdef FM1_INPUT_LAT
            kb_out_tick = t0 + (HALF_FRAMES + b) * DAC_TICKS;   /* when this block plays (seq.c kb_lat) */
#endif
            audio_block(o + 2u * b, CTL);
        }
#if !BRIBE_ONLY
        fm1_audio_ack_half();
#endif
        audio_halves++;
#if BRIBE_ONLY && BRIBE_KIT && !defined(TRIBE_BENCH)
        load_half(fm1_ticks() - t0, kit_job_last);
#endif
        us = shed_check(fm1_ticks() - t0);
        if (us > audio_max_us)
            audio_max_us = us;
#if BRIBE_KIT && !defined(TRIBE_BENCH)
        if (kit_job && us > kit_half_most)
            kit_half_most = us;
#endif
        {
            uint32_t load = song.cpu_q8 * (CPU_AVG - 1u) + (us * 256u) / (HALF_FRAMES * 1000000u / FS) + audio_cpu_rem;
            song.cpu_q8 = load / CPU_AVG;
            audio_cpu_rem = load % CPU_AVG;
        }
#if !BRIBE_ONLY
        if (fm1_audio_free_half() != half)
            felucca_dbg.late++;                         /* the DMA moved on while we rendered */
#endif
        felucca_dbg.halves++;
#if BRIBE_ONLY
        fm1_beat_halves++;
#endif
        felucca_dbg.last_us = us;
        if (us > felucca_dbg.max_us)
            felucca_dbg.max_us = us;
        felucca_dbg.cpu_q8 = song.cpu_q8;
#if BRIBE_ONLY
        half_due += DUE_TICKS;
        if (half_more()) {
            t0 = fm1_ticks();
            t5_nested_ticks = 0;
            half_late = t0 - half_due;
            goto more;
        }
#endif
    }
    felucca_dbg.in_audio = 0;
}
extern void isr_alnk0(void);

static void audio_init(void)                   /* codec and ALNK0 bring-up (fm1_audio.h) */
{
    uint32_t i;
    for (i = 0; i < 2u * HALF_WORDS; i++)
        abuf[i] = 0;
    fm1_audio_init(abuf, HALF_WORDS, isr_alnk0, 3);
}
