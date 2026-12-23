/* SPDX-License-Identifier: GPL-3.0-only */
/* Where a frozen FM-1 was (BRIBE_ONLY). A hang leaves no crash record: the watchdog resets after 8 s and that's all.
 * So TIMER5's interrupt runs at priority 6, above the render and the USB service, and hands its old work (fm1_timer5_irq)
 * to a software interrupt at the old priority. When the main loop hasn't fed the watchdog for 1.5 s it notes what was
 * running 8 times, 0.1 s apart, and restarts. If even this stops, the core itself did: only the watchdog's reset is
 * seen, and the history says so (console `crash`). */
#pragma once
#include "fm1_irq.h"
#include "fm1_sys.h"
#include "fm1_timer.h"

#define FM1_HANG_MAGIC 0x474E4148u           /* "HANG" */
typedef struct {
    uint32_t magic, count, uptime_ms, batt, ticks[2], halves[2];
    uint32_t pc[8], rets[8], stack[48];
    uint32_t starts, ran_ms, batt_now, batt_min;
    struct { uint32_t rst, ran_ms, batt; } was[8];   /* the last starts: why, and how long the one before it had run */
} fm1_hang_t;
fm1_hang_t fm1_hang __attribute__((section(".noinit")));
static volatile uint32_t fm1_beat_ticks, fm1_beat_halves;     /* the old TIMER5 work and the render, counted by them */
static void fm1_beat_restart(void);          /* application: a restart that isn't a failed start */

static void fm1_beat_boot(uint32_t rst)
{
    if (fm1_hang.magic != FM1_HANG_MAGIC) {
        uint32_t i;
        for (i = 0; i < sizeof fm1_hang / 4u; i++)
            ((volatile uint32_t *)&fm1_hang)[i] = 0;
        fm1_hang.magic = FM1_HANG_MAGIC;
    }
    fm1_hang.was[fm1_hang.starts & 7u].rst = rst;
    fm1_hang.was[fm1_hang.starts & 7u].ran_ms = fm1_hang.ran_ms;
    fm1_hang.was[fm1_hang.starts & 7u].batt = fm1_hang.batt_now;
    fm1_hang.starts++;
    fm1_hang.ran_ms = 0;
    fm1_hang.batt_min = 0;
}

void fm1_beat_irq(const uint32_t *f)
{
    static uint32_t seen, still, tenth;
    uint32_t i, k;
    fm1_timer5_ack();
    FM1_ILAT_SET = 1u;
    if (++tenth == 10u) {
        tenth = 0;
        fm1_hang.ran_ms++;
    }
    if (fm1_beats != seen || !seen) {
        seen = fm1_beats;
        still = 0;
        return;
    }
    if (++still < 15000u || still % 1000u)
        return;
    k = still / 1000u - 15u;
    if (!k) {
        fm1_hang.count++;
        fm1_hang.uptime_ms = fm1_hang.ran_ms;
        fm1_hang.batt = fm1_hang.batt_now;
        fm1_hang.ticks[0] = fm1_beat_ticks;
        fm1_hang.halves[0] = fm1_beat_halves;
        for (i = 0; i < 48u; i++)
            fm1_hang.stack[i] = (uint32_t)(uintptr_t)(f + 7u + i) < 0x01C7C000u ? f[7u + i] : 0u;
    }
    if (k < 8u) {
        fm1_hang.pc[k] = f[4];
        fm1_hang.rets[k] = f[5];
        return;
    }
    fm1_hang.ticks[1] = fm1_beat_ticks;
    fm1_hang.halves[1] = fm1_beat_halves;
    fm1_beat_restart();
}
extern void isr_beat(void);

FM1_INLINE void fm1_beat_start(void (*isr)(void), uint32_t prio)   /* IRQs off */
{
    fm1_irq_attach(FM1_IRQ_SOFT0, isr, prio);
    fm1_timer5_start(isr_beat, 6);
}
FM1_INLINE void fm1_beat_ack(void) { FM1_ILAT_CLR = 1u; }
