/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Charles Vestal
 * This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0. If a copy of the MPL was not
 * distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.
 * From felucca-bsp chip/fm1_clock.h (github.com/hugelton/felucca-bsp), changed for BribeFM1: the flash controller's
 * chip-select pause goes along, and less of it is kept. */
/* The FM-1's clock, 360 MHz whichever boot loader started us.
 *
 * V15's boot loader leaves 360 MHz: PLL1 = 24 MHz / 12 * 270 = 540 MHz, the system clock 2/3 of it, HSB /2 = 180, LSB /3
 * = 60. V16's leaves 320 (the 480 MHz main PLL, PLL1 off), HSB 160, LSB 53.3, and it stays in the flash when another
 * firmware goes on after it: every load is 12 % higher (measured 2026-12-29). Update packages don't write that area.
 *
 * The steps: onto the crystal while PLL1 starts, pick it, back. From RAM with interrupts off (the flash's clock moves
 * under it), waits on TIMER4 (the crystal). The flash's chip select stays high 8 HSB clocks under V16's, 9 under V15's:
 * 50 ns both. The supply must be up first (fm1_supply, fm1_cpu1.h). */
#pragma once
#include <stdint.h>
#include "fm1_flash.h"

#define CLK_HSB_CON   REG32(0x10008u)                   /* [17:16] HSB divider - 1, [10:8] LSB divider - 1 */
#define CLK_MUX_CON   REG32(0x1000Cu)                   /* bit 8: the system clock from the PLL mux */
#define CLK_SYS_CON   REG32(0x10014u)                   /* [7:0]: 6 = PLL1 * 2/3 */
#define CLK_PLL1_CON0 REG32(0x119A8u)                   /* [1:0] enable, run */
#define CLK_PLL1_CON1 REG32(0x119ACu)                   /* [11:0] multiplier - 2 */
#define CLK_360_SYS   6u
#define CLK_360_PLL0  0x0940022Bu
#define CLK_360_PLL1  0x0750310Cu
#define CLK_360_HSB   0x00010200u

static uint8_t fm1_clock_was;                           /* the source we were started on (the console's) */
static int8_t fm1_clock_did;                            /* 0 nothing to do, 1 set, -1 set but reads back wrong, -2 left alone */

static int fm1_clock_is_360(void)
{
    return (CLK_SYS_CON & 0xFFu) == CLK_360_SYS && CLK_PLL1_CON0 == CLK_360_PLL0 &&
           (CLK_PLL1_CON1 & 0x07FFFFFFu) == CLK_360_PLL1 && (CLK_MUX_CON & (1u << 8));
}

RAMINL void fm1_clock_wait_us(uint32_t us)              /* (inline: RAM code calls nothing) */
{
    uint32_t t0 = T4_CNT;
    while ((uint32_t)(T4_CNT - t0) < us * 24u)
        ;
}

static RAMFN void fm1_clock_360_ram(void)
{
    uint32_t sfc;
    fl_cache_idle();
    fl_csync();
    while ((int32_t)SFC_CON < 0)                        /* the flash controller idle: nothing below reads the flash */
        ;
    CLK_MUX_CON &= ~(1u << 8);                          /* on the crystal */
    fl_csync();
    fm1_clock_wait_us(20);
    CLK_PLL1_CON0 = CLK_360_PLL0 & ~3u;
    CLK_PLL1_CON1 = CLK_360_PLL1;
    CLK_PLL1_CON0 |= 1u;
    fm1_clock_wait_us(100);
    CLK_PLL1_CON0 |= 2u;
    fm1_clock_wait_us(900);                             /* its lock */
    CLK_SYS_CON = (CLK_SYS_CON & ~0xFFu) | CLK_360_SYS;
    CLK_HSB_CON = (CLK_HSB_CON & ~0x30700u) | CLK_360_HSB;
    sfc = SFC_CON;
    if (((sfc >> 20) & 15u) == 8u) {                    /* the chip-select pause, before the faster clock */
        SFC_CON = 0;
        fl_csync();
        SFC_CON = sfc + (1u << 20);
        fl_csync();
    }
    CLK_MUX_CON |= (1u << 6) | (1u << 7);
    CLK_MUX_CON |= 1u << 8;                             /* and back */
    fl_csync();
    fm1_clock_wait_us(20);
}

/* interrupts off, core 1 held, the supply up: the caller's */
static void fm1_clock_360(void)
{
    fm1_clock_was = (uint8_t)CLK_SYS_CON;
    if (fm1_clock_is_360()) {
        fm1_clock_did = 0;
        return;
    }
    FL_FAR(fm1_clock_360_ram)();
    fm1_clock_did = fm1_clock_is_360() ? 1 : -1;
}
