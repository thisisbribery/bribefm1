/* SPDX-License-Identifier: GPL-3.0-only */
/* The Bluetooth speed test (ble_test.c), as the console sees it */
#pragma once
#include <stdint.h>
struct bt_stats {
    uint32_t bytes, frames, late_most_ms, behind, in, changes;
    uint32_t irqs, irq_ticks, irq_most[2];   /* the radio's interrupts, the audio's that came in between counted too */
    uint32_t start_us, since;
    uint32_t connected, listening, interval, mtu, octets, events, rx, rx_bad, tx, acked, cal, said;
};
void bt_attach(void);                        /* interrupts off and the vectors open: the caller's */
int bt_start(volatile uint32_t *ms);
void bt_enable(int on);
void bt_send(uint32_t size, uint32_t every_us, int on);
void bt_ask(uint32_t lo, uint32_t hi, uint32_t timeout);
void bt_per(uint32_t n);
void bt_clear(void);
/* GLASS=1 (ble_glass.c) */
void glass_from_deluge(uint32_t pkt, uint32_t now);
uint32_t glass_to_deluge(uint32_t now);
int glass_wanted(void), glass_listening(void);
void glass_idle(int up);
const volatile uint32_t *bt_crumb(void);
const struct bt_stats *bt_look(void);
