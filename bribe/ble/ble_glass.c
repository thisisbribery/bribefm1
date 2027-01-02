/* SPDX-License-Identifier: GPL-3.0-only */
/* GLASS=1 (tools/build.py): Glass over this FM-1's Bluetooth. The Deluge sends what it has for Glass on the USB lead's second MIDI
 * cable (number 1), beside the notes, and it goes out here as Bluetooth MIDI from "BribeFM1 XXXX"; what Glass sends goes back the
 * same way. SysEx only. The radio is slower than the lead and a packet can't be refused (the notes come in the same ones), so the
 * Deluge is told how many have been taken and never has more than GL_IN on the way. Control packets are song positions on that
 * cable: from the Deluge F2 0 0 a new start, F2 1 0 still there; from here F2 and the count taken, 14 bits, from its start.
 * The radio comes on with the first start heard, so with a Deluge that doesn't know of this nothing's different.
 * The stack is Henri David's (bt/: GPL-3.0-only OR MPL-2.0, from Optimist by way of fm1-base), the radio felucca-bsp's (chip/).
 * A unit of its own: its memory goes to the pool (bribe/app_bribe.ld). The radio's two interrupts run below the audio. */
#include <stdint.h>
#define FM1_IRQ_DEFS 0
#define BLE_DIAG 0
#define RING_PUBLISH() __asm__ volatile("" ::: "memory")   /* (firmware/src/core.h) */
#define BLE_DEVICE_NAME "BribeFM1 "
/* 15 ms, and a 2 s timeout: what a Mac takes (at the stack's 7.5 it stays at 30 ms, half the speed; measured 2027-01-02) */
#define BLE_CONN_MIN 12u
#define BLE_CONN_MAX 12u
#define BLE_CONN_RETRY_MIN 12u
#define BLE_CONN_RETRY_MAX 24u
#define BLE_CONN_TIMEOUT 200u
#define BLE_MIDI_PER_EVENT 4u
static uint32_t bt_said;                              /* the central's answers to our asking, newest last: 1 yes, 2 no */
#define BLE_APP_SIG_ANSWER(r) (bt_said = bt_said << 4 | ((r) ? 2u : 1u))
/* the two interrupt bodies, timed from here */
#define ble_wl82_rx_irq bt_rx_body
#define ble_wl82_event_irq bt_event_body
#include "ble_stack.c"
#undef ble_wl82_rx_irq
#undef ble_wl82_event_irq
#include "ble_test.h"

static struct bt_stats st;
static volatile uint32_t *now_ms;                     /* the firmware's millisecond clock */

static void bt_timed(uint32_t t0, uint32_t which)
{
    uint32_t d = fm1_ticks() - t0;
    st.irq_ticks += d;
    st.irqs++;
    if (d > st.irq_most[which])
        st.irq_most[which] = d;
}
void ble_wl82_rx_irq(void) { uint32_t t0 = fm1_ticks(); bt_rx_body(); bt_timed(t0, 0); }
void ble_wl82_event_irq(void) { uint32_t t0 = fm1_ticks(); bt_event_body(); bt_timed(t0, 1); }

/* ---- the two rings, of USB-MIDI packets: in from the lead, out to it. Each end of each is one interrupt's alone */
#define GL_IN 256u
#define GL_OUT 64u
#define CABLE 0x10u
/* (in the main RAM, where the pictures of the Deluge's screen were: this build has no face to show them) */
static uint32_t in_q[GL_IN] __attribute__((section(".sbss.glass"))), out_q[GL_OUT] __attribute__((section(".sbss.glass")));
static volatile uint32_t in_w, in_r, out_w, out_r;
static uint32_t base, told, told_at, heard_at;        /* (the USB interrupt's) */
static volatile uint8_t heard, out_cut;

/* the USB interrupt: a packet off cable 1 */
void glass_from_deluge(uint32_t pkt, uint32_t now)
{
    uint32_t cin = pkt & 15u;
    if (cin == 3u && (pkt >> 8 & 0xFFu) == 0xF2u) {
        heard_at = now;
        if (!(pkt >> 16 & 0x7Fu)) {                   /* a new start: counted from here */
            base = in_w;
            told_at = now - 1000u;
        }
        heard = 1;
        return;
    }
    if (cin < 4u || cin > 7u)
        return;
    if (in_w - in_r >= GL_IN) {                       /* (more than it was told there's room for) */
        st.behind++;
        return;
    }
    in_q[in_w % GL_IN] = pkt;
    RING_PUBLISH();
    in_w++;
}
/* the USB interrupt: the next packet for the lead, or 0 */
uint32_t glass_to_deluge(uint32_t now)
{
    uint32_t taken, pkt;
    if (!heard)
        return 0;
    if (now - heard_at > 1500u) {                     /* gone: what's left for it is thrown away */
        heard = 0;
        out_r = out_w;
        return 0;
    }
    taken = in_r - base;
    if (taken - told >= GL_IN / 8u || now - told_at >= 100u) {
        told = taken;
        told_at = now;
        return 3u | CABLE | 0xF2u << 8 | (taken & 0x7Fu) << 16 | (taken >> 7 & 0x7Fu) << 24;
    }
    if (out_r == out_w)
        return 0;
    RING_PUBLISH();
    pkt = out_q[out_r % GL_OUT];
    RING_PUBLISH();
    out_r++;
    return (pkt & ~0xF0u) | CABLE;
}
/* the main loop: whether to start the radio. And with nobody listening nothing's kept (the radio throws them away itself
 * while it's connected) */
int glass_wanted(void) { return heard; }
int glass_listening(void) { return ble_midi_ready(); }
void glass_idle(int up)
{
    if (in_r == in_w || (up && ble_connected()))
        return;
    if (up)
        fm1_ble_irqs_hold(1);
    in_r = in_w;
    if (up)
        fm1_ble_irqs_hold(0);
}

BLE_API int ble_app_midi_peek(uint32_t *pkt, uint32_t *t_ms)
{
    *t_ms = *now_ms;
    if (in_r == in_w)
        return 0;
    RING_PUBLISH();
    *pkt = in_q[in_r % GL_IN] & ~0xF0u;
    return 1;
}
BLE_API void ble_app_midi_pop(void)
{
    uint32_t cin = in_q[in_r % GL_IN] & 15u;
    st.bytes += cin == 4u ? 3u : cin - 4u;
    st.frames += cin > 4u;
    RING_PUBLISH();
    in_r++;
}
BLE_API void ble_app_midi_in(uint32_t pkt, uint16_t ts, uint16_t last_ts)
{
    uint32_t cin = pkt & 15u;
    (void)ts, (void)last_ts;
    st.in++;
    if (!heard || ((cin < 4u || cin > 7u) && cin != 11u))   /* (control changes too: the Deluge leaves them, a test counts them) */
        return;
    if ((pkt >> 8 & 0xFFu) == 0xF0u)
        out_cut = 0;
    if (out_cut)
        return;
    if (out_w - out_r >= GL_OUT) {                    /* no room: the rest of this message goes too. (The next one's F0 ends it) */
        out_cut = 1;
        st.late_most_ms++;
        return;
    }
    out_q[out_w % GL_OUT] = pkt;
    RING_PUBLISH();
    out_w++;
}
BLE_API void ble_app_state(void) { st.changes++; }

/* ---- the console's side (console.c con_ble) */
/* the SDK board's constants (docs/bt/RF-CALIBRATION.md in fm1-base); the rest is measured at each start */
static const struct ble_rf_trims TRIMS = {{0x0B, 0x0B}, {1, 7, 4, 7, 11, 1, 7}, {0}, {0}};

void bt_attach(void) { fm1_ble_irq_attach(2u); fm1_ble_irqs_hold(1); }   /* interrupts off, the vectors open */
int bt_start(volatile uint32_t *ms)
{
    static const uint8_t ADDR[6] = {0x0E, 0xB1, 0x31, 0x42, 0x52, 0xC4};   /* fixed: the Mac knows it again after a flash */
    uint32_t t0 = fm1_ticks();
    now_ms = ms;
    ble_init(ADDR, 1);
    fm1_rf_cal_on = 1;
    if (!ble_hw_wl82_start(&TRIMS))
        return 0;
    st.start_us = (fm1_ticks() - t0) / FM1_TICKS_PER_US;
    fm1_ble_irqs_hold(1);
    ble_enable(1);
    fm1_ble_irqs_hold(0);
    return 1;
}
/* where the last run's start-up had got to (fm1_ble_rf.h's breadcrumb), for the console: now, irqs, op, op in group, address, stop */
const volatile uint32_t *bt_crumb(void) { return &fm1_ble_bc.now; }
void bt_enable(int on)
{
    fm1_ble_irqs_hold(1);
    ble_enable(on);
    fm1_ble_irqs_hold(0);
}
void bt_ask(uint32_t lo, uint32_t hi, uint32_t timeout)   /* another interval, x 1.25 ms; the timeout x 10 ms */
{
    fm1_ble_irqs_hold(1);
    bhs.fast = 3;                                     /* (no asking again by itself) */
    if (ble_connected())
        sig_conn_params((uint16_t)lo, (uint16_t)hi, (uint16_t)timeout);
    fm1_ble_irqs_hold(0);
}
void bt_clear(void)
{
    uint32_t start = st.start_us;
    fm1_ble_irqs_hold(1);
    ble_zero((uint8_t *)&st, sizeof st);
    st.start_us = start;
    ble_hw_stat.events = ble_hw_stat.rx = ble_hw_stat.rx_error = ble_hw_stat.tx = ble_hw_stat.acked = 0;
    st.since = fm1_ticks();
    fm1_ble_irqs_hold(0);
}
const struct bt_stats *bt_look(void)
{
    st.connected = (uint32_t)ble_connected();
    st.listening = (uint32_t)ble_midi_ready();
    st.interval = ble_ll_interval();
    st.mtu = ble_att_mtu();
    st.octets = ble_ll_tx_octets();
    st.said = bt_said;
    st.events = ble_hw_stat.events;
    st.rx = ble_hw_stat.rx;
    st.rx_bad = ble_hw_stat.rx_error;
    st.tx = ble_hw_stat.tx;
    st.acked = ble_hw_stat.acked;
    st.cal = (uint32_t)fm1_rfc_scanned << 16 | (uint32_t)fm1_rfc_trimmed << 8 | ((uint32_t)fm1_rfc.err & 0xFFu);
    return &st;
}
