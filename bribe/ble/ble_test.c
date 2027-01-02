/* SPDX-License-Identifier: GPL-3.0-only */
/* BLE_TEST=1 (tools/build.py), a speed test: could Glass reach the Deluge through this FM-1's Bluetooth? Off until the console
 * says "ble on". Then the FM-1 is a Bluetooth MIDI device, "BribeFM1 XXXX", and sends numbered SysEx frames the way the Deluge
 * sends Glass its updates, at a steady rate or as fast as the link takes them, while the engines play over USB as ever. It sends
 * back every control change it gets (a knob turned in Glass: how long until the answer).
 * The stack is Henri David's (bt/: GPL-3.0-only OR MPL-2.0, from Optimist by way of fm1-base), the radio felucca-bsp's (chip/).
 * A unit of its own: its memory goes to the pool (bribe/app_bribe.ld). The radio's two interrupts run below the audio. */
#include <stdint.h>
#define FM1_IRQ_DEFS 0
#define BLE_DIAG 0
#define RING_PUBLISH() __asm__ volatile("" ::: "memory")   /* (firmware/src/core.h) */
#define BLE_DEVICE_NAME "BribeFM1 "
#define BLE_CONN_TIMEOUT 200u                         /* 2 s: at the stack's 1 s Apple refuses the short interval (its rules: 2 to 6 s) */
#define BLE_LL_TX_RING 2048u
static uint32_t bt_said;                              /* the central's answers to our asking, newest last: 1 yes, 2 no */
#define BLE_APP_SIG_ANSWER(r) (bt_said = bt_said << 4 | ((r) ? 2u : 1u))
static unsigned bt_per_event = 2;                     /* packets queued each time the two talk (console: ble per N) */
#define BLE_MIDI_PER_EVENT bt_per_event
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

/* ---- what goes out: F0 7D 42 54, number (4 x 7 bits), when it was due (ms, 4 x 7), length (2 x 7), the length's bytes, their sum, F7 */
#define HEAD 14u
static struct {
    uint32_t want, size, every_us;                          /* bytes in a frame, all told; 0 us: as fast as it goes */
    uint32_t pos, seq, due;                      /* the frame under way: the next byte (0: none), its number, due ms */
    uint32_t next_ms, frac_us;
    uint8_t on;
} gen;
static struct { uint32_t pkt[16]; volatile uint32_t w, r; } echo;   /* (written and read in the radio's interrupts) */
static uint8_t from_echo;

static uint32_t gen_byte(uint32_t i)
{
    static const uint8_t ID[4] = {0xF0, 0x7D, 0x42, 0x54};
    if (i < 4u) return ID[i];
    if (i < 8u) return gen.seq >> 7u * (7u - i) & 0x7Fu;
    if (i < 12u) return gen.due >> 7u * (11u - i) & 0x7Fu;
    if (i < HEAD) return gen.size - HEAD - 2u >> 7u * (13u - i) & 0x7Fu;
    if (i == gen.size - 1u) return 0xF7u;
    if (i == gen.size - 2u) {                          /* the sum of bytes HEAD .. size - 3, mod 128 */
        uint32_t n = gen.size - HEAD - 2u;
        return (n * gen.seq * 5u + 3u * (n * (HEAD + gen.size - 3u) / 2u)) & 0x7Fu;
    }
    return gen.seq * 5u + i * 3u & 0x7Fu;
}
BLE_API int ble_app_midi_peek(uint32_t *pkt, uint32_t *t_ms)
{
    uint32_t now = *now_ms, n, i;
    *t_ms = now;
    from_echo = 0;
    if (!gen.pos && echo.r != echo.w) {
        from_echo = 1;
        *pkt = echo.pkt[echo.r & 15u];
        return 1;
    }
    if (!gen.pos) {                                    /* is the next one due? (one under way goes on to its end) */
        if (!gen.on)
            return 0;
        if (gen.every_us && (int32_t)(now - gen.next_ms) < 0)
            return 0;
        gen.due = gen.every_us ? gen.next_ms : now;
        gen.size = gen.want;
    }
    n = gen.size - gen.pos;
    if (n > 3u) n = 3u;
    *pkt = gen.size - gen.pos > 3u ? 4u : 4u + n;
    for (i = 0; i < n; i++)
        *pkt |= gen_byte(gen.pos + i) << (8u + 8u * i);
    return 1;
}
BLE_API void ble_app_midi_pop(void)
{
    uint32_t n;
    if (from_echo) {
        from_echo = 0;
        echo.r++;
        return;
    }
    n = gen.size - gen.pos;
    if (n > 3u) n = 3u;
    gen.pos += n;
    st.bytes += n;
    if (gen.pos < gen.size)
        return;
    gen.pos = 0;
    gen.seq++;
    st.frames++;
    if (gen.every_us) {
        uint32_t late = *now_ms - gen.due;
        if (late < 0x80000000u && late > st.late_most_ms)
            st.late_most_ms = late;
        gen.frac_us += gen.every_us;
        gen.next_ms += gen.frac_us / 1000u;
        gen.frac_us %= 1000u;
        if ((int32_t)(*now_ms - gen.next_ms) > 1000) {   /* a second behind: it can't keep up. Counted, and on from here */
            st.behind++;
            gen.next_ms = *now_ms;
        }
    }
}
BLE_API void ble_app_midi_in(uint32_t pkt, uint16_t ts, uint16_t last_ts)
{
    (void)ts, (void)last_ts;
    st.in++;
    if ((pkt & 15u) == 11u && echo.w - echo.r < 16u)
        echo.pkt[echo.w++ & 15u] = pkt;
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
void bt_send(uint32_t size, uint32_t every_us, int on)
{
    fm1_ble_irqs_hold(1);
    if (!ble_midi_ready())
        gen.pos = 0;
    if (on)
        gen.want = size < HEAD + 3u ? HEAD + 3u : size > 4000u ? 4000u : size;
    gen.every_us = every_us;
    gen.next_ms = *now_ms;
    gen.frac_us = 0;
    gen.on = (uint8_t)on;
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
void bt_per(uint32_t n) { bt_per_event = n < 1u ? 1u : n > 8u ? 8u : n; }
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
