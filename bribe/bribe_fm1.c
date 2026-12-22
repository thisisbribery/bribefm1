/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bribe Link on the FM-1: what the firmware's own C needs around bribe_voice.cpp (included by felucca.c) */
#if !BRIBE_ONLY
static int32_t bribe_out[2][HALF_FRAMES] __attribute__((section(".pool")));  /* the half being sent, left and right */
#endif
static uint8_t bribe_on;                                /* a track is here: parts 3 and 4 are its left and right */
static uint32_t bribe_at;                               /* how far into the half (audio.c) */

/* Main loop: while the Deluge talks to us, tell it we're here and whose settings we have */
static int ota_wire_send(const uint8_t *p, uint32_t n);
static uint32_t bribe_heard_at;                         /* when the Deluge was last heard */
static uint8_t bribe_ever;
static uint32_t bribe_linked(void)                     /* a Deluge is linked (it talks at least every 500 ms) */
{
    return bribe_ever && fm1_ms - bribe_heard_at < 1500u;
}
static void bribe_service(void)
{
    static uint32_t seen, sent_at;
    uint32_t m = bribe_messages();
    if (m != seen) {
        seen = m;
        bribe_heard_at = fm1_ms;
        bribe_ever = 1;
    }
    if (bribe_ever && fm1_ms - bribe_heard_at < 500u && fm1_ms - sent_at >= 100u) {
        uint32_t load = song.cpu_q8 * 100u / 256u;
        uint8_t b[] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x03, 48, 0x00, (uint8_t)bribe_generation(),
#if BRIBE_KIT && !defined(TRIBE_BENCH)
                       (uint8_t)(bribe_kit_generation() & 0x7Fu), /* the kit rows' settings that are in */
#else
                       0,
#endif
                       BRIBE_SETUP_VERSION, (uint8_t)(load > 127u ? 127u : load), (uint8_t)bribe_voices(),
#if BRIBE_KIT && !defined(TRIBE_BENCH)
                       (uint8_t)bribe_second_generation(), (uint8_t)bribe_303_generation(), /* the mono track, the 303 */
#endif
                       0xF7};
        sent_at = fm1_ms;
        ota_wire_send(b, sizeof b);
    }
}
uint32_t bribe_ticks(void) { return fm1_ticks(); }
