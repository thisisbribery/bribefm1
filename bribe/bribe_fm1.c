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
#if BRIBE_ONLY
extern volatile uint32_t kit_job_sum, kit_job_halves;   /* audio.c */
#endif
#if BRIBE_ONLY
/* The Deluge's OLED picture, 128 x 48 (GLO, bribe_face.c): six rows of 128 bytes, a byte eight pixels down, bit 0 the top. We
 * say in the answer when we want it, and it sends what changes: a block of eight bytes to start at, then they, as its
 * pack.c pack_8to7_rle() has them */
static uint8_t mir_want;                                /* the screen: 0 the face (HOME), 1 its picture (GLO), 2 its tracks (SEL) */
static uint8_t mir_img[768];
static volatile uint8_t mir_new;                       /* a bit for each row with something new in it */
static volatile uint32_t mir_pieces, mir_bad;
void bribe_mirror_in(const uint8_t *p, uint32_t n)     /* (from the USB interrupt) */
{
    static const uint8_t OFF[4] = {0, 4, 12, 28};      /* two to five bytes as they are, their top bits first */
    uint32_t s = 1, at, from;
    if (n < 3u || p[0] >= 96u)
        goto bad;
    at = from = p[0] * 8u;
    while (s < n) {
        uint32_t c = p[s++], k, i;
        if (c < 60u) {
            for (k = 3; c < OFF[k]; k--)
                ;
            c -= OFF[k];
            k += 2u;
            if (s + k > n || at + k > sizeof mir_img)
                goto bad;
            for (i = 0; i < k; i++)
                mir_img[at++] = (uint8_t)(p[s++] | (c >> i & 1u) << 7);
        } else {
            if (c < 64u)
                goto bad;
            k = (c - 64u) >> 1;
            if (k == 31u && s < n)
                k += p[s++];
            if (s >= n || at + k > sizeof mir_img)
                goto bad;
            memset(mir_img + at, (int)(p[s++] | (c & 1u) << 7), k);
            at += k;
        }
    }
    for (; from < at; from = (from | 127u) + 1u)
        mir_new |= (uint8_t)(1u << (from >> 7));
    mir_pieces++;
    return;
bad:
    mir_bad++;
}
/* The Deluge's SATELLITE tracks (SEL, bribe_face.c): a line's number, how many there are, what plays it (share_link.cpp
 * LineKind: a poly, a mono, a 303, a kit, or why it's not here), a kit's rows here, its name. Or 127, and which are sounding */
#define NAM_MOST 12u
#define NAM_LEN 24u
typedef struct { uint8_t kind, rows, out; char name[NAM_LEN + 1u]; } nam_line_t;
static nam_line_t nam_line[NAM_MOST];
static volatile uint8_t nam_count = 255u;              /* 255 not told yet */
static volatile uint16_t nam_new, nam_lights;          /* (nam_new: bit 15, how many) */
void bribe_names_in(const uint8_t *p, uint32_t n)      /* (from the USB interrupt) */
{
    nam_line_t *l;
    uint32_t i;
    if (n == 3u && p[0] == 127u) {
        nam_lights = (uint16_t)(p[1] | p[2] << 7);
        return;
    }
    if (n < 4u || n > 4u + NAM_LEN || p[0] >= NAM_MOST || p[1] > NAM_MOST || (p[1] && p[0] >= p[1]))
        return;
    if (p[1] != nam_count) {
        nam_count = p[1];
        nam_new |= 0x8000u;
    }
    if (!p[1])
        return;
    l = nam_line + p[0];
    l->kind = p[2] & 7u;
    l->out = p[2] >> 3 & 3u;                            /* (0 the Deluge's outs, else ours: bribe_voice.cpp Jack) */
    l->rows = p[3];
    for (i = 0; i < NAM_LEN; i++)
        l->name[i] = (char)(4u + i < n ? p[4u + i] : 0u);
    nam_new |= (uint16_t)(1u << p[0]);
}
#else
void bribe_names_in(const uint8_t *p, uint32_t n) { (void)p; (void)n; }
void bribe_mirror_in(const uint8_t *p, uint32_t n) { (void)p; (void)n; }
#endif
static void bribe_service(void)
{
    static uint32_t seen, sent_at;
#if BRIBE_ONLY
    static uint8_t said;                                /* (GLO or HOME pressed: say so at once) */
    if (said != mir_want) {
        said = mir_want;
        sent_at = fm1_ms - 100u;
        if (said == 2u) {                               /* (it sends them all again, once it's heard this) */
            uint32_t i;
            nam_count = 255u;
            nam_lights = 0;
            for (i = 0; i < NAM_MOST; i++)
                nam_line[i].kind = 255u;
        }
    }
#endif
    uint32_t m = bribe_messages();
    if (m != seen) {
        seen = m;
        bribe_heard_at = fm1_ms;
        bribe_ever = 1;
    }
    if (bribe_ever && fm1_ms - bribe_heard_at < 500u && fm1_ms - sent_at >= 100u) {
        uint32_t load = song.cpu_q8 * 100u / 256u;
#if BRIBE_ONLY
        static uint32_t kit_sum;                        /* the second core's load since the last one */
        static uint32_t kit_halves;
        uint32_t sum = kit_job_sum, halves = kit_job_halves, second = 0;
        if (halves > kit_halves && sum > kit_sum)
            second = (sum - kit_sum) / (halves - kit_halves) * 100u / (HALF_FRAMES * 544u);
        kit_sum = sum;
        kit_halves = halves;
#endif
        uint8_t b[] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x03, 48, 0x00, (uint8_t)bribe_voices(),
#if BRIBE_KIT && !defined(TRIBE_BENCH)
                       (uint8_t)(bribe_kit_generation() & 0x7Fu), /* the kit rows' settings that are in */
#else
                       0,
#endif
                       BRIBE_WIRE_VERSION, (uint8_t)(load > 127u ? 127u : load),
#if BRIBE_ONLY
                       (uint8_t)(second > 127u ? 127u : second), (uint8_t)(bribe_cut() & 0x7Fu),
                       mir_want,
#else
                       0, 0, 0,
#endif
                       0, 0, 0, 0, 0, 0, 0, 0, 0, 0, /* each track's settings that are in */
                       0xF7};
        uint32_t t;
        for (t = 0; t < BRIBE_TRACKS; t++)
            b[sizeof b - 1u - BRIBE_TRACKS + t] = (uint8_t)bribe_track_generation(t);
        sent_at = fm1_ms;
        ota_wire_send(b, sizeof b);
    }
}
uint32_t bribe_ticks(void) { return fm1_ticks(); }
