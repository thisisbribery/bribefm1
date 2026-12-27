/* SPDX-License-Identifier: GPL-3.0-only
 * The FM-1's screen while a Deluge is linked: the Bribery acid smiley, as Glass shows it when it finds a Deluge.
 * The link comes up: it fades in, grins, the brows come down, the charge shakes it. Then it holds, and charges again
 * every few seconds. Touch anything on the FM-1 and its own page is back; 3 s untouched and the face returns (no
 * intro). Drawn only when the picture changes (a held face costs nothing); the art is bribe_face.h
 * (bribe/face/gen_face.py). Included by felucca.c after gfx.c, ui.c and bribe_fm1.c, before fmini_app.c. */
#include "bribe_face.h"

#define BF_IDLE_MS 3000u          /* untouched this long: the face */
#define BF_CHARGE_EVERY 6000u
#define BF_CHARGE_MS 600u
#if BRIBE_ONLY
#define BF_STRIP 30u              /* rows drawn at a time: the canvas's (gfx.c CV_MAX) */
#else
#define BF_STRIP 120u
#endif

static uint8_t bf_on, bf_was_linked;
static uint32_t bf_link_at, bf_key = 0xFFFFFFFFu;
static uint8_t bf_row_base[240], bf_row_step[240];

typedef struct {
    const uint8_t *p;
    uint32_t n;
    uint8_t c;
} bf_dec_t;

static void bf_row(bf_dec_t *d, uint8_t *row)    /* one row of 240 colours (a run may go on into the next row) */
{
    uint32_t x = 0, k;
    while (x < 240u) {
        if (!d->n) {
            uint8_t b = *d->p++;
            d->c = b & 15u;
            d->n = b >> 4 ? b >> 4 : 16u + *d->p++;
        }
        k = d->n < 240u - x ? d->n : 240u - x;
        memset(row + x, d->c, k);
        x += k;
        d->n -= k;
    }
}

static uint16_t bf_rgb(uint32_t r, uint32_t g, uint32_t b, uint32_t level)   /* level 0..16 */
{
    r = r * level >> 4;
    g = g * level >> 4;
    b = b * level >> 4;
    return swap16((uint16_t)((r >> 3) << 11 | (g >> 2) << 5 | b >> 3));
}

/* step: 0 the held face, 1.. the intro's; charge 0 none, 1 / 2 the off-register shadows; level the fade */
static void bf_draw(uint32_t step, uint32_t charge, uint32_t level)
{
    static const int8_t SRC[3][2] = {{0, 0}, {3, -3}, {-2, 4}};   /* where the cyan / magenta shadows come from */
    uint16_t pal[BRIBE_FACE_NCOL], cyan = bf_rgb(21, 217, 190, level), mag = bf_rgb(230, 28, 193, level);
    bf_dec_t base = {BRIBE_FACE_DATA, 0, 0}, st = {BRIBE_FACE_DATA + BRIBE_FACE_AT[step], 0, 0};
    uint32_t y0 = BRIBE_FACE_ROWS[step][0], y1 = y0 + BRIBE_FACE_ROWS[step][1], band, y, x, i;
    for (i = 0; i < BRIBE_FACE_NCOL; i++)
        pal[i] = bf_rgb(BRIBE_FACE_RGB[i][0], BRIBE_FACE_RGB[i][1], BRIBE_FACE_RGB[i][2], level);
    for (band = 0; band < 240u / BF_STRIP; band++) {
        cv_begin(240, BF_STRIP, 0);
        for (y = band * BF_STRIP; y < band * BF_STRIP + BF_STRIP; y++) {
            const uint8_t *row = bf_row_base;
            uint16_t *o = cv_px + (y - band * BF_STRIP) * 240u;
            bf_row(&base, bf_row_base);
            if (step && y >= y0 && y < y1) {
                bf_row(&st, bf_row_step);
                row = bf_row_step;
            }
            for (x = 0; x < 240u; x++) {
                uint8_t c = row[x];
                uint16_t v = pal[c];
                if (charge && !BRIBE_FACE_INK[c]) {
                    int32_t a = (int32_t)x + SRC[charge][0], b = (int32_t)x + SRC[charge][1];
                    if (b >= 0 && b < 240 && BRIBE_FACE_INK[row[b]])
                        v = mag;
                    else if (a >= 0 && a < 240 && BRIBE_FACE_INK[row[a]])
                        v = cyan;
                }
                o[x] = v;
            }
        }
        cv_blit(0, band * BF_STRIP);
    }
}

/* fa_draw, every pass: 1 = the face is up (the page is not drawn), 0 = the page. busy: something the page must show */
static int bribe_face(int busy)
{
    uint32_t linked = bribe_linked(), t, step = 0, charge = 0, level = 16, key, i;
    if (linked && !bf_was_linked)
        bf_link_at = fm1_ms;
    bf_was_linked = (uint8_t)linked;
    if (!linked || busy || scrn.st != SCR_ON || fm1_ms - scrn.idle < BF_IDLE_MS) {
        if (bf_on) {
            bf_on = 0;
            ui.force = 1;                          /* the page, whole */
        }
        return 0;
    }
    if (!bf_on)
        bf_key = 0xFFFFFFFFu;
    bf_on = 1;
    t = fm1_ms - bf_link_at;
    if (t < BRIBE_FACE_MS[0]) {                    /* the intro */
        for (i = 1; i < BRIBE_FACE_STEPS; i++)
            if (t >= BRIBE_FACE_MS[i])
                step = i;
        if (t < 380u) {                            /* the fade in: 1 - (1 - u)^3 */
            uint32_t u = 16u - t * 16u / 380u;
            level = 16u - u * u * u / 256u;
        }
    } else {
        uint32_t ph = t - BRIBE_FACE_MS[0];
        if (ph < 360u)
            charge = 1u + (ph / 100u) % 3u;        /* the intro's charge */
        else {
            ph = (ph - 360u) % BF_CHARGE_EVERY;
            if (ph >= BF_CHARGE_EVERY - BF_CHARGE_MS)
                charge = 1u + (ph - (BF_CHARGE_EVERY - BF_CHARGE_MS)) / 100u % 3u;
        }
        if (charge == 3u)
            charge = 0;
    }
    key = step | charge << 4 | level << 8;
    if (key != bf_key) {
        bf_key = key;
        bf_draw(step, charge, level);
    }
    return 1;
}
