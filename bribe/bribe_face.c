/* SPDX-License-Identifier: GPL-3.0-only
 * The FM-1's screen while a Deluge is linked: the Bribery acid smiley, as Glass shows it when it finds a Deluge.
 * The link comes up: it fades in and the charge shakes it. Then it holds, and charges again
 * every few seconds. Touch anything on the FM-1 and its own page is back; 3 s untouched and the face returns (no
 * fade). Drawn only when the picture changes (a held face costs nothing); the art is bribe_face.h
 * (bribe/face/gen_face.py). BRIBE_ONLY: GLO is the Deluge's OLED screen instead, SEL its tracks, HOME the face again. Either side of it: how full the FM-1 is (BRIBE_ONLY, bf_meter). Included by felucca.c after gfx.c, ui.c and bribe_fm1.c, before fmini_app.c. */
#include "bribe_face.h"

#define BF_IDLE_MS 3000u          /* untouched this long: the face */
#define BF_FADE_MS 380u           /* the fade in; the charge comes right after */
#define BF_CHARGE_EVERY 6000u
#define BF_CHARGE_MS 600u
#define BF_X 32u                  /* the art and its shadows: these columns and rows; black around them */
#define BF_W 176u
#define BF_Y 30u
#define BF_STRIP 23u              /* rows drawn at a time (the canvas: gfx.c CV_MAX), */
#define BF_STRIPS 8u              /* and how many: rows 30 to 213 */

static uint8_t bf_on, bf_was_linked;
static uint32_t bf_link_at, bf_key = 0xFFFFFFFFu;
static uint8_t bf_row_base[240];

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

/* charge 0 none, 1 / 2 the off-register shadows; level the fade */
static void bf_draw(uint32_t charge, uint32_t level)
{
    static const int8_t SRC[3][2] = {{0, 0}, {3, -3}, {-2, 4}};   /* where the cyan / magenta shadows come from */
    uint16_t pal[BRIBE_FACE_NCOL], cyan = bf_rgb(21, 217, 190, level), mag = bf_rgb(230, 28, 193, level);
    bf_dec_t base = {BRIBE_FACE_DATA, 0, 0};
    uint32_t band, y, x, i;
    for (i = 0; i < BRIBE_FACE_NCOL; i++)
        pal[i] = bf_rgb(BRIBE_FACE_RGB[i][0], BRIBE_FACE_RGB[i][1], BRIBE_FACE_RGB[i][2], level);
    for (y = 0; y < BF_Y; y++)                     /* (nothing in these, but they come first in the art) */
        bf_row(&base, bf_row_base);
    for (band = 0; band < BF_STRIPS; band++) {
        cv_begin(BF_W, BF_STRIP, 0);
        for (i = 0; i < BF_STRIP; i++) {
            const uint8_t *row = bf_row_base;
            uint16_t *o = cv_px + i * BF_W;
            bf_row(&base, bf_row_base);
            for (x = BF_X; x < BF_X + BF_W; x++) {
                uint8_t c = row[x];
                uint16_t v = pal[c];
                if (charge && !BRIBE_FACE_INK[c]) {
                    int32_t a = (int32_t)x + SRC[charge][0], b = (int32_t)x + SRC[charge][1];
                    if (b >= 0 && b < 240 && BRIBE_FACE_INK[row[b]])
                        v = mag;
                    else if (a >= 0 && a < 240 && BRIBE_FACE_INK[row[a]])
                        v = cyan;
                }
                o[x - BF_X] = v;
            }
        }
        cv_blit(BF_X, BF_Y + band * BF_STRIP);
    }
}

#if BRIBE_ONLY
/* How full the FM-1 is: a bar either side of the face, both the same, and the figure under it. 100 is where notes begin to
 * be let go (audio.c load_half), so what's dark is the room there is. The most of the last second, so it can be read. A
 * note let go: FULL, all red, for two seconds. Only what changes is drawn */
static uint32_t load_take(void)
{
    uint32_t f = irq_save(), m = load_most;
    load_most = 0;
    irq_restore(f);
    return m / (LOAD_RUN * (HALF_FRAMES * 544u) / 1000u);
}
static uint32_t load_told(void)                            /* the same since the Deluge was last told (bribe_fm1.c) */
{
    uint32_t f = irq_save(), m = load_said;
    load_said = 0;
    irq_restore(f);
    return m / (LOAD_RUN * (HALF_FRAMES * 544u) / 1000u);
}
#define BM_SEGS 20u
#define BM_W 24u
#define BM_TOP 780u               /* thousandths of a core: FULL */
#define BM_EVERY 100u             /* ms: a look */
#define BM_LOOKS 10u              /* the most of so many */
#define BM_FULL_MS 2000u
#define BM_FIG_Y 215u             /* the figure, under the face; */
#define BM_BAR_Y 156u             /* under the Deluge's screen: the bar, one across, */
#define BM_MIR_FIG_Y 190u         /* and the figure */
#define BM_LIST_BAR_Y 217u        /* under the tracks: only the bar */
static uint8_t bf_mirror;         /* 1 GLO, 2 SEL (mir_want) */
static uint32_t bm_lit = 99u;
uint32_t bm_shown = 999u;         /* (console kitstat: load_pc) */
static void bm_digit(int32_t x, uint32_t on, uint16_t c)   /* seven segments, as the Deluge's: bit 0 the top one, then round */
{
    static const uint8_t R[7][4] = {{2, 0, 10, 3}, {11, 2, 3, 9}, {11, 13, 3, 9}, {2, 21, 10, 3}, {0, 13, 3, 9}, {0, 2, 3, 9}, {2, 11, 10, 3}};
    uint32_t i;
    for (i = 0; i < 7u; i++)
        if (on >> i & 1u)
            cv_rect(x + R[i][0], R[i][1], R[i][2], R[i][3], c);
}
static uint16_t bm_rgb(uint32_t r, uint32_t g, uint32_t b) { return swap16(bf_rgb(r, g, b, 16)); }   /* (cv_rect and cv_text swap it themselves) */
static void bf_meter(void)
{
    static uint32_t looks[BM_LOOKS], at, look_at, cuts, cut_at, text_at;
    static uint8_t full;
    uint32_t i, most = 0, lit, pc, c = bribe_cut();
    if (fm1_ms - look_at < BM_EVERY)
        return;
    look_at = fm1_ms;
    looks[at] = load_take();
    at = (at + 1u) % BM_LOOKS;
    for (i = 0; i < BM_LOOKS; i++)
        most = looks[i] > most ? looks[i] : most;
    if (c != cuts) {
        full = c > cuts;                               /* (less: begun again) */
        cuts = c;
        cut_at = fm1_ms;
    } else if (fm1_ms - cut_at >= BM_FULL_MS)
        full = 0;
    pc = most * 100u / BM_TOP;
    pc = full ? 100u : pc > 99u ? 99u : pc;            /* (100 is a note let go) */
    lit = (pc * BM_SEGS + 50u) / 100u + full;          /* 21: FULL */
    if (lit != bm_lit) {
        bm_lit = lit;
        cv_begin(bf_mirror ? 238u : BM_W, bf_mirror ? BM_W - 4u : BM_SEGS * 10u - 2u, 0);
        for (i = 0; i < BM_SEGS; i++) {                /* from the bottom: green, from 60 % amber, from 85 % red */
            const uint32_t on = i < lit, red = full || i >= 17u, amber = i >= 12u;
            const uint16_t c1 = !on ? bm_rgb(38, 38, 44) : red ? bm_rgb(255, 40, 40) : amber ? bm_rgb(255, 176, 0) : bm_rgb(40, 230, 90);
            if (bf_mirror)
                cv_rect((int32_t)(i * 12u), 0, 10, BM_W - 4u, c1);
            else
                cv_rect(0, (int32_t)((BM_SEGS - 1u - i) * 10u), BM_W, 8, c1);
        }
        if (bf_mirror)
            cv_blit(1, bf_mirror == 2u ? BM_LIST_BAR_Y : BM_BAR_Y);
        else {
            cv_blit(5, 12);
            cv_blit(240 - 5 - BM_W, 12);
        }
    }
    if (full)
        pc = 100u;
    if (pc != bm_shown && (full || bm_shown > 99u || fm1_ms - text_at >= 400u)) {   /* (slow enough to read) */
        static const uint8_t SEG[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
        const uint16_t c7 = full ? bm_rgb(255, 40, 40) : bm_rgb(255, 255, 255);
        text_at = fm1_ms;
        bm_shown = pc;
        if (bf_mirror == 2u)
            return;
        cv_begin(120, 24, 0);
        if (full) {
            bm_digit(24, 0x71, c7);                    /* F U L L */
            bm_digit(43, 0x3E, c7);
            bm_digit(62, 0x38, c7);
            bm_digit(81, 0x38, c7);
        } else {
            cv_text(17, 3, &AF_M, "LOAD", bm_rgb(170, 170, 180));
            if (pc >= 10u)
                bm_digit(70, SEG[pc / 10u], c7);
            bm_digit(89, SEG[pc % 10u], c7);
        }
        cv_blit(60, bf_mirror ? BM_MIR_FIG_Y : BM_FIG_Y);
    }
}

/* GLO: the Deluge's OLED screen (bribe_fm1.c mir_img), 128 x 48 at 1.875: 240 x 90, in its own shape. Eight pixels are
 * fifteen of ours, so a byte's worth is drawn without its neighbours. One of ours is as light as the part of it that's lit */
#define BF_MIR_Y 40u
static void bf_mirror_row(uint32_t page)
{
    static uint16_t pal[65];
    const uint8_t *s = mir_img + page * 128u;
    uint32_t x, y, i;
    if (!pal[64])
        for (i = 0; i < 65u; i++) {
            uint32_t v = 0;
            while ((v + 1u) * (v + 1u) <= i * 1016u)    /* (255 at 64, and even to the eye between) */
                v++;
            pal[i] = bf_rgb(v, v, v, 16);
        }
    cv_begin(240, 15, 0);
    for (x = 0; x < 240u; x++) {
        const uint32_t a = x * 8u / 15u, m = (a + 1u) * 15u - x * 8u, w = m < 8u ? m : 8u;
        const uint32_t l = s[a], r = w < 8u ? s[a + 1u] : 0u;
        for (y = 0; y < 15u; y++) {
            const uint32_t b = y * 8u / 15u, n = (b + 1u) * 15u - y * 8u, h = n < 8u ? n : 8u;
            const uint32_t top = (l >> b & 1u) * w + (r >> b & 1u) * (8u - w);
            const uint32_t low = (l >> b >> 1 & 1u) * w + (r >> b >> 1 & 1u) * (8u - w);
            cv_px[y * 240u + x] = pal[top * h + low * (8u - h)];
        }
    }
    cv_blit(0, BF_MIR_Y + page * 15u);
}
static void bf_mirror_draw(int fresh)
{
    static uint32_t since, pieces;
    static uint8_t shown;                               /* 0 nothing yet, 1 the picture, 2 what's wrong */
    uint32_t i, f, todo;
    if (fresh) {
        since = fm1_ms;
        pieces = mir_pieces;
        shown = 0;
    }
    if (shown != 1u) {
        if (mir_pieces == pieces) {
            if (!shown && fm1_ms - since >= 2000u) {    /* (one from before it could) */
                shown = 2;
                draw_text_box(0, 62, 240, &AF_M, "NO SCREEN FROM THE DELUGE", swap16(0xFFFFu), 1);
                draw_text_box(0, 88, 240, &AF_M, "ITS FIRMWARE IS TOO OLD", swap16(0xFFFFu), 1);
            }
            return;
        }
        if (fm1_ms - since < 120u)                      /* (what's here is from the last time, until it's all come) */
            return;
        shown = 1;
        mir_new = 63u;
    }
    f = irq_save();
    todo = mir_new;
    mir_new = 0;
    irq_restore(f);
    for (i = 0; i < 6u; i++)
        if (todo >> i & 1u)
            bf_mirror_row(i);
}
/* SEL: the Deluge's SATELLITE tracks. A light for its notes, the name, and what plays it; one that has no place here is dim */
#define BL_H (nam_count > 9u ? 17u : 23u)                /* (more than nine: closer together, and smaller) */
static void bl_line(uint32_t i, uint32_t lit)
{
    static const char *const WHERE[6] = {"POLY", "MONO", "303", 0, "NO ROOM", "CAN'T PLAY"};
    const uint32_t h = BL_H, small = h < 23u;
    nam_line_t l;
    static const char *const OUTS[4] = {0, "3-4", "3", "4"};
    char b[8], d[NAM_LEN + 2u], o[16];
    const char *where = b;
    uint32_t f = irq_save(), here, k, w;
    l = nam_line[i];
    irq_restore(f);
    here = l.kind < 4u;
    if (l.kind == 3u) {                 /* a kit: its rows */
        k = 0;
        if (l.rows >= 10u)
            b[k++] = (char)('0' + l.rows / 10u % 10u);
        b[k++] = (char)('0' + l.rows % 10u);
        memcpy(b + k, l.rows == 1u ? " ROW" : " ROWS", l.rows == 1u ? 5u : 6u);
    } else
        where = WHERE[l.kind < 6u ? l.kind : 5u];
    if (here && l.out) {                /* it goes to our own output */
        const char *t = OUTS[l.out];
        for (k = 0; where[k] && k < 7u; k++)
            o[k] = where[k];
        memcpy(o + k, " > ", 3u);
        for (k += 3u; *t; t++)
            o[k++] = *t;
        o[k] = 0;
        where = o;
    }
    w = (uint32_t)text_w(&AF_S, where);
    cv_begin(240, h, 0);
    if (here)
        cv_rect(5, small ? 4 : 7, 9, 9, lit ? bm_rgb(255, 212, 0) : bm_rgb(52, 48, 30));
    text_fit(d, sizeof d, l.name, small ? &AF_S : &AF_M, (int32_t)(240u - 6u - w - 8u - 21u));
    cv_text(21, small ? 2 : 3, small ? &AF_S : &AF_M, d[0] ? d : "(NO NAME)", here ? bm_rgb(255, 255, 255) : bm_rgb(120, 120, 128));
    cv_text((int32_t)(240u - 6u - w), small ? 2 : 5, &AF_S, where, here ? bm_rgb(170, 170, 180) : l.kind == 4u ? bm_rgb(255, 120, 60) : bm_rgb(120, 120, 128));
    cv_blit(0, 4u + i * h);
}
static void bf_list_draw(int fresh)
{
    static uint32_t since;
    static uint16_t lit;
    static uint8_t shown;                               /* 0 nothing yet, 1 the lines, 2 a message */
    uint32_t i, f, todo, now;
    if (fresh) {
        since = fm1_ms;
        shown = 0;
    }
    if (nam_count == 255u) {
        if (!shown && fm1_ms - since >= 2000u) {
            shown = 2;
            draw_text_box(0, 100, 240, &AF_M, "NO TRACKS FROM THE DELUGE", swap16(0xFFFFu), 1);
        }
        return;
    }
    f = irq_save();
    todo = nam_new;
    nam_new = 0;
    now = nam_lights;
    irq_restore(f);
    if (!shown || shown == 2u)
        todo |= 0x8000u;
    if (todo & 0x8000u) {
        lcd_fill(0, 0, 240, BM_LIST_BAR_Y - 1u, 0);
        shown = 1;
        if (!nam_count) {
            draw_text_box(0, 78, 240, &AF_M, "NO SATELLITE TRACKS", swap16(0xFFFFu), 1);
            draw_text_box(0, 108, 240, &AF_S, "TURN SATELLITE ON IN A TRACK'S MENU", bm_rgb(170, 170, 180), 1);
        }
        todo = 0;
        for (i = 0; i < nam_count; i++)                 /* (the lines come after: only those already right) */
            if (nam_line[i].kind != 255u)
                todo |= 1u << i;
    }
    todo |= now ^ lit;
    lit = (uint16_t)now;
    for (i = 0; i < nam_count && i < NAM_MOST; i++)
        if (todo >> i & 1u)
            bl_line(i, now >> i & 1u);
}
/* The lights: the button whose screen is up is lit, the other two steady and about half as bright (the rest are dark, as they do nothing) */
static void bf_leds(void)
{
    uint32_t p, r;
    for (p = 0; p < FM1_NCOL; p++) {
        uint32_t lit = 0, soft = 0;
        for (r = 1; r < 5u; r++) {
            const int8_t id = FM1_KEYMAP[r][p];         /* (B_SCL is printed SEL) */
            const uint32_t it = id == PANEL_DEFAULT.btn[B_HOME] ? 0u : id == PANEL_DEFAULT.btn[B_GLO] ? 1u : id == PANEL_DEFAULT.btn[B_SCL] ? 2u : 3u;
            if (it == mir_want)
                lit |= 1u << r;
            else if (it < 3u)
                soft |= 1u << r;
        }
        fm1_led_soft[p] = (uint8_t)soft;
        fm1_led[p] = (uint8_t)lit;
    }
}
static void bf_buttons(void)
{
    static uint32_t was;
    const uint32_t is = fm1_in.buttons, down = is & ~was;
    was = is;
    if (down >> PANEL_DEFAULT.btn[B_GLO] & 1u)
        mir_want = 1;
    if (down >> PANEL_DEFAULT.btn[B_SCL] & 1u)          /* (printed SEL) */
        mir_want = 2;
    if (down >> PANEL_DEFAULT.btn[B_HOME] & 1u)
        mir_want = 0;
    bf_leds();
}
#endif

#if GLASS
/* Over the smiley and the Deluge's screen: GLASS while one is connected, BLUETOOTH while there's none. (The tracks take the whole screen) */
static uint8_t bg_shown;                                /* 0 not drawn, else what is, and 1 */
static void bf_glass(void)
{
    const uint8_t is = (uint8_t)(1u + (con_ble_up ? 1u + (uint32_t)glass_listening() : 0u));
    if (is == bg_shown || bf_mirror == 2u)
        return;
    bg_shown = is;
    cv_begin(120, 15, 0);
    if (is > 1u) {
        const char *t = is > 2u ? "GLASS" : "BLUETOOTH";
        cv_text((120 - text_w(&AF_S, t)) / 2, 0, &AF_S, t, is > 2u ? bm_rgb(255, 31, 214) : bm_rgb(120, 120, 128));
    }
    cv_blit(60, 8);
}
#endif

/* fa_draw, every pass: 1 = the face is up (the page is not drawn), 0 = the page. busy: something the page must show */
static int bribe_face(int busy)
{
    uint32_t linked = bribe_linked(), t, charge = 0, level = 16, key;
#if BRIBE_ONLY
    uint32_t i;
#endif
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
#if BRIBE_ONLY
    if (bf_mirror != mir_want) {
        bf_mirror = mir_want;
        bf_on = 0;
        bf_link_at = fm1_ms - BF_FADE_MS;              /* (no fade) */
    }
    i = !bf_on;
#endif
    if (!bf_on) {
        bf_key = 0xFFFFFFFFu;
        lcd_fill(0, 0, 240, 240, 0);
#if BRIBE_ONLY
        bm_lit = 99u;
        bm_shown = 999u;
        load_take();
#if GLASS
        bg_shown = 0;
#endif
#endif
    }
    bf_on = 1;
#if BRIBE_ONLY
    bf_meter();
#if GLASS
    bf_glass();
#endif
    if (bf_mirror) {
        if (bf_mirror == 2u)
            bf_list_draw((int)i);
        else
            bf_mirror_draw((int)i);
        return 1;
    }
#endif
    t = fm1_ms - bf_link_at;
    if (t < BF_FADE_MS) {                          /* 1 - (1 - u)^3 */
        uint32_t u = 16u - t * 16u / BF_FADE_MS;
        level = 16u - u * u * u / 256u;
    } else {
        uint32_t ph = t - BF_FADE_MS;
        if (ph < 360u)
            charge = 1u + (ph / 100u) % 3u;        /* the first charge */
        else {
            ph = (ph - 360u) % BF_CHARGE_EVERY;
            if (ph >= BF_CHARGE_EVERY - BF_CHARGE_MS)
                charge = 1u + (ph - (BF_CHARGE_EVERY - BF_CHARGE_MS)) / 100u % 3u;
        }
        if (charge == 3u)
            charge = 0;
    }
    key = charge << 4 | level << 8;
    if (key != bf_key) {
        bf_key = key;
        bf_draw(charge, level);
    }
    return 1;
}
