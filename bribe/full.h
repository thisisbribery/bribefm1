#pragma once
/* How full the FM-1 tells the Deluge it is, for its effects (test32's share_link.cpp tendFx(), tendAll()): at 80 or more it
 * takes one back each half second, under 65 it hands more over. Asked every 100 ms with the busiest 23 ms of either core since
 * the last time, in thousandths of a core (audio.c load_half): notes start to be let go at 780, the screen's meter's 100.
 * So 80 is its 92, at once, and 65 its 80, at the most of the last four seconds. Once it's been full it waits half a minute
 * before it takes any more, unless there's far less to play: it'd only have to give them back again */
#include <stdint.h>
#define FULL_BACK 718u  /* the meter's 92 */
#define FULL_TAKE 624u  /* 80 */
#define FULL_EASY 390u  /* 50 */
#define FULL_LOOKS 8u   /* half seconds: the most of each, in 8 thousandths, rounded up (RAM's short) */
#define FULL_WAIT 300u  /* times asked */
typedef struct { uint8_t looks[FULL_LOOKS]; uint8_t at, times; uint16_t wait; } bribe_full_t;
static inline uint8_t bribe_full(bribe_full_t *f, uint32_t now)
{
    uint32_t i, most = now, said;
    const uint32_t eighth = now > 2000u ? 250u : (now + 7u) / 8u;
    if (++f->times >= 5u) {
        f->times = 0;
        f->at = (uint8_t)((f->at + 1u) % FULL_LOOKS);
        f->looks[f->at] = 0;
    }
    if (eighth > f->looks[f->at])
        f->looks[f->at] = (uint8_t)eighth;
    if (now >= FULL_BACK) {
        f->wait = FULL_WAIT;
        said = 80u + (now - FULL_BACK) * 15u / (FULL_BACK - FULL_TAKE);
        return (uint8_t)(said > 127u ? 127u : said);
    }
    for (i = 0; i < FULL_LOOKS; i++)
        most = f->looks[i] * 8u > most ? f->looks[i] * 8u : most;
    if (f->wait)
        f->wait = (uint16_t)(most < FULL_EASY ? 0u : f->wait - 1u);
    said = most < FULL_TAKE ? most * 65u / FULL_TAKE : 65u + (most - FULL_TAKE) * 15u / (FULL_BACK - FULL_TAKE);
    said = said > 79u ? 79u : said;
    return (uint8_t)(f->wait && said < 65u ? 65u : said);
}
