/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bribe Link: a Deluge synth track's voices on the FM-1. See bribe_voice.cpp. Integers only: the two sides of this
 * interface are built for different float conventions. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Messages: F0 00 21 7B 01 02 60 <kind> ... F7, as share_link.cpp in the Deluge firmware sends them */
enum { BRIBE_MSG_TRACKS = 1, BRIBE_MSG_PRESET = 2, BRIBE_MSG_EVENTS = 3, BRIBE_MSG_SYNC = 4, BRIBE_MSG_SETUP = 5, BRIBE_MSG_ROW = 6,
       BRIBE_MSG_SETUP_2 = 7, BRIBE_MSG_SETUP_303 = 8, BRIBE_MSG_SETUP_B = 9, BRIBE_MSG_SETUP_C = 10,
       BRIBE_MSG_MIRROR = 11, /* a piece of its OLED picture: bribe_mirror_in() */
       BRIBE_MSG_NAMES = 12   /* its SATELLITE tracks, a line at a time: bribe_names_in() */ };
#define BRIBE_MIRROR_MOST 48
/* Events have their slot in the top bits: 0 poly A, 2 the lead (one channel), 4 poly B, 6 poly C; 1 a kit row (its number
 * next), 3 the 303. The stream (usb.c): the lead, the 303, three pairs for the polys, the first kit's left, right, both kits'
 * reverb send. A poly's settings end with its first channel there (2 to 7), and 8 if it takes only the one: its voices don't
 * pan themselves, and the Deluge does the pan. The third pair is the second kit's, unless a poly has it */
enum {
    BRIBE_TIME, BRIBE_NOTE_ON, BRIBE_NOTE_OFF, BRIBE_ALL_OFF, BRIBE_PATCHED, BRIBE_UNPATCHED, BRIBE_CABLE,
    BRIBE_EXPRESSION, BRIBE_LFO_PHASE, BRIBE_TEMPO, BRIBE_CHOKE,
    BRIBE_MARK, /* the Deluge times us: the frame it plays at comes back marked (bribe_mark) */
    BRIBE_SETUP = 15
};
#ifndef BRIBE_PROFILE
#define BRIBE_PROFILE 0            /* 1: time the parts of a voice (console: status) */
#endif
#define BRIBE_SETUP_VERSION 3
#define BRIBE_WIRE_VERSION 6         /* in the answer: another one, and the Deluge plays its tracks itself. 6: 303 V2, the tracks' names */
#define BRIBE_SETUP_MOST 360
#define BRIBE_SAWS 10               /* the way in a setup for BRIBERSAW (share_setup.h kSetupBribersaw), and its settings' bytes */
#define BRIBE_SAW_BYTES 25
#define BRIBE_PORTAMENTO 30     /* the Deluge's UNPATCHED_PORTAMENTO */
#ifndef BRIBE_HALF
#define BRIBE_HALF 64           /* frames: the FM-1's half buffer (core.h HALF_FRAMES) */
#endif
/* Frames of finished sound kept in the USB ring beyond what the stream itself needs. A half that takes longer than a half
 * starts the next one late, and this is how late it may get before anyone hears it: a chord's start is spread over the
 * quiet halves around it. The Deluge measures the way there and back, so what it sends ahead stays on the beat */
#ifndef BRIBE_DEEP
#define BRIBE_DEEP 64
#endif
#define BRIBE_MARGIN (BRIBE_HALF + 32) /* samples: an event arrives up to a half buffer after the best one */
#define BRIBE_TIME_AHEAD 0x40   /* in a TIME's first byte: what follows was sent before its time, so it says nothing of the clock */
#define BRIBE_MARGIN_MOST 700
#ifndef BRIBE_KIT
#define BRIBE_KIT 0             /* 1: a TRIBE kit's rows too, on the second core (bribe_kit_job) */
#endif

int bribe_rx(uint8_t b);                   /* every SysEx byte, F0 and F7 included (USB interrupt). Whether it was ours */
int bribe_room(void);                      /* whether another USB packet's bytes fit */
void bribe_reset(int likeDeluge);
int bribe_render(int32_t *l, int32_t *r, uint32_t n);
void bribe_shed(void);
uint32_t bribe_cut(void); /* notes let go early to keep up */
uint32_t bribe_cut_kit(void);            /* the kits' part of it */
int bribe_voices(void);
int bribe_most(void);                      /* since last asked */
uint32_t bribe_generation(void);           /* the settings that are in, 0 none */
uint32_t bribe_second_generation(void);    /* and the other tracks': the one with a single channel, the 303 */
uint32_t bribe_303_generation(void);
uint32_t bribe_b_generation(void);
uint32_t bribe_c_generation(void);
uint32_t bribe_messages(void);
uint32_t bribe_late(uint32_t *worst);
int32_t bribe_margin(void);
uint32_t bribe_ticks(void);                /* TIMER4, 24 MHz (bribe_fm1.c) */
uint32_t bribe_spent(int k);
#if BRIBE_KIT
extern int32_t bribe_out[2][8][BRIBE_HALF];  /* as the stream's first channels: the lead, the 303, the polys' pairs */
extern uint8_t bribe_used[2];                /* which of those someone has (a bit each), per half made */
extern int32_t bribe_kit_out[2][5][BRIBE_HALF]; /* left, right, both kits' send, the second kit's left, right */
extern uint32_t bribe_behind;             /* how late this half started (ticks of the 24 MHz): audio.c */
extern uint32_t bribe_mark[2];             /* per half made: the frame a MARK plays at, plus one; 0 none */
void bribe_kit_start(uint32_t back);       /* the audio interrupt, before the job: it makes bribe_kit_out[back] */
void bribe_kit_job(uint32_t n);
uint32_t bribe_kit_generation(void);       /* the rows' settings that are in, 0 none */
int bribe_kit_voices(void);
uint32_t bribe_kit_late(void);
#endif
#ifdef __cplusplus
}
#endif
