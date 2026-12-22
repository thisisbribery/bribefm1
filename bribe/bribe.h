/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bribe Link: a Deluge synth track's voices on the FM-1. See bribe_voice.cpp. Integers only: the two sides of this
 * interface are built for different float conventions. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Messages: F0 00 21 7B 01 02 60 <kind> ... F7, as share_link.cpp in the Deluge firmware sends them */
enum { BRIBE_MSG_TRACKS = 1, BRIBE_MSG_PRESET = 2, BRIBE_MSG_EVENTS = 3, BRIBE_MSG_SYNC = 4, BRIBE_MSG_SETUP = 5, BRIBE_MSG_ROW = 6 };
enum {
    BRIBE_TIME, BRIBE_NOTE_ON, BRIBE_NOTE_OFF, BRIBE_ALL_OFF, BRIBE_PATCHED, BRIBE_UNPATCHED, BRIBE_CABLE,
    BRIBE_EXPRESSION, BRIBE_LFO_PHASE, BRIBE_TEMPO, BRIBE_CHOKE, BRIBE_SETUP = 15
};
#ifndef BRIBE_PROFILE
#define BRIBE_PROFILE 0            /* 1: time the parts of a voice (console: status) */
#endif
#define BRIBE_SETUP_VERSION 1
#define BRIBE_SETUP_MOST 240
#define BRIBE_PORTAMENTO 30     /* the Deluge's UNPATCHED_PORTAMENTO */
#define BRIBE_MARGIN 160        /* samples: an event arrives up to a half buffer (128) after the best one */
#define BRIBE_MARGIN_MOST 700
#define BRIBE_HALF 128          /* frames: the FM-1's half buffer */
#ifndef BRIBE_KIT
#define BRIBE_KIT 0             /* 1: a TRIBE kit's rows too, on the second core (bribe_kit_job) */
#endif

int bribe_rx(uint8_t b);                   /* every SysEx byte, F0 and F7 included (USB interrupt). Whether it was ours */
int bribe_room(void);                      /* whether another USB packet's bytes fit */
void bribe_reset(int likeDeluge);
int bribe_render(int32_t *l, int32_t *r, uint32_t n);
void bribe_shed(void);
int bribe_voices(void);
int bribe_most(void);                      /* since last asked */
uint32_t bribe_generation(void);           /* the settings that are in, 0 none */
uint32_t bribe_messages(void);
uint32_t bribe_late(uint32_t *worst);
int32_t bribe_margin(void);
uint32_t bribe_ticks(void);                /* TIMER4, 24 MHz (bribe_fm1.c) */
uint32_t bribe_spent(int k);
#if BRIBE_KIT
extern int32_t bribe_out[2][4][BRIBE_HALF];  /* as the stream's channels: the mono synth, the 303, the synth's left, right */
extern int32_t bribe_kit_out[2][3][BRIBE_HALF];
void bribe_kit_start(uint32_t back);       /* the audio interrupt, before the job: it makes bribe_kit_out[back] */
void bribe_kit_job(uint32_t n);
/* console kitfilt, a speed test: LPF mode (-1 off, else the Deluge's FilterMode), its frequency and resonance (the
 * Deluge's final param values), HPF on, its frequency and resonance, the route, the LPF morph */
extern volatile int32_t bribe_filter_test[10];
uint32_t bribe_filter_bench(int useFloat);
uint32_t bribe_lane_bench(int lanes);            /* either core: the kit's half into bribe_kit_out[back] */
uint32_t bribe_kit_generation(void);       /* the rows' settings that are in, 0 none */
int bribe_kit_voices(void);
uint32_t bribe_kit_late(void);
#endif
#ifdef __cplusplus
}
#endif
