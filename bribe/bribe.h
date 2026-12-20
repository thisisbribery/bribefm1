/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bribe Link: a Deluge synth track's voices on the FM-1. See bribe_voice.cpp. Integers only: the two sides of this
 * interface are built for different float conventions. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Messages: F0 00 21 7B 01 02 60 <kind> ... F7, as share_link.cpp in the Deluge firmware sends them */
enum { BRIBE_MSG_TRACKS = 1, BRIBE_MSG_PRESET = 2, BRIBE_MSG_EVENTS = 3, BRIBE_MSG_SYNC = 4, BRIBE_MSG_SETUP = 5 };
enum {
    BRIBE_TIME, BRIBE_NOTE_ON, BRIBE_NOTE_OFF, BRIBE_ALL_OFF, BRIBE_PATCHED, BRIBE_UNPATCHED, BRIBE_CABLE,
    BRIBE_EXPRESSION, BRIBE_LFO_PHASE, BRIBE_TEMPO, BRIBE_SETUP = 15
};
#ifndef BRIBE_PROFILE
#define BRIBE_PROFILE 0            /* 1: time the parts of a voice (console: status) */
#endif
#define BRIBE_SETUP_VERSION 1
#define BRIBE_SETUP_MOST 240
#define BRIBE_PORTAMENTO 30     /* the Deluge's UNPATCHED_PORTAMENTO */
#define BRIBE_MARGIN 160        /* samples: an event arrives up to a half buffer (128) after the best one */
#define BRIBE_MARGIN_MOST 700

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
#ifdef __cplusplus
}
#endif
