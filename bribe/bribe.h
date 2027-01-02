/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bribe Link: a Deluge synth track's voices on the FM-1. See bribe_voice.cpp. Integers only: the two sides of this
 * interface are built for different float conventions. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Messages: F0 00 21 7B 01 02 60 <kind> ... F7, as share_link.cpp in the Deluge firmware sends them */
enum { BRIBE_MSG_EVENTS = 3, BRIBE_MSG_SYNC = 4,
       BRIBE_MSG_ROW = 6,     /* a kit row's settings: the row, its kit, then they. On its own, the row (or 64 + a kit, 127) leaves */
       BRIBE_MSG_MIRROR = 11, /* a piece of its OLED picture: bribe_mirror_in() */
       BRIBE_MSG_NAMES = 12,  /* its SATELLITE tracks, a line at a time: bribe_names_in() */
       BRIBE_MSG_TRACK = 13   /* a track's settings: its number, 0 a synth or 1 a 303, its place, then they. On its own, it leaves */ };
#define BRIBE_MIRROR_MOST 48
/* An event's type, + BRIBE_OF_ROW: a kit row's, + BRIBE_OF_TRACK: a track's, whose number comes next. A time and a mark are
 * everybody's. The stream (usb.c) has eleven channels: ten for whoever has them, and every kit's reverb send. A kit has the
 * pair a PLACE says, its own or one that several share. A track's place is its first channel, + BRIBE_ONE_CHANNEL if it takes only the one: its voices don't pan themselves,
 * and the Deluge does the pan */
#define BRIBE_TRACKS 10
#define BRIBE_KITS 10
#define BRIBE_CHANNELS 11
#define BRIBE_SEND_CHANNEL 10
#define BRIBE_ONE_CHANNEL 16
#define BRIBE_OF_ROW 0x10
#define BRIBE_OF_TRACK 0x20
enum {
    BRIBE_TIME, BRIBE_NOTE_ON, BRIBE_NOTE_OFF, BRIBE_ALL_OFF, BRIBE_PATCHED, BRIBE_UNPATCHED, BRIBE_CABLE,
    BRIBE_EXPRESSION, BRIBE_LFO_PHASE, BRIBE_TEMPO, BRIBE_CHOKE,
    BRIBE_MARK, /* the Deluge times us: the frame it plays at comes back marked (bribe_mark) */
    BRIBE_PLACE, /* 64 + a kit: its pair (+ 16: shared, and its volume's done here), then that volume */
    BRIBE_JACK, /* where a track or a kit (64 + it) goes on our own output, and how loud: bribe_voice.cpp Jack */
    BRIBE_FX, /* a track's, a row's or a kit's (64 + it) effects: which (0 to BRIBE_FXS - 1), the word (fx.h FxWord), then it */
    BRIBE_SETUP = 15
};
#define BRIBE_JACK_BYTES 7
#define BRIBE_FXS 28            /* effects at once */
#define BRIBE_KIT_FXS 5         /* kits with saturation or filters of their own at once */
#define BRIBE_JACK_ALIGN 127    /* a JACK with this for its track: frames from an event to its sound in the Deluge */
#ifndef BRIBE_PROFILE
#define BRIBE_PROFILE 0            /* 1: time the parts of a voice (console: status) */
#endif
#define BRIBE_SETUP_VERSION 4
#define BRIBE_WIRE_VERSION 12        /* in the answer: another one, and the Deluge plays its tracks itself. 9: stock synths, CHIP, DX7 and saturation. 10: BRIBERING. 11: our own output (JACK), and a 303's saturation is done here. 12: the effects (FX) */
#define BRIBE_SETUP_MOST 440
#define BRIBE_SAWS 10               /* the way in a setup for BRIBERSAW (share_setup.h kSetupBribersaw), and its settings' bytes */
#define BRIBE_SAW_BYTES 25
#define BRIBE_STOCK 11              /* the Deluge's own synths: SUBTRACTIVE, FM, RING MOD (share_setup.h kSetupStock) */
#define BRIBE_STOCK_BYTES 52
#define BRIBE_PORTAMENTO 30     /* the Deluge's UNPATCHED_PORTAMENTO */
#define BRIBE_SATURATION 13 /* ... and the saturation's drive (UNPATCHED_SATURATION) */
#define BRIBE_PALM 31        /* ... PALM: how open the string is (dsp/palm.h there) */
#define BRIBE_CAN_GLASS 2    /* bit 1, its Bluetooth takes Glass (bribe/ble/ble_glass.c) */
#define BRIBE_CAN_PALM 1     /* in the answer, where a second load was: bit 0, its tracks have PALM */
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
uint32_t bribe_track_generation(uint32_t track); /* its settings that are in, 0 none */
uint32_t bribe_generation(void);           /* of the first track that's here */
uint32_t bribe_messages(void);
uint32_t bribe_late(uint32_t *worst);
int32_t bribe_margin(void);
uint32_t bribe_ticks(void);                /* TIMER4, 24 MHz (bribe_fm1.c) */
uint32_t bribe_spent(int k);
#if BRIBE_KIT
extern int32_t bribe_out[2][BRIBE_CHANNELS][BRIBE_HALF]; /* the stream's channels: the half being made, the one going out */
extern uint16_t bribe_used[2];               /* which of those someone has (a bit each), per half made */
extern uint32_t bribe_behind;             /* how late this half started (ticks of the 24 MHz): audio.c */
extern uint32_t bribe_mark[2];             /* per half made: the frame a MARK plays at, plus one; 0 none */
void bribe_kit_start(uint32_t back);       /* the audio interrupt, before the job: both cores make bribe_out[back] */
void bribe_kit_job(uint32_t n);            /* the second core's part, beside bribe_render() */
void bribe_jack(int32_t *out, const int16_t (*ring)[BRIBE_CHANNELS], uint32_t frames, uint32_t to, uint32_t master);
extern int32_t bribe_jack_state[4];        /* the lag, the loudest since it was last read, how many go there, ticks */
void bribe_kit_sum(void);                  /* both done: what the second made of a kit they share goes in, if it hasn't */
uint32_t bribe_kit_generation(void);       /* the rows' settings that are in, 0 none */
int bribe_kit_voices(void);
uint32_t bribe_kit_late(void);
#endif
#ifdef __cplusplus
}
#endif
