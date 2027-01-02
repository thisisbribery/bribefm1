/* SPDX-License-Identifier: GPL-3.0-only
 * The memory map of a BRIBE_ONLY build (firmware/app.ld is the FM-1's own): the synths' code and most of the kit's run from
 * RAM, not from the flash: code that hasn't run for a moment has to be fetched again, and a drum's first block took up to
 * four times as long for it (2026-12-27: a Cycles kit's slowest half 82 % > 49 %).
 * Both cores do. On 2026-12-23 that reset the FM-1 within seconds; since fm1_supply() (hal/fm1_cpu1.h) it doesn't.
 * LOW: what used to be left for a RAM-run debug build. The room the screen's canvas and the projects took is the code's.
 * A direct call reaches 4 MiB, and the flash (0x02000120) is 4 MiB and a bit above the RAM. So flash code reaches only the
 * RAM at least as far from the RAM's start as it is itself from the flash's start, and the other way round: the RAM code
 * is at the top, and in the flash the code comes first, then the constants, and last the RAM's code and data, packed
 * (_packed: tools/build.py puts them there, bribe/unpack.h gets them out; PACKED is no place, only a name for that).
 * STACKS: the main one has 6 KB of app.ld's 24 (2026-12-29: about 1 KB of it had ever been written, after hours of
 * playing and an update; the voices' code has the rest). NOINIT and the reserved top: as in app.ld. */
MEMORY
{
    XIP    (rx)  : ORIGIN = 0x02000120, LENGTH = 0x8DFBC
    PACKED (r)   : ORIGIN = 0x03000000, LENGTH = 0x100000
    RAMTEXT (rwx): ORIGIN = 0x01C00000, LENGTH = 0x1000
    LOW    (rw)  : ORIGIN = 0x01C01000, LENGTH = 0x7000
    RAM    (rwx) : ORIGIN = 0x01C08000, LENGTH = 0xC000
    POOL   (rw)  : ORIGIN = 0x01C14000, LENGTH = 0x33000
    HOT    (rwx) : ORIGIN = 0x01C47000, LENGTH = 0x31800
    NOINIT (rw)  : ORIGIN = 0x01C7C000, LENGTH = 0x3D50
}
SECTIONS
{
    .start : { KEEP(*(.text.crt0)) . = ALIGN(4); } > XIP
    /* (before .text, which would take it all; its copy in the flash is the last thing there, so the code there is near) */
    .hot_text : { _hot_start = .;
        *bribe_voice.o(.text*bribe_jack* .text*jackAdd* .text*stockVoice* .text*fmVoice* .text*stockSource* .text*clearTwo* .text*SndILb0E* .text*playTrack* .text.bribe_render .text*coldLadder* .text*leanLadder* .text*leanHpf* .text*broogInto* .text*sh101Into* .text*coldInto* .text*sumHpf* .text*BrophetFilter4into*)
        *eng_*.o(.text*drum_synth7brophet* .text*drum_synth5broog* .text*drum_synth8brash101* .text*BrophetFilter9setConfig* .text*BroogFilter9setConfig* .text*Bruno106Filter9setConfig*)
        /* (the filters' Deluge loops stay in the flash: only for an HPF or FEEDBACK with them. The usual way is filters_into.h) */
        *eng_tb303_open303.o(.text*renderParts* .text*ladderRun*ELi2E* .text*halfbandRun* .text*driveRun* .text*envRun* .text*settingsRun* .text*levelRun* .text*waveRun* .text*endRunILi2*)
        *bruno106_osc.o(.text*) *bribe_saws.o(.text*) *bribe_stock.o(.text* .hot_rodata*) *bribe_fast_maths.o(.text*)
        /* the kit's, on core 1. (ULTRAKIK, XIA and RINGS run from the flash whole, so their way in does too; of GIN its loop is here) */
        *bribe_voice.o(.text*bribe_kit_job* .text*SndILb1E* .text*bribe_filter6ladder*) *eng_drum_synth_cyc.o(.text*) *eng_drum_synth_drum_synth.o(.text*drum_synth5Voice[4-8]* .text*drum_synth5Voice9renderCyc* .text*drum_synth5Voice9lxr* .text*drum_synth5Voice1[1-5]render[BLT]* .text*drum_synth5Voice11controlTick* .text*drum_synth5Voice14updateSettings* .text*7lxrWave* .text*6lxrMix* .text*addFloatChunk*) *eng_drum_synth_tribe.o(.text*) *eng_drum_synth_gin.o(.text*renderRaw*)
        *lpladder.o(.text*LpLadderFilter9setConfig*) *hpladder.o(.text*HpLadderFilter8doFilter* .text*HpLadderFilter9setConfig*)
        . = ALIGN(4); _hot_end = .; } > HOT AT > PACKED
    .text : { *(.text*) *(.rare_text*) . = ALIGN(4); _text_calls_end = .; *(.rodata*) . = ALIGN(4); _etext = .; } > XIP
    _text_load = LOADADDR(.text);
    .ram_text : { _rt_start = .; KEEP(*(.ram_text*)) . = ALIGN(4); _rt_end = .; } > RAMTEXT AT > XIP
    _rt_load = LOADADDR(.ram_text);
    .c1_text : { _c1_start = .; KEEP(*(.c1_text*)) . = ALIGN(4); _c1_end = .; } > RAMTEXT AT > XIP
    _c1_load = LOADADDR(.c1_text);
    .data : { . = ALIGN(4); _data_start = .; *(.data*) *(.sdata*) . = ALIGN(4); _data_end = .; } > RAM AT > PACKED
    _packed = LOADADDR(.c1_text) + SIZEOF(.c1_text);
    .bss (NOLOAD) : { _bss_start = .; *(EXCLUDE_FILE(*ble_test.o *ble_glass.o) .bss*) *(.sbss*) *(COMMON) . = ALIGN(4); _bss_end = .; } > RAM
    .low (NOLOAD) : { _low_start = .; *(.pool.low) *(.pool.ua_wide) . = ALIGN(4); _low_end = .; } > LOW
    .pool (NOLOAD) : { _pool_start = .; *(.pool*) *ble_test.o(.bss*) *ble_glass.o(.bss*) . = ALIGN(4); _pool_end = .; } > POOL
    .noinit (NOLOAD) : { *(.noinit) *(.noinit.*) } > NOINIT  /* (.noinit.late: ours, after the crash records, which stay where they are) */
    _guard0 = 0x01C78800; _ustack_lo = 0x01C78900; _ustack_top = 0x01C7A000;
    _guard1 = 0x01C7A000; _sstack_lo = 0x01C7A100; _sstack_top = 0x01C7C000;
    /DISCARD/ : { *(.comment) *(.note*) }
}
