/* SPDX-License-Identifier: GPL-3.0-only
 * The memory map of a BRIBE_ONLY build (firmware/app.ld is the FM-1's own): the synth tracks' code runs from RAM, not from
 * the flash, which both cores would wait for.
 * Only core 0's: with both cores running code from RAM at once the FM-1 resets within seconds (2026-12-23; core 1 is
 * known to misread now and then under load, hal/fm1_cpu1.h). So nothing the kit or the 303 calls may be in .hot_text.
 * A direct call reaches 4 MiB, and the flash (0x02000120) is 4 MiB and a bit above the RAM. So flash code reaches only the
 * RAM at least as far from the RAM's start as it is itself from the flash's start, and the other way round: the RAM code
 * is at the top, and in the flash the code comes first, then the constants.
 * STACKS, NOINIT and the reserved top: as in app.ld. */
MEMORY
{
    XIP    (rx)  : ORIGIN = 0x02000120, LENGTH = 0x8DFBC
    RAMTEXT (rwx): ORIGIN = 0x01C00000, LENGTH = 0x6000
    RAM    (rwx) : ORIGIN = 0x01C08000, LENGTH = 0xC000
    POOL   (rw)  : ORIGIN = 0x01C14000, LENGTH = 0x42000
    HOT    (rwx) : ORIGIN = 0x01C56000, LENGTH = 0x1E000
    NOINIT (rw)  : ORIGIN = 0x01C7C000, LENGTH = 0x3D50
}
SECTIONS
{
    .start : { KEEP(*(.text.crt0)) . = ALIGN(4); } > XIP
    .hot_text : { /* (before .text, which would take it all) */ _hot_start = .;
        *bribe_voice.o(.text*SndILb0E* .text*playTrack* .text.bribe_render .text*coldLadder*ELi*EfE* .text*leanLadder*ELi*Ef*)
        *eng_*.o(.text*drum_synth7brophet* .text*drum_synth5broog* .text*drum_synth8brash101* .text*BrophetFilter* .text*BroogFilter* .text*Bruno106Filter*)
        *bruno106_osc.o(.text*) *bribe_saws.o(.text*)
        . = ALIGN(4); _hot_end = .; } > HOT AT > XIP
    _hot_load = LOADADDR(.hot_text);
    .text : { *(.text*) . = ALIGN(4); _text_calls_end = .; *(.rodata*) . = ALIGN(4); _etext = .; } > XIP
    _text_load = LOADADDR(.text);
    .ram_text : { _rt_start = .; KEEP(*(.ram_text*)) . = ALIGN(4); _rt_end = .; } > RAMTEXT AT > XIP
    _rt_load = LOADADDR(.ram_text);
    .c1_text : { _c1_start = .; KEEP(*(.c1_text*)) . = ALIGN(4); _c1_end = .; } > RAMTEXT AT > XIP
    _c1_load = LOADADDR(.c1_text);
    .data : { . = ALIGN(4); _data_start = .; *(.data*) *(.sdata*) . = ALIGN(4); _data_end = .; } > RAM AT > XIP
    _data_load = LOADADDR(.data);
    .bss (NOLOAD) : { _bss_start = .; *(.bss*) *(.sbss*) *(COMMON) . = ALIGN(4); _bss_end = .; } > RAM
    .pool (NOLOAD) : { _pool_start = .; *(.pool*) . = ALIGN(4); _pool_end = .; } > POOL
    .noinit (NOLOAD) : { *(.noinit*) } > NOINIT
    _guard0 = 0x01C74000; _ustack_lo = 0x01C74100; _ustack_top = 0x01C7A000;
    _guard1 = 0x01C7A000; _sstack_lo = 0x01C7A100; _sstack_top = 0x01C7C000;
    /DISCARD/ : { *(.comment) *(.note*) }
}
