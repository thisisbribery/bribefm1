/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* IRQ entry wrappers: save what a C call may
 * clobber, call the plain C body, restore, csync, rti. Our clang never emits
 * the csync stock ISRs have before rti, so ISRs are not written in C directly. */
	.macro FM1_ISR name, body
	.section .text.\name,"ax",@progbits
	.globl \name
\name:
	[--sp] = {psr, rets, reti}
	[--sp] = {r3-r0}
	call \body
	{r3-r0} = [sp++]
	{psr, rets, reti} = [sp++]
	csync
	rti
	.endm

	FM1_ISR isr_timer5, fm1_timer5_irq
/* the beat (hal/fm1_beat.h): above everything, its frame handed over: r0..r3, reti, rets, psr, then the stack it met */
	.section .text.isr_beat,"ax",@progbits
	.globl isr_beat
	.weak fm1_beat_irq	/* (only a BRIBE_ONLY build has it) */
isr_beat:
	[--sp] = {psr, rets, reti}
	[--sp] = {r3-r0}
	r0 = sp
	call fm1_beat_irq
	{r3-r0} = [sp++]
	{psr, rets, reti} = [sp++]
	csync
	rti
	FM1_ISR isr_alnk0, fm1_alnk0_irq
