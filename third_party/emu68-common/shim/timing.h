/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dwc2usb shim for emu68-common's timing.h: delay_us() for reset_guard.c,
 * and get_time() for the driver's own reset quiesce.
 *
 * The BCM283x system timer's free-running 1MHz counter (CLO, bus address
 * 0x7E003004), at the 68k address Emu68 maps the Pi 3 peripherals to - the
 * same mapping that puts the DWC2 at 0xF2980000. Readable from any context,
 * including interrupts, which is why reset-time waits use it rather than
 * timer.device. Little-endian, like every BCM register.
 */
#ifndef DWC2_SHIM_TIMING_H
#define DWC2_SHIM_TIMING_H
#include <exec/types.h>

static inline ULONG get_time(void)
{
    ULONG v = *(volatile ULONG *)0xF2003004UL;

    /* Access pattern as dwc2_rd (include/dwc2_regs.h): keeps the JIT from
     * merging this read with the next access. */
    __asm__ volatile ("move.l %0,%0" : "+d"(v) : : "cc");
    return (v >> 24) | ((v >> 8) & 0xFF00UL) | ((v << 8) & 0xFF0000UL) | (v << 24);
}

static inline void delay_us(ULONG us)
{
    ULONG start = get_time();

    while ((ULONG)(get_time() - start) < us)
        ;
}
#endif
