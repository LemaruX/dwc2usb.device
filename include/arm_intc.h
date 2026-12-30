/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Philippe Carpentier
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * arm_intc.h - call stubs for arm-intc.library, the exec interrupt servers on the
 * ARM interrupt controller of the BCM2837 family (Raspberry Pi 3 family) under
 * Emu68. The library has no Open-time state a client needs: the base returned by
 * OpenLibrary() is passed explicitly.
 *
 * Vectors (arm-intc_lib.sfd, bias 30): AddIntServer -30, RemIntServer -36,
 * EnableInt -42, DisableInt -48. A line is named bank * 32 + line.
 */

#ifndef DWC2USB_ARM_INTC_H
#define DWC2USB_ARM_INTC_H

#include <exec/types.h>
#include <exec/libraries.h>
#include <exec/interrupts.h>

#define ARMINTCNAME     "arm-intc.library"

#define AICERR_OK       0
#define AICERR_BADIRQ   (-1)
#define AICERR_BADARGS  (-2)
#define AICERR_NOTFOUND (-3)
#define AICERR_NOSERVER (-4)

/* Called from a task. The line is enabled when the first server goes in. */
static inline LONG AIC_AddIntServer(struct Library *b, ULONG irq,
                                    struct Interrupt *is)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = irq;
    register struct Interrupt *a1 __asm("a1") = is;

    __asm volatile ("jsr -30(%%a6)"
        : "+r"(d0), "+r"(a1) : "r"(a6) : "d1", "a0", "memory", "cc");
    return (LONG)d0;
}

/* Called from a task. The line is disabled when the last server goes out. */
static inline LONG AIC_RemIntServer(struct Library *b, ULONG irq,
                                    struct Interrupt *is)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = irq;
    register struct Interrupt *a1 __asm("a1") = is;

    __asm volatile ("jsr -36(%%a6)"
        : "+r"(d0), "+r"(a1) : "r"(a6) : "d1", "a0", "memory", "cc");
    return (LONG)d0;
}

static inline LONG AIC_EnableInt(struct Library *b, ULONG irq)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = irq;

    __asm volatile ("jsr -42(%%a6)"
        : "+r"(d0) : "r"(a6) : "d1", "a0", "a1", "memory", "cc");
    return (LONG)d0;
}

/* May be called from an interrupt. */
static inline LONG AIC_DisableInt(struct Library *b, ULONG irq)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = irq;

    __asm volatile ("jsr -48(%%a6)"
        : "+r"(d0) : "r"(a6) : "d1", "a0", "a1", "memory", "cc");
    return (LONG)d0;
}

#endif /* DWC2USB_ARM_INTC_H */
