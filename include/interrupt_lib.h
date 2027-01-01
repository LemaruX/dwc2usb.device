/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2027 Philippe Carpentier
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * interrupt_lib.h - call stubs for interrupt.library 2 (emu68-interrupt-library),
 * which gives a device's interrupt a number whatever the interrupt controller of
 * the board is, from the line as the devicetree names it. The base returned by
 * OpenLibrary() is passed explicitly.
 *
 * Vectors (interrupt_lib.sfd, bias 30): ResolveInterrupt -30,
 * AddInterruptServer -36, RemInterruptServer -42, EnableInterrupt -48,
 * DisableInterrupt -54. A server is called as an Exec interrupt server and
 * answers in Z, as on INTB_EXTER.
 */

#ifndef DWC2USB_INTERRUPT_LIB_H
#define DWC2USB_INTERRUPT_LIB_H

#include <exec/types.h>
#include <exec/libraries.h>
#include <exec/interrupts.h>

#define INTERRUPTNAME       "interrupt.library"
#define INTERRUPT_VERSION   2

#define INTERR_OK           0

/* What ResolveInterrupt() fills in. */
struct InterruptRoute {
    ULONG ir_Number;        /* the line's number in the library */
    ULONG ir_Flags;         /* its trigger, for AddInterruptServer() */
};

/* Called from a task. Opens the controller's module when it is the first call
 * for that controller. */
static inline LONG INT_ResolveInterrupt(struct Library *b, APTR controller,
                                        const ULONG *specifier, ULONG cells,
                                        struct InterruptRoute *route)
{
    register struct Library *a6 __asm("a6") = b;
    register APTR a0 __asm("a0") = controller;
    register const ULONG *a1 __asm("a1") = specifier;
    register ULONG d0 __asm("d0") = cells;
    register struct InterruptRoute *a2 __asm("a2") = route;

    __asm volatile ("jsr -30(%%a6)"
        : "+r"(d0), "+r"(a0), "+r"(a1)
        : "r"(a6), "r"(a2) : "d1", "memory", "cc");
    return (LONG)d0;
}

/* Called from a task. The line is enabled when the first server goes in. */
static inline LONG INT_AddInterruptServer(struct Library *b, ULONG number,
                                          ULONG flags, struct Interrupt *is)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = number;
    register ULONG d1 __asm("d1") = flags;
    register struct Interrupt *a1 __asm("a1") = is;

    __asm volatile ("jsr -36(%%a6)"
        : "+r"(d0), "+r"(d1), "+r"(a1) : "r"(a6) : "a0", "memory", "cc");
    return (LONG)d0;
}

/* Called from a task. The line is disabled when the last server goes out. */
static inline LONG INT_RemInterruptServer(struct Library *b, ULONG number,
                                          struct Interrupt *is)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = number;
    register struct Interrupt *a1 __asm("a1") = is;

    __asm volatile ("jsr -42(%%a6)"
        : "+r"(d0), "+r"(a1) : "r"(a6) : "d1", "a0", "memory", "cc");
    return (LONG)d0;
}

/* May be called from an interrupt. */
static inline LONG INT_DisableInterrupt(struct Library *b, ULONG number)
{
    register struct Library *a6 __asm("a6") = b;
    register ULONG d0 __asm("d0") = number;

    __asm volatile ("jsr -54(%%a6)"
        : "+r"(d0) : "r"(a6) : "d1", "a0", "a1", "memory", "cc");
    return (LONG)d0;
}

#endif /* DWC2USB_INTERRUPT_LIB_H */
