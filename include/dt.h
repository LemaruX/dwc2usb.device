/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dt.h - devicetree.resource entry points.
 *
 * Emu68 exposes the board's flattened devicetree through a 68k resource. The
 * Emu68 SDK ships sfdc-generated glue for it, but that is not part of the
 * bebbo NDK, so the handful of calls this driver needs are declared here
 * directly. LVOs and register assignments are taken from the resource's
 * published interface:
 *
 *   -6   DT_OpenKey(a0)                -36  DT_GetPropLen(a0)
 *   -12  DT_CloseKey(a0)               -42  DT_GetPropName(a0)
 *   -18  DT_GetChild(a0,a1)            -48  DT_GetPropValue(a0)
 *   -24  DT_FindProperty(a0,a1)        -54  DT_GetParent(a0)
 *   -30  DT_GetProperty(a0,a1)         -60  DT_GetKeyName(a0)
 *                                      -66  DT_FindPropertyRecursive(a0,a1)
 *
 * d0/d1/a0/a1 are scratch per the Amiga ABI, so the register inputs are
 * declared read-write and d1/a1 are clobbered.
 */

#ifndef DWC2USB_DT_H
#define DWC2USB_DT_H

#include <exec/types.h>

#define DT_CALL1(lvo, rettype, base, arg0)                          \
    ({                                                              \
        register APTR  _b asm("a6") = (base);                       \
        register ULONG _a0 asm("a0") = (ULONG)(arg0);               \
        register ULONG _r asm("d0");                                \
        asm volatile ("jsr " #lvo "(%%a6)"                          \
                      : "=r"(_r), "+r"(_a0)                         \
                      : "r"(_b)                                     \
                      : "d1", "a1", "cc", "memory");                \
        (rettype)_r;                                                \
    })

#define DT_CALL2(lvo, rettype, base, arg0, arg1)                    \
    ({                                                              \
        register APTR  _b asm("a6") = (base);                       \
        register ULONG _a0 asm("a0") = (ULONG)(arg0);               \
        register ULONG _a1 asm("a1") = (ULONG)(arg1);               \
        register ULONG _r asm("d0");                                \
        asm volatile ("jsr " #lvo "(%%a6)"                          \
                      : "=r"(_r), "+r"(_a0), "+r"(_a1)              \
                      : "r"(_b)                                     \
                      : "d1", "cc", "memory");                      \
        (rettype)_r;                                                \
    })

#define DT_OpenKey(base, name)          DT_CALL1(-6,  APTR, base, name)
#define DT_CloseKey(base, key)          ((void)DT_CALL1(-12, APTR, base, key))
#define DT_GetChild(base, key, prev)    DT_CALL2(-18, APTR, base, key, prev)
#define DT_FindProperty(base, key, p)   DT_CALL2(-24, APTR, base, key, p)
#define DT_GetProperty(base, key, prev) DT_CALL2(-30, APTR, base, key, prev)
#define DT_GetPropLen(base, prop)       DT_CALL1(-36, ULONG, base, prop)
#define DT_GetPropName(base, prop)      DT_CALL1(-42, CONST_STRPTR, base, prop)
#define DT_GetPropValue(base, prop)     DT_CALL1(-48, CONST_APTR, base, prop)
#define DT_GetParent(base, key)         DT_CALL1(-54, APTR, base, key)
#define DT_GetKeyName(base, key)        DT_CALL1(-60, CONST_STRPTR, base, key)

/* src/devtree.c */

/*
 * Read a devicetree address of `cells` 32-bit big-endian words and return the
 * low 32 bits. Everything the 68k side can reach fits in 32 bits, and the
 * devicetree is big-endian like the 68k, so no swapping is involved.
 */
ULONG dwc2_dt_number(const ULONG *p, ULONG cells);

/*
 * Map a bus address through the parent node's "ranges" into an address the
 * 68k can actually access. Returns TRUE on success.
 */
BOOL dwc2_dt_translate(APTR dtbase, ULONG *addr, APTR parent);

/*
 * Locate the DWC2 controller and the firmware mailbox, returning 68k-visible
 * register bases, or NULL if the devicetree has no usable node.
 */
APTR dwc2_dt_find_usb(APTR dtbase);
APTR dwc2_dt_find_mailbox(APTR dtbase);
APTR dwc2_dt_find_intc(APTR dtbase);
APTR dwc2_dt_find_systimer(APTR dtbase);
ULONG dwc2_dt_find_gic_irq(APTR dtbase);
ULONG dwc2_dt_usb_interrupts(APTR dtbase, ULONG *out, ULONG max);

#endif /* DWC2USB_DT_H */
