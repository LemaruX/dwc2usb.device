/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * devtree.c - locate the DWC2 controller through Emu68's devicetree.resource.
 *
 * The devicetree describes registers in VideoCore bus addresses. Getting from
 * there to something the 68k can dereference means reading the node's "reg"
 * and then walking the parent's "ranges" to translate.
 */

#include <exec/types.h>
#include <exec/libraries.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dt.h"

ULONG dwc2_dt_number(const ULONG *p, ULONG cells)
{
    if (!p || cells == 0)
        return 0;

    /* The low word is last; anything above 32 bits is not reachable from the
     * 68k side anyway, so it is deliberately discarded. */
    return p[cells - 1];
}

static ULONG dt_cells(APTR dtbase, APTR key, const char *name, ULONG def)
{
    APTR prop;

    if (!key)
        return def;

    prop = DT_FindProperty(dtbase, key, (CONST_STRPTR)name);
    if (!prop || DT_GetPropLen(dtbase, prop) < 4)
        return def;

    return *(const ULONG *)DT_GetPropValue(dtbase, prop);
}

BOOL dwc2_dt_translate(APTR dtbase, ULONG *addr, APTR parent)
{
    APTR prop;
    const ULONG *ranges;
    ULONG len, ac_child, ac_parent, sc, stride, i;

    if (!parent || !addr)
        return FALSE;

    prop = DT_FindProperty(dtbase, parent, (CONST_STRPTR)"ranges");
    if (!prop)
        return FALSE;

    ranges = (const ULONG *)DT_GetPropValue(dtbase, prop);
    len    = DT_GetPropLen(dtbase, prop) / 4;   /* in cells */
    if (!ranges || len == 0)
        return FALSE;

    /*
     * A "ranges" entry is (child-address, parent-address, size). The child
     * address is sized by this node's #address-cells, the parent address by
     * the grandparent's.
     */
    ac_child  = dt_cells(dtbase, parent, "#address-cells", 1);
    ac_parent = dt_cells(dtbase, DT_GetParent(dtbase, parent), "#address-cells", 1);
    sc        = dt_cells(dtbase, parent, "#size-cells", 1);

    stride = ac_child + ac_parent + sc;
    if (stride == 0 || stride > len)
        return FALSE;

    for (i = 0; i + stride <= len; i += stride) {
        ULONG child  = dwc2_dt_number(&ranges[i], ac_child);
        ULONG cpu    = dwc2_dt_number(&ranges[i + ac_child], ac_parent);
        ULONG size   = dwc2_dt_number(&ranges[i + ac_child + ac_parent], sc);

        if (*addr >= child && (*addr - child) < size) {
            *addr = cpu + (*addr - child);
            return TRUE;
        }
    }

    return FALSE;
}

/*
 * Candidate paths. The Pi's devicetree names nodes after their bus address,
 * but unadorned forms show up on some trees, so try several spellings rather
 * than depending on one.
 */
static const char * const usb_paths[] = {
    "/soc/usb@7e980000",
    "/soc/usb",
    NULL
};

static const char * const mbox_paths[] = {
    "/soc/mailbox@7e00b880",
    "/soc/mailbox",
    NULL
};

static APTR dt_base_for(APTR dtbase, const char * const *paths)
{
    const char * const *path;

    if (!dtbase)
        return NULL;

    for (path = paths; *path; path++) {
        APTR key = DT_OpenKey(dtbase, (CONST_STRPTR)*path);
        APTR parent, prop;
        ULONG addr, ac;

        if (!key)
            continue;

        parent = DT_GetParent(dtbase, key);
        prop   = DT_FindProperty(dtbase, key, (CONST_STRPTR)"reg");
        if (!prop) {
            DT_CloseKey(dtbase, key);
            continue;
        }

        ac   = dt_cells(dtbase, parent, "#address-cells", 1);
        addr = dwc2_dt_number((const ULONG *)DT_GetPropValue(dtbase, prop), ac);

        DT_CloseKey(dtbase, key);

        if (!addr)
            continue;

        if (!dwc2_dt_translate(dtbase, &addr, parent)) {
            DBGF("dwc2usb: no ranges translation for %s (0x%08lx)\n",
                 (ULONG)*path, addr);
            continue;
        }

        DBGF("dwc2usb: %s -> 0x%08lx\n", (ULONG)*path, addr);
        return (APTR)addr;
    }

    return NULL;
}

/* The Pi 3 family's own ("legacy", pre-GIC) ARM interrupt controller. */
static const char * const intc_paths[] = {
    "/soc/interrupt-controller@7e00b200",
    "/soc/interrupt-controller",
    NULL
};

/*
 * BCM2712 (Raspberry Pi 5 / CM5) under Emu68 exposes the mapped DWC2 OTG
 * controller, GIC-400 INTID, mailbox and 1MHz system timer directly as
 * 68k-visible addresses under /emu68/bcm2712-dwc2.
 */
static ULONG dt_emu68_dwc2_u32(APTR dtbase, const char *propname)
{
    APTR key, prop;
    ULONG val = 0;

    if (!dtbase)
        return 0;

    key = DT_OpenKey(dtbase, (CONST_STRPTR)"/emu68/bcm2712-dwc2");
    if (!key)
        return 0;

    prop = DT_FindProperty(dtbase, key, (CONST_STRPTR)propname);
    if (prop && DT_GetPropLen(dtbase, prop) >= 4)
        val = *(const ULONG *)DT_GetPropValue(dtbase, prop);

    DT_CloseKey(dtbase, key);
    return val;
}

APTR dwc2_dt_find_usb(APTR dtbase)
{
    ULONG pi5_reg = dt_emu68_dwc2_u32(dtbase, "reg");

    if (pi5_reg) {
        DBGF("dwc2usb: /emu68/bcm2712-dwc2 -> 0x%08lx\n", pi5_reg);
        return (APTR)pi5_reg;
    }
    return dt_base_for(dtbase, usb_paths);
}

APTR dwc2_dt_find_intc(APTR dtbase)
{
    if (dt_emu68_dwc2_u32(dtbase, "gic-irq"))
        return NULL;
    return dt_base_for(dtbase, intc_paths);
}

ULONG dwc2_dt_find_gic_irq(APTR dtbase)
{
    return dt_emu68_dwc2_u32(dtbase, "gic-irq");
}

/*
 * The USB node's raw "interrupts" cells: for the Pi 3 controller that is
 * <bank irq> (USB is bank 1, irq 9). Returns the number of cells copied.
 */
ULONG dwc2_dt_usb_interrupts(APTR dtbase, ULONG *out, ULONG max)
{
    const char * const *path;
    ULONG gic_irq;

    if (!dtbase)
        return 0;

    gic_irq = dt_emu68_dwc2_u32(dtbase, "gic-irq");
    if (gic_irq && max >= 1) {
        out[0] = gic_irq;
        return 1;
    }

    for (path = usb_paths; *path; path++) {
        APTR key = DT_OpenKey(dtbase, (CONST_STRPTR)*path);
        APTR prop;
        ULONG n = 0, i;

        if (!key)
            continue;
        prop = DT_FindProperty(dtbase, key, (CONST_STRPTR)"interrupts");
        if (prop) {
            const ULONG *v = (const ULONG *)DT_GetPropValue(dtbase, prop);
            n = DT_GetPropLen(dtbase, prop) / 4;
            if (n > max)
                n = max;
            for (i = 0; i < n; i++)
                out[i] = v[i];
        }
        DT_CloseKey(dtbase, key);
        return n;
    }
    return 0;
}

APTR dwc2_dt_find_mailbox(APTR dtbase)
{
    ULONG pi5_mbox = dt_emu68_dwc2_u32(dtbase, "mailbox");

    if (pi5_mbox) {
        DBGF("dwc2usb: /emu68/bcm2712-dwc2 mailbox -> 0x%08lx\n", pi5_mbox);
        return (APTR)pi5_mbox;
    }
    return dt_base_for(dtbase, mbox_paths);
}

/* The BCM283x system timer: a free-running 1MHz counter, CLO at +4 and CHI
 * at +8, that nothing on the Amiga side can set. */
static const char * const systimer_paths[] = {
    "/soc/timer@7e003000",
    "/soc/timer",
    NULL
};

APTR dwc2_dt_find_systimer(APTR dtbase)
{
    ULONG pi5_timer = dt_emu68_dwc2_u32(dtbase, "systimer");

    if (pi5_timer)
        return (APTR)pi5_timer;
    return dt_base_for(dtbase, systimer_paths);
}

/* The system timer has one interrupt for each of its four compare channels. */
#define ST_COMPATIBLE       "brcm,bcm2835-system-timer"
#define ST_INTERRUPT_C3     3

BOOL dwc2_dt_interrupt(APTR dtbase, BOOL pacer, struct DTInterrupt *out)
{
    const char * const *path;

    if (!dtbase || ((struct Library *)dtbase)->lib_Version < DT_VERSION_2)
        return FALSE;

    if (pacer) {
        APTR key = DT_FindKeyByCompatible(dtbase, NULL,
                                          (CONST_STRPTR)ST_COMPATIBLE);

        return key && DT_GetInterrupt(dtbase, key, ST_INTERRUPT_C3, out) == DTERR_OK;
    }

    for (path = usb_paths; *path; path++) {
        APTR key = DT_OpenKey(dtbase, (CONST_STRPTR)*path);
        LONG err;

        if (!key)
            continue;
        err = DT_GetInterrupt(dtbase, key, 0, out);
        DT_CloseKey(dtbase, key);
        if (err == DTERR_OK)
            return TRUE;
    }
    return FALSE;
}
