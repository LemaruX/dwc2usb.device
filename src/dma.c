/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dma.c - addresses as the DWC2's DMA engine sees them.
 *
 * The DWC2 is a VideoCore-side peripheral, so the address it DMAs to must be
 * a VideoCore bus address. The uncached alias of ARM RAM on BCM2837 is
 * 0xC0000000 | physical: the controller then bypasses the VideoCore L2, and
 * the CPU side stays coherent through CachePreDMA/CachePostDMA alone.
 *
 * Note the contrast with the firmware mailbox, which accepts a plain CPU
 * address (proven on hardware). The two are not interchangeable, and this
 * alias is required for every HCDMA write. Keeping the rule in one function
 * means there is one place to get it wrong rather than many.
 */

#include <exec/types.h>

#include "dwc2usb.h"

/* `phys` is what CachePreDMA returned for the buffer. On BCM2712 (Pi 5 / CM5)
 * the DWC2 sits on the AXI bus with 1:1 identity DMA into ARM RAM. On BCM2837
 * (Pi 3 / Pi Zero 2 W) it is a VideoCore peripheral requiring the 0xC0000000
 * uncached bus alias. */
ULONG dwc2_dma_bus(struct DWC2Unit *unit, APTR phys)
{
    if (unit && unit->du_Pi5Mode)
        return (ULONG)phys;
    return ((ULONG)phys & 0x3FFFFFFFUL) | 0xC0000000UL;
}

/*
 * DMA BUFFERS MUST BE IN THE PI'S OWN RAM.
 *
 * The DWC2 can only DMA to the Pi's DRAM. Emu68 adds that to Exec as Fast RAM
 * at a high priority, so AllocMem(MEMF_FAST) normally returns it - but not
 * once it is exhausted on a machine that also has accelerator or Zorro Fast
 * RAM, and a buffer there is silently unreachable: the transfer reads or
 * writes some other memory and USB just breaks.
 *
 * So take the Pi-DRAM window(s) from
 * the devicetree's /memory "reg", find the Exec MEMF_FAST headers that lie
 * inside them, and Allocate() from those directly. Nothing else needs to
 * change on the way out: FreeMem() returns a block to whichever system header
 * contains it, so memory taken this way is freed with a plain FreeMem().
 *
 * With no devicetree (an emulator) or no matching header this falls back to
 * plain AllocMem(MEMF_FAST).
 */
#include <exec/memory.h>
#include <exec/execbase.h>
#include <proto/exec.h>
#include "dt.h"

#define MAX_WINDOWS DWC2_DMA_WINDOWS

static ULONG dt_root_cells(APTR dtbase, const char *name, ULONG def)
{
    APTR root = DT_OpenKey(dtbase, (CONST_STRPTR)"/");
    APTR prop = root ? DT_FindProperty(dtbase, root, (CONST_STRPTR)name) : NULL;

    if (!prop || DT_GetPropLen(dtbase, prop) < 4)
        return def;
    return *(const ULONG *)DT_GetPropValue(dtbase, prop);
}

/* The Pi-DRAM windows from /memory, as [lo, hi) pairs. Returns the count. */
static ULONG pi_ram_windows(struct ExecBase *SysBase, ULONG *lo, ULONG *hi)
{
    APTR dtbase = OpenResource((CONST_STRPTR)"devicetree.resource");
    APTR key, prop;
    const ULONG *reg;
    ULONG cells, ac, sc, pos = 0, n = 0;

    if (!dtbase)
        return 0;
    key  = DT_OpenKey(dtbase, (CONST_STRPTR)"/memory");
    prop = key ? DT_FindProperty(dtbase, key, (CONST_STRPTR)"reg") : NULL;
    if (!prop)
        return 0;

    reg   = (const ULONG *)DT_GetPropValue(dtbase, prop);
    cells = DT_GetPropLen(dtbase, prop) / 4;
    ac    = dt_root_cells(dtbase, "#address-cells", 2);
    sc    = dt_root_cells(dtbase, "#size-cells", 1);
    if (!reg || ac == 0 || sc == 0)
        return 0;

    while (pos + ac + sc <= cells && n < MAX_WINDOWS) {
        ULONG base    = dwc2_dt_number(&reg[pos], ac);
        ULONG size    = dwc2_dt_number(&reg[pos + ac], sc);
        ULONG size_hi = (sc > 1) ? reg[pos + ac] : 0;

        pos += ac + sc;
        /* An upper address cell that is non-zero is above 4GB: not ours. */
        if (ac > 1 && reg[pos - ac - sc] != 0)
            continue;
        if (size == 0 && size_hi == 0)
            continue;
        lo[n] = base;
        hi[n] = (size_hi != 0 || base + size < base) ? 0xFFFFFFFFUL : base + size;
        n++;
    }
    return n;
}

/* The windows, read once into the device base: dwc2_dma_reachable() runs for
 * every bulk chunk. */
static void read_windows(struct DWC2Device *dd)
{
    struct Dwc2DmaWin *w = &dd->dd_Win;

    if (!w->read) {
        w->n = pi_ram_windows(dd->dd_SysBase, w->lo, w->hi);
        w->read = TRUE;
    }
}

/*
 * Can the controller DMA straight to/from [p, p+len)? Only if it lies wholly
 * in Pi RAM. With no devicetree (WinUAE) nothing is, so callers keep using
 * their own buffers - the safe answer when we cannot tell.
 */
BOOL dwc2_dma_reachable(struct DWC2Device *dd, APTR p, ULONG len)
{
    struct Dwc2DmaWin *w = &dd->dd_Win;
    ULONG a = (ULONG)p, i;

    read_windows(dd);
    if (len == 0 || a + len < a)
        return FALSE;
    for (i = 0; i < w->n; i++)
        if (a >= w->lo[i] && a + len <= w->hi[i])
            return TRUE;
    return FALSE;
}

APTR dwc2_dma_alloc(struct DWC2Device *dd, ULONG size)
{
    struct ExecBase *SysBase = dd->dd_SysBase;
    ULONG *lo = dd->dd_Win.lo, *hi = dd->dd_Win.hi, nwin, i;
    struct MemHeader *mh;
    APTR p = NULL;

    read_windows(dd);
    nwin = dd->dd_Win.n;

    Forbid();
    for (mh = (struct MemHeader *)SysBase->MemList.lh_Head;
         !p && mh->mh_Node.ln_Succ;
         mh = (struct MemHeader *)mh->mh_Node.ln_Succ) {
        if (!(mh->mh_Attributes & MEMF_FAST))
            continue;
        for (i = 0; i < nwin; i++)
            if ((ULONG)mh->mh_Lower >= lo[i] && (ULONG)mh->mh_Upper <= hi[i]) {
                p = Allocate(mh, size);
                break;
            }
    }
    Permit();

    if (p) {
        memset(p, 0, size);
        DBGF("dma: %ld bytes at %08lx in Pi RAM\n", (LONG)size, (ULONG)p);
        return p;
    }
    if (nwin)
        DBGF("dma: no room in Pi RAM for %ld bytes - using any Fast RAM\n",
             (LONG)size);
    return AllocMem(size, MEMF_FAST | MEMF_PUBLIC | MEMF_CLEAR);
}
