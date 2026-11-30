/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dwc2_chan.c - the host-channel layer.
 *
 * A DWC2 host channel runs one transfer to one endpoint. In buffer-DMA mode
 * the core moves the data itself and halts the channel when it is done or
 * when something goes wrong; software programs the channel, starts it, and
 * reads back why it halted.
 *
 * Waits here are bounded by TIME, never by loop count - on Emu68 the CPU is
 * fast enough that a loop count means almost nothing.
 */

#include <exec/types.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

/* Spin this many register reads before falling back to 1ms sleeps. Keeps
 * short transfers fast without busy-burning a whole timeout. */
#define CHAN_FAST_SPINS     20000

/* After a forced disable, how long to wait for the halt to be acknowledged. */
#define CHAN_DISABLE_MS     100

void dwc2_chan_init(APTR regs)
{
    int ch;

    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++) {
        dwc2_wr(regs, HC_REG(ch, HCINTMSK), 0);
        dwc2_wr(regs, HC_REG(ch, HCINT), 0xFFFFFFFFUL);    /* clear all */
        dwc2_wr(regs, HC_REG(ch, HCSPLT), 0);
    }
    /* Polled, not interrupt-driven: nothing is routed to GINTSTS. */
    dwc2_wr(regs, HAINTMSK, 0);
}

static BOOL wait_halt(struct DWC2Unit *unit, int ch, ULONG ms);

/*
 * After a port reset: stop any channel the hardware still has enabled. A
 * channel started while the port was dead never halts, and would otherwise
 * still be half-running when the port comes back. Idle channels are left
 * alone; their owners' bookkeeping is unaffected.
 */
void dwc2_chan_quiesce(struct DWC2Unit *unit)
{
    APTR regs = unit->du_Regs;
    int ch;

    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++) {
        ULONG hcchar = dwc2_rd(regs, HC_REG(ch, HCCHAR));

        if (!(hcchar & HCCHAR_CHENA))
            continue;
        dwc2_wr(regs, HC_REG(ch, HCCHAR), hcchar | HCCHAR_CHENA | HCCHAR_CHDIS);
        if (!wait_halt(unit, ch, 5))
            DBGF("chan%ld: still enabled after port reset\n", (LONG)ch);
        else
            DBGF("chan%ld: stopped after port reset\n", (LONG)ch);
        dwc2_wr(regs, HC_REG(ch, HCINT), 0xFFFFFFFFUL);
    }
}

#ifdef DWC2_HW_DUMP
/*
 * TEST ONLY (`make device HWDUMP=1`): the whole controller state, read-only -
 * global status, both transmit request queues, and every channel that is
 * enabled or has status pending. For the wedge left behind when a hub is
 * pulled. Capped so a dead bus cannot fill the log with it.
 */
void dwc2_hw_dump(struct DWC2Unit *unit, const char *why)
{
    APTR regs = unit->du_Regs;
    int ch;

    if (!regs || unit->du_HwDumps >= 16)
        return;
    unit->du_HwDumps++;
    DBGF("hw[%s] HPRT0 %08lx GINTSTS %08lx GINTMSK %08lx HAINT %08lx"
         " HFNUM %08lx\n", (ULONG)why, dwc2_rd(regs, HPRT0),
         dwc2_rd(regs, GINTSTS), dwc2_rd(regs, GINTMSK), dwc2_rd(regs, HAINT),
         dwc2_rd(regs, HFNUM));
    DBGF("hw[%s] GNPTXSTS %08lx HPTXSTS %08lx HCFG %08lx HFIR %08lx\n",
         (ULONG)why, dwc2_rd(regs, GNPTXSTS), dwc2_rd(regs, HPTXSTS),
         dwc2_rd(regs, HCFG), dwc2_rd(regs, HFIR));
    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++) {
        ULONG c = dwc2_rd(regs, HC_REG(ch, HCCHAR));
        ULONG i = dwc2_rd(regs, HC_REG(ch, HCINT));

        if (!(c & HCCHAR_CHENA) && !(i & ~HCINT_CHHLTD))
            continue;
        DBGF("hw[%s]  ch%ld HCCHAR %08lx HCSPLT %08lx HCINT %08lx"
             " HCTSIZ %08lx%s\n", (ULONG)why, (LONG)ch, c,
             dwc2_rd(regs, HC_REG(ch, HCSPLT)), i,
             dwc2_rd(regs, HC_REG(ch, HCTSIZ)),
             (ULONG)((c & HCCHAR_CHENA) ? " ENABLED" : ""));
    }
}
#endif

/* Wait up to `ms` for the channel to report CHHLTD. */
static BOOL wait_halt(struct DWC2Unit *unit, int ch, ULONG ms)
{
    APTR regs = unit->du_Regs;
    ULONG t, spins;

    for (t = 0; t <= ms; t++) {
        for (spins = 0; spins < CHAN_FAST_SPINS; spins++)
            if (dwc2_rd(regs, HC_REG(ch, HCINT)) & HCINT_CHHLTD)
                return TRUE;
        dwc2_delay_ms(unit, 1);
    }
    return FALSE;
}

/*
 * Program channel `ch` and start it; returns at once.
 *
 * `hcchar` carries MPS, endpoint, direction, type, device address and the
 * low-speed flag; this function adds CHENA and the odd-frame bit. `hctsiz`
 * carries transfer size, packet count and PID. `dma_bus` must already be a
 * VideoCore bus address (dwc2_dma_bus).
 */
void dwc2_chan_start(struct DWC2Unit *unit, int ch, ULONG hcchar, ULONG hctsiz,
                     ULONG dma_bus)
{
    dwc2_chan_start_split(unit, ch, hcchar, 0, hctsiz, dma_bus);
}

/* As dwc2_chan_start, with HCSPLT routing: `hcsplt` 0 for none. */
void dwc2_chan_start_split(struct DWC2Unit *unit, int ch, ULONG hcchar,
                           ULONG hcsplt, ULONG hctsiz, ULONG dma_bus)
{
    APTR regs = unit->du_Regs;
    ULONG type = hcchar & HCCHAR_EPTYPE_INTR;   /* the 2-bit type field */

    dwc2_wr(regs, HC_REG(ch, HCINT), 0xFFFFFFFFUL);
    /*
     * In interrupt mode a halt raises the interrupt; the owner still reads
     * HCINT itself, so only CHHLTD needs to be routed.
     *
     * NOT FOR A SPLIT, THOUGH. split.c waits for these channels by SPINNING on
     * HFNUM and HCINT, because the start-split and complete-split are 125us
     * apart - far finer than the task can be rescheduled. Routing the halt to
     * an interrupt then preempts the very loop that is waiting for it, inside
     * that 125us window, and the transaction misses its microframe.
     *
     * A channel somebody is already spinning on gains nothing from an
     * interrupt and can only have its microframe timing disturbed by one, so
     * it does not get one.
     */
    dwc2_wr(regs, HC_REG(ch, HCINTMSK),
            (unit->du_IrqOn && !hcsplt) ? HCINT_CHHLTD : 0);
    dwc2_wr(regs, HC_REG(ch, HCSPLT), hcsplt);
    dwc2_wr(regs, HC_REG(ch, HCTSIZ), hctsiz);
    dwc2_wr(regs, HC_REG(ch, HCDMA), dma_bus);

    /*
     * A periodic channel runs only in a (micro)frame of the parity ODDFRM
     * names. Aim at the NEXT one: the current one may already be too far
     * gone to fit the transaction. Harmless for non-periodic types.
     */
    hcchar &= ~(HCCHAR_ODDFRM | HCCHAR_CHDIS);
    if (type == HCCHAR_EPTYPE_INTR || type == HCCHAR_EPTYPE_ISO) {
        if (hcsplt && unit->du_SplitParity) {
            /* A start-split with an assigned slot (split.c): use the slot's
             * parity. Recomputing it here would aim one microframe late if
             * the frame counter moved since the slot check - measured: such
             * slipped start-splits failed 93% of the time. */
            if (unit->du_SplitParity == 2)
                hcchar |= HCCHAR_ODDFRM;
        } else if (((dwc2_rd(regs, HFNUM) & 0xFFFF) + 1) & 1)
            hcchar |= HCCHAR_ODDFRM;
    } else if (dwc2_rd(regs, HFNUM) & 1) {
        hcchar |= HCCHAR_ODDFRM;
    }

    dwc2_wr(regs, HC_REG(ch, HCCHAR), hcchar | HCCHAR_CHENA);
}

/* Has the channel halted? One register read; never waits. */
BOOL dwc2_chan_halted(struct DWC2Unit *unit, int ch)
{
    return (dwc2_rd(unit->du_Regs, HC_REG(ch, HCINT)) & HCINT_CHHLTD)
           ? TRUE : FALSE;
}

/* Read back why a halted channel stopped, and clear it for reuse. */
void dwc2_chan_collect(struct DWC2Unit *unit, int ch, struct Dwc2ChanResult *res)
{
    APTR regs = unit->du_Regs;

    res->hcint  = dwc2_rd(regs, HC_REG(ch, HCINT));
    res->hctsiz = dwc2_rd(regs, HC_REG(ch, HCTSIZ));
    dwc2_wr(regs, HC_REG(ch, HCINT), 0xFFFFFFFFUL);
}

/*
 * Stop a running channel and collect it. The databook requires CHENA and
 * CHDIS written together; the halt then arrives within a (micro)frame or so.
 */
void dwc2_chan_stop(struct DWC2Unit *unit, int ch, struct Dwc2ChanResult *res)
{
    APTR regs = unit->du_Regs;

    if (!dwc2_chan_halted(unit, ch)) {
        dwc2_wr(regs, HC_REG(ch, HCCHAR),
                dwc2_rd(regs, HC_REG(ch, HCCHAR)) | HCCHAR_CHENA | HCCHAR_CHDIS);
        /* This repeats every poll while the port is dead; say it a few
         * times, not until the log is nothing else. */
        if (!wait_halt(unit, ch, CHAN_DISABLE_MS) && unit->du_StuckLogged < 8) {
            unit->du_StuckLogged++;
            DBGF("chan%ld: did not halt even after disable\n", (LONG)ch);
        }
    }
    dwc2_chan_collect(unit, ch, res);
}

/*
 * After dwc2_chan_stop(): did the channel finish on its own as we stopped it?
 * A stop and a completion can cross - the transfer completes between our last
 * look at HCINT and the disable taking effect - and then the halt carries the
 * real outcome (`mask`: XFERCOMP, or an error) rather than a bare CHHLTD.
 * Every halt is judged by its status bits, whoever caused it: the caller must
 * not throw a finished transfer away as a timeout. The first few are logged, to show
 * whether this ever happens in practice.
 */
BOOL dwc2_chan_raced(struct DWC2Unit *unit, int ch,
                     const struct Dwc2ChanResult *res, ULONG mask)
{
    if (!(res->hcint & mask))
        return FALSE;
    if (unit->du_RacedLogged < 8) {
        unit->du_RacedLogged++;
        DBGF("chan%ld: finished as we stopped it (hcint %08lx)\n",
             (LONG)ch, res->hcint);
    }
    return TRUE;
}

/*
 * Start channel `ch` and wait up to `timeout_ms` for it to halt.
 *
 * In buffer-DMA mode the core retries NAKed non-periodic transactions on its
 * own, so a device that NAKs indefinitely simply never halts the channel. The
 * timeout is what bounds that; on expiry the channel is disabled so it is
 * reusable, and `timedout` is set.
 */
void dwc2_chan_run_split(struct DWC2Unit *unit, int ch, ULONG hcchar,
                         ULONG hcsplt, ULONG hctsiz, ULONG dma_bus,
                         ULONG timeout_ms, struct Dwc2ChanResult *res)
{
    res->timedout = FALSE;

    dwc2_chan_start_split(unit, ch, hcchar, hcsplt, hctsiz, dma_bus);

    if (!wait_halt(unit, ch, timeout_ms))
        res->timedout = TRUE;   /* most likely a device NAKing without end */

    dwc2_chan_stop(unit, ch, res);

    /* A complete-split that delivered as we stopped it is a result, not a
     * timeout. (A start-split's late ACK stays a timeout: the complete-split
     * would be far too late for the TT by now.) */
    if (res->timedout && dwc2_chan_raced(unit, ch, res, HCINT_XFERCOMP))
        res->timedout = FALSE;

    /* Never leave split routing armed for the channel's next user. */
    if (hcsplt)
        dwc2_wr(unit->du_Regs, HC_REG(ch, HCSPLT), 0);
}
