/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * irq.c - the DWC2 interrupt, delivered through Emu68.
 *
 * On the Pi 3 family an ARM interrupt routed to core 0 reaches the 68k as an
 * ordinary Amiga EXTER (level 6) interrupt: Emu68 masks ARM IRQs on core 0
 * as it raises the 68k interrupt and unmasks them only once the 68k's IPL
 * drops below 6, and clearing EXTER in INTREQ (which exec's level-6 handler
 * does) acknowledges it. So this is a plain INTB_EXTER server - shared with
 * CIA-B, so it always lets the chain continue.
 *
 * The USB line is level triggered. The server therefore only QUIETENS the
 * controller (masking non-SOF sources in GINTMSK) and signals the unit
 * task; the task services everything - it owns all channel state - and
 * unmasks them again when done. SOF is never masked this way: it is what sends
 * each staged audio packet, so it must keep firing however late the task is.
 *
 * ON BY DEFAULT, enabled by the unit task once its signal is allocated -
 * isochronous audio cannot work without it, because SOF is the only wake
 * source locked to the bus clock. DWC2CMD_SETIRQ switches it off again for
 * diagnosis. Two safeguards: a line that stays asserted with no enabled source
 * behind it is disabled at the interrupt controller by the server itself; and an
 * interrupt storm makes the task switch interrupt mode off. The existing
 * timer polling keeps running underneath, so a lost interrupt only costs
 * latency, never correctness.
 */

#include <exec/types.h>
#include <exec/interrupts.h>
#include <hardware/intbits.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"
#include <timing.h>     /* get_time(): emu68-common shim, see dwc2_reset_quiesce */

/* Pi 3 legacy ARM interrupt controller, relative to its devicetree base. */
#define INTC_PEND1      0x04
#define INTC_EN1        0x10
#define INTC_DIS1       0x1C

/* What we let the core interrupt us for. */
#define IRQ_GINTMSK     (GINTSTS_HCHINT | GINTSTS_PRTINT | GINTSTS_DISCONNINT)

#define STORM_PER_SEC   20000

/* Consecutive server entries with our line up and no enabled source asserting
 * it before the line is declared stuck. A genuinely stuck level line re-enters
 * the server continuously, so it reaches this in microseconds; a one-off race
 * between masking and the line dropping cannot. */
#define STUCK_LIMIT     64

void dwc2_isr_body(struct DWC2Unit *unit asm("a1"));

/*
 * Exec calls a server with is_Data in A1 and decides whether to continue the
 * chain from the Z flag on return. What compiled C leaves in the condition
 * codes is not something to rely on, so this stub always returns D0 = 0 with
 * Z set: "continue", which CIA-B's server on the same chain depends on.
 */
asm("       .text                       \n"
    "       .even                       \n"
    "_dwc2_isr_stub:                    \n"
    "       jsr     _dwc2_isr_body      \n"
    "       moveq   #0,d0               \n"
    "       rts                         \n");
void dwc2_isr_stub(void);

void __attribute__((used)) dwc2_isr_body(struct DWC2Unit *unit asm("a1"))
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR  regs = unit->du_Regs;
    ULONG gahb = dwc2_rd(regs, GAHBCFG);
    ULONG sts;

    if (!(gahb & GAHBCFG_GLBL_INTR_EN)) {
        /*
         * Our enable is already off, so the USB line should be low. If the
         * controller still shows it pending, it is stuck: cut it off at the
         * source rather than let it hold level 6 forever.
         */
        if (unit->du_IrqIntc &&
            (dwc2_rd(unit->du_IrqIntc, INTC_PEND1) & unit->du_IrqBit)) {
            dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
            unit->du_IrqKilled = TRUE;
        }
        return;
    }

    sts = dwc2_rd(regs, GINTSTS) & dwc2_rd(regs, GINTMSK);
    if (!sts) {
        /*
         * STUCK-LINE GUARD. Normally this is just CIA-B's interrupt - it
         * shares the chain - and our line is low. But if the controller shows
         * OUR line pending while no source we have enabled is asserting it,
         * the line is stuck, and a level-6 line that never drops takes the
         * machine with it. Cut it off at the source. (The line is quietened in
         * GINTMSK and the global enable stays on, so the test is "line up,
         * nothing enabled asserting it".)
         */
        if (unit->du_IrqIntc &&
            (dwc2_rd(unit->du_IrqIntc, INTC_PEND1) & unit->du_IrqBit)) {
            if (++unit->du_StuckSeen >= STUCK_LIMIT) {
                dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
                unit->du_IrqKilled = TRUE;
            }
        } else {
            unit->du_StuckSeen = 0;
        }
        return;                     /* not ours - CIA-B shares this chain */
    }
    unit->du_StuckSeen = 0;

    /* SOF is write-1-to-clear and fires every microframe. It must be acked
     * here: it stays unmasked, so an unacked SOF would re-interrupt as soon
     * as the server returns, and the storm guard would shut interrupt mode
     * down. */
    if (sts & GINTSTS_SOF) {
        UWORD fr;

        dwc2_wr(regs, GINTSTS, GINTSTS_SOF);
        unit->du_SofCount++;

        /*
         * COUNT THE STARTS OF FRAME THAT NEVER REACHED US. A frame whose SOF
         * interrupt is lost gets no packet, whatever is staged - so this is the
         * direct measure of the fault the masking below exists to prevent, as
         * opposed to the staged queue simply running dry.
         */
        fr = (UWORD)(dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP);
        if (unit->du_SofLastFr != 0xFFFF) {
            UWORD d = (UWORD)((fr - unit->du_SofLastFr) & HFNUM_FRNUM_WRAP);
            if (d > 1) {
                unit->du_SofMissed += d - 1;
#ifdef DWC2_SOF_GAPLOG
                {
                    ULONG i = unit->du_SofGapN & 31;

                    unit->du_SofGapT[i] = get_time() / 1000;
                    unit->du_SofGapD[i] = d - 1;
                    unit->du_SofGapN++;
                }
#endif
            }
        }
        unit->du_SofLastFr = fr;

        /*
         * Launch one already-prepared isochronous packet per running stream,
         * here, on the frame clock. This is the whole point of arming SOF: the
         * unit task cannot be relied on to run inside a given millisecond, and
         * a frame that gets no packet is a hole in the audio that nothing can
         * fill in afterwards.
         *
         * Safe at interrupt level because everything expensive was done in
         * advance - the class's hook, the copy, CachePreDMA all happen on the
         * task. This writes five registers from a staged slot and returns.
         */
        if (unit->du_IsoIsrDispatch)
            dwc2_iso_dispatch(unit);
    }

    unit->du_IrqCount++;

    /*
     * ONLY QUIETEN THE CORE FOR EVENTS THAT NEED THE TASK.
     *
     * The USB line is level triggered, so an event the task must service is
     * masked until it has. SOF is NOT such an event: it is write-1-to-clear,
     * it was acked above, and its line has already dropped. Gating SOF behind
     * the task would mean a start of frame could only be delivered as often
     * as the task ran, defeating the whole point of SOF dispatch.
     *
     * So: quieten the core only when something other than SOF is pending. A
     * SOF-only interrupt leaves interrupts enabled and the frame clock running
     * at full rate, and still signals the task so it refills the queue.
     */
    if (sts & ~GINTSTS_SOF) {
        /*
         * QUIETEN THE OTHER SOURCES IN GINTMSK AND LEAVE SOF RUNNING.
         *
         * Turning the core's global interrupt enable off instead would quieten
         * the level line too, but it silences SOF as well - and SOF is what
         * sends each staged audio packet. Any non-SOF event (a channel halt
         * from a device's interrupt endpoint, a port change) would then switch
         * the audio clock off until the TASK got round to re-arming, and a task
         * held off by a higher-priority program would mean frames with no
         * packet however much was staged. Measured with a card whose HID
         * endpoint polls every 2ms (~500 non-SOF interrupts a second) and a
         * player running at priority 120: 572 missed frames in two minutes.
         *
         * Masking a source in GINTMSK drops the line just as surely, so non-SOF
         * events are still held off until the task has serviced them.
         */
        dwc2_wr(regs, GINTMSK, unit->du_SofArmed ? GINTSTS_SOF : 0);
        unit->du_IrqQuiet = TRUE;
    }

    /*
     * WAKE THE TASK EVERY FRAME.
     *
     * Signalling only when the staged queue needed refilling cuts task passes
     * 4.2x (1000/s -> 236/s), but it also makes the task refill in BURSTS of
     * several packets instead of one per frame, and bad seams went from 2.0
     * to 18.8 per 8000 packets ON AN IDLE MACHINE - as bad as a saturated
     * CPU. See "WHY ONE PACKET PER PASS MATTERS" in stream_cycle (xfer_iso.c):
     * pulling several buffers back to back asks the class for audio its mixer
     * has not written yet. Cutting the wake rate here is therefore not the
     * way to reduce our CPU cost; making each pass cheaper is.
     */
    /*
     * HIGH-SPEED PORT (split isochronous behind a HS hub): SOF fires every
     * MICROFRAME, 8000 a second, but the task stages one packet per FRAME. A
     * SOF-only interrupt wakes it at the first SOF of each frame and no more -
     * measured at ~24% of the machine for 1000 wakes a
     * second, where 8000 would be unaffordable. Keyed on the frame number
     * changing rather than on microframe 0, so one late interrupt does not
     * cost a whole frame's wake.
     */
    if (unit->du_SofHs && !(sts & ~GINTSTS_SOF)) {
        UWORD f = (UWORD)(unit->du_SofLastFr >> 3);

        if (f == unit->du_SofWakeFr)
            return;
        unit->du_SofWakeFr = f;
    }

    Signal(unit->du_Task, unit->du_IrqSigMask);
}

/* Called on the unit task, which owns du_IrqSigMask. */
BOOL dwc2_irq_enable(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;

    if (unit->du_IrqOn)
        return TRUE;
    if (!regs || !unit->du_IrqIntc || !unit->du_IrqBit || !unit->du_IrqSigMask) {
        DBGF("irq: cannot enable (regs %08lx intc %08lx bit %08lx sig %08lx)\n",
             (ULONG)regs, (ULONG)unit->du_IrqIntc, unit->du_IrqBit,
             unit->du_IrqSigMask);
        return FALSE;
    }

    unit->du_IrqServer.is_Node.ln_Type = NT_INTERRUPT;
    unit->du_IrqServer.is_Node.ln_Pri  = 0;
    unit->du_IrqServer.is_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
    unit->du_IrqServer.is_Data         = unit;
    unit->du_IrqServer.is_Code         = (void (*)())dwc2_isr_stub;
    AddIntServer(INTB_EXTER, &unit->du_IrqServer);

    /* Core side: which events, and every channel's halt. */
    dwc2_wr(regs, GINTSTS, IRQ_GINTMSK);            /* drop stale W1C events */
    dwc2_wr(regs, GINTMSK, IRQ_GINTMSK);
    dwc2_wr(regs, HAINTMSK, (1UL << DWC2_NUM_CHANNELS) - 1);
    unit->du_IrqOn     = TRUE;                      /* chan_start arms HCINTMSK */
    unit->du_IrqKilled = FALSE;
    unit->du_IrqQuiet  = FALSE;
    unit->du_StuckSeen = 0;
    unit->du_SofLastFr = 0xFFFF;
    unit->du_IrqCount  = 0;
    unit->du_IrqStormMark  = 0;
    unit->du_IrqStormTime  = dwc2_now_ms(unit);

    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_GLBL_INTR_EN);
    dwc2_wr(unit->du_IrqIntc, INTC_EN1, unit->du_IrqBit);   /* write-1-to-set */

    DBGF("irq: ON (intc %08lx bit %08lx)\n", (ULONG)unit->du_IrqIntc,
         unit->du_IrqBit);
    return TRUE;
}

/* Safe to call at any time on the unit task; turns everything off in the
 * order that can never leave the line asserted with no server behind it. */
void dwc2_irq_disable(struct DWC2Unit *unit, const char *why)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;
    int ch;

    if (!unit->du_IrqOn)
        return;

    dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) & ~GAHBCFG_GLBL_INTR_EN);
    dwc2_wr(regs, GINTMSK, 0);
    dwc2_wr(regs, HAINTMSK, 0);
    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++)
        dwc2_wr(regs, HC_REG(ch, HCINTMSK), 0);
    unit->du_IrqOn    = FALSE;
    unit->du_SofArmed = FALSE;
    unit->du_IrqQuiet = FALSE;

    RemIntServer(INTB_EXTER, &unit->du_IrqServer);

    DBGF("irq: OFF (%s) after %ld interrupts\n", (ULONG)why, unit->du_IrqCount);
}

/*
 * Start-of-frame arming.
 *
 * Periodic attempts are started by the unit task, which wakes from
 * timer.device - and that wake-up is late by a millisecond or two, every
 * time. The core's own SOF interrupt is the hardware heartbeat the schedule
 * should really run on, and the only option for a periodic schedule when
 * descriptor DMA is unavailable, which on this core it always is.
 *
 * SOF fires every microframe, so leaving it enabled would mean 8000
 * interrupts a second. It is therefore armed ONLY while an isochronous stream
 * is running, and masked again as soon as the last one stops. It was tried for
 * the periodic scheduler too and is not used there - see the note in task.c.
 */
void dwc2_irq_sof(struct DWC2Unit *unit, BOOL on)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;

    if (!unit->du_IrqOn || unit->du_SofArmed == on)
        return;

    /*
     * Under Disable() because the server reads du_SofArmed and writes GINTMSK
     * too. While the server has the other sources masked (du_IrqQuiet), only
     * the SOF bit may change here: unmasking them early would re-raise an
     * event the task has not serviced yet.
     */
    Disable();
    unit->du_SofArmed = on;
    if (on) {
        dwc2_wr(regs, GINTSTS, GINTSTS_SOF);        /* drop a stale one */
        unit->du_SofLastFr = 0xFFFF;                /* new run: no gap yet */
        unit->du_SofHs = (dwc2_rd(regs, HPRT0) & HPRT_SPD_MASK) ==
                         HPRT_SPD_HIGH;
        unit->du_SofWakeFr = 0xFFFF;
    }
    dwc2_wr(regs, GINTMSK, (unit->du_IrqQuiet ? 0 : IRQ_GINTMSK) |
                           (on ? GINTSTS_SOF : 0));
    Enable();
}

/*
 * After each service pass: unmask the sources the server masked in GINTMSK,
 * unless the safeguards say interrupt mode must end.
 */
void dwc2_irq_rearm(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    ULONG now;

    if (!unit->du_IrqOn)
        return;

    if (unit->du_IrqKilled) {
        dwc2_irq_disable(unit, "line stuck; cut off at the controller");
        return;
    }

    now = dwc2_now_ms(unit);
    if ((LONG)(now - unit->du_IrqStormTime) >= 1000) {
        if (unit->du_IrqCount - unit->du_IrqStormMark > STORM_PER_SEC) {
            dwc2_irq_disable(unit, "interrupt storm");
            return;
        }
        unit->du_IrqStormMark = unit->du_IrqCount;
        unit->du_IrqStormTime = now;
    }

    /*
     * Unmask what the server masked. The global enable is not touched: once
     * dwc2_irq_enable() has set it, only bring-up (before interrupt mode) and
     * dwc2_irq_disable() ever clear it. Nothing to do if nothing was masked.
     */
    if (unit->du_IrqQuiet) {
        Disable();
        unit->du_IrqQuiet = FALSE;
        dwc2_wr(unit->du_Regs, GINTMSK,
                IRQ_GINTMSK | (unit->du_SofArmed ? GINTSTS_SOF : 0));
        Enable();
    }
}

/*
 * STOP THE CONTROLLER BEFORE THE AMIGA RESETS.
 *
 * The DWC2 is a Pi peripheral: neither Ctrl-Amiga-Amiga nor ColdReboot() resets
 * it (on PiStorm the 68k RESET only re-inits the display and pulses the Amiga
 * bus reset - Emu68 do_reset()). Left alone, a channel can keep DMA-ing into
 * memory Exec is re-initialising, and the USB interrupt stays enabled at the
 * Pi's controller with no server behind it. emu68-common's reset_guard calls
 * this on both reset routes (src/device.c).
 *
 * Its contract: interrupt-safe and bounded - MMIO, busy waits, nothing that
 * Wait()s or allocates - and terminal: the hardware stays down until the next
 * boot brings it up again. Waits are bounded by the Pi's microsecond timer
 * (get_time), which works in any context, AND by an iteration count:
 * a counter that stops must not hang a reboot.
 */

static void quiesce_wait(APTR regs, ULONG reg, ULONG mask, ULONG want, ULONG us)
{
    ULONG start = get_time(), n;

    for (n = 0; n < 200000; n++) {
        if ((dwc2_rd(regs, reg) & mask) == want)
            return;
        if ((ULONG)(get_time() - start) >= us)
            return;
    }
}

void dwc2_reset_quiesce(struct DWC2Unit *unit)
{
    APTR regs;
    int ch;

    if (!unit)
        return;

    /* First the interrupt, at the Pi's controller: nothing may assert level 6
     * once the OS that would service it is gone. */
    if (unit->du_IrqIntc && unit->du_IrqBit)
        dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);

    regs = unit->du_Regs;
    if (!regs)
        return;                         /* no controller was ever brought up */

    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) & ~GAHBCFG_GLBL_INTR_EN);
    dwc2_wr(regs, GINTMSK, 0);

    /* Halt any channel still running, so no DMA is mid-transfer. */
    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++) {
        ULONG hcchar = dwc2_rd(regs, HC_REG(ch, HCCHAR));

        if (hcchar & HCCHAR_CHENA) {
            dwc2_wr(regs, HC_REG(ch, HCCHAR),
                    hcchar | HCCHAR_CHENA | HCCHAR_CHDIS);
            quiesce_wait(regs, HC_REG(ch, HCINT), HCINT_CHHLTD, HCINT_CHHLTD,
                         1000);
        }
    }

    /*
     * Then a core soft reset, which stops everything the core does - DMA
     * included - whatever the channels made of the halt. The sequence for
     * cores before 4.20a (ours is 2.80a): read-modify-write CSFTRST, wait for
     * it to clear (10ms), then wait for AHB idle.
     *
     * Powering the block's clocks/PHY down would also stop DMA, but cannot be
     * done from here: the firmware mailbox call sleeps, which this context
     * forbids - so the soft reset does that job.
     */
    dwc2_wr(regs, GRSTCTL, dwc2_rd(regs, GRSTCTL) | GRSTCTL_CSFTRST);
    quiesce_wait(regs, GRSTCTL, GRSTCTL_CSFTRST, 0, 10000);
    quiesce_wait(regs, GRSTCTL, GRSTCTL_AHBIDLE, GRSTCTL_AHBIDLE, 10000);
}
