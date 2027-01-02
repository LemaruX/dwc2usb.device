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
 * does) acknowledges it. So this is a plain INTB_EXTER server, shared with
 * CIA-B: it sits ahead of CIA-B's server and ends the chain only when it
 * served an interrupt of its own.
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
#include "arm_intc.h"
#include "interrupt_lib.h"
#include "dt.h"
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

/* The BCM283x system timer, relative to its devicetree base (du_SysTimer).
 * Compare 3 is free for the ARM side (the VideoCore uses 0 and 2); its match
 * is GPU IRQ 3, bit 3 of the Pi 3 controller's bank 1. */
#define ST_CS           0x00
#define ST_CLO          0x04
#define ST_C3           0x18
#define ST_M3           (1UL << 3)
#define BCM2712_ST_C3_GIC_IRQ   99UL

/*
 * gic400.library entry points (used on BCM2712 / Pi 5 / CM5).
 * Direct LVO calls keep the driver freestanding and ROM-able (__NOLIBBASE__).
 *   -30  AddIntServerEx(irq/d0, pri/d1, edge/d2, isr/a1)
 *   -36  RemIntServerEx(irq/d0, isr/a1)
 *   -54  DisableInt(irq/d0)
 */
static inline LONG gic_add_int_server(struct Library *base, ULONG irq,
                                      UBYTE pri, BOOL edge,
                                      struct Interrupt *isr)
{
    register struct Library  *_b  asm("a6") = base;
    register ULONG            _d0 asm("d0") = irq;
    register ULONG            _d1 asm("d1") = (ULONG)pri;
    register ULONG            _d2 asm("d2") = (ULONG)edge;
    register struct Interrupt *_a1 asm("a1") = isr;

    asm volatile ("jsr -30(%%a6)"
                  : "+r"(_d0), "+r"(_d1), "+r"(_a1)
                  : "r"(_b), "r"(_d2)
                  : "a0", "cc", "memory");
    return (LONG)_d0;
}

static inline LONG gic_rem_int_server(struct Library *base, ULONG irq,
                                      struct Interrupt *isr)
{
    register struct Library  *_b  asm("a6") = base;
    register ULONG            _d0 asm("d0") = irq;
    register struct Interrupt *_a1 asm("a1") = isr;

    asm volatile ("jsr -36(%%a6)"
                  : "+r"(_d0), "+r"(_a1)
                  : "r"(_b)
                  : "d1", "a0", "cc", "memory");
    return (LONG)_d0;
}

static inline LONG gic_disable_int(struct Library *base, ULONG irq)
{
    register struct Library *_b  asm("a6") = base;
    register ULONG           _d0 asm("d0") = irq;

    asm volatile ("jsr -54(%%a6)"
                  : "+r"(_d0)
                  : "r"(_b)
                  : "d1", "a0", "a1", "cc", "memory");
    return (LONG)_d0;
}

/* Server priorities on INTB_EXTER. Above ciab.resource (120), so a USB or
 * pacer interrupt is served without CIA-B's register reads first, and the
 * chain then stops there. A CIA-B interrupt arriving at the same moment keeps
 * its line up and is served on the very next entry. */
#define PRI_USB         125
#define PRI_PACER       126

/* Compare 3 of the system timer as a line of arm-intc.library: bank 1, bit 3. */
#define AIC_LINE_C3     35

/* The pacer aims this far into a microframe, so the core's frame counter has
 * certainly moved on when the server reads it (the system timer and the USB
 * clock come from different crystals). */
#define PACER_MARGIN_US 10
/* The pacer counts as dead when it has not fired for this long. It fires
 * every millisecond, so this is ten missed ticks. */
#define PACER_DEAD_MS   10

ULONG dwc2_isr_body(struct DWC2Unit *unit asm("a1"));
ULONG dwc2_pacer_body(struct DWC2Unit *unit asm("a1"));

/*
 * Exec calls a server with is_Data in A1 and decides whether to continue the
 * chain from the Z flag on return: Z clear ends the chain, Z set continues
 * it. What compiled C leaves in the condition codes is not something to rely
 * on, so the stubs set Z from D0 themselves. The bodies return 0 ("not ours")
 * unless they served an interrupt of their own - CIA-B's server further down
 * the chain depends on that.
 */
asm("       .text                       \n"
    "       .even                       \n"
    "_dwc2_isr_stub:                    \n"
    "       jsr     _dwc2_isr_body      \n"
    "       tst.l   d0                  \n"
    "       rts                         \n"
    "       .even                       \n"
    "_dwc2_pacer_stub:                  \n"
    "       jsr     _dwc2_pacer_body    \n"
    "       tst.l   d0                  \n"
    "       rts                         \n");
void dwc2_isr_stub(void);
void dwc2_pacer_stub(void);

ULONG __attribute__((used)) dwc2_isr_body(struct DWC2Unit *unit asm("a1"))
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR  regs = unit->du_Regs;
    ULONG msk = unit->du_GintMsk;
    ULONG sts = 0;

    if (!msk) {
        /* Nothing enabled. Only then is the global enable worth reading -
         * the usual entry reads one register fewer. */
        if (!(dwc2_rd(regs, GAHBCFG) & GAHBCFG_GLBL_INTR_EN)) {
            /*
             * Our enable is already off, so the USB line should be low. If
             * the controller still shows it pending, it is stuck: cut it off
             * at the source rather than let it hold level 6 forever.
             */
            if (unit->du_IntBase) {
                (void)INT_DisableInterrupt(unit->du_IntBase, unit->du_IntUsb);
                unit->du_IrqKilled = TRUE;
            } else if (unit->du_AicBase) {
                (void)AIC_DisableInt(unit->du_AicBase, unit->du_AicLine);
                unit->du_IrqKilled = TRUE;
            } else if (unit->du_IrqIntc &&
                (dwc2_rd(unit->du_IrqIntc, INTC_PEND1) & unit->du_IrqBit)) {
                dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
                unit->du_IrqKilled = TRUE;
            } else if (unit->du_GicBase && unit->du_GicIrq) {
                gic_disable_int(unit->du_GicBase, unit->du_GicIrq);
                unit->du_IrqKilled = TRUE;
            }
            return 0;
        }
        /* Enabled but fully masked: fall through to the stuck-line guard. */
    } else {
        sts = dwc2_rd(regs, GINTSTS) & msk;
    }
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
        if (unit->du_IntBase) {
            /* The library calls this server for our line only. */
            if (++unit->du_StuckSeen >= STUCK_LIMIT) {
                (void)INT_DisableInterrupt(unit->du_IntBase, unit->du_IntUsb);
                unit->du_IrqKilled = TRUE;
            }
        } else if (unit->du_AicBase) {
            /* The library calls this server for our line only. */
            if (++unit->du_StuckSeen >= STUCK_LIMIT) {
                (void)AIC_DisableInt(unit->du_AicBase, unit->du_AicLine);
                unit->du_IrqKilled = TRUE;
            }
        } else if (unit->du_IrqIntc &&
            (dwc2_rd(unit->du_IrqIntc, INTC_PEND1) & unit->du_IrqBit)) {
            if (++unit->du_StuckSeen >= STUCK_LIMIT) {
                dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
                unit->du_IrqKilled = TRUE;
            }
        } else if (unit->du_GicBase && unit->du_GicIrq) {
            /* On GIC-400 our ISR is only invoked for our own SPI. */
            if (++unit->du_StuckSeen >= STUCK_LIMIT) {
                gic_disable_int(unit->du_GicBase, unit->du_GicIrq);
                unit->du_IrqKilled = TRUE;
            }
        } else {
            unit->du_StuckSeen = 0;
        }
        return 0;                   /* not ours - CIA-B shares this chain */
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
         *
         * At high speed most microframes have nothing to launch;
         * dwc2_iso_sof_skip() says so from memory, without a register read.
         */
        if (unit->du_IsoIsrDispatch &&
            !(unit->du_SofHs && dwc2_iso_sof_skip(unit, fr)))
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
        ULONG quiet = (unit->du_SofArmed && !unit->du_PacerOn) ? GINTSTS_SOF : 0;

        unit->du_GintMsk = quiet;
        dwc2_wr(regs, GINTMSK, quiet);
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
            return 1;
        unit->du_SofWakeFr = f;
    }

    Signal(unit->du_Task, unit->du_IrqSigMask);
    return 1;
}

/*
 * THE SYSTEM-TIMER PACER.
 *
 * Behind a high-speed hub a split audio stream needs the server once a frame,
 * in microframe 6, where the start-split is armed ahead for microframe 7 -
 * and, for a 48kHz packet, once more at the start of microframe 7 to arm the
 * END for microframe 0 (see stream_dispatch). SOF would interrupt every
 * microframe to provide that: 8000 interrupts a second for one or two useful
 * ones a frame, every one an entry through exec's level-6 chain.
 *
 * Instead the Pi's system timer compare 3 is aimed at exactly those moments,
 * computed from the core's own frame counter at each entry: the microframe
 * number and the time left in it (FRREM, in 60MHz ticks at high speed). So
 * there is no drift to correct - every entry re-reads where the bus is.
 *
 * The END is normally armed together with its BEGIN, in microframe 6, on the
 * other iso channel (see stream_dispatch): measured, a channel armed in
 * microframe N goes out in the NEXT microframe of matching parity, never in N
 * itself, so an END aimed at microframe 0 waits for it although microframe 6
 * has the same parity. The second entry is the fallback for when that is not
 * possible (the other stream running, or its channel still busy).
 *
 * A compare written for a moment that has already passed would not match
 * again for 71 minutes, so every write is checked against the counter
 * afterwards. All loops are bounded by a count.
 */
static ULONG pacer_us(ULONG hfnum)
{
    return (hfnum >> 16) / 60;          /* FRREM: 60MHz ticks -> us */
}

/* Aim compare 3 at the start of the microframe `d` ahead of the current one
 * (d >= 1). Returns FALSE if that moment had passed before the write landed. */
static BOOL pacer_aim(APTR st, ULONG hfnum, ULONG clo, ULONG d)
{
    ULONG target = clo + pacer_us(hfnum) + (d - 1) * 125 + PACER_MARGIN_US;

    dwc2_wr(st, ST_C3, target);
    return (LONG)(dwc2_rd(st, ST_CLO) - target) < 0;
}

/* Aim at microframe 6 of the next frame. Never leaves the compare dead. */
static void pacer_aim_frame(struct DWC2Unit *unit)
{
    APTR  st = unit->du_SysTimer;
    ULONG hf = dwc2_rd(unit->du_Regs, HFNUM);
    ULONG clo = dwc2_rd(st, ST_CLO);
    ULONG d = (6 - (hf & 7)) & 7;

    if (!pacer_aim(st, hf, clo, d ? d : 8))
        dwc2_wr(st, ST_C3, dwc2_rd(st, ST_CLO) + 50);
}

ULONG __attribute__((used)) dwc2_pacer_body(struct DWC2Unit *unit asm("a1"))
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR  st = unit->du_SysTimer;
    APTR  regs = unit->du_Regs;
    ULONG hf, n;
    UWORD fr;

    if (!unit->du_PacerOn || !(dwc2_rd(st, ST_CS) & ST_M3))
        return 0;                       /* not ours */
    dwc2_wr(st, ST_CS, ST_M3);          /* write-1-to-clear: line drops */
    unit->du_PacerTicks++;
#ifdef DWC2_PACER_STOP
    /* TEST ONLY: stop re-aiming after a few seconds, as if another program
     * had taken compare 3, so the watchdog can be seen to take over. */
    if (unit->du_PacerTicks > 3000)
        return 1;
#endif

    unit->du_SofCount++;
    unit->du_IrqCount++;

    /* Frames between entries, as the SOF path counts microframes. */
    hf = dwc2_rd(regs, HFNUM);
    fr = (UWORD)(hf & HFNUM_FRNUM_WRAP);
    if (unit->du_SofLastFr != 0xFFFF) {
        UWORD d = (UWORD)(((fr >> 3) - (unit->du_SofLastFr >> 3)) &
                          (HFNUM_FRNUM_WRAP >> 3));
        if (d > 1)
            unit->du_SofMissed += d - 1;
    }
    unit->du_SofLastFr = fr;

    if (unit->du_IsoIsrDispatch)
        dwc2_iso_dispatch(unit);

    /*
     * A 48kHz END is due: wake at the start of its BEGIN's microframe. If
     * that has already come, arm it now. Bounded: a pass either arms the
     * END, records it lost, or (a slipped BEGIN) moves it two microframes on.
     */
    for (n = 0; n < 3; n++) {
        LONG  want = dwc2_iso_end_uf(unit);
        ULONG clo, d;

        if (want < 0)
            break;
        hf  = dwc2_rd(regs, HFNUM);
        clo = dwc2_rd(st, ST_CLO);
        d = ((ULONG)want - (hf & HFNUM_FRNUM_WRAP)) & HFNUM_FRNUM_WRAP;
        if (d >= 1 && d <= 8) {
            if (pacer_aim(st, hf, clo, d))
                goto woken;
            continue;                   /* passed while writing: look again */
        }
        dwc2_iso_dispatch(unit);        /* its microframe has come (or gone) */
    }
    pacer_aim_frame(unit);

woken:
    /* Wake the task once per frame, as the SOF path does at high speed. */
    {
        UWORD f = (UWORD)(fr >> 3);

        if (f == unit->du_SofWakeFr)
            return 1;
        unit->du_SofWakeFr = f;
    }
    Signal(unit->du_Task, unit->du_IrqSigMask);
    return 1;
}

/* On the unit task. */
static BOOL pacer_start(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR st = unit->du_SysTimer;

    if (unit->du_PacerOn)
        return TRUE;
    if (!st || (!unit->du_IrqIntc && !unit->du_GicBase && !unit->du_IntBase))
        return FALSE;

    unit->du_PacerServer.is_Node.ln_Type = NT_INTERRUPT;
    unit->du_PacerServer.is_Node.ln_Pri  = PRI_PACER;
    unit->du_PacerServer.is_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
    unit->du_PacerServer.is_Data         = unit;
    unit->du_PacerServer.is_Code         = (void (*)())dwc2_pacer_stub;

    if (unit->du_IntBase) {
        struct DTInterrupt source;
        struct InterruptRoute route;
        LONG err = -1;

        /* Compare 3's line, as the devicetree names it. */
        if (dwc2_dt_interrupt(OpenResource((CONST_STRPTR)"devicetree.resource"),
                              TRUE, &source))
            err = INT_ResolveInterrupt(unit->du_IntBase, source.controller,
                                       source.specifier, source.cells, &route);
        if (err == INTERR_OK) {
            Disable();
            dwc2_wr(st, ST_CS, ST_M3);              /* drop a stale match */
            unit->du_PacerOn = TRUE;
            unit->du_PacerSeen = unit->du_PacerTicks;
            unit->du_PacerSeenMs = dwc2_now_ms(unit);
            pacer_aim_frame(unit);
            Enable();
            unit->du_IntPacer = route.ir_Number;
            err = INT_AddInterruptServer(unit->du_IntBase, route.ir_Number,
                                         route.ir_Flags, &unit->du_PacerServer);
        }
        if (err != INTERR_OK) {
            unit->du_PacerOn = FALSE;
            unit->du_PacerDead = TRUE;
            DBGF("irq: C3 pacer on interrupt.library failed (%ld), falling back to SOF\n",
                 err);
            return FALSE;
        }
        DBGF("irq: system-timer pacer on (interrupt.library line %lu)\n",
             unit->du_IntPacer);
        return TRUE;
    }

    if (unit->du_GicBase) {
        LONG err;

        Disable();
        dwc2_wr(st, ST_CS, ST_M3);                  /* drop a stale match */
        unit->du_PacerOn = TRUE;
        unit->du_PacerSeen = unit->du_PacerTicks;
        unit->du_PacerSeenMs = dwc2_now_ms(unit);
        pacer_aim_frame(unit);
        Enable();
        err = gic_add_int_server(unit->du_GicBase, BCM2712_ST_C3_GIC_IRQ,
                                 0x40, FALSE, &unit->du_PacerServer);
        if (err != 0) {
            unit->du_PacerOn = FALSE;
            /* Someone else has compare 3. Stay on SOF for good: without this
             * dwc2_irq_sof() would try again on every pass. */
            unit->du_PacerDead = TRUE;
            DBGF("irq: C3 pacer GIC %lu failed (%ld), falling back to SOF\n",
                 BCM2712_ST_C3_GIC_IRQ, err);
            return FALSE;
        }
        DBGF("irq: system-timer pacer on (GIC %lu, instead of high-speed SOF)\n",
             BCM2712_ST_C3_GIC_IRQ);
        return TRUE;
    }

    if (unit->du_AicBase) {
        LONG err;

        Disable();
        dwc2_wr(st, ST_CS, ST_M3);                  /* drop a stale match */
        unit->du_PacerOn = TRUE;
        unit->du_PacerSeen = unit->du_PacerTicks;
        unit->du_PacerSeenMs = dwc2_now_ms(unit);
        pacer_aim_frame(unit);
        Enable();
        err = AIC_AddIntServer(unit->du_AicBase, AIC_LINE_C3,
                               &unit->du_PacerServer);
        if (err != AICERR_OK) {
            unit->du_PacerOn = FALSE;
            unit->du_PacerDead = TRUE;
            DBGF("irq: C3 pacer on arm-intc failed (%ld), falling back to SOF\n",
                 err);
            return FALSE;
        }
        DBGF("irq: system-timer pacer on (arm-intc line %ld)\n",
             (LONG)AIC_LINE_C3);
        return TRUE;
    }

    AddIntServer(INTB_EXTER, &unit->du_PacerServer);

    Disable();
    dwc2_wr(st, ST_CS, ST_M3);                  /* drop a stale match */
    unit->du_PacerOn = TRUE;
    unit->du_PacerSeen = unit->du_PacerTicks;
    unit->du_PacerSeenMs = dwc2_now_ms(unit);
    pacer_aim_frame(unit);
    dwc2_wr(unit->du_IrqIntc, INTC_EN1, ST_M3); /* write-1-to-set */
    Enable();
    DBGF("irq: system-timer pacer on (instead of high-speed SOF)\n");
    return TRUE;
}

/* On the unit task. */
static void pacer_stop(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;

    if (!unit->du_PacerOn)
        return;
    if (unit->du_IntBase) {
        (void)INT_RemInterruptServer(unit->du_IntBase, unit->du_IntPacer,
                                     &unit->du_PacerServer);
        Disable();
        dwc2_wr(unit->du_SysTimer, ST_CS, ST_M3);
        unit->du_PacerOn = FALSE;
        Enable();
        DBGF("irq: system-timer pacer off (interrupt.library)\n");
        return;
    }
    if (unit->du_GicBase) {
        gic_rem_int_server(unit->du_GicBase, BCM2712_ST_C3_GIC_IRQ,
                           &unit->du_PacerServer);
        Disable();
        dwc2_wr(unit->du_SysTimer, ST_CS, ST_M3);
        unit->du_PacerOn = FALSE;
        Enable();
        DBGF("irq: system-timer pacer off (GIC %lu)\n", BCM2712_ST_C3_GIC_IRQ);
        return;
    }
    if (unit->du_AicBase) {
        (void)AIC_RemIntServer(unit->du_AicBase, AIC_LINE_C3,
                               &unit->du_PacerServer);
        Disable();
        dwc2_wr(unit->du_SysTimer, ST_CS, ST_M3);
        unit->du_PacerOn = FALSE;
        Enable();
        DBGF("irq: system-timer pacer off (arm-intc)\n");
        return;
    }
    Disable();
    dwc2_wr(unit->du_IrqIntc, INTC_DIS1, ST_M3);
    dwc2_wr(unit->du_SysTimer, ST_CS, ST_M3);
    unit->du_PacerOn = FALSE;
    Enable();
    RemIntServer(INTB_EXTER, &unit->du_PacerServer);
    DBGF("irq: system-timer pacer off\n");
}

/*
 * interrupt.library, when it is installed and has a module for the interrupt
 * controller of this board: the USB line is taken as the devicetree names it,
 * and the library's module enables, disables and decodes it. Tried first, on
 * the unit task. FALSE leaves everything as it was, for the older paths: a
 * devicetree.resource before version 2, no library, no module, or a line
 * that somebody else holds with another trigger.
 */
static BOOL irq_enable_interrupt_library(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;
    struct DTInterrupt source;
    struct InterruptRoute route;
    struct Library *base;
    LONG err;

    if (!dwc2_dt_interrupt(OpenResource((CONST_STRPTR)"devicetree.resource"),
                           FALSE, &source))
        return FALSE;
    base = OpenLibrary((CONST_STRPTR)INTERRUPTNAME, INTERRUPT_VERSION);
    if (!base)
        return FALSE;
    err = INT_ResolveInterrupt(base, source.controller, source.specifier,
                               source.cells, &route);
    if (err != INTERR_OK) {
        DBGF("irq: interrupt.library has no line for USB (%ld)\n", err);
        CloseLibrary(base);
        return FALSE;
    }

    unit->du_IrqServer.is_Node.ln_Type = NT_INTERRUPT;
    unit->du_IrqServer.is_Node.ln_Pri  = PRI_USB;
    unit->du_IrqServer.is_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
    unit->du_IrqServer.is_Data         = unit;
    unit->du_IrqServer.is_Code         = (void (*)())dwc2_isr_stub;

    /* Core side: which events, and every channel's halt. */
    dwc2_wr(regs, GINTSTS, IRQ_GINTMSK);            /* drop stale W1C events */
    unit->du_GintMsk = IRQ_GINTMSK;
    dwc2_wr(regs, GINTMSK, IRQ_GINTMSK);
    dwc2_wr(regs, HAINTMSK, (1UL << DWC2_NUM_CHANNELS) - 1);
    unit->du_IrqOn         = TRUE;
    unit->du_IrqKilled     = FALSE;
    unit->du_IrqQuiet      = FALSE;
    unit->du_StuckSeen     = 0;
    unit->du_SofLastFr     = 0xFFFF;
    unit->du_IrqCount      = 0;
    unit->du_IrqStormMark  = 0;
    unit->du_IrqStormTime  = dwc2_now_ms(unit);
    unit->du_IntBase       = base;
    unit->du_IntUsb        = route.ir_Number;

    /* The library enables the line as its first server goes in: the core was
     * cleared above and its global enable is still off. */
    err = INT_AddInterruptServer(base, route.ir_Number, route.ir_Flags,
                                 &unit->du_IrqServer);
    if (err != INTERR_OK) {
        DBGF("irq: interrupt.library AddInterruptServer(%lu) failed (%ld)\n",
             route.ir_Number, err);
        unit->du_GintMsk = 0;
        dwc2_wr(regs, GINTMSK, 0);
        dwc2_wr(regs, HAINTMSK, 0);
        unit->du_IrqOn   = FALSE;
        unit->du_IntBase = NULL;
        CloseLibrary(base);
        return FALSE;
    }

    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_GLBL_INTR_EN);
    DBGF("irq: ON via interrupt.library (line %lu)\n", unit->du_IntUsb);
    return TRUE;
}

/* Called on the unit task, which owns du_IrqSigMask. */
BOOL dwc2_irq_enable(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;

    if (unit->du_IrqOn)
        return TRUE;
    if (!regs || !unit->du_IrqSigMask) {
        DBGF("irq: cannot enable (regs %08lx sig %08lx)\n",
             (ULONG)regs, unit->du_IrqSigMask);
        return FALSE;
    }

    if (irq_enable_interrupt_library(unit))
        return TRUE;

    if (unit->du_Pi5Mode && unit->du_GicIrq) {
        struct Library *gic = OpenLibrary((CONST_STRPTR)"gic400.library", 1);
        LONG err;

        if (!gic) {
            DBGF("irq: cannot open gic400.library v1 for GIC IRQ %lu\n",
                 unit->du_GicIrq);
            return FALSE;
        }
        unit->du_GicBase = gic;

        unit->du_IrqServer.is_Node.ln_Type = NT_INTERRUPT;
        unit->du_IrqServer.is_Node.ln_Pri  = PRI_USB;
        unit->du_IrqServer.is_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
        unit->du_IrqServer.is_Data         = unit;
        unit->du_IrqServer.is_Code         = (void (*)())dwc2_isr_stub;

        dwc2_wr(regs, GINTSTS, IRQ_GINTMSK);
        unit->du_GintMsk = IRQ_GINTMSK;
        dwc2_wr(regs, GINTMSK, IRQ_GINTMSK);
        dwc2_wr(regs, HAINTMSK, (1UL << DWC2_NUM_CHANNELS) - 1);
        unit->du_IrqOn         = TRUE;
        unit->du_IrqKilled     = FALSE;
        unit->du_IrqQuiet      = FALSE;
        unit->du_StuckSeen     = 0;
        unit->du_SofLastFr     = 0xFFFF;
        unit->du_IrqCount      = 0;
        unit->du_IrqStormMark  = 0;
        unit->du_IrqStormTime  = dwc2_now_ms(unit);

        err = gic_add_int_server(gic, unit->du_GicIrq, 0x40, FALSE,
                                 &unit->du_IrqServer);
        if (err != 0) {
            DBGF("irq: gic400 AddIntServerEx(%lu) failed (%ld)\n",
                 unit->du_GicIrq, err);
            unit->du_GintMsk = 0;
            dwc2_wr(regs, GINTMSK, 0);
            unit->du_IrqOn = FALSE;
            unit->du_GicBase = NULL;
            CloseLibrary(gic);
            return FALSE;
        }

        dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_GLBL_INTR_EN);
        DBGF("irq: ON (gic400 IRQ %lu, level-triggered)\n", unit->du_GicIrq);
        return TRUE;
    }

    if (!unit->du_IrqIntc || !unit->du_IrqBit) {
        DBGF("irq: cannot enable (regs %08lx intc %08lx bit %08lx sig %08lx)\n",
             (ULONG)regs, (ULONG)unit->du_IrqIntc, unit->du_IrqBit,
             unit->du_IrqSigMask);
        return FALSE;
    }

    unit->du_IrqServer.is_Node.ln_Type = NT_INTERRUPT;
    unit->du_IrqServer.is_Node.ln_Pri  = PRI_USB;
    unit->du_IrqServer.is_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
    unit->du_IrqServer.is_Data         = unit;
    unit->du_IrqServer.is_Code         = (void (*)())dwc2_isr_stub;

#ifndef DWC2_NO_ARM_INTC
    /*
     * arm-intc.library, when it is installed, owns the ARM interrupt
     * controller: it enables and disables the lines and decodes which line
     * rang before it calls a server. Opened here, on the unit task.
     */
    {
        ULONG bit = unit->du_IrqBit, line = 32;

        while (!(bit & 1)) {
            bit >>= 1;
            line++;
        }
        unit->du_AicLine = line;
        unit->du_AicBase = OpenLibrary((CONST_STRPTR)ARMINTCNAME, 0);
    }
#endif
    if (!unit->du_AicBase)
        AddIntServer(INTB_EXTER, &unit->du_IrqServer);

    /* Core side: which events, and every channel's halt. */
    dwc2_wr(regs, GINTSTS, IRQ_GINTMSK);            /* drop stale W1C events */
    unit->du_GintMsk = IRQ_GINTMSK;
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

    if (unit->du_AicBase) {
        /* The library enables the line as its first server goes in: the core
         * was cleared above and its global enable is still off. */
        LONG err = AIC_AddIntServer(unit->du_AicBase, unit->du_AicLine,
                                    &unit->du_IrqServer);

        if (err != AICERR_OK) {
            DBGF("irq: arm-intc AddIntServer(%ld) failed %ld, using INTB_EXTER\n",
                 unit->du_AicLine, err);
            CloseLibrary(unit->du_AicBase);
            unit->du_AicBase = NULL;
            AddIntServer(INTB_EXTER, &unit->du_IrqServer);
        }
    }

    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_GLBL_INTR_EN);
    if (!unit->du_AicBase)
        dwc2_wr(unit->du_IrqIntc, INTC_EN1, unit->du_IrqBit);   /* write-1-to-set */

    DBGF("irq: ON via %s (intc %08lx bit %08lx line %ld)\n",
         (ULONG)(unit->du_AicBase ? "arm-intc.library" : "INTB_EXTER"),
         (ULONG)unit->du_IrqIntc, unit->du_IrqBit, unit->du_AicLine);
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

    pacer_stop(unit);
    if (unit->du_IntBase) {
        (void)INT_DisableInterrupt(unit->du_IntBase, unit->du_IntUsb);
    } else if (unit->du_GicBase) {
        gic_disable_int(unit->du_GicBase, unit->du_GicIrq);
    } else if (unit->du_AicBase) {
        (void)AIC_DisableInt(unit->du_AicBase, unit->du_AicLine);
    } else if (unit->du_IrqIntc) {
        dwc2_wr(unit->du_IrqIntc, INTC_DIS1, unit->du_IrqBit);
    }
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) & ~GAHBCFG_GLBL_INTR_EN);
    unit->du_GintMsk = 0;
    dwc2_wr(regs, GINTMSK, 0);
    dwc2_wr(regs, HAINTMSK, 0);
    for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++)
        dwc2_wr(regs, HC_REG(ch, HCINTMSK), 0);
    unit->du_IrqOn    = FALSE;
    unit->du_SofArmed = FALSE;
    unit->du_IrqQuiet = FALSE;

    if (unit->du_IntBase) {
        struct Library *base = unit->du_IntBase;

        (void)INT_RemInterruptServer(base, unit->du_IntUsb, &unit->du_IrqServer);
        unit->du_IntBase = NULL;
        CloseLibrary(base);
    } else if (unit->du_GicBase) {
        struct Library *gic = unit->du_GicBase;

        gic_rem_int_server(gic, unit->du_GicIrq, &unit->du_IrqServer);
        unit->du_GicBase = NULL;
        CloseLibrary(gic);
    } else if (unit->du_AicBase) {
        struct Library *aic = unit->du_AicBase;

        (void)AIC_RemIntServer(aic, unit->du_AicLine, &unit->du_IrqServer);
        unit->du_AicBase = NULL;
        CloseLibrary(aic);
    } else {
        RemIntServer(INTB_EXTER, &unit->du_IrqServer);
    }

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
 *
 * On a high-speed port with only split streams running, the system-timer
 * pacer stands in for SOF (see dwc2_pacer_body); SOF stays masked then. The
 * choice is re-made on every call, so a stream that needs every microframe
 * (a high-speed device) switches SOF back on when it starts.
 *
 * Called on every pass: cheap when nothing changes.
 */
void dwc2_irq_sof(struct DWC2Unit *unit, BOOL on)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR regs = unit->du_Regs;
    BOOL pacer;

    if (!unit->du_IrqOn)
        return;

    if (!on) {
        if (!unit->du_SofArmed)
            return;
        pacer_stop(unit);
        Disable();
        unit->du_SofArmed = FALSE;
        unit->du_GintMsk = unit->du_IrqQuiet ? 0 : IRQ_GINTMSK;
        dwc2_wr(regs, GINTMSK, unit->du_GintMsk);
        Enable();
        return;
    }

    if (!unit->du_SofArmed) {
        unit->du_SofLastFr = 0xFFFF;                /* new run: no gap yet */
        unit->du_SofWakeFr = 0xFFFF;
        unit->du_SofHs = (dwc2_rd(regs, HPRT0) & HPRT_SPD_MASK) ==
                         HPRT_SPD_HIGH;
    }
    /* The watchdog (see du_PacerDead). The task comes here at least every
     * DWC2_ISO_SOF_FALLBACK_MS even with the pacer silent. */
    if (unit->du_PacerOn) {
        ULONG now = dwc2_now_ms(unit);

        if (unit->du_PacerTicks != unit->du_PacerSeen) {
            unit->du_PacerSeen = unit->du_PacerTicks;
            unit->du_PacerSeenMs = now;
        } else if (now - unit->du_PacerSeenMs >= PACER_DEAD_MS) {
            unit->du_PacerDead = TRUE;
            DBGF("irq: system-timer pacer silent for %ldms - SOF from now on\n",
                 (LONG)(now - unit->du_PacerSeenMs));
        }
    }
    pacer = unit->du_SofHs && unit->du_SysTimer &&
            (unit->du_IrqIntc || unit->du_GicBase) &&
            !unit->du_PacerDead && dwc2_iso_pacer_ok(unit);
    if (unit->du_SofArmed && pacer == unit->du_PacerOn)
        return;                                     /* nothing changes */

    if (pacer)
        pacer = pacer_start(unit);
    else
        pacer_stop(unit);

    /*
     * Under Disable() because the server reads du_SofArmed and writes GINTMSK
     * too. While the server has the other sources masked (du_IrqQuiet), only
     * the SOF bit may change here: unmasking them early would re-raise an
     * event the task has not serviced yet.
     */
    Disable();
    if (!unit->du_SofArmed || !pacer)
        unit->du_SofLastFr = 0xFFFF;                /* clock changed */
    unit->du_SofArmed = TRUE;
    if (!pacer)
        dwc2_wr(regs, GINTSTS, GINTSTS_SOF);        /* drop a stale one */
    unit->du_GintMsk = (unit->du_IrqQuiet ? 0 : IRQ_GINTMSK) |
                       (pacer ? 0 : GINTSTS_SOF);
    dwc2_wr(regs, GINTMSK, unit->du_GintMsk);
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
        unit->du_GintMsk = IRQ_GINTMSK |
            ((unit->du_SofArmed && !unit->du_PacerOn) ? GINTSTS_SOF : 0);
        dwc2_wr(unit->du_Regs, GINTMSK, unit->du_GintMsk);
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

    /* First the interrupts, at the Pi's controller: nothing may assert level 6
     * once the OS that would service it is gone. */
    if (unit->du_PacerOn && unit->du_SysTimer) {
        if (unit->du_IntBase)
            (void)INT_DisableInterrupt(unit->du_IntBase, unit->du_IntPacer);
        else if (unit->du_GicBase)
            gic_disable_int(unit->du_GicBase, BCM2712_ST_C3_GIC_IRQ);
        else if (unit->du_IrqIntc && !unit->du_AicBase)
            dwc2_wr(unit->du_IrqIntc, INTC_DIS1, ST_M3);
        dwc2_wr(unit->du_SysTimer, ST_CS, ST_M3);
        unit->du_PacerOn = FALSE;
    }
    if (unit->du_IntBase)
        (void)INT_DisableInterrupt(unit->du_IntBase, unit->du_IntUsb);
    else if (unit->du_GicBase && unit->du_GicIrq)
        gic_disable_int(unit->du_GicBase, unit->du_GicIrq);
    else if (unit->du_IrqIntc && unit->du_IrqBit && !unit->du_AicBase)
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
