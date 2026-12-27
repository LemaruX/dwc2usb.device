/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * unit.c - one-time DWC2 bring-up.
 *
 * Discover the controller through the devicetree, ask the firmware to power
 * it, reset the core, put it in host mode and power the root port. Everything
 * here runs once, from the first OpenDevice.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <devices/timer.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2diag.h"
#include "dwc2_regs.h"
#include <timing.h>     /* delay_us(): emu68-common shim */
#include "dt.h"

/* Where bring-up got to, and what it found, live in the device base
 * (dd->dd_Hw, struct Dwc2Hw): read back by DWC2CMD_GETINFO, which on a
 * console-less PiStorm is the only way to see any of this. The ARM interrupt
 * controller is located here too; src/irq.c enables and disables our line. */

/* Emu68 executes 68k code far faster than real hardware, so spin bounds are
 * generous; they exist to bound a wedged core, not to time anything. */
#define RESET_SPINS     0x00200000UL

#define GUSBCFG_FORCEHOSTMODE   0x20000000UL
/*
 * HS/FS timeout calibration: PHY clocks added to the inter-packet timeout to
 * cover the PHY's own delay in reporting the line state. Set to the maximum,
 * 7, on every host init; its reset value is 0. Too short a timeout reads a
 * slow hub's reply as no reply - a transaction error.
 */
#define GUSBCFG_TOUTCAL_MASK    0x00000007UL
#define GUSBCFG_TOUTCAL_MAX     0x00000007UL

/* One 64-byte cache line for the message, plus slack to align it. */
#define MBUF_ALLOC      (64 + 64)


/* ------------------------------------------------------------------ */
/* Timing                                                              */
/* ------------------------------------------------------------------ */

/*
 * Bring-up needs real millisecond waits (host mode settle, port reset). A
 * busy loop cannot provide them honestly on an emulated CPU of unknown speed,
 * so timer.device is opened for the duration.
 */
struct dwc2_timer {
    struct ExecBase    *sysbase;
    struct MsgPort     *port;
    struct timerequest *req;
    BOOL                open;
};

static BOOL timer_open(struct dwc2_timer *t)
{
    struct ExecBase *SysBase = t->sysbase;

    t->port = CreateMsgPort();
    if (!t->port)
        return FALSE;

    t->req = (struct timerequest *)CreateIORequest(t->port, sizeof(*t->req));
    if (!t->req) {
        DeleteMsgPort(t->port);
        t->port = NULL;
        return FALSE;
    }

    if (OpenDevice((CONST_STRPTR)"timer.device", UNIT_MICROHZ,
                   (struct IORequest *)t->req, 0)) {
        DeleteIORequest((struct IORequest *)t->req);
        DeleteMsgPort(t->port);
        t->req = NULL;
        t->port = NULL;
        return FALSE;
    }

    t->open = TRUE;
    return TRUE;
}

static void timer_close(struct dwc2_timer *t)
{
    struct ExecBase *SysBase = t->sysbase;

    if (t->open) {
        CloseDevice((struct IORequest *)t->req);
        t->open = FALSE;
    }
    if (t->req) {
        DeleteIORequest((struct IORequest *)t->req);
        t->req = NULL;
    }
    if (t->port) {
        DeleteMsgPort(t->port);
        t->port = NULL;
    }
}

static void timer_wait_ms(struct dwc2_timer *t, ULONG ms)
{
    struct ExecBase *SysBase = t->sysbase;

    if (!t->open)
        return;

    t->req->tr_node.io_Command = TR_ADDREQUEST;
    t->req->tr_time.tv_secs    = ms / 1000;
    t->req->tr_time.tv_micro   = (ms % 1000) * 1000;
    DoIO((struct IORequest *)t->req);
}

/* dwc2_wait_fn adapter so the mailbox code can sleep on our timer. */
static void timer_wait_cb(APTR ctx, ULONG ms)
{
    timer_wait_ms((struct dwc2_timer *)ctx, ms);
}

/* ------------------------------------------------------------------ */
/* Core bring-up                                                       */
/* ------------------------------------------------------------------ */

static BOOL wait_ahb_idle(APTR regs)
{
    ULONG spins;

    for (spins = 0; spins < RESET_SPINS; spins++)
        if (dwc2_rd(regs, GRSTCTL) & GRSTCTL_AHBIDLE)
            return TRUE;

    DBGF("dwc2usb: AHB never went idle (GRSTCTL 0x%08lx)\n",
         dwc2_rd(regs, GRSTCTL));
    return FALSE;
}

static BOOL core_reset(APTR regs)
{
    ULONG spins;

    if (!wait_ahb_idle(regs))
        return FALSE;

    dwc2_wr(regs, GRSTCTL, GRSTCTL_CSFTRST);

    /* The core clears CSFTRST itself when the reset completes. */
    for (spins = 0; spins < RESET_SPINS; spins++)
        if (!(dwc2_rd(regs, GRSTCTL) & GRSTCTL_CSFTRST))
            break;

    if (spins >= RESET_SPINS) {
        DBGF("dwc2usb: soft reset never completed\n");
        return FALSE;
    }

    return wait_ahb_idle(regs);
}

static BOOL flush_fifos(APTR regs)
{
    ULONG spins;

    if (!wait_ahb_idle(regs))
        return FALSE;

    dwc2_wr(regs, GRSTCTL, GRSTCTL_TXFNUM_ALL | GRSTCTL_TXFFLSH);
    for (spins = 0; spins < RESET_SPINS; spins++)
        if (!(dwc2_rd(regs, GRSTCTL) & GRSTCTL_TXFFLSH))
            break;
    /* Wait at least 3 PHY clocks after a TX flush, and for AHB idle before
     * EACH flush, not only the first. */
    delay_us(1);
    if (!wait_ahb_idle(regs))
        return FALSE;

    dwc2_wr(regs, GRSTCTL, GRSTCTL_RXFFLSH);
    for (spins = 0; spins < RESET_SPINS; spins++)
        if (!(dwc2_rd(regs, GRSTCTL) & GRSTCTL_RXFFLSH))
            break;

    return TRUE;
}

/*
 * FIFO layout. The BCM2837 core has 4080 words of FIFO RAM; this split is the
 * one the Pi's own firmware uses, and leaves room for the eight host
 * channels to be busy at once.
 */
#define FIFO_RX_SIZE        0x0306
#define FIFO_NPTX_START     0x0306
#define FIFO_NPTX_SIZE      0x0100
#define FIFO_PTX_START      0x0406
#define FIFO_PTX_SIZE       0x0200

static void configure_fifos(APTR regs)
{
    dwc2_wr(regs, GRXFSIZ,   FIFO_RX_SIZE);
    dwc2_wr(regs, GNPTXFSIZ, (FIFO_NPTX_SIZE << 16) | FIFO_NPTX_START);
    dwc2_wr(regs, HPTXFSIZ,  (FIFO_PTX_SIZE  << 16) | FIFO_PTX_START);
}

/*
 * Bring the controller up. Returns TRUE and stores the register base if the
 * core is alive and the root port is powered.
 */
BOOL dwc2_hw_init(struct DWC2Device *dd, APTR *regs_out)
{
    struct ExecBase *SysBase = dd->dd_SysBase;
    struct Dwc2Hw *hw = &dd->dd_Hw;
    struct dwc2_timer timer;
    APTR dtbase, regs, mbox;
    ULONG *mbuf, *aligned;
    ULONG snpsid, hprt;
    BOOL ok = FALSE;

    timer.sysbase = SysBase;
    timer.port = NULL;
    timer.req  = NULL;
    timer.open = FALSE;

    *regs_out = NULL;

    dtbase = OpenResource((CONST_STRPTR)"devicetree.resource");
    if (!dtbase) {
        /* Not an Emu68 machine. This is the expected outcome on a plain
         * Amiga or under an emulator, and is not an error worth shouting
         * about. */
        hw->stage = DWC2_STAGE_NO_DTRES;
        DBGF("dwc2usb: no devicetree.resource; not running under Emu68\n");
        return FALSE;
    }

    regs = dwc2_dt_find_usb(dtbase);
    if (!regs) {
        hw->stage = DWC2_STAGE_NO_USB_NODE;
        DBGF("dwc2usb: no USB node in devicetree\n");
        return FALSE;
    }
    dd->dd_RegsBase = regs;      /* recorded early so diagnostics can read it */

    hw->gic_irq  = dwc2_dt_find_gic_irq(dtbase);
    hw->pi5_mode = (hw->gic_irq != 0);

    mbox = dwc2_dt_find_mailbox(dtbase);
    if (!mbox && !hw->pi5_mode) {
        hw->stage = DWC2_STAGE_NO_MBOX_NODE;
        DBGF("dwc2usb: no mailbox node in devicetree\n");
        return FALSE;
    }
    hw->mbox = mbox;

    /* Where the USB interrupt comes from; src/irq.c enables it there. */
    hw->intc     = dwc2_dt_find_intc(dtbase);
    hw->usbirq_n = dwc2_dt_usb_interrupts(dtbase, hw->usbirq, 3);
    if (hw->pi5_mode) {
        DBGF("dwc2usb: BCM2712 mode (1:1 DMA, GIC-400 IRQ %lu)\n", hw->gic_irq);
    } else {
        DBGF("dwc2usb: intc at 0x%08lx, usb interrupts (%ld cells) %08lx %08lx\n",
             (ULONG)hw->intc, hw->usbirq_n, hw->usbirq[0], hw->usbirq[1]);
    }

    /*
     * The mailbox word carries the channel in its low nibble, so the buffer
     * needs 16-byte alignment at minimum. It gets a whole 64-byte cache line
     * to itself: CachePostDMA invalidates whole lines, and a message sharing a
     * line with anything else would have that neighbour's data thrown away.
     */
    mbuf = (ULONG *)dwc2_dma_alloc(dd, MBUF_ALLOC);    /* the firmware reads it */
    if (!mbuf) {
        hw->stage = DWC2_STAGE_NO_MEM;
        DBGF("dwc2usb: no memory for mailbox buffer\n");
        return FALSE;
    }
    aligned = (ULONG *)(((ULONG)mbuf + 63) & ~63UL);

    if (!timer_open(&timer)) {
        hw->stage = DWC2_STAGE_NO_TIMER;
        DBGF("dwc2usb: could not open timer.device\n");
        goto out_free;
    }

    /* On BCM2712 (Pi 5 / CM5) the DWC2 block is already powered by firmware;
     * check GSNPSID first and only call the VPU mailbox if needed. */
    snpsid = hw->pi5_mode ? dwc2_rd(regs, GSNPSID) : 0;
    if ((snpsid & 0xFFFFF000UL) != 0x4F542000UL &&
        (snpsid & 0xFFFFF000UL) != 0x4F543000UL) {
        if (!mbox ||
            !dwc2_mbox_power_on_usb(SysBase, mbox, aligned, timer_wait_cb, &timer)) {
            hw->stage = DWC2_STAGE_POWER_FAILED;
            DBGF("dwc2usb: failed to power up the USB block\n");
            goto out_timer;
        }
        snpsid = dwc2_rd(regs, GSNPSID);
    }

    /* With the block powered, the core should identify itself. The top 16
     * bits are "OT2"/"OT3"; a wild value means we are poking the wrong
     * address and must stop before writing anything. */
    if ((snpsid & 0xFFFFF000UL) != 0x4F542000UL &&
        (snpsid & 0xFFFFF000UL) != 0x4F543000UL) {
        hw->stage = DWC2_STAGE_BAD_SNPSID;
        DBGF("dwc2usb: GSNPSID 0x%08lx is not a DWC2 core; aborting\n", snpsid);
        goto out_timer;
    }
    DBGF("dwc2usb: DWC2 core id 0x%08lx at 0x%08lx\n", snpsid, (ULONG)regs);

    /* Mask everything for now; the unit task enables interrupt mode once it
     * is running, and src/irq.c owns GINTMSK from then on. */
    dwc2_wr(regs, GINTMSK, 0);
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) & ~GAHBCFG_GLBL_INTR_EN);

    if (!core_reset(regs)) {
        hw->stage = DWC2_STAGE_RESET_FAILED;
        goto out_timer;
    }

    /* UTMI+, not ULPI: the BCM2837 PHY is internal. */
    dwc2_wr(regs, GUSBCFG,
            dwc2_rd(regs, GUSBCFG) & ~(GUSBCFG_ULPI_EXT_VBUS |
                                       GUSBCFG_TERM_SEL_DL));

    /* Host mode is forced rather than negotiated; there is no OTG partner. */
    dwc2_wr(regs, GUSBCFG, dwc2_rd(regs, GUSBCFG) | GUSBCFG_FORCEHOSTMODE);
    timer_wait_ms(&timer, 70);      /* the core requires >=65ms to settle */
    dwc2_wr(regs, GUSBCFG, (dwc2_rd(regs, GUSBCFG) & ~GUSBCFG_TOUTCAL_MASK) |
                           GUSBCFG_TOUTCAL_MAX);

    /* Internal DMA: the controller reads and writes RAM itself. */
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_DMA_EN |
                                                    GAHBCFG_WAIT_AXI);

    /* Ungate the PHY clock and power; a stopped PHY clock would leave the
     * port looking alive while no transaction ever completes. */
    dwc2_wr(regs, PCGCCTL, 0);

    /* The BCM2837 PHY is UTMI+ high-speed, clocked at 30/60MHz. The core had
     * FSLSPCLKSEL at 1 (48MHz, meant for a dedicated full-speed PHY) after
     * reset; it must be cleared for a UTMI PHY. */
    dwc2_wr(regs, HCFG, (dwc2_rd(regs, HCFG) & ~HCFG_FSLSPCLKSEL_MASK) |
                        HCFG_FSLSPCLKSEL_30_60);

    configure_fifos(regs);
    if (!flush_fifos(regs)) {
        hw->stage = DWC2_STAGE_FIFO_FAILED;
        goto out_timer;
    }

    dwc2_chan_init(regs);

    /* Power the root port. HPRT is full of write-1-to-clear and
     * write-1-to-disable bits, so never read-modify-write it raw. */
    hprt = dwc2_hprt_safe(regs);
    if (!(hprt & HPRT_PWR)) {
        dwc2_wr(regs, HPRT0, hprt | HPRT_PWR);
        timer_wait_ms(&timer, 50);
    }

    DBGF("dwc2usb: HPRT0 0x%08lx after power-on\n", dwc2_rd(regs, HPRT0));

    *regs_out = regs;
    hw->stage = DWC2_STAGE_OK;
    ok = TRUE;

out_timer:
    timer_close(&timer);
out_free:
    /* The mailbox buffer is only needed during bring-up. */
    FreeMem(mbuf, MBUF_ALLOC);
    return ok;
}

/*
 * Reset and re-initialise the core on a running unit - the same steps as
 * bring-up, minus the firmware power-on.
 *
 * WHY: a periodic channel that was mid-transfer when the device on the root
 * port vanished (a hub pulled out) can be left ENABLED for good. The frame
 * counter stops with the port, so it never halts by itself, and disabling it
 * does not work either: in buffer DMA mode a channel disable must not be
 * programmed for a non-split periodic channel (measured: "chan3: did not halt
 * even after disable", with its entry stuck in the periodic request queue).
 * When the port reset does not clear it, the next device's SETUP fails with
 * transaction errors until the core is reset, and the machine can freeze.
 * Only called from the port reset that follows a disconnect, when no device
 * is enumerated, so nothing is lost.
 */
BOOL dwc2_core_reinit(struct DWC2Unit *unit)
{
    APTR regs = unit->du_Regs;
    BOOL irq = unit->du_IrqOn;
    ULONG hprt;

    if (!regs)
        return FALSE;
    if (irq)
        dwc2_irq_disable(unit, "core reset");
    dwc2_wr(regs, GINTMSK, 0);
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) & ~GAHBCFG_GLBL_INTR_EN);

    if (!core_reset(regs)) {
        DBGF("rh: core reset FAILED\n");
        return FALSE;
    }
    dwc2_wr(regs, GUSBCFG,
            dwc2_rd(regs, GUSBCFG) & ~(GUSBCFG_ULPI_EXT_VBUS |
                                       GUSBCFG_TERM_SEL_DL));
    dwc2_wr(regs, GUSBCFG, dwc2_rd(regs, GUSBCFG) | GUSBCFG_FORCEHOSTMODE);
    dwc2_delay_ms(unit, 70);        /* >=65ms to settle, as at bring-up */
    dwc2_wr(regs, GUSBCFG, (dwc2_rd(regs, GUSBCFG) & ~GUSBCFG_TOUTCAL_MASK) |
                           GUSBCFG_TOUTCAL_MAX);
    dwc2_wr(regs, GAHBCFG, dwc2_rd(regs, GAHBCFG) | GAHBCFG_DMA_EN |
                                                    GAHBCFG_WAIT_AXI);
    dwc2_wr(regs, PCGCCTL, 0);
    dwc2_wr(regs, HCFG, (dwc2_rd(regs, HCFG) & ~HCFG_FSLSPCLKSEL_MASK) |
                        HCFG_FSLSPCLKSEL_30_60);
    configure_fifos(regs);
    if (!flush_fifos(regs)) {
        DBGF("rh: FIFO flush after core reset FAILED\n");
        return FALSE;
    }
    dwc2_chan_init(regs);
    hprt = dwc2_hprt_safe(regs);
    if (!(hprt & HPRT_PWR)) {
        dwc2_wr(regs, HPRT0, hprt | HPRT_PWR);
        dwc2_delay_ms(unit, 50);
    }
    if (irq)
        dwc2_irq_enable(unit);
    DBGF("rh: core reset and re-initialised, HPRT0 %08lx\n",
         dwc2_rd(regs, HPRT0));
    return TRUE;
}

/*
 * Where the USB interrupt comes in: the Pi 3 controller's base and USB's bit
 * in its bank-1 registers. Zero when the devicetree does not describe it as
 * a bank-1 source, in which case interrupt mode simply stays unavailable.
 */
void dwc2_hw_irq_source(struct DWC2Device *dd, APTR *intc, ULONG *bank1_bit)
{
    struct Dwc2Hw *hw = &dd->dd_Hw;

    *intc = NULL;
    *bank1_bit = 0;
    if (!hw->intc || hw->usbirq_n < 2 || hw->usbirq[0] != 1 || hw->usbirq[1] > 31)
        return;
    *intc = hw->intc;
    *bank1_bit = 1UL << hw->usbirq[1];
}

/*
 * Snapshot for DWC2CMD_GETINFO. Registers are read live, so this also serves
 * as a "what is the port doing right now" probe, not just a post-mortem.
 */
void dwc2_fill_info(struct DWC2Device *dd, struct Dwc2Info *info)
{
    struct Dwc2Hw *hw = &dd->dd_Hw;
    APTR regs = dd->dd_RegsBase;

    memset(info, 0, sizeof(*info));

    info->di_Size     = sizeof(*info);
    info->di_Stage    = hw->stage;
    info->di_RegsBase = (ULONG)regs;
    info->di_MboxBase = (ULONG)hw->mbox;

    if (dd->dd_HwReady)
        info->di_Flags |= DWC2_INFOF_ATTEMPTED;
    if (dd->dd_State & UHSF_OPERATIONAL)
        info->di_Flags |= DWC2_INFOF_OPERATIONAL;
    if (dd->dd_Unit) {
        info->di_RootAddr = dd->dd_Unit->du_RootAddr;
        ULONG i;

        info->di_IrqOn    = dd->dd_Unit->du_IrqOn;
        info->di_IrqCount = dd->dd_Unit->du_IrqCount;
        for (i = 0; i < 6; i++) {
            info->di_LateHist[i] = dd->dd_Unit->du_LateHist[i];
            info->di_GapHist[i]  = dd->dd_Unit->du_GapHist[i];
        }
        info->di_LateMax = dd->dd_Unit->du_LateMax;
        for (i = 0; i < 6; i++)
            info->di_SpxStat[i] = dd->dd_Unit->du_SpxStat[i];
        info->di_SpxNyetSum = dd->dd_Unit->du_SpxNyetSum;
        info->di_SofCount   = dd->dd_Unit->du_SofCount;
        info->di_BulkReqs   = dd->dd_Unit->du_BulkReqs;
        info->di_BulkChunks = dd->dd_Unit->du_BulkChunks;
        info->di_BulkBytes  = dd->dd_Unit->du_BulkBytes;
        for (i = 0; i < 6; i++) {
            info->di_IntrUf[i] = dd->dd_Unit->du_IntrUf[i];
            info->di_BulkUf[i] = dd->dd_Unit->du_BulkUf[i];
            info->di_PassUf[i] = dd->dd_Unit->du_PassUf[i];
        }
        info->di_IntrUfMax = dd->dd_Unit->du_IntrUfMax;
        info->di_BulkUfMax = dd->dd_Unit->du_BulkUfMax;
        info->di_PassUfMax = dd->dd_Unit->du_PassUfMax;
    }

    info->di_IntcBase    = (ULONG)hw->intc;
    info->di_UsbIrqCells = hw->usbirq_n;
    info->di_UsbIrq[0]   = hw->usbirq[0];
    info->di_UsbIrq[1]   = hw->usbirq[1];
    info->di_UsbIrq[2]   = hw->usbirq[2];
    if (hw->intc) {
        /* Plain reads: none of these registers has a read side effect. */
        info->di_IrqBasicPend = dwc2_rd(hw->intc, 0x00);
        info->di_IrqPend1     = dwc2_rd(hw->intc, 0x04);
        info->di_IrqPend2     = dwc2_rd(hw->intc, 0x08);
        info->di_FiqCtl       = dwc2_rd(hw->intc, 0x0C);
        info->di_IrqEn1       = dwc2_rd(hw->intc, 0x10);
        info->di_IrqEn2       = dwc2_rd(hw->intc, 0x14);
        info->di_IrqEnBasic   = dwc2_rd(hw->intc, 0x18);
    }

    /* Only touch registers once bring-up got far enough to trust the base;
     * reading a bogus address would be a bus error, not a diagnostic. */
    if (!regs || hw->stage < DWC2_STAGE_BAD_SNPSID)
        return;

    info->di_GSNPSID = dwc2_rd(regs, GSNPSID);
    info->di_GAHBCFG = dwc2_rd(regs, GAHBCFG);
    info->di_GUSBCFG = dwc2_rd(regs, GUSBCFG);
    info->di_GRSTCTL = dwc2_rd(regs, GRSTCTL);
    info->di_HCFG    = dwc2_rd(regs, HCFG);
    info->di_HPRT0   = dwc2_rd(regs, HPRT0);
    info->di_GINTSTS = dwc2_rd(regs, GINTSTS);
    info->di_HFNUM   = dwc2_rd(regs, HFNUM);
    info->di_GHWCFG2 = dwc2_rd(regs, GHWCFG2);
    info->di_GHWCFG3 = dwc2_rd(regs, GHWCFG3);
    info->di_GHWCFG4 = dwc2_rd(regs, GHWCFG4);
}

/*
 * DWC2CMD_CLEARINFO: start the statistics again, so a test can be measured
 * on its own instead of by subtracting two dumps. Called from the caller's
 * task; the interrupt server counts too, so the counters are zeroed with
 * interrupts off - a few hundred stores, nothing that waits. Only counters
 * are touched, never state the engines run on.
 */
void dwc2_clear_info(struct DWC2Device *dd)
{
    struct ExecBase *SysBase = dd->dd_SysBase;
    struct DWC2Unit *u = dd->dd_Unit;

    if (!u)
        return;
    Disable();
    /* The storm guard (irq.c) measures interrupts per second as
     * du_IrqCount - du_IrqStormMark, so its mark must restart with the
     * count: zeroing the count alone wraps that difference to ~4 billion,
     * which reads as a storm and switches interrupt mode off (seen on the
     * first test of this). */
    u->du_IrqCount = 0;
    u->du_IrqStormMark = 0;
    u->du_SofCount = 0;
    memset(u->du_LateHist, 0, sizeof(u->du_LateHist));
    memset(u->du_GapHist, 0, sizeof(u->du_GapHist));
    u->du_LateMax = 0;
    memset(u->du_SpxStat, 0, sizeof(u->du_SpxStat));
    u->du_SpxNyetSum = 0;
    u->du_BulkReqs = u->du_BulkChunks = u->du_BulkBytes = 0;
    memset(u->du_IntrUf, 0, sizeof(u->du_IntrUf));
    memset(u->du_BulkUf, 0, sizeof(u->du_BulkUf));
    memset(u->du_PassUf, 0, sizeof(u->du_PassUf));
    u->du_IntrUfMax = u->du_BulkUfMax = u->du_PassUfMax = 0;
    memset(u->du_SpxOkUf, 0, sizeof(u->du_SpxOkUf));
    memset(u->du_SpxNakUf, 0, sizeof(u->du_SpxNakUf));
    memset(u->du_SpxGiveUf, 0, sizeof(u->du_SpxGiveUf));
    u->du_SplitDeferred = 0;
    u->du_SpxLate = u->du_SpxLateOk = 0;
    u->du_TglDiff = 0;
    Enable();
    DBGF("statistics cleared (Dwc2Diag CLEAR)\n");
}
