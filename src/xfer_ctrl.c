/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * xfer_ctrl.c - control transfers to real devices.
 *
 * A control transfer is three stages on one channel: SETUP (8 bytes, PID
 * SETUP), an optional DATA stage in the direction bmRequestType says, and a
 * zero-length STATUS stage in the opposite direction (IN when there was no
 * data stage). Data and status both begin with DATA1.
 *
 * ASYNCHRONOUS, like the bulk and interrupt engines. A request is queued on
 * du_CtrlQueue; dwc2_ctrl_service() runs them one at a time on channel 0 and
 * moves the one in progress on by ONE STAGE per pass: start the stage, return,
 * and on a later pass - woken by the channel-halt interrupt - collect it and
 * start the next.
 *
 * Running each transfer to completion on the unit task instead would let a
 * device that NAKs a control stage freeze every other device for up to the
 * stage timeout (5s): nothing else would be serviced until it finished.
 *
 * Behind a TT each packet is a split transaction (split.c), which still has to
 * spin for its microframes - but only one packet per pass, and a NAK
 * reschedules instead of spinning in place, so the task is free in between.
 *
 * Deliberately conservative in two places:
 *   - without UHFF_NAKTIMEOUT a stage is still bounded (DEFAULT_TIMEOUT_MS);
 *     strictly a NAK should never error, but one channel serves every
 *     device's control transfers, so a device that never answers must not
 *     hold it for ever. Poseidon's control transfers set UHFF_NAKTIMEOUT.
 *   - a transaction error in the DATA stage restarts the whole transfer from
 *     SETUP. Resuming the data stage would also be valid; this is the one
 *     proven here.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

#define CH_CTRL             0
#define SETUP_TIMEOUT_MS    200     /* a device must accept SETUP; never NAKed */
#define DEFAULT_TIMEOUT_MS  5000    /* see the header above */
#define XACT_RETRIES        3       /* consecutive transaction errors tolerated */
#define SPLIT_QUICK         8       /* split NAKs retried on the next pass,
                                     * then 1ms apart */
#define STAGES_PER_PASS     4       /* bound on stages begun in one pass */
#define CTRL_LOG_FIRST      400     /* transfers logged in full, then errors only.
                                     * Set high enough that successful
                                     * class requests do not scroll away
                                     * and leave only the failures: a
                                     * biased sample is worse than no
                                     * sample. */

/* The setup packet gets the first cache line of the bounce buffer to itself;
 * data goes after it so the two never share a line. */
#define DATA_OFFSET         64

enum { CS_SETUP, CS_DATA, CS_STATUS };

static UWORD le16(const void *p)
{
    const UBYTE *b = (const UBYTE *)p;
    return (UWORD)(b[0] | (b[1] << 8));
}

static BOOL is_internal(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    return io >= &unit->du_TtReq[0] && io < &unit->du_TtReq[DWC2_TT_REQS];
}

/* ------------------------------------------------------------------ */
/* Completion                                                          */
/* ------------------------------------------------------------------ */

static void tt_release(struct DWC2Unit *unit, struct IOUsbHWReq *io, BYTE err)
{
    ULONG value = (ULONG)io->iouh_DriverPrivate1;

    DBGF("tt clear hub=%ld port=%ld dev=%ld ep=%ld val=%04lx -> err=%ld\n",
         (LONG)io->iouh_DevAddr, (LONG)(ULONG)io->iouh_DriverPrivate2,
         (LONG)((value >> 4) & 0x7F), (LONG)(value & 0xF), value, (LONG)err);
    unit->du_TtUsed[io - &unit->du_TtReq[0]] = 0;
}

/*
 * The transfer in progress is over, one way or the other. The channel must
 * already be idle. Every ending goes through here, so a request is replied
 * exactly once and channel 0 is free for the next one afterwards.
 */
static void ctrl_complete(struct DWC2Unit *unit, BYTE err, ULONG hcint)
{
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    struct IOUsbHWReq *io = c->io;
    UBYTE bmrt = io->iouh_SetupData.bmRequestType;

    c->io = NULL;
    c->running = FALSE;

    if (is_internal(unit, io)) {
        tt_release(unit, io, err);
        return;
    }

    if (!err) {
        io->iouh_Actual = c->actual;

        /* Per the HCD ABI: a short IN is an error unless the caller allowed
         * it. Measured against wLength, never against the buffer size. */
        if (c->dir_in && c->actual < c->wlen &&
            !(io->iouh_Flags & UHFF_ALLOWRUNTPKTS))
            err = UHIOERR_RUNTPACKET;
    }

    /*
     * The only requests that reset data toggles (see xfer_bulk.c). They are
     * applied only once the device has accepted them.
     */
    if (!err && bmrt == (URTF_OUT | URTF_STANDARD | URTF_DEVICE)) {
        UWORD value = le16(&io->iouh_SetupData.wValue);

        if (io->iouh_SetupData.bRequest == USR_SET_ADDRESS) {
            /* A new device at that address: all its endpoints start at
             * DATA0. USB 2.0 s9.2.6.3: it has 2ms before it must answer -
             * the next control transfer is held back that long, without
             * blocking the task. */
            dwc2_toggle_clear_dev(unit, (UBYTE)(value & 0x7F));
            dwc2_split_forget(unit, (UBYTE)(value & 0x7F));
            unit->du_CtrlHold = dwc2_now_ms(unit) + 2;
            unit->du_CtrlHoldOn = TRUE;
        } else if (io->iouh_SetupData.bRequest == USR_SET_CONFIGURATION) {
            dwc2_toggle_clear_dev(unit, (UBYTE)io->iouh_DevAddr);
        }
    }
    if (!err && bmrt == (URTF_OUT | URTF_STANDARD | URTF_ENDPOINT) &&
        io->iouh_SetupData.bRequest == USR_CLEAR_FEATURE &&
        le16(&io->iouh_SetupData.wValue) == UFS_ENDPOINT_HALT) {
        /* Only that one endpoint - never the whole bus, which would break
         * every other device's toggle state. */
        dwc2_toggle_clear_ep(unit, (UBYTE)io->iouh_DevAddr,
                             le16(&io->iouh_SetupData.wIndex));
    }

    if (err)
        io->iouh_ExtError = (UWORD)(hcint & 0xFFFF);

    if (err || unit->du_CtrlLogged < CTRL_LOG_FIRST) {
        if (unit->du_CtrlLogged < CTRL_LOG_FIRST)
            unit->du_CtrlLogged++;
        /* wIndex matters as much as wValue for class requests - it names the
         * interface or endpoint being addressed, which is the difference
         * between "set the speaker's rate" and "set the microphone's". */
        DBGF("ctrl addr=%ld ep=%ld %02lx %02lx val=%04lx idx=%04lx len=%ld"
             " fl=%04lx -> err=%ld act=%ld\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint, (ULONG)bmrt,
             (ULONG)io->iouh_SetupData.bRequest,
             (ULONG)le16(&io->iouh_SetupData.wValue),
             (ULONG)le16(&io->iouh_SetupData.wIndex), (LONG)c->wlen,
             (ULONG)io->iouh_Flags, (LONG)err, io->iouh_Actual);
    }

    /* A failed split can leave the hub's TT holding a half-done transaction:
     * queue its clear ahead of everything else (see dwc2_tt_clear). */
    if (dwc2_tt_error(err))
        dwc2_tt_clear(unit, io, TRUE, FALSE);

    dwc2_finish(io, err);
}

/* ------------------------------------------------------------------ */
/* Starting a transfer                                                 */
/* ------------------------------------------------------------------ */

/* Take over `io` as the transfer in progress. Nonzero = it cannot run. */
static BYTE ctrl_begin(struct DWC2Unit *unit, struct IOUsbHWReq *io, ULONG now)
{
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    UBYTE bmrt = io->iouh_SetupData.bmRequestType;

    c->io       = io;
    c->running  = FALSE;
    c->wlen     = le16(&io->iouh_SetupData.wLength);
    c->dir_in   = (bmrt & URTF_IN) ? TRUE : FALSE;
    c->mps      = io->iouh_MaxPktSize ? io->iouh_MaxPktSize : 8;
    c->timeout  = ((io->iouh_Flags & UHFF_NAKTIMEOUT) && io->iouh_NakTimeout)
                  ? io->iouh_NakTimeout : DEFAULT_TIMEOUT_MS;
    c->actual   = 0;
    c->attempt  = 0;
    c->xacterr  = 0;
    c->setup_naks = 0;
    c->quick    = 0;
    c->pid      = HCTSIZ_PID_DATA1;
    c->stage    = CS_SETUP;
    c->retry_at = now;
    c->split    = FALSE;
    io->iouh_Actual = 0;

    if (!unit->du_DmaBuf)
        return UHIOERR_OUTOFMEMORY;
    if (dwc2_ls_behind_fs_hub(unit, io)) {
        DBGF("ctrl addr=%ld: low-speed device behind a full-speed hub is not"
             " supported (needs PRE); refused to protect the bus\n",
             (LONG)io->iouh_DevAddr);
        return UHIOERR_HOSTERROR;
    }
    if (c->mps > 64 || io->iouh_DevAddr > 127 || io->iouh_Endpoint > 15 ||
        (c->wlen && (!io->iouh_Data || io->iouh_Length < c->wlen)))
        return UHIOERR_BADPARAMS;

    /* An IN data stage reserves whole packets: the device decides where to
     * stop, and must not be able to overrun the buffer doing so. */
    c->xfer = c->dir_in ? ((c->wlen + c->mps - 1) / c->mps) * c->mps : c->wlen;
    if (c->xfer > DWC2_DMA_SIZE - DATA_OFFSET)
        return UHIOERR_BADPARAMS;

    c->hcchar = (c->mps & HCCHAR_MPS_MASK) |
                ((ULONG)io->iouh_Endpoint << HCCHAR_EPNUM_SHIFT) |
                HCCHAR_EPTYPE_CTRL | HCCHAR_MULTICNT_1 |
                ((ULONG)io->iouh_DevAddr << HCCHAR_DEVADDR_SHIFT);
    if (io->iouh_Flags & UHFF_LOWSPEED)
        c->hcchar |= HCCHAR_LSDEV;

    /* Behind a high-speed hub's TT the deadline covers the whole transfer,
     * not each stage. */
    c->split = dwc2_needs_split(unit, io);
    c->stage_end = now + (c->split ? c->timeout : SETUP_TIMEOUT_MS);
    return 0;
}

/* Move to `stage`, whose deadline starts now. */
static void enter_stage(struct Dwc2CtrlXfer *c, UBYTE stage, ULONG now)
{
    c->stage    = stage;
    c->xacterr  = 0;
    c->quick    = 0;
    c->retry_at = now;
    if (!c->split)
        c->stage_end = now + (stage == CS_SETUP ? SETUP_TIMEOUT_MS : c->timeout);
}

/* SETUP done, or a data stage done: what comes next. */
static void after_setup(struct Dwc2CtrlXfer *c, ULONG now)
{
    enter_stage(c, c->wlen ? CS_DATA : CS_STATUS, now);
}

/* ------------------------------------------------------------------ */
/* Direct (non-split) stages                                           */
/* ------------------------------------------------------------------ */

static void stage_start(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    struct IOUsbHWReq *io = c->io;
    UBYTE *setup = unit->du_DmaBuf;
    UBYTE *data  = unit->du_DmaBuf + DATA_OFFSET;
    ULONG hcchar = c->hcchar, hctsiz, len;
    APTR  phys;

    switch (c->stage) {
    case CS_SETUP:
        /* The struct already holds the packet in wire (little-endian)
         * order, so it is copied as-is. */
        memcpy(setup, &io->iouh_SetupData, 8);
        c->buf = setup;
        len = 8;
        c->dmaflags = DMA_ReadFromRAM;
        hctsiz = 8 | (1UL << HCTSIZ_PKTCNT_SHIFT) | HCTSIZ_PID_SETUP;
        break;

    case CS_DATA:
        c->buf = data;
        if (c->dir_in) {
            len = c->xfer;
            c->dmaflags = 0;
            hcchar |= HCCHAR_EPDIR_IN;
            hctsiz = c->xfer | ((c->xfer / c->mps) << HCTSIZ_PKTCNT_SHIFT) |
                     HCTSIZ_PID_DATA1;
        } else {
            memcpy(data, io->iouh_Data, c->wlen);
            len = c->wlen;
            c->dmaflags = DMA_ReadFromRAM;
            hctsiz = c->wlen |
                     (((c->wlen + c->mps - 1) / c->mps) << HCTSIZ_PKTCNT_SHIFT) |
                     HCTSIZ_PID_DATA1;
        }
        break;

    default: {                      /* STATUS: zero length, DATA1, opposite */
        BOOL status_in = (c->wlen == 0) || !c->dir_in;

        c->buf = data;
        len = 0;
        c->dmaflags = status_in ? 0 : DMA_ReadFromRAM;
        if (status_in)
            hcchar |= HCCHAR_EPDIR_IN;
        hctsiz = (1UL << HCTSIZ_PKTCNT_SHIFT) | HCTSIZ_PID_DATA1;
        break;
    }
    }

    /* A zero-length stage still needs a valid DMA address; map a token few
     * bytes of the buffer. */
    c->maplen = len ? len : 4;
    {
        ULONG maplen = c->maplen;

        phys = CachePreDMA(c->buf, &maplen, c->dmaflags);
    }
    c->running = TRUE;
    dwc2_chan_start(unit, CH_CTRL, hcchar, hctsiz, dwc2_dma_bus(unit, phys));
}

/* The stage's channel has stopped: make what the controller wrote visible. */
static void stage_end_dma(struct DWC2Unit *unit, struct Dwc2CtrlXfer *c)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    ULONG maplen = c->maplen;

    CachePostDMA(c->buf, &maplen, c->dmaflags);
    c->running = FALSE;
}

/* Decide what a finished (or abandoned) stage means. */
static void stage_result(struct DWC2Unit *unit, struct Dwc2ChanResult *res,
                         BOOL timedout, ULONG now)
{
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    ULONG hcint = res->hcint;
    BOOL  stage_rx;
    static const char *const name[] = { "setup", "data", "status" };

    /* Stage detail only when a stage did not simply complete; the normal
     * case is proven and the log has better uses for its space. */
    if (!(hcint & HCINT_XFERCOMP))
        DBGF("ctrl %s: hcint=%08lx hctsiz=%08lx%s\n", (ULONG)name[c->stage],
             hcint, res->hctsiz, (ULONG)(timedout ? " TIMEOUT" : ""));

    if (hcint & HCINT_XFERCOMP) {
        switch (c->stage) {
        case CS_SETUP:
            after_setup(c, now);
            return;
        case CS_DATA:
            if (c->dir_in) {
                /* The residual transfer size is what the device did not
                 * send. The cache work is already done (stage_end_dma). */
                c->actual = c->xfer - (res->hctsiz & HCTSIZ_XFERSIZE_MASK);
                if (c->actual > c->wlen)
                    c->actual = c->wlen;
                memcpy(c->io->iouh_Data, unit->du_DmaBuf + DATA_OFFSET,
                       c->actual);
            } else {
                c->actual = c->wlen;
            }
            enter_stage(c, CS_STATUS, now);
            return;
        default:
            ctrl_complete(unit, 0, hcint);
            return;
        }
    }
    if (hcint & HCINT_STALL)  { ctrl_complete(unit, UHIOERR_STALL, hcint);  return; }
    if (hcint & HCINT_BBLERR) { ctrl_complete(unit, UHIOERR_BABBLE, hcint); return; }
    if (hcint & HCINT_AHBERR) {
        /* The controller could not DMA to the address we gave it. This is
         * what a wrong bus alias looks like - worth saying plainly. */
        DBGF("ctrl %s: AHB error - DMA address rejected\n",
             (ULONG)name[c->stage]);
        ctrl_complete(unit, UHIOERR_HOSTERROR, hcint);
        return;
    }
    /* A toggle error on a stage that receives is a repeated packet the core
     * has dropped, not a failure (Synopsys programming model, bulk/control
     * IN in DMA mode); it only restarts the error count, below. */
    stage_rx = (c->stage == CS_DATA && c->dir_in) ||
               (c->stage == CS_STATUS && (c->wlen == 0 || !c->dir_in));
    if ((hcint & HCINT_DATATGLERR) && !stage_rx) {
        ctrl_complete(unit, UHIOERR_HOSTERROR, hcint);
        return;
    }
    if (timedout) {
        ctrl_complete(unit, (hcint & HCINT_NAK) ? UHIOERR_NAKTIMEOUT
                                                : UHIOERR_HOSTERROR, hcint);
        return;
    }
    if (hcint & HCINT_XACTERR) {
        if (c->stage == CS_SETUP)
            HW_DUMP(unit, "setup xacterr");
        /*
         * A DATA stage cannot simply be run again: packets before the error
         * may already have been accepted, so the device's toggle and buffer
         * position have moved on, and resending from packet 1 with DATA1
         * desynchronises it. Only a SETUP resets a control pipe (USB 2.0
         * 8.5.3), so the whole transfer restarts, XACT_RETRIES times at most.
         * SETUP and STATUS are single packets and retry in place.
         */
        /* ACK or NAK beside the error: the device answered during this
         * stage, so the errors are not consecutive and the per-packet count
         * restarts at one (Synopsys programming model, as for bulk). The
         * whole-transfer restart count below is NOT reset: it is what bounds
         * a device that answers and then fails every time. */
        if (hcint & (HCINT_ACK | HCINT_NAK |
                     (stage_rx ? HCINT_DATATGLERR : 0))) {
            c->xacterr = 0;
            dwc2_xact_restart(unit, "ctrl", hcint);
        }
        if (c->stage == CS_DATA) {
            if (++c->attempt >= XACT_RETRIES) {
                ctrl_complete(unit, UHIOERR_TIMEOUT, hcint);
                return;
            }
            DBGF("ctrl addr=%ld: data stage error - restarting from SETUP\n",
                 (LONG)c->io->iouh_DevAddr);
            c->actual = 0;
            enter_stage(c, CS_SETUP, now);
            return;
        }
        /* CRC, bit-stuff or no response. Repeated failure means the device
         * genuinely is not answering, which is an honest timeout. */
        if (++c->xacterr >= XACT_RETRIES) {
            ctrl_complete(unit, UHIOERR_TIMEOUT, hcint);
            return;
        }
        c->retry_at = now;
        return;
    }
    if (hcint & HCINT_NAK) {
        /* A high-speed control OUT can halt on NAK on this core (2.80a has
         * the OUT NAK enhancement); run the stage again in a millisecond,
         * within the stage's deadline. */
        c->retry_at = now + 1;
        return;
    }

    /* Halted for no reason we recognise. */
    ctrl_complete(unit, UHIOERR_HOSTERROR, hcint);
}

/* ------------------------------------------------------------------ */
/* Split stages: one downstream packet per pass                        */
/* ------------------------------------------------------------------ */

/*
 * One control packet as a split transaction, through the bounce buffer: the
 * SETUP, ONE data packet, or the STATUS. A split IN reserves a full max
 * packet whatever is expected. Data packets alternate DATA1/DATA0 from DATA1,
 * advanced here per packet rather than read back from HCTSIZ.
 */
static void split_step(struct DWC2Unit *unit, ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    struct IOUsbHWReq *io = c->io;
    struct Dwc2ChanResult res;
    UBYTE *buf = unit->du_DmaBuf;
    BOOL  dir_in;
    ULONG n = 0, xfer, pid, flags, maplen, got;
    APTR  phys;
    int   rc;

    switch (c->stage) {
    case CS_SETUP:
        memcpy(buf, &io->iouh_SetupData, 8);
        dir_in = FALSE;
        n = 8;
        pid = HCTSIZ_PID_SETUP;
        break;
    case CS_DATA:
        buf += DATA_OFFSET;
        dir_in = c->dir_in;
        n = c->wlen - c->actual;
        if (n > c->mps)
            n = c->mps;
        if (!dir_in)
            memcpy(buf, (UBYTE *)io->iouh_Data + c->actual, n);
        pid = c->pid;
        break;
    default:
        buf += DATA_OFFSET;
        dir_in = (c->wlen == 0) || !c->dir_in;
        pid = HCTSIZ_PID_DATA1;
        break;
    }
    xfer   = dir_in ? c->mps : n;
    flags  = dir_in ? 0 : DMA_ReadFromRAM;
    maplen = xfer ? xfer : 4;
    phys = CachePreDMA(buf, &maplen, flags);
    rc = dwc2_split_xact(unit, CH_CTRL, io,
                         c->hcchar | (dir_in ? HCCHAR_EPDIR_IN : 0), dir_in,
                         FALSE, xfer | (1UL << HCTSIZ_PKTCNT_SHIFT) | pid,
                         dwc2_dma_bus(unit, phys), &res);
    maplen = xfer ? xfer : 4;
    CachePostDMA(buf, &maplen, flags);

    switch (rc) {
    case SPX_OK:
        break;
    case SPX_STALL: ctrl_complete(unit, UHIOERR_STALL, res.hcint);     return;
    case SPX_XACT:  ctrl_complete(unit, UHIOERR_TIMEOUT, res.hcint);   return;
    case SPX_FATAL: ctrl_complete(unit, UHIOERR_HOSTERROR, res.hcint); return;
    default:                                    /* SPX_NAK */
        /*
         * A DEVICE NAKing a SETUP is a protocol error ("A function may not
         * respond to a SETUP token with either STALL or NAK", USB 2.0 8.5.3),
         * so the 2002 errata (Figure 11-49) makes it count towards the usual
         * three strikes instead of being retried until the request's timeout.
         * A busy TT refusing the START-split (SPS_BUSY) is not the device and
         * is still retried.
         */
        if (c->stage == CS_SETUP && res.split_why == SPS_DEVNAK &&
            ++c->setup_naks >= 3) {
            ctrl_complete(unit, UHIOERR_TIMEOUT, res.hcint);
            return;
        }
        if ((LONG)(now - c->stage_end) >= 0) {
            ctrl_complete(unit, UHIOERR_NAKTIMEOUT, res.hcint);
            return;
        }
        /* A few retries on the next pass, then 1ms apart: a device that is
         * simply not ready yet must not keep the task busy. */
        c->retry_at = (++c->quick < SPLIT_QUICK) ? now : now + 1;
        return;
    }

    switch (c->stage) {
    case CS_SETUP:
        after_setup(c, now);
        return;
    case CS_DATA:
        got = dir_in ? xfer - (res.hctsiz & HCTSIZ_XFERSIZE_MASK) : n;
        if (got > n)
            got = n;
        if (dir_in)
            memcpy((UBYTE *)io->iouh_Data + c->actual, buf, got);
        c->actual += got;
        c->pid = (c->pid == HCTSIZ_PID_DATA1) ? HCTSIZ_PID_DATA0
                                              : HCTSIZ_PID_DATA1;
        c->quick = 0;
        /* A short packet ends the data stage. */
        if (c->actual >= c->wlen || (dir_in && got < c->mps))
            enter_stage(c, CS_STATUS, now);
        else
            c->retry_at = now;
        return;
    default:
        ctrl_complete(unit, 0, res.hcint);
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Queue, service, wake-up, abort                                      */
/* ------------------------------------------------------------------ */

void dwc2_ctrl_init(struct DWC2Unit *unit)
{
    struct List *l = &unit->du_CtrlQueue;

    /* NewList() is amiga.lib, which -nostdlib does not link. */
    l->lh_Head     = (struct Node *)&l->lh_Tail;
    l->lh_Tail     = NULL;
    l->lh_TailPred = (struct Node *)&l->lh_Head;
    unit->du_Ctrl.io = NULL;
    unit->du_Ctrl.running = FALSE;
    unit->du_CtrlHold = 0;
    unit->du_CtrlHoldOn = FALSE;
}

/* A transaction error with ACK or NAK beside it: count it, log the first few. */
void dwc2_xact_restart(struct DWC2Unit *unit, const char *what, ULONG hcint)
{
    if (++unit->du_XactRestart <= 8)
        DBGF("%s: transaction error after an answer (hcint %08lx) - error count restarted (%ld so far)\n",
             (ULONG)what, hcint, unit->du_XactRestart);
}

void dwc2_control_xfer(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    io->iouh_Actual = 0;
    if (!unit->du_Regs) {
        dwc2_finish(io, UHIOERR_USBOFFLINE);
        return;
    }
    AddTail(&unit->du_CtrlQueue, (struct Node *)io);
}

/* Fail every queued request - the port has gone (see dwc2_port_usable). */
static void fail_queued(struct DWC2Unit *unit, BYTE err)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io;

    while ((io = (struct IOUsbHWReq *)RemHead(&unit->du_CtrlQueue)) != NULL) {
        if (is_internal(unit, io))
            tt_release(unit, io, err);
        else
            dwc2_finish(io, err);
    }
}

/* Make the next queued request the one in progress. FALSE: nothing to do. */
static BOOL ctrl_next(struct DWC2Unit *unit, ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io;
    BYTE err;

    if (IsListEmpty(&unit->du_CtrlQueue))
        return FALSE;
    /*
     * The port has gone. Every device behind it is gone with it, so nothing
     * queued can ever complete; fail it all now rather than starting stages
     * against hardware that halts every channel instantly.
     */
    if (!dwc2_port_usable(unit)) {
        fail_queued(unit, UHIOERR_USBOFFLINE);
        return FALSE;
    }
    /*
     * A device is still taking its address. ONLY while a hold is in force:
     * the ms clock wraps 32 bits, so for half of every 49.7 days it reads
     * negative as a LONG, and "now - 0" with no hold ever set would say
     * "wait" for ever - the first control transfer to a newly attached device
     * would never start.
     */
    if (unit->du_CtrlHoldOn) {
        if ((LONG)(now - unit->du_CtrlHold) < 0)
            return FALSE;
        unit->du_CtrlHoldOn = FALSE;
    }

    io = (struct IOUsbHWReq *)RemHead(&unit->du_CtrlQueue);
    err = ctrl_begin(unit, io, now);
    if (err)
        ctrl_complete(unit, err, 0);
    return TRUE;
}

/*
 * Called from the task loop on every wake-up: collect a finished stage, then
 * start the next stage, or the next transfer. Never waits for the bus.
 */
void dwc2_ctrl_service(struct DWC2Unit *unit)
{
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    struct Dwc2ChanResult res;
    ULONG now;
    int n;

    if (!unit->du_Regs)
        return;
    now = dwc2_now_ms(unit);

    /* 1. A stage on the channel. */
    if (c->io && c->running) {
        if (dwc2_chan_halted(unit, CH_CTRL)) {
            dwc2_chan_collect(unit, CH_CTRL, &res);
            stage_end_dma(unit, c);
            stage_result(unit, &res, FALSE, now);
        } else if (!dwc2_port_usable(unit)) {
            dwc2_chan_stop(unit, CH_CTRL, &res);
            stage_end_dma(unit, c);
            ctrl_complete(unit, UHIOERR_USBOFFLINE, res.hcint);
        } else if ((LONG)(now - c->stage_end) >= 0) {
            /* In buffer-DMA mode the core retries a NAKed control stage by
             * itself, so a device that never answers never halts the
             * channel: the deadline is what ends it. */
            dwc2_chan_stop(unit, CH_CTRL, &res);
            stage_end_dma(unit, c);
            stage_result(unit, &res, TRUE, now);
        }
    }

    /* 2. Start what can be started - a bounded number of stages per pass. */
    for (n = 0; n < STAGES_PER_PASS; n++) {
        if (!c->io && !ctrl_next(unit, now))
            break;
        if (!c->io)
            continue;               /* refused at once; try the next one */
        if (c->running || (LONG)(now - c->retry_at) < 0)
            break;
        if (!dwc2_port_usable(unit)) {
            ctrl_complete(unit, UHIOERR_USBOFFLINE, 0);
            continue;
        }
        if (c->split) {
            split_step(unit, now);  /* one packet, spun to completion */
            break;
        }
        stage_start(unit);
        break;
    }
}

/*
 * How long the task may sleep before the control engine needs it. A stage in
 * flight is collected by the channel-halt interrupt, so the timer is only a
 * safety net (and the stage deadline); without interrupts it is the
 * mechanism. Zero only when a stage or transfer can start right now.
 */
LONG dwc2_ctrl_next_wake(struct DWC2Unit *unit)
{
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    ULONG now = dwc2_now_ms(unit);
    LONG d;

    if (c->io) {
        if (c->running) {
            LONG w = unit->du_IrqOn ? 10 : 1;

            d = (LONG)(c->stage_end - now);
            if (d < 0)
                d = 0;
            return d < w ? d : w;
        }
        d = (LONG)(c->retry_at - now);
        return d > 0 ? d : 0;
    }
    if (IsListEmpty(&unit->du_CtrlQueue))
        return -1;
    if (!dwc2_port_usable(unit))
        return 0;                   /* fail them on this pass */
    if (!unit->du_CtrlHoldOn)
        return 0;
    d = (LONG)(unit->du_CtrlHold - now);
    return d > 0 ? d : 0;
}

/*
 * Retire requests AbortIO has marked (all of them when `all`, for CMD_FLUSH
 * and unit shutdown). A transfer with a stage on the channel has it stopped
 * first, so the controller never writes into a buffer being handed back.
 */
void dwc2_ctrl_abort(struct DWC2Unit *unit, BOOL all)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2CtrlXfer *c = &unit->du_Ctrl;
    struct Node *node, *next;
    struct Dwc2ChanResult res;
    BOOL marked;

    for (node = unit->du_CtrlQueue.lh_Head; (next = node->ln_Succ) != NULL;
         node = next) {
        struct IOUsbHWReq *io = (struct IOUsbHWReq *)node;

        if (is_internal(unit, io)) {
            if (all) {
                Remove(node);
                tt_release(unit, io, IOERR_ABORTED);
            }
            continue;
        }
        Disable();
        marked = (io->iouh_Req.io_Flags & DWC2_IOF_ABORT) ? TRUE : FALSE;
        Enable();
        if (marked || all) {
            Remove(node);
            dwc2_finish(io, IOERR_ABORTED);
        }
    }

    if (!c->io)
        return;
    if (is_internal(unit, c->io)) {
        marked = all;
    } else {
        Disable();
        marked = (c->io->iouh_Req.io_Flags & DWC2_IOF_ABORT) ? TRUE : FALSE;
        Enable();
    }
    if (!marked && !all)
        return;
    if (c->running) {
        dwc2_chan_stop(unit, CH_CTRL, &res);
        stage_end_dma(unit, c);
    }
    c->actual = 0;
    ctrl_complete(unit, IOERR_ABORTED, 0);
}

/*
 * CLEAR THE HUB'S TRANSACTION TRANSLATOR BUFFER after a failed split.
 *
 * A control or bulk transaction that dies part-way through a TT can leave it
 * holding a half-done transaction for that endpoint, which then corrupts the
 * next one. The buffer is cleared after transaction-level failures (timeout,
 * host error, CRC, babble) - not on STALL or a short read - and never for the
 * root hub's pretend TT. The clear is queued at the HEAD of the control
 * queue, so it runs before any other control transfer, including the class's
 * retry of the one that failed. Clear_TT_Buffer (USB 2.0 11.24.2.3) is for
 * non-periodic endpoints, so this is called only from the control and bulk
 * engines. A failure of the clear itself is ignored: there is nothing better
 * to do than carry on.
 *
 * wValue: endpoint number, device address << 4, endpoint type << 11 (0
 * control, 2 bulk), IN << 15. wIndex: the TT's port - 1 on a single-TT hub,
 * the device's port on a multi-TT one. A control endpoint is bidirectional,
 * so both directions are cleared.
 */
BOOL dwc2_tt_error(BYTE err)
{
    return err == UHIOERR_TIMEOUT || err == UHIOERR_HOSTERROR ||
           err == UHIOERR_CRCERROR || err == UHIOERR_BABBLE;
}

static void tt_queue(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                     UWORD value, UWORD tt_port)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *req;
    ULONG i;

    for (i = 0; i < DWC2_TT_REQS; i++)
        if (!unit->du_TtUsed[i])
            break;
    if (i == DWC2_TT_REQS) {
        DBGF("tt clear hub=%ld val=%04lx: dropped, %ld already queued\n",
             (LONG)io->iouh_SplitHubAddr, (ULONG)value, (LONG)DWC2_TT_REQS);
        return;
    }
    req = &unit->du_TtReq[i];
    unit->du_TtUsed[i] = 1;

    memset(req, 0, sizeof(*req));
    req->iouh_DevAddr    = io->iouh_SplitHubAddr;
    req->iouh_Endpoint   = 0;
    req->iouh_MaxPktSize = 64;
    req->iouh_Flags      = UHFF_HIGHSPEED | UHFF_NAKTIMEOUT;
    req->iouh_NakTimeout = 500;
    req->iouh_SetupData.bmRequestType = URTF_OUT | URTF_CLASS | URTF_OTHER;
    req->iouh_SetupData.bRequest      = 8;          /* CLEAR_TT_BUFFER */
    req->iouh_SetupData.wValue        = (UWORD)((value << 8) | (value >> 8));
    req->iouh_SetupData.wIndex        = (UWORD)((tt_port << 8) | (tt_port >> 8));
    req->iouh_SetupData.wLength       = 0;
    req->iouh_DriverPrivate1 = (APTR)(ULONG)value;      /* for the log */
    req->iouh_DriverPrivate2 = (APTR)(ULONG)tt_port;

    AddHead(&unit->du_CtrlQueue, (struct Node *)req);
}

void dwc2_tt_clear(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                   BOOL control, BOOL dir_in)
{
    UWORD value, tt_port;

    if (!dwc2_needs_split(unit, io))
        return;                 /* no real TT in the path */

    tt_port = (io->iouh_Flags & UHFF_TT_MULTI) ? io->iouh_SplitHubPort : 1;
    value = (UWORD)((io->iouh_Endpoint & 0xF) |
                    ((io->iouh_DevAddr & 0x7F) << 4) |
                    ((control ? 0 : 2) << 11));

    if (control) {
        tt_queue(unit, io, (UWORD)(value | 0x8000), tt_port);
        tt_queue(unit, io, value, tt_port);     /* runs first: AddHead */
    } else {
        tt_queue(unit, io, (UWORD)(value | (dir_in ? 0x8000 : 0)), tt_port);
    }
}
