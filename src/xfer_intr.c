/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * xfer_intr.c - interrupt transfers: the periodic scheduler.
 *
 * An interrupt endpoint answers NAK until it has something to say - a
 * keyboard with no key pressed NAKs every poll, indefinitely. Poseidon's
 * contract (usbhardware.doc, UHCMD_INTXFER) is that the HCD keeps retrying
 * at iouh_Interval until the device answers, and the request stays pending
 * all that time. hid.class and hub.class do not set UHFF_NAKTIMEOUT on these
 * pipes, so a NAK must never become an error.
 *
 * On the DWC2 in buffer-DMA mode a periodic channel does NOT retry a NAK by
 * itself: it halts, once per attempt. So this is a real scheduler, and unlike
 * control and bulk it never blocks the unit task:
 *
 *   - every pending request has a slot holding its next due time;
 *   - when due, it is started on a free periodic channel and left running;
 *   - the task comes back about a millisecond later, reads why the channel
 *     halted, and either completes the request or releases the channel and
 *     reschedules one interval on.
 *
 * A request holds a channel only while an attempt is actually in flight, so
 * any number of idle keyboards and hubs share the channels without starving
 * one another. Aborts are honoured by stopping the channel first, then
 * replying.
 *
 * Split transactions (a full/low-speed device behind a high-speed hub) run
 * to completion in attempt_split() rather than through this scheduler: the
 * two halves are microframes apart, far finer than the task's tick. See
 * split.c.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

#define XACT_RETRIES        3
#define ATTEMPT_MAX_MS      50      /* an attempt halts within a frame or two */
#define INTR_LOG_FIRST      16

#define NO_CHAN             0xFF
/* An endpoint's last-poll time is only used to keep its phase if it is this
 * recent; the longest interrupt interval is 4s (high speed, 2^15 uframes). */
#define EP_HISTORY_MS       60000

static void slot_free(struct Dwc2IntSlot *s)
{
    s->io = NULL;
    s->ch = NO_CHAN;
}

/*
 * The endpoint's interval in milliseconds, which is the scheduler's tick.
 * Poseidon gives ms for full/low speed and microframes for high speed.
 *
 * Rounded DOWN to a power of two, as host controller drivers generally do:
 * USB allows polling a periodic endpoint at any power of two up to its
 * interval, and it makes a typical
 * 10ms mouse 8ms here as everywhere else. A "Turbo mouse" setting in
 * hid.class arrives as iouh_Interval and is honoured the same way.
 */
#define SPLIT_MIN_IV_MS 8

static ULONG interval_ms(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    ULONG iv = io->iouh_Interval, p = 1;

    if (io->iouh_Flags & UHFF_HIGHSPEED)
        iv = iv / 8;                /* microframes -> ms, rounding down */
    while (p * 2 <= iv && p < 256)
        p *= 2;
#ifdef DWC2_FORCE_IV
    /* TEST ONLY (`make device FORCEIV=n`): poll every interrupt endpoint at
     * most n ms apart, to recreate a heavy split load (a sound card's buttons
     * at 1ms, a wireless keyboard receiver at 2ms). */
    if (p > DWC2_FORCE_IV)
        p = DWC2_FORCE_IV;
#endif
    /*
     * A FLOOR FOR ENDPOINTS BEHIND A TT. A split poll is a synchronous spin on
     * the unit task (0.4ms at best, ~1.4ms when the TT gives up), so a device
     * asking for 1-2ms - a sound card's buttons, a wireless keyboard
     * receiver - turns into thousands of spins a second, and that has frozen
     * a machine. Endpoints behind a TT are polled no faster than every
     * SPLIT_MIN_IV_MS. USB 2.0 5.7 promises the interval as a maximum service
     * period, so this is a deliberate deviation, taken because this
     * controller has no hardware split scheduling: 8ms is what HID mice and
     * keyboards ask for anyway, and a device polled less often than it asked
     * simply sends bigger reports. Devices on the root port are not affected -
     * their polls run asynchronously and never spin on the unit task.
     */
    if (p < SPLIT_MIN_IV_MS && dwc2_needs_split(unit, io))
        p = SPLIT_MIN_IV_MS;
    return p;
}

/*
 * THE SPLIT CPU BUDGET. A periodic split runs to completion on the unit task,
 * spinning for its microframes (split.c) - 0.4ms at best, ~1.4ms when a TT
 * gives up, plus the wait for its start-split slot. Enough fast endpoints
 * behind a hub make that continuous: a wireless keyboard receiver and a sound
 * card's buttons asked for ~2100 split polls a second behind one hub, the
 * task spun in 80% of its passes, and once audio raised it to priority 25 the
 * machine froze. While audio plays the start-of-frame interrupt wakes the task
 * every millisecond, so a pass longer than that leaves the next wake already
 * pending and the task never sleeps.
 *
 * So split polls get a duty cycle: at most SPLIT_PASS_UF microframes in one
 * pass, and SPLIT_WIN_UF in every SPLIT_WIN_MS window. A poll over budget is
 * simply left due and tried on a later pass - exactly what a NAK would do.
 * Under overload, mice and buttons are polled less often; nothing freezes.
 */
#define SPLIT_PASS_UF   12      /* 1.5ms of split time per pass */
#define SPLIT_WIN_MS    8
#define SPLIT_WIN_UF    32      /* 4ms of every 8ms = 50% at most */
/*
 * While an isochronous stream runs the budget is far tighter. Audio behind a
 * high-speed hub already costs about half the machine (8000 start-of-frame
 * interrupts a second and per-frame work), and it is the one thing with a
 * hard deadline. Measured with the 50% budget, 1ms polling of a mouse and a
 * card's buttons behind one hub while a tone played: a priority-0 benchmark
 * got 4% of the machine, 217 starts of frame were missed and the tone had
 * audible gaps. With the 8ms floor in interval_ms() there are fewer polls,
 * but 8 microframes per window still deferred half of a mouse's polls
 * (reports 14-20ms apart), so the window is 25%.
 */
#define SPLIT_PASS_UF_ISO 4     /* 0.5ms per pass */
#define SPLIT_WIN_UF_ISO  16    /* 2ms of every 8ms = 25% */

/*
 * Per-endpoint poll history, kept across requests (see struct Dwc2EpPoll).
 * Found by linear search: there are only ever a handful of live periodic
 * endpoints, and the table is smaller than the slot array.
 */
static struct Dwc2EpPoll *ep_slot(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                                  BOOL make)
{
    UBYTE addr = (UBYTE)io->iouh_DevAddr;
    UBYTE ep   = (UBYTE)io->iouh_Endpoint;
    UBYTE dir  = (io->iouh_Dir == UHDIR_IN) ? 1 : 0;
    struct Dwc2EpPoll *free_one = NULL, *oldest = NULL;
    ULONG i;

    for (i = 0; i < DWC2_EP_TRACK; i++) {
        struct Dwc2EpPoll *e = &unit->du_EpLast[i];

        if (e->used && e->addr == addr && e->ep == ep && e->dir == dir)
            return e;
        if (!e->used && !free_one)
            free_one = e;
        if (e->used && (!oldest || (LONG)(e->last - oldest->last) < 0))
            oldest = e;
    }

    /* Devices come and go and their addresses are reused, so entries are
     * never explicitly freed; the least recently polled one is recycled.
     * Getting this wrong costs one early poll, not correctness. */
    if (!free_one)
        free_one = oldest;
    if (!make || !free_one)
        return NULL;

    free_one->used = 1;
    free_one->addr = addr;
    free_one->ep   = ep;
    free_one->dir  = dir;
    free_one->last = 0;
    return free_one;
}

static UBYTE *chan_buf(struct DWC2Unit *unit, int ch)
{
    return unit->du_IntBuf + (ch - DWC2_INT_FIRST_CH) * DWC2_INT_BUF;
}

static ULONG bucket(ULONG v, const ULONG *edges, ULONG n)
{
    ULONG i;

    for (i = 0; i < n; i++)
        if (v < edges[i])
            return i;
    return n;
}

static const ULONG late_edges[5] = { 1, 2, 4, 8, 16 };
static const ULONG gap_edges[5]  = { 6, 10, 14, 20, 40 };

/* An attempt is starting `late` ms after it was due. */
static void note_late(struct DWC2Unit *unit, ULONG late)
{
    unit->du_LateHist[bucket(late, late_edges, 5)]++;
    if (late > unit->du_LateMax)
        unit->du_LateMax = late;
}

/* A report with data arrived from `addr`: how long since the previous one?
 * Gaps over a second are the device having been idle, not jitter. */
static void note_data(struct DWC2Unit *unit, UBYTE addr)
{
    ULONG now = dwc2_now_ms(unit), gap;

    addr &= 0x7F;
    gap = now - unit->du_LastData[addr];
    if (unit->du_LastData[addr] && gap < 1000)
        unit->du_GapHist[bucket(gap, gap_edges, 5)]++;
    unit->du_LastData[addr] = now;
}

#define BYTE0_LOG_FIRST 24

/* Record a delivered report in the trace ring, and log it if its first
 * byte is non-zero (for a mouse, that is a button being reported). */
static void trace_report(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2Trace *t = &unit->du_Trace[unit->du_TraceNext++ & 63];
    const UBYTE *d = (const UBYTE *)io->iouh_Data;
    ULONG n = io->iouh_Actual > 8 ? 8 : io->iouh_Actual, i;

    t->t    = dwc2_now_ms(unit);
    t->addr = (UBYTE)io->iouh_DevAddr;
    t->ep   = (UBYTE)io->iouh_Endpoint;
    t->len  = (UBYTE)(io->iouh_Actual > 255 ? 255 : io->iouh_Actual);
    for (i = 0; i < 8; i++)
        t->data[i] = (i < n) ? d[i] : 0;

    if (n && d[0]) {
        if (unit->du_Byte0Count++ < BYTE0_LOG_FIRST)
            DBGF("report addr=%ld ep=%ld len=%ld: %02lx %02lx %02lx %02lx"
                 " %02lx %02lx %02lx %02lx\n",
                 (LONG)t->addr, (LONG)t->ep, (LONG)t->len,
                 (ULONG)t->data[0], (ULONG)t->data[1], (ULONG)t->data[2],
                 (ULONG)t->data[3], (ULONG)t->data[4], (ULONG)t->data[5],
                 (ULONG)t->data[6], (ULONG)t->data[7]);
    }
}

static void intr_done(struct DWC2Unit *unit, struct Dwc2IntSlot *s, BYTE err,
                      ULONG hcint)
{
    struct IOUsbHWReq *io = s->io;

    if (!err && io->iouh_Dir == UHDIR_IN && io->iouh_Actual) {
        note_data(unit, (UBYTE)io->iouh_DevAddr);
        trace_report(unit, io);
    }

    if (err)
        io->iouh_ExtError = (UWORD)(hcint & 0xFFFF);

    if (err || unit->du_IntLogged < INTR_LOG_FIRST) {
        if (unit->du_IntLogged < INTR_LOG_FIRST)
            unit->du_IntLogged++;
        DBGF("int addr=%ld ep=%ld %s len=%ld iv=%ld fl=%04lx -> err=%ld"
             " act=%ld hcint=%08lx\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint,
             (ULONG)(io->iouh_Dir == UHDIR_IN ? "IN " : "OUT"),
             io->iouh_Length, (LONG)io->iouh_Interval, (ULONG)io->iouh_Flags,
             (LONG)err, io->iouh_Actual, hcint);
    }

    slot_free(s);
    dwc2_finish(io, err);
}

/* ------------------------------------------------------------------ */

/*
 * BATCHED SPLIT POLLS (see dwc2_split_batch in split.c). On by default; the
 * one-at-a-time engine stays as `make device SPLITSERIAL=1` for A/B.
 */
#ifndef DWC2_SPLIT_SERIAL
#define SPLIT_BATCHED
#endif

#define SPLIT_GRID_MS 8

/*
 * When endpoint `io`, last polled (or due) at `base`, is next due.
 *
 * Split polls only share a pass - and so a batch - if they fall due
 * together, so behind a TT the next poll goes on a common 8ms grid: the
 * first grid tick at least HALF an interval after `base`. Rounding plainly
 * down would put the next poll in the past whenever a poll had run a few ms
 * late, which it often does, and the endpoints would be polled almost twice
 * as often as they should be (measured: 930 polls/s against 500). With "at
 * least half an interval" the spacing is between 0.5 and 1.5 intervals and
 * averages exactly one. Endpoints on the root port are left alone, and so
 * is everything while audio plays (see the hybrid note in
 * dwc2_intr_service).
 */
static ULONG next_due(struct DWC2Unit *unit, struct IOUsbHWReq *io, ULONG base)
{
    ULONG iv = interval_ms(unit, io);

#ifdef SPLIT_BATCHED
    if (iv >= SPLIT_GRID_MS && !unit->du_IsoActive &&
        dwc2_needs_split(unit, io))
        return (base + iv / 2 + SPLIT_GRID_MS - 1) & ~(ULONG)(SPLIT_GRID_MS - 1);
#endif
    return base + iv;
}

void dwc2_intr_submit(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2IntSlot *s = NULL;
    ULONG i;

    io->iouh_Actual = 0;

    if (!unit->du_Regs) {
        dwc2_finish(io, UHIOERR_USBOFFLINE);
        return;
    }
    if (!unit->du_IntBuf) {
        dwc2_finish(io, UHIOERR_OUTOFMEMORY);
        return;
    }
    if (dwc2_ls_behind_fs_hub(unit, io)) {
        DBGF("int addr=%ld: low-speed device behind a full-speed hub is not"
             " supported (needs PRE)\n", (LONG)io->iouh_DevAddr);
        dwc2_finish(io, UHIOERR_HOSTERROR);
        return;
    }
    if (io->iouh_MaxPktSize == 0 || io->iouh_MaxPktSize > 1024 ||
        io->iouh_DevAddr == 0 || io->iouh_DevAddr > 127 ||
        io->iouh_Endpoint == 0 || io->iouh_Endpoint > 15 ||
        io->iouh_Length > DWC2_INT_BUF || (io->iouh_Length && !io->iouh_Data) ||
        (io->iouh_Dir != UHDIR_IN && io->iouh_Dir != UHDIR_OUT)) {
        DBGF("int addr=%ld ep=%ld len=%ld mps=%ld: bad parameters\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint,
             io->iouh_Length, (LONG)io->iouh_MaxPktSize);
        dwc2_finish(io, UHIOERR_BADPARAMS);
        return;
    }

    for (i = 0; i < DWC2_INT_SLOTS; i++)
        if (!unit->du_IntSlot[i].io) {
            s = &unit->du_IntSlot[i];
            break;
        }
    if (!s) {
        DBGF("int: all %ld slots busy\n", (LONG)DWC2_INT_SLOTS);
        dwc2_finish(io, UHIOERR_HOSTERROR);
        return;
    }

    s->io    = io;
    s->ch    = NO_CHAN;
    s->errs  = 0;

    /*
     * An endpoint's interval applies across requests, not just within one.
     * Poseidon's classes resubmit the instant a report is delivered, and
     * polling again straight away only produces a NAK - the device has just
     * spoken. Behind a TT that wasted attempt costs the unit task 0.4-1.25ms
     * of spinning, which is what makes the pointer stutter through a hub.
     */
    {
        struct Dwc2EpPoll *e = ep_slot(unit, io, TRUE);
        ULONG now = dwc2_now_ms(unit);

        /* Only RECENT history counts: entries are never freed, and a last
         * poll more than 24.8 days old would read as being in the future
         * through the signed difference below, leaving the endpoint
         * unpolled until the clock caught up. "Since" is unsigned because
         * e->last is always in the past. */
        s->due = now;
        if (e && e->last && now - e->last < EP_HISTORY_MS) {
            ULONG next = next_due(unit, io, e->last);

            if ((LONG)(next - now) > 0)
                s->due = next;
        }
    }
    s->has_deadline = (io->iouh_Flags & UHFF_NAKTIMEOUT) && io->iouh_NakTimeout;
    s->deadline = s->due + io->iouh_NakTimeout;
}

static ULONG intr_hcchar(struct IOUsbHWReq *io)
{
    ULONG hcchar = ((ULONG)io->iouh_MaxPktSize & HCCHAR_MPS_MASK) |
                   ((ULONG)io->iouh_Endpoint << HCCHAR_EPNUM_SHIFT) |
                   HCCHAR_EPTYPE_INTR | HCCHAR_MULTICNT_1 |
                   ((ULONG)io->iouh_DevAddr << HCCHAR_DEVADDR_SHIFT) |
                   (io->iouh_Dir == UHDIR_IN ? HCCHAR_EPDIR_IN : 0);
    if (io->iouh_Flags & UHFF_LOWSPEED)
        hcchar |= HCCHAR_LSDEV;
    return hcchar;
}

static void retry_later(struct DWC2Unit *unit, struct Dwc2IntSlot *s, ULONG now,
                        ULONG hcint);

/*
 * One attempt for an endpoint behind a high-speed hub's TT. Unlike a direct
 * attempt this runs to completion here - the start and complete splits are
 * microframes apart, far finer than the task's tick (see split.c) - and
 * leaves no channel in flight. One packet per attempt; on success the
 * toggle is taken from HCTSIZ (see split_finish).
 */
/* What one split poll's outcome means for its request. Shared by the
 * one-at-a-time and the batched path. `buf` holds the packet (IN data
 * arrives there), `data1` is the PID that was sent. */
static void split_finish(struct DWC2Unit *unit, struct Dwc2IntSlot *s,
                         int rc, struct Dwc2ChanResult *r, ULONG xfer,
                         UBYTE *buf, BOOL data1, ULONG now)
{
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
    ULONG len = io->iouh_Length, got;
    struct Dwc2ChanResult res = *r;

    switch (rc) {
    case SPX_OK: {
        /*
         * Take the next toggle from the controller: the PID the core leaves
         * in HCTSIZ after a completed transfer, split or not. A plain
         * software flip can drift out of step if a hub loses a handshake and
         * the device re-sends a report. Measured: 0 disagreements in 6309
         * reports on a good hub; du_TglDiff counts any disagreement, shown in
         * the split timing lines.
         */
        BOOL next1 = (res.hctsiz & HCTSIZ_PID_MASK) == HCTSIZ_PID_DATA1;

        if (next1 == data1 && unit->du_TglDiff++ < 8)
            DBGF("split toggle: addr=%ld ep=%ld sent %s, controller says next"
                 " %s (hctsiz %08lx)\n", (LONG)io->iouh_DevAddr,
                 (LONG)io->iouh_Endpoint, (ULONG)(data1 ? "DATA1" : "DATA0"),
                 (ULONG)(next1 ? "DATA1" : "DATA0"), res.hctsiz);
        dwc2_toggle_set(unit, (UBYTE)io->iouh_DevAddr,
                        (UBYTE)io->iouh_Endpoint, dir_in, next1);
        s->errs = 0;
        if (dir_in) {
            got = xfer - (res.hctsiz & HCTSIZ_XFERSIZE_MASK);
            if (got > len)
                got = len;
            memcpy(io->iouh_Data, buf, got);
            io->iouh_Actual = got;
            if (got < len && !(io->iouh_Flags & UHFF_ALLOWRUNTPKTS)) {
                intr_done(unit, s, UHIOERR_RUNTPACKET, res.hcint);
                return;
            }
        } else {
            io->iouh_Actual = xfer;
        }
        intr_done(unit, s, 0, res.hcint);
        return;
    }

    case SPX_NAK:                       /* nothing to report yet */
        s->errs = 0;
        retry_later(unit, s, now, res.hcint);
        return;

    case SPX_STALL:
        intr_done(unit, s, UHIOERR_STALL, res.hcint);
        return;

    case SPX_XACT:
        if (++s->errs >= XACT_RETRIES) {
            intr_done(unit, s, UHIOERR_TIMEOUT, res.hcint);
            return;
        }
        retry_later(unit, s, now, res.hcint);
        return;

    default:
        intr_done(unit, s, UHIOERR_HOSTERROR, res.hcint);
        return;
    }
}

static void attempt_split(struct DWC2Unit *unit, struct Dwc2IntSlot *s, int ch,
                          ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
    ULONG mps  = io->iouh_MaxPktSize & HCCHAR_MPS_MASK;
    ULONG len  = io->iouh_Length;
    ULONG xfer = dir_in ? mps : (len > mps ? mps : len);
    ULONG flags = dir_in ? 0 : DMA_ReadFromRAM;
    ULONG maplen = xfer ? xfer : 4;
    UBYTE *buf = chan_buf(unit, ch);
    BOOL  data1 = dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                                  (UBYTE)io->iouh_Endpoint, dir_in);
    struct Dwc2ChanResult res;
    APTR  phys;
    int   rc;

    if (!dir_in && xfer)
        memcpy(buf, io->iouh_Data, xfer);

    phys = CachePreDMA(buf, &maplen, flags);
    rc = dwc2_split_xact(unit, ch, io, intr_hcchar(io), dir_in, TRUE,
                         xfer | (1UL << HCTSIZ_PKTCNT_SHIFT) |
                         (data1 ? HCTSIZ_PID_DATA1 : HCTSIZ_PID_DATA0),
                         dwc2_dma_bus(unit, phys), &res);
    maplen = xfer ? xfer : 4;
    CachePostDMA(buf, &maplen, flags);

    split_finish(unit, s, rc, &res, xfer, buf, data1, now);
}

#ifdef SPLIT_BATCHED
/* Is endpoint `io` (address, endpoint, direction) already in the batch? */
static BOOL in_batch(struct Dwc2IntSlot **b, int nb, struct IOUsbHWReq *io)
{
    int i;

    for (i = 0; i < nb; i++) {
        struct IOUsbHWReq *o = b[i]->io;

        if (o->iouh_DevAddr == io->iouh_DevAddr &&
            o->iouh_Endpoint == io->iouh_Endpoint &&
            o->iouh_Dir == io->iouh_Dir)
            return TRUE;
    }
    return FALSE;
}

/*
 * Run this pass's split polls as one batch. Each job gets its own small DMA
 * buffer (the slot's, not a channel's), because which channel it runs on is
 * only decided when its slot comes. The engine's time counts against the
 * split CPU budget like the serial polls' did.
 */
static void run_batch(struct DWC2Unit *unit, struct Dwc2IntSlot **sl, int nb,
                      ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    /* On the unit task's stack (8K): ~90 bytes a job, and it only lives for
     * this one batch. ROM-able: no static arrays. */
    struct Dwc2SplitJob batch_jobs[DWC2_SPLIT_BATCH];
    UBYTE *bufs[DWC2_SPLIT_BATCH];
    ULONG xfers[DWC2_SPLIT_BATCH], mask = 0, maplen;
    BOOL  d1[DWC2_SPLIT_BATCH];
    int   i, ch;

    for (ch = DWC2_INT_FIRST_CH; ch < DWC2_INT_LAST_CH; ch++)
        if (!unit->du_IntChan[ch])
            mask |= 1UL << ch;
    if (!mask)
        return;                         /* all busy: still due next pass */

    for (i = 0; i < nb; i++) {
        struct Dwc2IntSlot *s = sl[i];
        struct IOUsbHWReq *io = s->io;
        struct Dwc2SplitJob *j = &batch_jobs[i];
        BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
        ULONG mps = io->iouh_MaxPktSize & HCCHAR_MPS_MASK;
        ULONG len = io->iouh_Length;
        APTR  phys;

        xfers[i] = dir_in ? mps : (len > mps ? mps : len);
        bufs[i]  = unit->du_SplitBuf + (ULONG)(s - unit->du_IntSlot) * DWC2_SPLIT_JOBBUF;
        d1[i]    = dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                                   (UBYTE)io->iouh_Endpoint, dir_in);
        if (!dir_in && xfers[i])
            memcpy(bufs[i], io->iouh_Data, xfers[i]);
        maplen = xfers[i] ? xfers[i] : 4;
        phys = CachePreDMA(bufs[i], &maplen, dir_in ? 0 : DMA_ReadFromRAM);

        j->io      = io;
        j->dir_in  = dir_in;
        j->hcchar  = intr_hcchar(io);
        j->hctsiz  = xfers[i] | (1UL << HCTSIZ_PKTCNT_SHIFT) |
                     (d1[i] ? HCTSIZ_PID_DATA1 : HCTSIZ_PID_DATA0);
        j->dma_bus = dwc2_dma_bus(unit, phys);
    }

    unit->du_SplitWinUf += dwc2_split_batch(unit, batch_jobs, nb, mask);

    for (i = 0; i < nb; i++) {
        BOOL dir_in = batch_jobs[i].dir_in;

        maplen = xfers[i] ? xfers[i] : 4;
        CachePostDMA(bufs[i], &maplen, dir_in ? 0 : DMA_ReadFromRAM);
        split_finish(unit, sl[i], batch_jobs[i].rc, &batch_jobs[i].res,
                     xfers[i], bufs[i], d1[i], now);
    }
}
#endif

/* Start one attempt of slot `s` on channel `ch`. */
static void attempt_start(struct DWC2Unit *unit, struct Dwc2IntSlot *s, int ch,
                          ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
    ULONG mps = io->iouh_MaxPktSize & 0x7FF;
    ULONG len = io->iouh_Length;
    UBYTE *buf = chan_buf(unit, ch);
    ULONG xfer, pkts, pid, hcchar, maplen;
    APTR phys;

    xfer = dir_in ? ((len + mps - 1) / mps) * mps : len;
    if (xfer > DWC2_INT_BUF)
        xfer = DWC2_INT_BUF;
    pkts = xfer ? (xfer + mps - 1) / mps : 1;
    pid  = dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                           (UBYTE)io->iouh_Endpoint, dir_in)
           ? HCTSIZ_PID_DATA1 : HCTSIZ_PID_DATA0;

    hcchar = intr_hcchar(io);

    if (!dir_in && len)
        memcpy(buf, io->iouh_Data, len);

    s->xfer    = xfer;
    s->pkts    = pkts;
    s->started = now;
    s->ch      = (UBYTE)ch;
    s->irq     = unit->du_IrqOn ? 1 : 0;    /* as dwc2_chan_start routes CHHLTD */
    unit->du_IntChan[ch] = s;

    maplen = xfer ? xfer : 4;
    phys = CachePreDMA(buf, &maplen, dir_in ? 0 : DMA_ReadFromRAM);
    dwc2_chan_start(unit, ch, hcchar, xfer | (pkts << HCTSIZ_PKTCNT_SHIFT) | pid,
                    dwc2_dma_bus(unit, phys));
}

/* Release the slot's channel after an attempt, doing the post-DMA cache work
 * and carrying the toggle forward. */
static void attempt_end(struct DWC2Unit *unit, struct Dwc2IntSlot *s,
                        struct Dwc2ChanResult *res)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
    UBYTE *buf = chan_buf(unit, s->ch);
    ULONG maplen = s->xfer ? s->xfer : 4;

    CachePostDMA(buf, &maplen, dir_in ? 0 : DMA_ReadFromRAM);

    /* The core leaves the PID it expects next; a NAKed attempt leaves it
     * unchanged, so this is right whatever happened. */
    dwc2_toggle_set(unit, (UBYTE)io->iouh_DevAddr, (UBYTE)io->iouh_Endpoint,
                    dir_in, (res->hctsiz & HCTSIZ_PID_MASK) != HCTSIZ_PID_DATA0);

    unit->du_IntChan[s->ch] = NULL;
    s->ch = NO_CHAN;
}

/* Try again one interval after `base`, unless the caller's NAK timeout says
 * otherwise. A due time already in the past means "now": a late poll is
 * caught up once, never in a burst. */
static void retry_from(struct DWC2Unit *unit, struct Dwc2IntSlot *s, ULONG now,
                       ULONG base, ULONG hcint)
{
    if (s->has_deadline && (LONG)(now - s->deadline) >= 0) {
        intr_done(unit, s, UHIOERR_NAKTIMEOUT, hcint);
        return;
    }
    s->due = next_due(unit, s->io, base);
    if ((LONG)(s->due - now) < 0)
        s->due = now;
}

/* A split attempt runs to completion where it starts, so `now` is its start. */
static void retry_later(struct DWC2Unit *unit, struct Dwc2IntSlot *s, ULONG now,
                        ULONG hcint)
{
    retry_from(unit, s, now, now, hcint);
}

/* A channel has halted: decide what that attempt means. */
static void attempt_result(struct DWC2Unit *unit, struct Dwc2IntSlot *s,
                           struct Dwc2ChanResult *res, ULONG now)
{
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = (io->iouh_Dir == UHDIR_IN);
    UBYTE *buf = chan_buf(unit, s->ch);
    ULONG hcint = res->hcint, got;

    /* A retry is timed from when this attempt STARTED, not from when its
     * halt was collected: the interval is the time between polls, and
     * counting it from the collection would add the collection delay and
     * the timer's lateness to every one of them - a 1ms endpoint would be
     * polled every 1.3ms or so. */

    attempt_end(unit, s, res);

    if (hcint & HCINT_XFERCOMP) {
        if (dir_in) {
            got = s->xfer - (res->hctsiz & HCTSIZ_XFERSIZE_MASK);
            if (got > io->iouh_Length)
                got = io->iouh_Length;
            memcpy(io->iouh_Data, buf, got);
            io->iouh_Actual = got;
            if (got < io->iouh_Length && !(io->iouh_Flags & UHFF_ALLOWRUNTPKTS)) {
                intr_done(unit, s, UHIOERR_RUNTPACKET, hcint);
                return;
            }
        } else {
            io->iouh_Actual = io->iouh_Length;
        }
        intr_done(unit, s, 0, hcint);
        return;
    }

    if (hcint & HCINT_STALL)  { intr_done(unit, s, UHIOERR_STALL, hcint);     return; }
    if (hcint & HCINT_BBLERR) { intr_done(unit, s, UHIOERR_BABBLE, hcint);    return; }
    if (hcint & HCINT_AHBERR) { intr_done(unit, s, UHIOERR_HOSTERROR, hcint); return; }

    if (hcint & HCINT_XACTERR) {
        /* CRC/bit-stuff/no handshake. A few in a row means the device
         * really is not answering. */
        if (++s->errs >= XACT_RETRIES) {
            intr_done(unit, s, UHIOERR_TIMEOUT, hcint);
            return;
        }
        retry_from(unit, s, now, s->started, hcint);
        return;
    }

    /* A toggle error on an IN is the device sending again a report whose
     * ACK it missed: we already have it. Like a NAK it is not an error -
     * the count is reset and the endpoint polled again next interval
     * (Synopsys programming model, interrupt IN in DMA mode). */
    if ((hcint & HCINT_DATATGLERR) && !dir_in) {
        if (++s->errs >= XACT_RETRIES) {
            intr_done(unit, s, UHIOERR_HOSTERROR, hcint);
            return;
        }
        retry_from(unit, s, now, s->started, hcint);
        return;
    }
    if ((hcint & HCINT_DATATGLERR) && ++unit->du_IntTglNak <= 8)
        DBGF("int addr=%ld ep=%ld: toggle error taken as NAK (%ld so far)\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint,
             unit->du_IntTglNak);

    /* NAK - the normal "nothing to report" - or a missed frame: neither is
     * an error, just try again next interval. Only a NAK or a toggle error
     * restarts the error count; a frame overrun leaves it as it was
     * (Synopsys programming model, interrupt transfers in DMA mode). */
    if (!(hcint & HCINT_FRMOVRUN) ||
        (hcint & (HCINT_NAK | HCINT_DATATGLERR)))
        s->errs = 0;
    /* A halt with none of those reasons is retried the same way (a port that
     * has gone is caught by the port guard before anything is started), but
     * it is counted, so a channel halting for no reason is not hidden. */
    if (!(hcint & (HCINT_NAK | HCINT_FRMOVRUN | HCINT_DATATGLERR)) &&
        ++unit->du_IntBareHalt <= 8)
        DBGF("int addr=%ld ep=%ld: halted with no status (hcint %08lx, %ld so far)\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint, hcint,
             unit->du_IntBareHalt);
    retry_from(unit, s, now, s->started, hcint);
}

/*
 * Called from the task loop on every wake-up. Collects finished attempts and
 * starts the ones that are due.
 */
void dwc2_intr_service(struct DWC2Unit *unit)
{
    struct Dwc2ChanResult res;
    ULONG now, i, pass_uf = 0, pass_max, win_max, npolls = 0, rr;
#ifdef SPLIT_BATCHED
    struct Dwc2IntSlot *batch[DWC2_SPLIT_BATCH];
    int nb = 0;
#endif
    BOOL  iso = dwc2_iso_next_wake(unit) >= 0;     /* a stream is running */
    int ch;

    unit->du_IsoActive = (UBYTE)iso;

    pass_max = iso ? SPLIT_PASS_UF_ISO : SPLIT_PASS_UF;
    win_max  = iso ? SPLIT_WIN_UF_ISO : SPLIT_WIN_UF;

    if (!unit->du_Regs || !unit->du_IntBuf)
        return;

    now = dwc2_now_ms(unit);
    /* UNSIGNED: the window start is always in the past, and the ms clock
     * wraps 32 bits - as a LONG, "now - 0" reads negative for half of every
     * 49.7 days, and the window would never reset. */
    if (now - unit->du_SplitWinStart >= SPLIT_WIN_MS) {
        unit->du_SplitWinStart = now;
        unit->du_SplitWinUf = 0;
    }

    /* 1. Attempts in flight. */
    for (ch = DWC2_INT_FIRST_CH; ch < DWC2_INT_LAST_CH; ch++) {
        struct Dwc2IntSlot *s = unit->du_IntChan[ch];

        if (!s)
            continue;
        if (dwc2_chan_halted(unit, ch)) {
            dwc2_chan_collect(unit, ch, &res);
            attempt_result(unit, s, &res, now);
        } else if ((LONG)(now - s->started) > ATTEMPT_MAX_MS) {
            /* Should halt within a frame or two. Stop it and try again. */
            dwc2_chan_stop(unit, ch, &res);
            if (unit->du_IntStuckLogged < 8) {
                unit->du_IntStuckLogged++;
                DBGF("int addr=%ld ep=%ld: attempt never halted (hcint %08lx)\n",
                     (LONG)s->io->iouh_DevAddr, (LONG)s->io->iouh_Endpoint,
                     res.hcint);
            }
            /* Judged like any halt: a report that arrived as we stopped the
             * channel is delivered, and a bare halt is retried next interval
             * exactly as before. */
            dwc2_chan_raced(unit, ch, &res, HCINT_XFERCOMP | HCINT_ERROR_MASK);
            attempt_result(unit, s, &res, now);
        }
    }

    /*
     * 2. Due requests. Nothing may be started while the port is down: every
     * channel would halt instantly reporting nothing and the retry paths
     * would grind against dead hardware, which can hang the machine.
     * The requests simply stay pending, which is what a NAK means anyway -
     * hub.class aborts them when it notices the device has gone.
     *
     * A request that asked for a NAK timeout must still get it, though: its
     * deadline is otherwise only checked after an attempt, and no attempt is
     * made while the port is down (the same rule as in xfer_bulk.c).
     *
     * In fact every queued request fails at once: a device behind a root
     * port that has lost its connection or been disabled is gone, and a
     * request left waiting holds up the class's teardown - see the same
     * guard in xfer_bulk.c.
     */
    if (!dwc2_port_usable(unit)) {
        for (i = 0; i < DWC2_INT_SLOTS; i++) {
            struct Dwc2IntSlot *s = &unit->du_IntSlot[i];

            if (s->io && s->ch == NO_CHAN)
                intr_done(unit, s, UHIOERR_USBOFFLINE, 0);
        }
        return;
    }

    /* Round-robin from where the last pass stopped so a busy endpoint can
     * never keep another off the channels.
     *
     * The starting point is taken ONCE. du_IntNext moves on every request
     * started below, and indexing from it inside the loop would skip the
     * slot after each one - behind a hub every tick would run as two batches
     * ~2ms apart, the skipped polls 2-4ms late. */
    rr = unit->du_IntNext;
    for (i = 0; i < DWC2_INT_SLOTS; i++) {
        ULONG idx = (rr + i) % DWC2_INT_SLOTS;
        struct Dwc2IntSlot *s = &unit->du_IntSlot[idx];

        if (!s->io || s->ch != NO_CHAN || (LONG)(now - s->due) < 0)
            continue;

        for (ch = DWC2_INT_FIRST_CH; ch < DWC2_INT_LAST_CH; ch++)
            if (!unit->du_IntChan[ch])
                break;
        if (ch == DWC2_INT_LAST_CH)
            break;                      /* all busy; next pass */

        note_late(unit, now - s->due);

        /* Remember when this endpoint was last polled, so the interval is
         * kept when the class resubmits (see dwc2_intr_submit). */
        {
            struct Dwc2EpPoll *e = ep_slot(unit, s->io, TRUE);
            if (e)
                e->last = now;
        }

        if (dwc2_needs_split(unit, s->io)) {
            ULONG t0, dt;

#ifdef SPLIT_BATCHED
            /*
             * Collect it for this pass's batch (see run_batch) - unless its
             * packets are bigger than the batch buffers, or AUDIO IS PLAYING.
             *
             * THE HYBRID. While an isochronous stream runs, split polls go
             * one at a time. Batched during audio measured far worse: NYET
             * give-ups 2735-5774 per 20s tone against ~305 one at a time, a
             * jerky mouse, and when audio was counted into the slot budget,
             * XACTERRs and then interrupt polling stopping altogether. The
             * likely cause is the audio packet filling the TT's full-speed
             * frame while a batch stacks every interrupt transaction into that
             * same frame; serial polls spread out on their own. Batching is
             * for the idle case, where it halves the CPU spent on split polls.
             */
            if (!iso && unit->du_SplitBuf &&
                (s->io->iouh_MaxPktSize & HCCHAR_MPS_MASK) <= DWC2_SPLIT_JOBBUF) {
                if (nb == 0 && unit->du_SplitWinUf >= win_max) {
                    if (unit->du_SplitDeferred++ == 0)
                        DBGF("int: split budget reached - polls deferred"
                             " (window %ld uf)\n", unit->du_SplitWinUf);
                    continue;
                }
                /*
                 * ONE request per endpoint in a batch. A class may keep
                 * several requests queued on one endpoint (a wireless
                 * keyboard receiver's does), and batching them all would send
                 * several start-splits to that endpoint in one microframe with
                 * the same toggle - a TT holds one transaction per endpoint,
                 * and the machine crashes. The others stay due for the next
                 * pass, one after another.
                 */
                if (nb < DWC2_SPLIT_BATCH && !in_batch(batch, nb, s->io))
                    batch[nb++] = s;
                unit->du_IntNext = (idx + 1) % DWC2_INT_SLOTS;
                continue;
            }
#endif
            if (pass_uf >= pass_max || unit->du_SplitWinUf >= win_max) {
                /* Over budget: leave it due for a later pass. */
                if (unit->du_SplitDeferred++ == 0)
                    DBGF("int: split budget reached - polls deferred (pass"
                         " %ld uf, window %ld uf)\n", pass_uf,
                         unit->du_SplitWinUf);
                continue;
            }
            t0 = dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP;
            attempt_split(unit, s, ch, now);    /* runs to completion */
            npolls++;
            dt = dwc2_uf_since(dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP,
                               t0);
            if (dt > 64)
                dt = 64;                /* a stalled task, not a split */
            pass_uf += dt;
            unit->du_SplitWinUf += dt;
        } else {
            attempt_start(unit, s, ch, now);
        }
        unit->du_IntNext = (idx + 1) % DWC2_INT_SLOTS;
    }
#ifdef SPLIT_BATCHED
    if (nb) {
        run_batch(unit, batch, nb, now);
        npolls += nb;
    }
#endif
    if (npolls)
        unit->du_SpxPerPass[npolls > 4 ? 4 : npolls]++;
}

/*
 * How long the task may sleep before the scheduler needs it: until the
 * earliest due request, or an in-flight attempt's watchdog (its halt wakes us
 * through the interrupt); 1ms for an attempt whose halt raises no interrupt.
 * -1 when nothing is pending at all.
 */
LONG dwc2_intr_next_wake(struct DWC2Unit *unit)
{
    ULONG now, i;
    LONG best = -1;
    int ch;

    now = dwc2_now_ms(unit);

    /*
     * An attempt in flight. In interrupt mode its halt raises an interrupt
     * that wakes the task, so no timer is needed for it - only the watchdog
     * that stops an attempt which never halts. A 1ms wake here would cost a
     * whole extra service pass per poll: the halt has usually been collected
     * by then, and the timer would wake the task for nothing (about three
     * passes per poll of an idle endpoint instead of two). Without interrupt
     * mode, or for an attempt started before it was on, the timer is the only
     * way to notice the halt, so look again in 1ms.
     */
    for (ch = DWC2_INT_FIRST_CH; ch < DWC2_INT_LAST_CH; ch++) {
        struct Dwc2IntSlot *s = unit->du_IntChan[ch];
        LONG d;

        if (!s)
            continue;
        if (!unit->du_IrqOn || !s->irq)
            return 1;
        d = (LONG)(s->started + ATTEMPT_MAX_MS + 1 - now);
        if (d < 1)
            d = 1;
        if (best < 0 || d < best)
            best = d;
    }

    for (i = 0; i < DWC2_INT_SLOTS; i++) {
        struct Dwc2IntSlot *s = &unit->du_IntSlot[i];
        LONG d;

        if (!s->io || s->ch != NO_CHAN)     /* in flight: handled above */
            continue;
        d = (LONG)(s->due - now);
        if (d < 1)
            d = 1;
        if (best < 0 || d < best)
            best = d;
    }
    return best;
}

/*
 * Time the sleep before a split batch from the USB frame counter, so the batch
 * starts just before the start-split slots (microframes 0-3) by design.
 *
 * Why it matters (measured): timer wakes are LOCKED to the USB
 * frame. The task computes its sleep right after a batch, which ends at a
 * fixed point in the frame, and sleeps whole milliseconds = whole frames, so
 * it wakes at the same point every time. Where that is depends on the cost of
 * each pass: with GetSysTime it locked at microframes 5-7 (slots just ahead),
 * with the cheaper Pi timer clock at 3-5 (slots just gone, ~4 uf of spinning
 * per batch). Aiming the wake removes the dependence on luck.
 *
 * FRAME_WAKE_UF is where the sleep is AIMED, ahead of where the batch starts:
 * timer.device delivers late. Measured with the Pi-timer clock: aimed at 4
 * the batch began in 5, at 5 in 6, at 6 in 7 - just before the next frame's
 * slots. With 6: slot wait per 4000 polls 15000 -> ~400 uf, split share
 * 14% -> 6%, give-ups unchanged. A poll already due is aimed too, at the next
 * such boundary.
 *
 * Returns microseconds to sleep, or -1 to leave the ms wake in charge: audio
 * playing (no batching), an attempt in flight, or a non-split endpoint due
 * before the aligned wake.
 */
#define FRAME_WAKE_UF   6

LONG dwc2_intr_wake_us(struct DWC2Unit *unit)
{
    ULONG now, i, due = 0, other = 0, hf, uf, rem_us, t, j, us;
    BOOL  any = FALSE, any_other = FALSE;
    int   ch;

    if (unit->du_IsoActive || !unit->du_Regs)
        return (unit->du_FwWhy[0]++, -1);
    for (ch = DWC2_INT_FIRST_CH; ch < DWC2_INT_LAST_CH; ch++)
        if (unit->du_IntChan[ch])
            return (unit->du_FwWhy[1]++, -1);

    now = dwc2_now_ms(unit);
    for (i = 0; i < DWC2_INT_SLOTS; i++) {
        struct Dwc2IntSlot *s = &unit->du_IntSlot[i];

        if (!s->io)
            continue;
        if (!dwc2_needs_split(unit, s->io)) {
            if (!any_other || (LONG)(s->due - other) < 0)
                other = s->due;
            any_other = TRUE;
            continue;
        }
        if (!any || (LONG)(s->due - due) < 0)
            due = s->due;
        any = TRUE;
    }
    if (!any)
        return (unit->du_FwWhy[2]++, -1);

    /* Microframe boundaries come rem_us, rem_us + 125, ... from now, and
     * boundary j starts microframe (uf + j) & 7. Take the first one at or
     * after the due time (t is an upper bound: `now` is a whole ms) that
     * starts FRAME_WAKE_UF - at most seven more. */
    hf = dwc2_rd(unit->du_Regs, HFNUM);
    uf = hf & 7;
    rem_us = ((hf >> HFNUM_FRREM_SHIFT) & 0xFFFF) / 60;
    /* A poll already due (the second batch of a tick, after the first filled
     * the slots) is aimed too, at the next boundary: at most a frame away,
     * where a plain sleep would be a whole ms and land at the locked phase. */
    t = ((LONG)(due - now) > 0) ? (due - now) * 1000 : 0;
    j = (t > rem_us) ? (t - rem_us + 124) / 125 + 1 : 1;
    j += (FRAME_WAKE_UF - (uf + j)) & 7;        /* closed form: no loop */
    us = rem_us + (j - 1) * 125;
    if (any_other && (LONG)(other - now) * 1000 < (LONG)us)
        return (unit->du_FwWhy[3]++, -1);
    unit->du_FrameWakes++;
    return (LONG)us;
}

/*
 * Retire requests AbortIO has marked (all of them when `all`, for CMD_FLUSH
 * and unit shutdown). A request mid-attempt has its channel stopped first,
 * so the controller is never still writing into a buffer we have handed back.
 */
void dwc2_intr_abort(struct DWC2Unit *unit, BOOL all)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2ChanResult res;
    ULONG i;

    for (i = 0; i < DWC2_INT_SLOTS; i++) {
        struct Dwc2IntSlot *s = &unit->du_IntSlot[i];
        BOOL marked;

        if (!s->io)
            continue;

        Disable();
        marked = (s->io->iouh_Req.io_Flags & DWC2_IOF_ABORT) ? TRUE : FALSE;
        Enable();

        if (!marked && !all)
            continue;

        if (s->ch != NO_CHAN) {
            dwc2_chan_stop(unit, s->ch, &res);
            attempt_end(unit, s, &res);
        }
        s->io->iouh_Actual = 0;
        intr_done(unit, s, IOERR_ABORTED, 0);
    }
}

void dwc2_intr_init(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_INT_SLOTS; i++)
        slot_free(&unit->du_IntSlot[i]);
}

