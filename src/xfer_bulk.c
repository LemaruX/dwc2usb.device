/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * xfer_bulk.c - bulk transfers, and the per-endpoint data toggles.
 *
 * DATA TOGGLES are what makes two bulk devices work at once. Keeping ONE
 * toggle for the whole bus, and clearing it for every pipe whenever any
 * endpoint's halt was cleared, is the classic way to break this. Here every
 * (address, endpoint, direction) has its own bit in du_Toggle, and the only
 * things that change a bit are:
 *   - a transfer on that very endpoint (the core reports the next PID),
 *   - CLEAR_FEATURE(ENDPOINT_HALT) on that endpoint (clears that one bit),
 *   - SET_ADDRESS / SET_CONFIGURATION on that device (clears its 32 bits),
 * which is what the USB spec and the Poseidon HCD autodoc require. Those
 * three control requests are snooped in xfer_ctrl.c.
 *
 * ASYNCHRONOUS, like the interrupt scheduler and for the same reason. A bulk
 * transfer is not a loop: the request gets a slot, and each pass of the task
 * loop starts ONE chunk on a free bulk channel and returns. When that chunk
 * halts, the next pass collects it and either finishes the request or starts
 * the following chunk. Between any two chunks every other device is serviced.
 *
 * That matters in two ways a synchronous engine cannot manage:
 *   - a long file copy does not stall mouse and keyboard polling;
 *   - a class that posts a bulk IN which may wait indefinitely (network,
 *     serial, Bluetooth, MIDI) does not freeze the whole driver. In
 *     buffer-DMA mode the core retries a non-periodic NAK itself, so such a
 *     channel simply never halts; it holds its channel, not the task, and is
 *     cut off only when UHFF_NAKTIMEOUT says so.
 *
 * Split transfers (a full-speed device behind a high-speed hub) are the one
 * exception: the two halves of a split are microframes apart, far finer than
 * the task's tick, so they run to completion here - but only a bounded batch
 * of packets per pass, so the task still comes up for air.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

#define XACT_RETRIES        3
#define SPLIT_BATCH         8       /* split packets per service pass */

/*
 * How long one chunk may hold a channel before it is stopped and the slot
 * goes back in the queue. This is what stops an endpoint that is simply
 * waiting for traffic - a network or serial adapter, whose channel the core
 * NAK-retries in hardware and therefore never halts - from owning a bulk
 * channel indefinitely. Progress and the data toggle are preserved across
 * the slice, so the transfer just resumes where the bus got to.
 *
 * Well above the time a full chunk takes - under 10ms at high speed (511
 * packets of 512 bytes), about 35ms at full speed (511 of 64) - so transfers
 * that are making progress never see it.
 */
#define CHUNK_SLICE_MS      100

#define NO_CHAN             0xFF

/* Transfers are logged in full only this many times, then only on error, so
 * the ring buffer still holds something useful after a long file copy. */
#define BULK_LOG_FIRST      24

/* ------------------------------------------------------------------ */
/* Data toggles                                                        */
/* ------------------------------------------------------------------ */

static ULONG toggle_bit(UBYTE ep, BOOL dir_in)
{
    return 1UL << ((ep & 0x0F) | (dir_in ? 0x10 : 0));
}

/* Shared with the interrupt scheduler: an endpoint's toggle is the same
 * state whichever engine drives it. */
BOOL dwc2_toggle_get(struct DWC2Unit *unit, UBYTE addr, UBYTE ep, BOOL dir_in)
{
    return (unit->du_Toggle[addr & 0x7F] & toggle_bit(ep, dir_in)) ? TRUE : FALSE;
}

void dwc2_toggle_set(struct DWC2Unit *unit, UBYTE addr, UBYTE ep, BOOL dir_in,
                     BOOL data1)
{
    if (data1)
        unit->du_Toggle[addr & 0x7F] |= toggle_bit(ep, dir_in);
    else
        unit->du_Toggle[addr & 0x7F] &= ~toggle_bit(ep, dir_in);
}

void dwc2_toggle_clear_dev(struct DWC2Unit *unit, UBYTE addr)
{
    unit->du_Toggle[addr & 0x7F] = 0;
}

/* wIndex of CLEAR_FEATURE(ENDPOINT_HALT) is an endpoint address: number in
 * the low nibble, direction in bit 7. */
void dwc2_toggle_clear_ep(struct DWC2Unit *unit, UBYTE addr, UWORD windex)
{
    dwc2_toggle_set(unit, addr, (UBYTE)(windex & 0x0F),
                    (windex & 0x80) ? TRUE : FALSE, FALSE);
}

/* ------------------------------------------------------------------ */
/* Slots                                                               */
/* ------------------------------------------------------------------ */

static UBYTE *chan_buf(struct DWC2Unit *unit, int ch)
{
    return unit->du_BulkBuf + (ch - DWC2_BULK_FIRST_CH) * DWC2_BULK_SIZE;
}

static void slot_free(struct Dwc2BulkSlot *s)
{
    s->io = NULL;
    s->ch = NO_CHAN;
}

static BOOL slot_dir_in(struct Dwc2BulkSlot *s)
{
    return (s->io->iouh_Dir == UHDIR_IN) ? TRUE : FALSE;
}

static ULONG bulk_hcchar(struct IOUsbHWReq *io)
{
    ULONG hcchar = ((ULONG)io->iouh_MaxPktSize & HCCHAR_MPS_MASK) |
                   ((ULONG)io->iouh_Endpoint << HCCHAR_EPNUM_SHIFT) |
                   HCCHAR_EPTYPE_BULK | HCCHAR_MULTICNT_1 |
                   ((ULONG)io->iouh_DevAddr << HCCHAR_DEVADDR_SHIFT) |
                   (io->iouh_Dir == UHDIR_IN ? HCCHAR_EPDIR_IN : 0);
    if (io->iouh_Flags & UHFF_LOWSPEED)
        hcchar |= HCCHAR_LSDEV;
    return hcchar;
}

static void bulk_done(struct DWC2Unit *unit, struct Dwc2BulkSlot *s, BYTE err,
                      ULONG hcint, ULONG hctsiz)
{
    struct IOUsbHWReq *io = s->io;
    BOOL dir_in = slot_dir_in(s);

    io->iouh_Actual = s->done;

    /* A short IN is only an error if the caller did not allow it. Measured
     * against what was asked for, never against the buffer size. */
    if (!err && dir_in && s->done < io->iouh_Length &&
        !(io->iouh_Flags & UHFF_ALLOWRUNTPKTS))
        err = UHIOERR_RUNTPACKET;

    if (err)
        io->iouh_ExtError = (UWORD)(hcint & 0xFFFF);

    if (err || unit->du_BulkLogged < BULK_LOG_FIRST) {
        if (unit->du_BulkLogged < BULK_LOG_FIRST)
            unit->du_BulkLogged++;
        DBGF("bulk addr=%ld ep=%ld %s len=%ld fl=%04lx -> err=%ld act=%ld"
             " hcint=%08lx hctsiz=%08lx tgl=%ld\n",
             (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint,
             (ULONG)(dir_in ? "IN " : "OUT"), io->iouh_Length,
             (ULONG)io->iouh_Flags, (LONG)err, s->done, hcint, hctsiz,
             (LONG)dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                                   (UBYTE)io->iouh_Endpoint, dir_in));
    }

    unit->du_BulkBytes += s->done;
    slot_free(s);
    dwc2_finish(io, err);
}

/* ------------------------------------------------------------------ */
/* Submission                                                          */
/* ------------------------------------------------------------------ */

void dwc2_bulk_submit(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2BulkSlot *s = NULL;
    UBYTE addr = (UBYTE)io->iouh_DevAddr;
    UBYTE ep   = (UBYTE)io->iouh_Endpoint;
    ULONG mps  = io->iouh_MaxPktSize;
    BOOL  nakto;
    ULONG i;

    io->iouh_Actual = 0;

    if (!unit->du_Regs) {
        dwc2_finish(io, UHIOERR_USBOFFLINE);
        return;
    }
    if (!unit->du_BulkBuf) {
        dwc2_finish(io, UHIOERR_OUTOFMEMORY);
        return;
    }
    if (dwc2_ls_behind_fs_hub(unit, io)) {
        DBGF("bulk addr=%ld: low-speed device behind a full-speed hub is not"
             " supported (needs PRE)\n", (LONG)addr);
        dwc2_finish(io, UHIOERR_HOSTERROR);
        return;
    }
    if (mps == 0 || mps > 512 || addr == 0 || addr > 127 ||
        ep == 0 || ep > 15 || (io->iouh_Length && !io->iouh_Data) ||
        (io->iouh_Dir != UHDIR_IN && io->iouh_Dir != UHDIR_OUT)) {
        dwc2_finish(io, UHIOERR_BADPARAMS);
        return;
    }

    for (i = 0; i < DWC2_BULK_SLOTS; i++)
        if (!unit->du_BulkSlot[i].io) {
            s = &unit->du_BulkSlot[i];
            break;
        }
    if (!s) {
        DBGF("bulk: all %ld slots busy\n", (LONG)DWC2_BULK_SLOTS);
        dwc2_finish(io, UHIOERR_HOSTERROR);
        return;
    }

    /*
     * Without UHFF_NAKTIMEOUT a NAK must never become an error: the request
     * stays pending until the device answers or the caller aborts it. That is
     * the ABI, and it is safe to honour now that a waiting transfer occupies
     * only a slot and a time-sliced channel rather than the whole task.
     */
    nakto = (io->iouh_Flags & UHFF_NAKTIMEOUT) && io->iouh_NakTimeout;

    s->io    = io;
    s->ch    = NO_CHAN;
    s->done  = 0;
    s->chunk = 0;
    s->errs  = 0;
    s->in_zlp = FALSE;
    s->has_deadline = nakto;
    s->deadline = dwc2_now_ms(unit) + (nakto ? io->iouh_NakTimeout : 0);

    /* Per the HCD ABI an OUT whose length is an exact multiple of the packet
     * size is terminated with a zero-length packet unless the caller said
     * not to. A zero-length OUT is itself that one packet. */
    unit->du_BulkReqs++;
    s->zlp_owed = (io->iouh_Dir == UHDIR_OUT) &&
                  !(io->iouh_Flags & UHFF_NOSHORTPKT) &&
                  (io->iouh_Length % mps) == 0;
}

/* ------------------------------------------------------------------ */
/* Split transfers: synchronous, but a bounded batch per pass          */
/* ------------------------------------------------------------------ */

/*
 * One split packet through this channel's bounce buffer. The endpoint's
 * toggle is advanced here on success only, not read back from HCTSIZ.
 */
static BYTE split_packet(struct DWC2Unit *unit, struct Dwc2BulkSlot *s, int ch,
                         ULONG n, ULONG deadline, ULONG *got,
                         struct Dwc2ChanResult *res)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = slot_dir_in(s);
    ULONG mps    = io->iouh_MaxPktSize & HCCHAR_MPS_MASK;
    UBYTE *buf   = chan_buf(unit, ch);
    ULONG xfer   = dir_in ? mps : n;    /* a split IN reserves a full packet */
    ULONG flags  = dir_in ? 0 : DMA_ReadFromRAM;
    ULONG maplen = xfer ? xfer : 4;
    BOOL  data1  = dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                                   (UBYTE)io->iouh_Endpoint, dir_in);
    APTR  phys;
    BYTE  err;

    if (!dir_in && n)
        dwc2_copy(unit, buf, (UBYTE *)io->iouh_Data + s->done, n);

    phys = CachePreDMA(buf, &maplen, flags);
    err = dwc2_split_retry(unit, ch, io, bulk_hcchar(io), dir_in,
                           xfer | (1UL << HCTSIZ_PKTCNT_SHIFT) |
                           (data1 ? HCTSIZ_PID_DATA1 : HCTSIZ_PID_DATA0),
                           dwc2_dma_bus(unit, phys), deadline, res);
    maplen = xfer ? xfer : 4;
    CachePostDMA(buf, &maplen, flags);

    if (err) {
        *got = 0;
        return err;
    }

    dwc2_toggle_set(unit, (UBYTE)io->iouh_DevAddr, (UBYTE)io->iouh_Endpoint,
                    dir_in, !data1);
    *got = dir_in ? xfer - (res->hctsiz & HCTSIZ_XFERSIZE_MASK) : n;
    return 0;
}

/*
 * Move a split transfer along by at most SPLIT_BATCH packets. Returns TRUE if
 * the request finished (and was replied to).
 */
static BOOL split_batch(struct DWC2Unit *unit, struct Dwc2BulkSlot *s, int ch)
{
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = slot_dir_in(s);
    ULONG mps = io->iouh_MaxPktSize & HCCHAR_MPS_MASK;
    ULONG len = io->iouh_Length;
    struct Dwc2ChanResult res;
    ULONG got, i;
    BYTE  err;

    /*
     * With no NAK timeout of its own, a packet is given only this pass's
     * slice: dwc2_split_retry reports NAKTIMEOUT when the deadline passes,
     * which here means "still nothing - come back next pass", not an error.
     */
    ULONG deadline = s->has_deadline ? s->deadline
                                     : dwc2_now_ms(unit) + CHUNK_SLICE_MS;

    res.hcint = 0;
    res.hctsiz = 0;

    for (i = 0; i < SPLIT_BATCH; i++) {
        if (s->done >= len) {
            if (!s->zlp_owed) {
                bulk_done(unit, s, 0, res.hcint, res.hctsiz);
                return TRUE;
            }
            err = split_packet(unit, s, ch, 0, deadline, &got, &res);
            if (err == UHIOERR_NAKTIMEOUT && !s->has_deadline)
                return FALSE;
            s->zlp_owed = FALSE;
            bulk_done(unit, s, err, res.hcint, res.hctsiz);
            return TRUE;
        }

        {
            ULONG n = len - s->done;

            if (n > mps)
                n = mps;

            err = split_packet(unit, s, ch, n, deadline, &got, &res);
            if (err == UHIOERR_NAKTIMEOUT && !s->has_deadline)
                return FALSE;
            if (err) {
                if (dwc2_tt_error(err))     /* see dwc2_tt_clear */
                    dwc2_tt_clear(unit, io, FALSE, dir_in);
                bulk_done(unit, s, err, res.hcint, res.hctsiz);
                return TRUE;
            }

            if (dir_in) {
                if (got > n)
                    got = n;
                dwc2_copy(unit, (UBYTE *)io->iouh_Data + s->done, chan_buf(unit, ch), got);
                s->done += got;
                if (got < mps) {
                    /* Short packet: the device has said it is done. */
                    s->zlp_owed = FALSE;
                    bulk_done(unit, s, 0, res.hcint, res.hctsiz);
                    return TRUE;
                }
            } else {
                s->done += n;
            }
        }
    }

    return FALSE;                   /* more to do on a later pass */
}

/* ------------------------------------------------------------------ */
/* Direct transfers: one chunk per pass, asynchronously                */
/* ------------------------------------------------------------------ */

/* Start one chunk of slot `s` on channel `ch`. */
/*
 * How OUT chunks went out: straight from the caller's buffer, or copied
 * through ours. Logged every BULK_OUT_EVERY chunks, so a log from any run
 * shows whether the no-copy path was actually in use.
 */
#define BULK_OUT_EVERY  4096

static void note_out(struct DWC2Unit *unit)
{
    if ((unit->du_BulkDirect + unit->du_BulkCopied) % BULK_OUT_EVERY == 0)
        DBGF("bulk OUT chunks: %ld direct, %ld copied\n",
             unit->du_BulkDirect, unit->du_BulkCopied);
}

static void chunk_start(struct DWC2Unit *unit, struct Dwc2BulkSlot *s, int ch,
                        ULONG now)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = slot_dir_in(s);
    ULONG mps = io->iouh_MaxPktSize & HCCHAR_MPS_MASK;
    UBYTE *buf = chan_buf(unit, ch);
    ULONG chunk_max, n, xfer, pkts, pid, maplen;
    APTR  phys;

    /* A chunk is a whole number of packets, so only the transfer's very last
     * packet can ever be short. */
    chunk_max = DWC2_BULK_SIZE - (DWC2_BULK_SIZE % mps);
    /* HCTSIZ.PktCnt is 10 bits: 1023 packets at most, or the count spills
     * into the PID field. A full-speed device with small packets reaches that
     * well inside one buffer (64K of 16-byte packets is 4096). Cap at 511
     * packets, the safe maximum for this core. HCTSIZ.XferSize is 19 bits,
     * so a chunk must also stay under 512K; 511 high-speed packets already
     * do, but the cap is kept explicit should either limit ever change. */
    if (chunk_max > 511 * mps)
        chunk_max = 511 * mps;
    if (chunk_max > HCTSIZ_XFERSIZE_MASK)
        chunk_max = HCTSIZ_XFERSIZE_MASK - (HCTSIZ_XFERSIZE_MASK % mps);

    if (s->done >= io->iouh_Length) {
        n = 0;                      /* the terminating zero-length packet */
        s->in_zlp = TRUE;
    } else {
        n = io->iouh_Length - s->done;
        if (n > chunk_max)
            n = chunk_max;
        s->in_zlp = FALSE;
    }

    /* An IN reserves whole packets: the device decides where to stop. */
    xfer = dir_in ? ((n + mps - 1) / mps) * mps : n;
    pkts = xfer ? (xfer + mps - 1) / mps : 1;   /* a ZLP is one packet */
    pid  = dwc2_toggle_get(unit, (UBYTE)io->iouh_DevAddr,
                           (UBYTE)io->iouh_Endpoint, dir_in)
           ? HCTSIZ_PID_DATA1 : HCTSIZ_PID_DATA0;

    s->chunk   = n;
    s->xfer    = xfer;
    s->pkts    = pkts;
    s->started = now;
    s->ch      = (UBYTE)ch;
    s->direct  = FALSE;
    unit->du_BulkChan[ch] = s;
    unit->du_BulkChunks++;

    /*
     * An OUT chunk goes straight from the caller's buffer when the controller
     * can reach it: in Pi RAM and 4-byte aligned (HCDMA needs a DWORD
     * address; anything else is bounced). That saves the copy.
     *
     * TWO EMU68 1.0.7 TRAPS. Its
     * 68040.library (1.3, 04/11/22, git:7a18c81) implements CachePreDMA as
     * "cpush.l every 32 bytes from the start", and Emu68's CPUSHL cleans the
     * 64-byte ARM line containing the address - so for a range that does not
     * start on a line, the LAST line is never pushed and the device reads
     * stale RAM there (massstorage's CBW at ...E3C went out with stale
     * fields; the stick STALLed everything). So the range handed to
     * CachePreDMA is rounded DOWN to the line: from an aligned start every
     * line is visited, on old and new libraries alike, and pushing a
     * neighbour's line only writes it back.
     * And its CachePostDMA ignores the direction flag and always
     * INVALIDATES - on a caller's buffer that would discard whatever its
     * neighbours had written since. A buffer the device only read needs no
     * post-DMA work, so a direct chunk never gets CachePostDMA (chunk_end).
     *
     * IN chunks always use the bounce buffer: invalidating the cache over a
     * caller's buffer that does not own whole lines would lose data too.
     */
    if (!dir_in && n) {
        UBYTE *src = (UBYTE *)io->iouh_Data + s->done;

#ifndef DWC2_BULK_ALWAYS_COPY
        if (!((ULONG)src & 3) && dwc2_dma_reachable(unit->du_Dev, src, n)) {
            ULONG off = (ULONG)src & 63;
            APTR  base = (APTR)((ULONG)src - off);

            maplen = n + off;
            phys = CachePreDMA(base, &maplen, DMA_ReadFromRAM);
            if (maplen >= n + off) {
                s->direct = TRUE;
                if (unit->du_BulkDirect++ == 0)
                    DBGF("bulk: OUT straight from the caller (%08lx)\n",
                         (ULONG)src);
                note_out(unit);
                dwc2_chan_start(unit, ch, bulk_hcchar(io),
                                xfer | (pkts << HCTSIZ_PKTCNT_SHIFT) | pid,
                                dwc2_dma_bus(unit, phys) + off);
                return;
            }
            /* Not one contiguous run as the DMA sees it: copy instead. */
        }
#endif
        dwc2_copy(unit, buf, src, n);
        unit->du_BulkCopied++;
        note_out(unit);
    }

    maplen = xfer ? xfer : 4;
    phys = CachePreDMA(buf, &maplen, dir_in ? 0 : DMA_ReadFromRAM);
    dwc2_chan_start(unit, ch, bulk_hcchar(io),
                    xfer | (pkts << HCTSIZ_PKTCNT_SHIFT) | pid,
                    dwc2_dma_bus(unit, phys));
}

/* Release the chunk's channel, doing the post-DMA cache work and carrying the
 * toggle forward from the PID the core says it expects next - so a transfer
 * that fails halfway still leaves the toggle in step with the device. */
static void chunk_end(struct DWC2Unit *unit, struct Dwc2BulkSlot *s,
                      struct Dwc2ChanResult *res)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    BOOL  dir_in = slot_dir_in(s);
    UBYTE *buf = chan_buf(unit, s->ch);
    ULONG maplen = s->xfer ? s->xfer : 4;

    /* Not for a direct chunk: see chunk_start - the device only read the
     * caller's buffer, and Emu68 1.0.7's CachePostDMA would invalidate it. */
    if (!s->direct)
        CachePostDMA(buf, &maplen, dir_in ? 0 : DMA_ReadFromRAM);

    dwc2_toggle_set(unit, (UBYTE)s->io->iouh_DevAddr,
                    (UBYTE)s->io->iouh_Endpoint, dir_in,
                    (res->hctsiz & HCTSIZ_PID_MASK) != HCTSIZ_PID_DATA0);

    unit->du_BulkChan[s->ch] = NULL;
    s->ch = NO_CHAN;
}

/* How many caller bytes a finished chunk actually moved. */
static ULONG chunk_moved(struct Dwc2BulkSlot *s, struct Dwc2ChanResult *res)
{
    ULONG moved, left;

    if (slot_dir_in(s)) {
        /* IN: the residual is what the device did not send. */
        moved = s->xfer - (res->hctsiz & HCTSIZ_XFERSIZE_MASK);
    } else if (res->hcint & HCINT_XFERCOMP) {
        moved = s->chunk;
    } else {
        /* OUT: the core does not decrement XferSize (seen on hardware), so
         * count the packets it no longer has to send. */
        ULONG mps = s->io->iouh_MaxPktSize & HCCHAR_MPS_MASK;

        left = (res->hctsiz & HCTSIZ_PKTCNT_MASK) >> HCTSIZ_PKTCNT_SHIFT;
        moved = (left < s->pkts) ? (s->pkts - left) * mps : 0;
    }

    return (moved > s->chunk) ? s->chunk : moved;
}

/*
 * Take a finished chunk off its channel and bank what it moved.
 *
 * The order matters: chunk_end() does the CachePostDMA that makes what the
 * controller wrote visible to the CPU, so the copy MUST come after it.
 * Copying first returns stale cached bytes - which shows up as a mass-storage
 * status block full of the previous transfer's data. Every path that ends a
 * chunk goes through here so the two can never drift apart again.
 */
static ULONG chunk_collect(struct DWC2Unit *unit, struct Dwc2BulkSlot *s,
                           struct Dwc2ChanResult *res)
{
    BOOL  dir_in = slot_dir_in(s);
    UBYTE *buf = chan_buf(unit, s->ch);
    ULONG moved = chunk_moved(s, res);

    chunk_end(unit, s, res);

    if (dir_in && moved)
        dwc2_copy(unit, (UBYTE *)s->io->iouh_Data + s->done, buf, moved);
    s->done += moved;
    return moved;
}

/* A bulk channel has halted: decide what that chunk meant. */
static void chunk_result(struct DWC2Unit *unit, struct Dwc2BulkSlot *s,
                         struct Dwc2ChanResult *res)
{
    struct IOUsbHWReq *io = s->io;
    BOOL  dir_in = slot_dir_in(s);
    ULONG hcint = res->hcint;
    BOOL  was_zlp = s->in_zlp;
    ULONG moved = chunk_collect(unit, s, res);

    if (hcint & HCINT_XFERCOMP) {
        s->errs = 0;

        if (was_zlp) {                      /* the terminating packet went */
            s->zlp_owed = FALSE;
            bulk_done(unit, s, 0, hcint, res->hctsiz);
            return;
        }
        /* A short IN packet ends the transfer wherever it falls. */
        if (dir_in && moved < s->xfer) {
            s->zlp_owed = FALSE;
            bulk_done(unit, s, 0, hcint, res->hctsiz);
            return;
        }
        if (s->done >= io->iouh_Length && !s->zlp_owed) {
            bulk_done(unit, s, 0, hcint, res->hctsiz);
            return;
        }
        return;                             /* next chunk on a later pass */
    }

    if (hcint & HCINT_STALL)  { bulk_done(unit, s, UHIOERR_STALL, hcint, res->hctsiz);     return; }
    if (hcint & HCINT_BBLERR) { bulk_done(unit, s, UHIOERR_BABBLE, hcint, res->hctsiz);    return; }
    if (hcint & HCINT_AHBERR) { bulk_done(unit, s, UHIOERR_HOSTERROR, hcint, res->hctsiz); return; }
    /* A toggle error on an IN is the device sending again a packet whose
     * ACK it missed; the core drops the copy. It is not a reason to fail the
     * transfer (Synopsys programming model, bulk/control IN in DMA mode). */
    if ((hcint & HCINT_DATATGLERR) && !dir_in) {
        bulk_done(unit, s, UHIOERR_HOSTERROR, hcint, res->hctsiz);
        return;
    }

    if (hcint & HCINT_XACTERR) {
        /* CRC, bit stuffing or no handshake. Resume from where the bus
         * actually got to; the toggle already reflects it.
         *
         * The core sets ACK and NAK in HCINT even while they are masked. If
         * either is set beside the error, the device answered during this
         * chunk, so the errors are not consecutive: the count starts again
         * at one (Synopsys programming model, bulk/control in DMA mode). On
         * an IN a toggle error counts the same way. */
        if (hcint & (HCINT_ACK | HCINT_NAK |
                     (dir_in ? HCINT_DATATGLERR : 0))) {
            s->errs = 0;
            dwc2_xact_restart(unit, "bulk", hcint);
        }
        if (++s->errs >= XACT_RETRIES) {
            bulk_done(unit, s, UHIOERR_CRCERROR, hcint, res->hctsiz);
            return;
        }
        return;
    }

    /*
     * Anything else: a bare halt with no status bits at all. The important
     * case is a channel started against a port that has gone away - the core
     * halts it immediately, every time, reporting nothing. Retrying that for
     * ever would hang the machine: the task would spin at priority 20
     * starting chunks that halt instantly, never sleeping, starving
     * Intuition and the network with it.
     *
     * So a halt that moved nothing and said nothing counts as an error. One
     * that DID move data is just a chunk boundary and resets the count.
     */
    if (moved) {
        s->errs = 0;
        return;
    }
    if (++s->errs >= XACT_RETRIES) {
        bulk_done(unit, s,
                  unit->du_Regs ? UHIOERR_HOSTERROR : UHIOERR_USBOFFLINE,
                  hcint, res->hctsiz);
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Service                                                             */
/* ------------------------------------------------------------------ */

/*
 * Called from the task loop on every wake-up: collect finished chunks, then
 * start chunks for slots that do not have one in flight.
 */
void dwc2_bulk_service(struct DWC2Unit *unit)
{
    struct Dwc2ChanResult res;
    ULONG now, i;
    int ch;

    if (!unit->du_Regs || !unit->du_BulkBuf)
        return;

    now = dwc2_now_ms(unit);

    /* 1. Chunks in flight. */
    for (ch = DWC2_BULK_FIRST_CH; ch < DWC2_INT_FIRST_CH; ch++) {
        struct Dwc2BulkSlot *s = unit->du_BulkChan[ch];

        if (!s)
            continue;

        if (dwc2_chan_halted(unit, ch)) {
            dwc2_chan_collect(unit, ch, &res);
            chunk_result(unit, s, &res);
            continue;
        }

        /*
         * Still running. In buffer-DMA mode the core retries a NAKed
         * non-periodic transaction by itself, so an endpoint with nothing to
         * say never halts at all.
         */
        if (s->has_deadline && (LONG)(now - s->deadline) >= 0) {
            dwc2_chan_stop(unit, s->ch, &res);
            if (dwc2_chan_raced(unit, s->ch, &res, HCINT_XFERCOMP | HCINT_ERROR_MASK)) {
                /* It finished as we stopped it: judge it as a halt. If that
                 * leaves the transfer unfinished, the queue loop below times
                 * it out on this same pass. */
                chunk_result(unit, s, &res);
                continue;
            }
            chunk_collect(unit, s, &res);
            bulk_done(unit, s,
                      (res.hcint & HCINT_NAK) ? UHIOERR_NAKTIMEOUT
                                              : UHIOERR_TIMEOUT,
                      res.hcint, res.hctsiz);
            continue;
        }

        /* Its slice is up: take the channel back and requeue the slot, so a
         * transfer that is only waiting cannot own a channel for ever. What
         * the bus managed is kept, and so is the toggle. */
        if ((LONG)(now - s->started) > CHUNK_SLICE_MS) {
            dwc2_chan_stop(unit, s->ch, &res);
            /* A chunk that completed as we stopped it may have ENDED the
             * transfer (a short IN, the zero-length packet): banking it as
             * mere progress would start another chunk and read the next
             * transfer's data into this request. */
            if (dwc2_chan_raced(unit, s->ch, &res, HCINT_XFERCOMP | HCINT_ERROR_MASK))
                chunk_result(unit, s, &res);
            else
                chunk_collect(unit, s, &res);
        }
    }

    /*
     * 2. Slots wanting a channel. As in the periodic engine, nothing may be
     * started while the port is down - a channel against a dead port halts
     * instantly reporting nothing, and the split path spins against hardware
     * that will never answer. Requests with a deadline still time out
     * normally; the rest wait for the port to come back or to be aborted.
     *
     * "Still time out" has to be done HERE, before returning: the deadline
     * check in the loop below is never reached while the port is down. A
     * stick that vanishes just as massstorage sends its first command would
     * leave that command waiting for ever, despite its 5s NAK timeout, so the
     * class could never exit and hub.class would wait on it - the port would
     * never be re-enumerated.
     *
     * And waiting for the deadline is still too slow: every device behind a
     * root port that has lost its connection or been disabled is GONE, so
     * nothing queued for it can ever complete. Pulling a hub with a stick on
     * it would leave massstorage's command waiting out its 30s timeout, and
     * hub.class would not see a device plugged in meanwhile until it did. So
     * every queued transfer fails at once with UHIOERR_USBOFFLINE, as control
     * transfers do. A suspended port keeps its enable bit, so it is not
     * caught by this.
     */
    if (!dwc2_port_usable(unit)) {
        for (i = 0; i < DWC2_BULK_SLOTS; i++) {
            struct Dwc2BulkSlot *s = &unit->du_BulkSlot[i];

            if (s->io && s->ch == NO_CHAN)
                bulk_done(unit, s, UHIOERR_USBOFFLINE, 0, 0);
        }
        return;
    }

    /* Round-robin from where the last pass stopped so one endpoint can never
     * keep another off the channels. */
    for (i = 0; i < DWC2_BULK_SLOTS; i++) {
        ULONG idx = (unit->du_BulkNext + i) % DWC2_BULK_SLOTS;
        struct Dwc2BulkSlot *s = &unit->du_BulkSlot[idx];

        if (!s->io || s->ch != NO_CHAN)
            continue;

        if (s->has_deadline && (LONG)(now - s->deadline) >= 0) {
            bulk_done(unit, s,
                      (s->io->iouh_Flags & UHFF_NAKTIMEOUT) ? UHIOERR_NAKTIMEOUT
                                                            : UHIOERR_TIMEOUT,
                      0, 0);
            continue;
        }

        for (ch = DWC2_BULK_FIRST_CH; ch < DWC2_INT_FIRST_CH; ch++)
            if (!unit->du_BulkChan[ch])
                break;
        if (ch == DWC2_INT_FIRST_CH)
            break;                          /* all busy; next pass */

        unit->du_BulkNext = (idx + 1) % DWC2_BULK_SLOTS;

        if (dwc2_needs_split(unit, s->io)) {
            /* Runs to completion, a bounded batch at a time. It never leaves
             * a channel in flight, so nothing is recorded in du_BulkChan. */
            split_batch(unit, s, ch);
        } else {
            chunk_start(unit, s, ch, now);
        }
    }
}

/*
 * How long the task may sleep before the bulk engine needs it.
 *
 * Zero only when a chunk could be STARTED right now, so that a file copy runs
 * back to back. With every chunk already in flight the answer is 1ms - long
 * enough not to spin, short enough to collect promptly if the channel-halt
 * interrupt is not enabled. A transfer that is merely waiting for a device to
 * have something to say must NOT return 0, or the task would spin at full
 * speed for as long as the device stays quiet.
 */
LONG dwc2_bulk_next_wake(struct DWC2Unit *unit)
{
    BOOL waiting = FALSE, free_chan = FALSE;
    ULONG i;
    int ch;

    /* With the port down nothing can be started, so a queued slot is not
     * work to do now: answering 0 would make the task spin (SPIN_YIELD caps
     * it, but it is still a busy loop for as long as the port stays down).
     * Wake for the poll interval instead; deadlines are checked then. */
    if (dwc2_port_usable(unit))
        for (ch = DWC2_BULK_FIRST_CH; ch < DWC2_INT_FIRST_CH; ch++)
            if (!unit->du_BulkChan[ch])
                free_chan = TRUE;

    for (i = 0; i < DWC2_BULK_SLOTS; i++) {
        struct Dwc2BulkSlot *s = &unit->du_BulkSlot[i];

        if (!s->io)
            continue;
        if (s->ch == NO_CHAN && free_chan)
            return 0;               /* a chunk can go on the bus now */
        waiting = TRUE;
    }

    if (!waiting)
        return -1;
    if (!dwc2_port_usable(unit))
        return 50;

    /*
     * Chunks are in flight with nothing startable. In interrupt mode the
     * channel-halt interrupt wakes us the moment one finishes, so the timer
     * is only a safety net and a 1ms floor here would cost a millisecond on
     * every chunk - about a third of the throughput of a large transfer.
     * Without interrupts the timer IS the mechanism, so it stays at 1ms.
     */
    return unit->du_IrqOn ? 10 : 1;
}

/*
 * Retire requests AbortIO has marked (all of them when `all`, for CMD_FLUSH
 * and unit shutdown). A request with a chunk in flight has its channel
 * stopped first, so the controller is never still writing into a buffer that
 * is about to be handed back.
 */
void dwc2_bulk_abort(struct DWC2Unit *unit, BOOL all)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2ChanResult res;
    ULONG i;

    for (i = 0; i < DWC2_BULK_SLOTS; i++) {
        struct Dwc2BulkSlot *s = &unit->du_BulkSlot[i];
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
            chunk_end(unit, s, &res);
        }
        s->done = 0;
        bulk_done(unit, s, IOERR_ABORTED, 0, 0);
    }
}

void dwc2_bulk_init(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_BULK_SLOTS; i++)
        slot_free(&unit->du_BulkSlot[i]);
}
