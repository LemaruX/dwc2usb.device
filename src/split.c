/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * split.c - split transactions: reaching a full/low-speed device that sits
 * behind a HIGH-speed hub.
 *
 * The hub's transaction translator (TT) runs the slow transaction on its
 * downstream bus. The host talks to the TT at high speed in two halves:
 *
 *   START-SPLIT (SSPLIT)     "please do this transaction": the TT ACKs to
 *                            accept it, or NAKs/NYETs when busy.
 *   COMPLETE-SPLIT (CSPLIT)  "how did it go": XFERCOMP (done; IN data
 *                            arrives here), NYET (not finished yet, ask
 *                            again), NAK (the DEVICE NAKed), STALL, errors.
 *
 * In buffer-DMA mode the DWC2 does not sequence these itself: software
 * starts each half and reads back why the channel halted. One call here is
 * one downstream transaction of one packet.
 *
 * TIMING is why this runs to completion without sleeping: the halves are
 * microframes (125us) apart, and for periodic endpoints the CSPLITs must
 * fall in a fixed window after the SSPLIT. The unit task's 1ms sleeps are
 * far too coarse, so the waits here spin on HFNUM, each bounded.
 *
 * Hardware rules applied, all confirmed on this core and matching what the
 * USB 2.0 spec requires of a transaction translator:
 *   - a split IN reserves a full max packet (XferSize = MPS, PktCnt 1);
 *   - a CSPLIT OUT carries XferSize 0 (the data went with the SSPLIT);
 *   - only ACK on an SSPLIT means accepted - a bare CHHLTD does not;
 *   - the first CSPLIT waits for the next microframe;
 *   - periodic endpoints get EC/MultiCnt 3, CSPLITs one microframe apart
 *     across a window counted in microframes from the start-split, and an
 *     SSPLIT never in the last microframes of a frame;
 *   - callers own the data toggle: control and bulk advance it in software
 *     per packet; the interrupt scheduler takes it from HCTSIZ on SPX_OK.
 */

#include <exec/types.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

#define PHASE_MS            5       /* one half halts within a few uframes */
#define SSPLIT_BUSY_MAX     16      /* TT refusing the start: give up, retry later */
#define XACT_MAX            3       /* transaction errors per transaction */
/*
 * Complete-split window for periodic splits: the last delta, in microframes
 * after the start-split's microframe X, at which a NYET still earns another
 * try (10 = keep asking up to X+11).
 *
 * The spec (11.18.4, rule 3b) schedules interrupt complete-splits only at
 * X+2..X+4. That needs complete-splits timed more precisely than software on
 * this controller (buffer DMA, no hardware split scheduling) can manage under
 * load. MEASURED with a mouse moving during a 20s tone from a sound card on
 * the same hub: X+2..X+4 (`make device SPLITNARROW=1`) gave up on 27% of
 * mouse polls against 11% here, delivered ~18% fewer reports, and the pointer
 * went "occasionally quite jerky". With the hub otherwise idle the two
 * windows measure the same (99.4% of answers at X+2). So the wide window
 * stays; the narrow one is kept only for testing.
 */
#ifdef DWC2_SPLIT_NARROW
#define NYET_UFRAMES_PERIODIC 3
#else
#define NYET_UFRAMES_PERIODIC 10
#endif
#define NYET_MAX_PERIODIC   32      /* backstop if the frame counter stops */
#define NYET_MAX_ASYNC      200     /* ~25ms of "not yet" for control/bulk */
#define SPLIT_LOG_FIRST     24
#define UFRAME_SPINS        50000
#define SPX_TIMING_EVERY    4000    /* periodic attempts between timing reports */

/*
 * Wait for the (micro)frame number to move on. HFNUM counts microframes at
 * high speed. Spins (a microframe is only 125us), with a 1ms sleep fallback
 * in case frames have stopped altogether - a dead port must not hang us.
 */
void dwc2_wait_uframe(struct DWC2Unit *unit)
{
    APTR regs = unit->du_Regs;
    ULONG start = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP, i;

    for (i = 0; i < UFRAME_SPINS; i++)
        if ((dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP) != start)
            return;
    dwc2_delay_ms(unit, 1);
}


/*
 * A small per-TT microframe budget: every FS/LS interrupt endpoint behind a
 * given TT gets a FIXED microframe for its start-split, chosen where its
 * estimated time on the downstream bus still fits that microframe's best-case
 * budget (11.18.1: 188 full-speed byte-times). Never 4..7: a transaction
 * started there can run into the full-speed frame's end, where the TT abandons
 * it (11.18.6.1), and 6 is forbidden outright (11.18.4 rule 1).
 *
 * The order of preference is MEASURED, not derived (mouse moving while a sound
 * card on the same hub streamed): NYET give-ups by start-split microframe were
 * 0: 2.3%, 1: 30%, 2: 7.2%, 3: 9.0%, 4: 19%, 5: 14%.
 */
static const UBYTE slot_pref[4] = { 0, 2, 3, 1 };

static UBYTE split_slot(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2SplitSlot *e, *free_e = NULL;
    UBYTE hub = (UBYTE)io->iouh_SplitHubAddr, addr = (UBYTE)io->iouh_DevAddr;
    UBYTE ep = (UBYTE)io->iouh_Endpoint;
    ULONG load[8], mps = io->iouh_MaxPktSize, cost, i, now = dwc2_now_ms(unit);

    for (i = 0; i < 8; i++)
        load[i] = 0;
    for (i = 0; i < DWC2_SPLIT_SLOT_TRACK; i++) {
        e = &unit->du_SplitSlot[i];
        if (!e->hub) {
            if (!free_e)
                free_e = e;
            continue;
        }
        if (e->hub == hub && e->addr == addr && e->ep == ep) {
            e->used = now;
            return e->slot;
        }
        /*
         * Only endpoints polled recently count towards a slot's load. A
         * device that was unplugged leaves its entry behind until its address
         * is reused (measured: a re-plugged sound card's old entry inflated
         * microframe 0 from 144 to 160), and enough of those would push new
         * devices out of the best slot. Every FS/LS interrupt endpoint polls
         * at least every 255ms, so 2s of silence means it has gone.
         */
        if (e->hub == hub && now - e->used < 2000)
            load[e->slot] += e->cost;
        else if (now - e->used >= 2000 && !free_e)
            free_e = e;                 /* stale: reuse this entry */
    }
    /* Token, data overhead, handshake and gaps (~12 bytes) plus the payload;
     * a low-speed byte takes 8 full-speed byte-times. */
    cost = 12 + mps;
    if (io->iouh_Flags & UHFF_LOWSPEED)
        cost *= 8;
    for (i = 0; i < 4; i++)
        if (load[slot_pref[i]] + cost <= 188)
            break;
    if (i == 4)
        i = 0;                          /* over budget everywhere: share */
    if (!free_e) {                      /* table full: recycle the first */
        free_e = &unit->du_SplitSlot[0];
    }
    free_e->hub  = hub;
    free_e->addr = addr;
    free_e->ep   = ep;
    free_e->slot = slot_pref[i];
    free_e->cost = (UWORD)cost;
    free_e->used = now;
    DBGF("split slot: hub=%ld addr=%ld ep=%ld %s mps=%ld -> start-split in"
         " uframe %ld (cost %ld, slot load now %ld)\n", (LONG)hub, (LONG)addr,
         (LONG)ep, (ULONG)((io->iouh_Flags & UHFF_LOWSPEED) ? "LS" : "FS"),
         mps, (LONG)free_e->slot, cost, load[free_e->slot] + cost);
    return free_e->slot;
}

/* Forget the slots of a device that has gone (its address may be reused). */
void dwc2_split_forget(struct DWC2Unit *unit, UBYTE addr)
{
    ULONG i;

    for (i = 0; i < DWC2_SPLIT_SLOT_TRACK; i++)
        if (unit->du_SplitSlot[i].hub && unit->du_SplitSlot[i].addr == addr)
            unit->du_SplitSlot[i].hub = 0;
}

/*
 * A complete-split IN that halts with DATATGLERR is the device sending again a
 * packet whose ACK it never saw; the core discards the repeat. That is not an
 * error, so it becomes a NAK here: poll again, no strike. Counting it as a
 * transaction error would fail the request after three, and hid.class waits
 * 50ms after every failed poll and gives up on the device after a run of
 * them. XACTERR beside a handshake still counts as an error. Whether that
 * ever happens is COUNTED (by direction, first few logged), so a hub that
 * produces it can be found.
 *
 * A FRAME OVERRUN alone (no XACTERR) means the half could not be sent in its
 * microframe - a timing miss, not the device or the hub failing. The poll
 * ends as "no answer" and runs again at its next interval, with no strike.
 */
static ULONG split_hcint(struct DWC2Unit *unit, ULONG h, BOOL dir_in, BOOL cs)
{
    if ((h & HCINT_XACTERR) && (h & (HCINT_ACK | HCINT_NAK | HCINT_NYET))) {
        if (unit->du_SpxXactHsIn + unit->du_SpxXactHsOut < 8)
            DBGF("split xact error beside a handshake: %s %s hcint %08lx\n",
                 (ULONG)(dir_in ? "IN" : "OUT"),
                 (ULONG)(cs ? "complete-split" : "start-split"), h);
        if (dir_in)
            unit->du_SpxXactHsIn++;
        else
            unit->du_SpxXactHsOut++;
    }
    if (dir_in && cs && (h & HCINT_DATATGLERR) && !(h & HCINT_XFERCOMP)) {
        h = (h & ~HCINT_DATATGLERR) | HCINT_NAK;
        unit->du_SpxTglNak++;
    }
    return h;
}

/* Outcome statistics of one periodic split, for Dwc2Diag and the timing
 * report. Shared by the one-at-a-time and the batched engine. */
static void split_account(struct DWC2Unit *unit, int rc, int why, BOOL ss_acked,
                          ULONG ss_uframe, BOOL late, ULONG nyets)
{
    if (ss_acked) {
        ULONG x = ss_uframe & 7;

        if (rc == SPX_OK) {
            unit->du_SpxOkUf[x]++;
            if (late)
                unit->du_SpxLateOk++;
        }
        else if (rc == SPX_NAK && why == SPS_DEVNAK)
            unit->du_SpxNakUf[x]++;
        else if (rc == SPX_NAK && why == SPS_NYET)
            unit->du_SpxGiveUf[x]++;
    }
    if (rc == SPX_OK) {
        unit->du_SpxStat[SPS_OK]++;
        unit->du_SpxNyetSum += nyets;
    } else if (rc == SPX_NAK) {
        unit->du_SpxStat[why]++;
    } else if (rc == SPX_XACT) {
        unit->du_SpxStat[SPS_XACT]++;
    } else {
        unit->du_SpxStat[SPS_OTHER]++;
    }
}

/* Where one serial poll's time went: waiting for its slot (t_entry ->
 * arm_uf), then start-split to the end. arm_uf 0 = never armed. */
static void split_time(struct DWC2Unit *unit, ULONG t_entry, ULONG arm_uf)
{
    ULONG end = dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP;
    ULONG x = arm_uf ? dwc2_uf_since(end, arm_uf) : dwc2_uf_since(end, t_entry);

    if (x > 64)
        x = 64;                         /* a stopped or wrapped counter */
    if (arm_uf)
        unit->du_SpxXactUf += x;
    else
        unit->du_SpxSlotUf += x;        /* missed its slot: all waiting */
    unit->du_SpxPolls++;
}

/* Every SPX_TIMING_EVERY periodic polls: the timing report. */
static void split_report(struct DWC2Unit *unit)
{
    ULONG now, win, *pp, *a, *l, *d, i;

    if (++unit->du_SpxTimingN < SPX_TIMING_EVERY)
        return;
    unit->du_SpxTimingN = 0;

    now = dwc2_now_ms(unit);
    win = now - unit->du_SpxWinMs;
    pp = unit->du_SpxPerPass;
    DBGF("split time: %ld polls in %ld ms - slot wait %ld uf, start-split"
         " to end %ld uf (= %ld%% of the time) | polls per pass 1:%ld"
         " 2:%ld 3:%ld 4+:%ld\n",
         unit->du_SpxPolls, win, unit->du_SpxSlotUf, unit->du_SpxXactUf,
         win ? ((unit->du_SpxSlotUf + unit->du_SpxXactUf) * 100) / (win * 8)
             : 0,
         pp[1], pp[2], pp[3], pp[4]);
    unit->du_SpxWinMs = now;
    unit->du_SpxSlotUf = unit->du_SpxXactUf = unit->du_SpxPolls = 0;
    pp[0] = pp[1] = pp[2] = pp[3] = pp[4] = 0;

    a = unit->du_SpxArmUf;
    l = unit->du_SpxSsLag;
    d = unit->du_SpxAnsDelta;
    DBGF("split timing: armed in uf 0:%ld 1:%ld 2:%ld 3:%ld 4:%ld 5:%ld"
         " 6:%ld 7:%ld | ss lag 0:%ld 1:%ld 2:%ld 3+:%ld\n",
         a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7],
         l[0], l[1], l[2], l[3]);
    a = unit->du_SpxEntryUf;
    DBGF("split timing: batches began in uf 0:%ld 1:%ld 2:%ld 3:%ld 4:%ld"
         " 5:%ld 6:%ld 7:%ld (frame-aimed sleeps %ld)\n",
         a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], unit->du_FrameWakes);
    DBGF("split timing: frame-aimed fell back: iso %ld, chan busy %ld,"
         " none due later %ld, non-split first %ld, other engine %ld\n",
         unit->du_FwWhy[0], unit->du_FwWhy[1], unit->du_FwWhy[2],
         unit->du_FwWhy[3], unit->du_FwWhy[4]);
    unit->du_FrameWakes = 0;
    for (i = 0; i < 5; i++)
        unit->du_FwWhy[i] = 0;
    for (i = 0; i < 8; i++)
        a[i] = 0;
    DBGF("split timing: answer at ss+ 1:%ld 2:%ld 3:%ld 4:%ld 5:%ld 6:%ld"
         " 7:%ld 8:%ld 9:%ld 10:%ld 11+:%ld (nyet give-ups %ld)\n",
         d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10],
         d[11] + d[12] + d[13] + d[14] + d[15],
         unit->du_SpxStat[SPS_NYET]);
    DBGF("split timing: complete-splits up to X+%ld, toggle"
         " disagreements %ld, late start-splits %ld (ok %ld), polls"
         " deferred by the CPU budget %ld\n",
         (LONG)NYET_UFRAMES_PERIODIC + 1, unit->du_TglDiff,
         unit->du_SpxLate, unit->du_SpxLateOk, unit->du_SplitDeferred);
    DBGF("split timing: toggle errors taken as NAK %ld, xact errors beside a"
         " handshake OUT %ld IN %ld, frame overruns retried %ld\n",
         unit->du_SpxTglNak, unit->du_SpxXactHsOut, unit->du_SpxXactHsIn,
         unit->du_SpxFrmOvrun);
}

static void log_split(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                      const char *what, int rc, ULONG ss, ULONG cs, ULONG nyets)
{
    if (rc != SPX_FATAL && rc != SPX_XACT && unit->du_SplitLogged >= SPLIT_LOG_FIRST)
        return;
    if (unit->du_SplitLogged < SPLIT_LOG_FIRST)
        unit->du_SplitLogged++;
    DBGF("split %s addr=%ld ep=%ld hub=%ld/%ld -> rc=%ld ss=%08lx cs=%08lx"
         " nyet=%ld\n", (ULONG)what, (LONG)io->iouh_DevAddr,
         (LONG)io->iouh_Endpoint, (LONG)io->iouh_SplitHubAddr,
         (LONG)io->iouh_SplitHubPort, (LONG)rc, ss, cs, nyets);
}

int dwc2_split_xact(struct DWC2Unit *unit, int ch, struct IOUsbHWReq *io,
                    ULONG hcchar, BOOL dir_in, BOOL periodic, ULONG hctsiz,
                    ULONG dma_bus, struct Dwc2ChanResult *res)
{
    APTR  regs = unit->du_Regs;
    /* XACTPOS says which part of an OUT payload a start-split carries. It has
     * no meaning for IN splits and complete-splits, so it is left 0 there. */
    ULONG splt = HCSPLT_SPLTENA |
                 (((ULONG)io->iouh_SplitHubAddr & 0x7F) << HCSPLT_HUBADDR_SHIFT) |
                 ((ULONG)io->iouh_SplitHubPort & HCSPLT_PRTADDR_MASK);
    ULONG ss_splt = dir_in ? splt : (splt | HCSPLT_XACTPOS_ALL);
    ULONG cs_tsiz = dir_in ? hctsiz : (hctsiz & ~HCTSIZ_XFERSIZE_MASK);
    ULONG busy = 0, xact = 0, nyets = 0, ss = 0, cs = 0, h, ss_uframe = 0;
    ULONG arm_uf = 0, want = 8;         /* 8 = no slot */
    BOOL  ss_acked = FALSE, late = FALSE;
    const char *what = periodic ? "int" : "async";
    int rc, why = SPS_OTHER;
    ULONG t_entry = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

    if (periodic)
        hcchar = (hcchar & ~HCCHAR_MULTICNT_MASK) | HCCHAR_MULTICNT_3;

restart:
    late = FALSE;
    /* ---- start split ---- */
    for (;;) {
        if (periodic) {
            /* The channel runs in the NEXT microframe (see ODDFRM in
             * dwc2_chan_start_split), so arm one microframe before the slot.
             * Bounded by a count as well as by the frame counter: if frames
             * stop, dwc2_wait_uframe sleeps 1ms a turn and this gives up
             * after at most 9. */
            ULONG n = 0;

            want = split_slot(unit, io);

            while ((((dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP) + 1) & 7) != want &&
                   n++ < 9)
                dwc2_wait_uframe(unit);
            if ((((dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP) + 1) & 7) != want) {
                /* Did not catch the slot within the cap (the task was held
                 * up, or frames stopped). Arming anyway would put the
                 * start-split wherever we happen to be - measured under bulk
                 * load: 22 in microframe 6, which the spec forbids (11.18.4
                 * rule 1). Treat it like a busy TT: nothing sent, the poll is
                 * retried at the next interval. */
                rc = SPX_NAK;
                why = SPS_BUSY;
                goto out;
            }
            unit->du_SplitParity = (UBYTE)((want & 1) ? 2 : 1);
        }

        arm_uf = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
        if (periodic) {
            ULONG w = dwc2_uf_since(arm_uf, t_entry);
            unit->du_SpxSlotUf += (w > 64) ? 64 : w;    /* stopped counter */
        }
        dwc2_chan_run_split(unit, ch, hcchar, ss_splt, hctsiz, dma_bus, PHASE_MS, res);
        unit->du_SplitParity = 0;           /* complete-splits: as before */
        ss = res->hcint;
        h = split_hcint(unit, ss, dir_in, FALSE);

        if (res->timedout)          { rc = SPX_FATAL; goto out; }
        if (h & HCINT_STALL)        { rc = SPX_STALL; goto out; }
        if (h & (HCINT_AHBERR | HCINT_BBLERR | HCINT_DATATGLERR)) {
            rc = SPX_FATAL; goto out;
        }
        if ((h & HCINT_FRMOVRUN) && !(h & HCINT_XACTERR)) {
            /* Missed its microframe: not an error (see split_hcint). */
            unit->du_SpxFrmOvrun++;
            rc = SPX_NAK; goto out;
        }
        if (h & (HCINT_XACTERR | HCINT_FRMOVRUN)) {
            if (++xact >= XACT_MAX) { rc = SPX_XACT; goto out; }
            dwc2_wait_uframe(unit);
            continue;
        }
        if (h & HCINT_ACK)
            break;                          /* the TT accepted it */
        if (h & (HCINT_NAK | HCINT_NYET)) {
            /* TT busy. Not the device's doing; try the start again. */
            if (++busy >= SSPLIT_BUSY_MAX) {
                rc = SPX_NAK; why = SPS_BUSY; goto out;
            }
            dwc2_wait_uframe(unit);
            continue;
        }
        rc = SPX_FATAL;                     /* halted for no reason we know */
        goto out;
    }

    /* The microframe the start-split ended in. The CSPLIT window is measured
     * from here (see the NYET handling below), NOT from the frame boundary:
     * a start-split that lands late in a frame would otherwise have its very
     * first complete-split fall in the next frame and be abandoned at once. */
    ss_uframe = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
    ss_acked = TRUE;
    /*
     * A start-split pinned to its slot (ODDFRM = the slot's parity) cannot go
     * out in the next microframe - if it is seen finishing there, it was sent
     * at the very END of its slot. Measuring from the late reading put the
     * first complete-split at the true X+3, by which time the TT has freed the
     * result (11.18.7, "NOW-2"): measured, every such poll was a NYET
     * give-up. So count from the slot, and do not wait again.
     */
    if (want < 8 && (ss_uframe & 7) == ((want + 1) & 7)) {
        late = TRUE;
        unit->du_SpxLate++;
        ss_uframe = (ss_uframe - 1) & HFNUM_FRNUM_WRAP;
    }
    if (periodic) {
        ULONG lag = dwc2_uf_since(ss_uframe, arm_uf);

        unit->du_SpxArmUf[arm_uf & 7]++;
        unit->du_SpxSsLag[lag > 3 ? 3 : lag]++;
    }

    /* ---- complete split ---- */
    if (!late)
        dwc2_wait_uframe(unit);
    for (;;) {
        dwc2_chan_run_split(unit, ch, hcchar, splt | HCSPLT_COMPSPLT, cs_tsiz,
                            dma_bus, PHASE_MS, res);
        cs = res->hcint;
        h = split_hcint(unit, cs, dir_in, TRUE);

        if (res->timedout)          { rc = SPX_FATAL; goto out; }
        if (periodic && (h & (HCINT_XFERCOMP | HCINT_NAK))) {
            ULONG d = dwc2_uf_since(dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP,
                                    ss_uframe);

            unit->du_SpxAnsDelta[d > 15 ? 15 : d]++;
        }
        if (h & HCINT_XFERCOMP)     { rc = SPX_OK;    goto out; }
        if (h & HCINT_STALL)        { rc = SPX_STALL; goto out; }
        if (h & (HCINT_AHBERR | HCINT_BBLERR)) { rc = SPX_FATAL; goto out; }
        if ((h & HCINT_FRMOVRUN) && !(h & HCINT_XACTERR)) {
            unit->du_SpxFrmOvrun++;
            rc = SPX_NAK; goto out;
        }
        if (h & (HCINT_XACTERR | HCINT_FRMOVRUN | HCINT_DATATGLERR)) {
            /* The whole transaction has to be started again. */
            if (++xact >= XACT_MAX) { rc = SPX_XACT; goto out; }
            dwc2_wait_uframe(unit);
            goto restart;
        }
        if (h & HCINT_NYET) {
            /*
             * The TT has not finished the downstream transaction. A
             * low-speed transaction through a TT is slow: the TT runs it on
             * its own bus and the result can take several microframes to
             * appear, so keep asking across a window measured in microframes
             * from the start-split. Anchoring on the frame boundary instead
             * throws away every report whose start-split happened to land
             * late in a frame (measured: half of all reports during motion).
             */
            ++nyets;
            /*
             * The microframe window is the real rule, but it CANNOT be the
             * only bound: if the root port dies the frame counter stops
             * (HFNUM parks), the delta stays 0 for ever and this loop never
             * ends - a hub plugged or unplugged would hang the machine. Any
             * exit condition that depends on
             * hardware still ticking needs a count beside it.
             */
            if (periodic
                ? (dwc2_uf_since(dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP, ss_uframe)
                       > NYET_UFRAMES_PERIODIC ||
                   nyets >= NYET_MAX_PERIODIC)
                : nyets >= NYET_MAX_ASYNC) {
                rc = SPX_NAK;       /* try the whole thing again later */
                why = SPS_NYET;
                goto out;
            }
            dwc2_wait_uframe(unit);
            continue;
        }
        if (h & HCINT_NAK) {                                        /* device NAK */
            rc = SPX_NAK; why = SPS_DEVNAK; goto out;
        }
        rc = SPX_FATAL;
        goto out;
    }

out:
    res->split_why = (UBYTE)(rc == SPX_OK ? SPS_OK : why);
    if (periodic) {
        split_account(unit, rc, why, ss_acked, ss_uframe, late, nyets);
        split_time(unit, t_entry, arm_uf);
    }
    log_split(unit, io, what, rc, ss, cs, nyets);
    if (periodic)
        split_report(unit);
    return rc;
}

/*
 * BATCHED PERIODIC SPLITS: several interrupt endpoints behind TTs polled in
 * ONE pass through the microframes, instead of one after another.
 *
 * Measured with a wireless keyboard receiver, a mouse and a sound card behind
 * one TT, polled one at a time: ~500 split polls a second took 35-37% of the
 * machine, each one spinning ~2.8 microframes for its slot and ~3 more for
 * its answer, and the polls almost never ran together. Their spins only
 * overlap if they are due together - xfer_intr.c lines them up on a common 8ms
 * grid - and if one loop drives all of them: each job's start-split goes out
 * in its own slot on a channel of its own, and every complete-split is issued
 * from the same loop.
 *
 * The spec rules that matter here (USB 2.0 11.18.4): at
 * most 16 start-splits per microframe per TT (p.405 - our 188-byte slot
 * budget is far stricter), at most one complete-split per microframe for one
 * transaction (p.403), and complete-splits issued in the SAME RELATIVE ORDER
 * as their start-splits within a microframe (p.406, p.409). The jobs are
 * walked in start-split order every microframe, so the last holds.
 *
 * Every per-transaction rule of dwc2_split_xact is kept: the slot and its
 * parity on the start-split, the late start-split correction, TT-busy and
 * transaction-error retries, the wide complete-split window. A channel is
 * taken when a job's slot comes and given back when it finishes, so five
 * endpoints can share the three interrupt channels within one frame.
 *
 * BOUNDS: the loop ends when every job is done, or when the batch has
 * run BATCH_UF_MAX microframes, or when the frame counter has not moved for
 * UFRAME_SPINS iterations (a dead port parks HFNUM) - a count beside every
 * hardware-dependent bound.
 */
enum { BJ_WAIT_SLOT, BJ_SS, BJ_CS_WAIT, BJ_CS, BJ_DONE };

#define BATCH_UF_MAX    40      /* the whole batch: 5ms */
#define BATCH_SLOT_UF   17      /* a job waiting for its slot: two frames */
#define BATCH_HALT_UF   40      /* an armed half that never halts: dead */
#define BATCH_ITER_MAX  1000000 /* loop turns: far more than 5ms ever takes */

static void bj_release(struct DWC2Unit *unit, struct Dwc2SplitJob *j,
                       ULONG *free)
{
    if (j->ch != 0xFF) {
        dwc2_wr(unit->du_Regs, HC_REG(j->ch, HCSPLT), 0);
        *free |= 1UL << j->ch;
        j->ch = 0xFF;
    }
}

static void bj_finish(struct DWC2Unit *unit, struct Dwc2SplitJob *j,
                      ULONG *free, int rc, int why)
{
    bj_release(unit, j, free);
    j->rc = rc;
    j->why = why;
    j->state = BJ_DONE;
}

/* Stop a job that is still on a channel (batch abandoned). */
static void bj_abort(struct DWC2Unit *unit, struct Dwc2SplitJob *j,
                     ULONG *free, int rc, int why)
{
    if (j->state == BJ_DONE)
        return;
    if (j->ch != 0xFF && (j->state == BJ_SS || j->state == BJ_CS)) {
        dwc2_chan_stop(unit, j->ch, &j->res);
        /* A complete-split that delivered as we stopped it is a report, not
         * a lost poll: the channel can halt between the decision to stop it
         * and the stop taking effect. */
        if (j->state == BJ_CS &&
            (split_hcint(unit, j->res.hcint, j->dir_in, TRUE) & HCINT_XFERCOMP) &&
            dwc2_chan_raced(unit, j->ch, &j->res, HCINT_XFERCOMP)) {
            j->cs_h = j->res.hcint;
            bj_finish(unit, j, free, SPX_OK, SPS_OK);
            return;
        }
    }
    bj_finish(unit, j, free, rc, why);
}

/* Why a batch job was abandoned - logged for the first few (unit->du_BjNoted). */

static void bj_note(struct DWC2Unit *unit, struct Dwc2SplitJob *j,
                    const char *why, ULONG now, ULONG start, ULONG spins)
{
    ULONG h = (j->ch != 0xFF) ? dwc2_rd(unit->du_Regs, HC_REG(j->ch, HCINT)) : 0;

    if (unit->du_BjNoted++ >= 24)
        return;
    DBGF("batch abort (%s): addr=%ld ep=%ld state=%ld ch=%ld armed %ld uf ago,"
         " batch %ld uf, spins %ld, hcint %08lx, now %04lx\n",
         (ULONG)why, (LONG)j->io->iouh_DevAddr, (LONG)j->io->iouh_Endpoint,
         (LONG)j->state, (LONG)(j->ch == 0xFF ? -1 : j->ch),
         (LONG)dwc2_uf_since(now, j->armed_at),
         (LONG)dwc2_uf_since(now, start), (LONG)spins, h, now);
}

/*
 * May job `j` send its complete-split now? COMPLETE-SPLITS MUST FOLLOW THE
 * ORDER OF THEIR START-SPLITS (USB 2.0 11.18.4/11.18.7): the TT keeps its
 * periodic results in the order the start-splits arrived and answers a
 * complete-split out of turn with NYET. Walking the jobs in slot order did not
 * guarantee it - a start-split retried after a busy TT is accepted out of the
 * walk order, and channel numbers decide which armed half goes out first.
 * Measured: give-ups on 11% of idle polls (one at a time: 0.9%), with the
 * first-accepted start-split often completing second.
 *
 * So: at most one armed per microframe, and always for the OLDEST
 * start-split still waiting.
 *
 * Several complete-splits may be in flight at once. With one start-split per
 * microframe each job's complete-split belongs in its own microframe X+2;
 * allowing only one in flight made a job wait behind another's NYET retry and
 * miss its X+2 (first complete-split at X+3). The spec asks only for the
 * start-split ORDER (11.18.8), which one arm per microframe, oldest first,
 * keeps. The one-in-flight rule is `make device CSONE=1`, for testing.
 */
static BOOL cs_turn(struct Dwc2SplitJob *jobs, int n, struct Dwc2SplitJob *j,
                    ULONG now, ULONG cs_uf)
{
    int k;

    if (now == j->mark || now == cs_uf)
        return FALSE;
    for (k = 0; k < n; k++) {
        struct Dwc2SplitJob *o = &jobs[k];

        if (o == j)
            continue;
#ifdef DWC2_CS_ONE_IN_FLIGHT
        if (o->state == BJ_CS)
            return FALSE;                       /* one in flight at a time */
#endif
        if (o->state == BJ_CS_WAIT && o->ss_seq < j->ss_seq && now != o->mark)
            return FALSE;                       /* an older one goes first */
    }
    return TRUE;
}

ULONG dwc2_split_batch(struct DWC2Unit *unit, struct Dwc2SplitJob *jobs, int n,
                       ULONG chan_mask)
{
    APTR  regs = unit->du_Regs;
    ULONG start = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
    ULONG last = start, stuck = 0, free = chan_mask, first_arm = 0xFFFFFFFF;
    ULONG end, total;
    int   order[DWC2_SPLIT_BATCH], i, k, left = n;
    UBYTE ss_next = 0;
    ULONG iters = 0;

    unit->du_SpxEntryUf[start & 7]++;   /* where in the frame batches begin */
    ULONG cs_uf = 0xFFFFFFFF;           /* microframe of the last complete-split */
    ULONG ss_uf_used = 0xFFFFFFFF;      /* microframe of the last start-split */

    if (n > DWC2_SPLIT_BATCH)
        n = left = DWC2_SPLIT_BATCH;

    for (i = 0; i < n; i++) {
        struct Dwc2SplitJob *j = &jobs[i];
        struct IOUsbHWReq *io = j->io;

        j->want   = split_slot(unit, io);
        j->state  = BJ_WAIT_SLOT;
        j->ch     = 0xFF;
        j->mark   = start;
        j->late   = j->acked = 0;
        j->nyets  = j->xact = j->busy = 0;
        j->ss_uf  = j->arm_uf = 0;
        j->ss_h   = j->cs_h = 0;
        j->ss_seq = 0xFF;
        j->rc     = SPX_FATAL;
        j->why    = SPS_OTHER;
        j->hcchar = (j->hcchar & ~HCCHAR_MULTICNT_MASK) | HCCHAR_MULTICNT_3;
        j->splt   = HCSPLT_SPLTENA |
                    (((ULONG)io->iouh_SplitHubAddr & 0x7F) << HCSPLT_HUBADDR_SHIFT) |
                    ((ULONG)io->iouh_SplitHubPort & HCSPLT_PRTADDR_MASK);
        j->res.hcint = j->res.hctsiz = 0;
        j->res.timedout = FALSE;
        /* Start-split order = slot order (insertion sort by slot). */
        for (k = i; k > 0 && jobs[order[k - 1]].want > j->want; k--)
            order[k] = order[k - 1];
        order[k] = i;
    }

    while (left > 0) {
        ULONG now = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

        if (now != last) {
            last = now;
            stuck = 0;
        } else if (++stuck > UFRAME_SPINS) {
            /* The frame counter has stopped: the port has gone. */
            for (k = 0; k < n; k++) {
                if (jobs[k].state != BJ_DONE)
                    bj_note(unit, &jobs[k], "frame counter stopped", now, start, stuck);
                bj_abort(unit, &jobs[k], &free, SPX_FATAL, SPS_OTHER);
            }
            break;
        }
        /*
         * A plain count beside the frame-counter bounds. If
         * the task is held off for over a second mid-batch the counter moves
         * more than half its range, dwc2_uf_since() reads that as 0 and the
         * time limit below would not fire until it had come round again - so
         * a jump of more than half the range ends the batch too.
         */
        if (++iters > BATCH_ITER_MAX ||
            (((now - start) & HFNUM_FRNUM_WRAP) > (HFNUM_FRNUM_WRAP >> 1) &&
             ((start - now) & HFNUM_FRNUM_WRAP) > 8) ||
            dwc2_uf_since(now, start) > BATCH_UF_MAX) {
            for (k = 0; k < n; k++) {
                struct Dwc2SplitJob *j = &jobs[k];

                if (j->state != BJ_DONE)
                    bj_note(unit, j, "batch time limit", now, start, stuck);
                if (j->state == BJ_WAIT_SLOT)
                    bj_abort(unit, j, &free, SPX_NAK, SPS_BUSY);
                else
                    bj_abort(unit, j, &free, SPX_NAK, SPS_NYET);
            }
            break;
        }

        for (k = 0; k < n; k++) {
            struct Dwc2SplitJob *j = &jobs[order[k]];
            ULONG h;

            /*
             * The microframe NOW, for this job's decision - not the one read
             * at the top of the pass. While audio plays the start-of-frame
             * interrupt fires 8000 times a second and preempts this loop, so
             * a value read a few jobs earlier is often a microframe stale:
             * start-splits are then recorded a microframe early, their
             * complete-split window ends early, and polls are given up
             * (measured: 2735 in 20s where the serial engine gave up ~300).
             */
            if (j->state != BJ_DONE)
                now = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

            switch (j->state) {
            case BJ_WAIT_SLOT:
                /*
                 * ONE START-SPLIT PER MICROFRAME. With two interrupt
                 * start-splits through a hub's TT in the same microframe, the
                 * second one's result never came (measured, with the
                 * complete-splits strictly in order: give-ups on 30% of idle
                 * polls, almost all the second job of a slot).
                 * A job whose slot is taken this frame uses the next free
                 * microframe up to 3 (4-7 risk the frame's end, 11.18.6.1),
                 * else waits for the next frame - the waits still overlap.
                 */
                if (free && now != ss_uf_used &&
                    ((now + 1) & 7) >= j->want && ((now + 1) & 7) <= 3) {
                    int ch = 0;

                    j->want = (UBYTE)((now + 1) & 7);  /* where it really goes */
                    ss_uf_used = now;

                    while (!(free & (1UL << ch)))
                        ch++;
                    free &= ~(1UL << ch);
                    j->ch = (UBYTE)ch;
                    /* Arm one microframe ahead, pinned to the slot's parity
                     * (see dwc2_chan_start_split). */
                    unit->du_SplitParity = (UBYTE)((j->want & 1) ? 2 : 1);
                    j->arm_uf = j->armed_at = now;
                    dwc2_chan_start_split(unit, ch, j->hcchar,
                                          j->dir_in ? j->splt : (j->splt | HCSPLT_XACTPOS_ALL),
                                          j->hctsiz, j->dma_bus);
                    unit->du_SplitParity = 0;
                    if (first_arm == 0xFFFFFFFF)
                        first_arm = now;
                    j->state = BJ_SS;
                } else if (dwc2_uf_since(now, j->mark) > BATCH_SLOT_UF) {
                    /* Never caught its slot with a channel free: like a busy
                     * TT, nothing was sent - poll again next interval. */
                    bj_finish(unit, j, &free, SPX_NAK, SPS_BUSY);
                    left--;
                }
                break;

            case BJ_SS:
                h = dwc2_rd(regs, HC_REG(j->ch, HCINT));
                if (!(h & HCINT_CHHLTD)) {
                    if (dwc2_uf_since(now, j->armed_at) > BATCH_HALT_UF) {
                        /*
                         * Too late for this transaction either way - but NOT
                         * an error. Seen in testing: the unit task held off
                         * for 200ms+ mid-batch, the channel had halted with
                         * ACK long before, and failing the poll as a host
                         * error sent hid.class towards giving up a wireless
                         * keyboard. A late batch is "no answer this time":
                         * poll again at the next interval, as for a NAK. A
                         * channel that truly never halts is stopped by
                         * bj_abort either way.
                         */
                        bj_note(unit, j, "no halt", now, start, stuck);
                        bj_abort(unit, j, &free, SPX_NAK, SPS_OTHER);
                        left--;
                    }
                    break;
                }
                dwc2_chan_collect(unit, j->ch, &j->res);
                j->ss_h = j->res.hcint;
                h = split_hcint(unit, j->ss_h, j->dir_in, FALSE);
                if (h & HCINT_STALL) {
                    bj_finish(unit, j, &free, SPX_STALL, SPS_OTHER); left--;
                } else if (h & (HCINT_AHBERR | HCINT_BBLERR | HCINT_DATATGLERR)) {
                    bj_finish(unit, j, &free, SPX_FATAL, SPS_OTHER); left--;
                } else if ((h & HCINT_FRMOVRUN) && !(h & HCINT_XACTERR)) {
                    unit->du_SpxFrmOvrun++;
                    bj_finish(unit, j, &free, SPX_NAK, SPS_OTHER); left--;
                } else if (h & (HCINT_XACTERR | HCINT_FRMOVRUN)) {
                    if (++j->xact >= XACT_MAX) {
                        bj_finish(unit, j, &free, SPX_XACT, SPS_XACT); left--;
                    } else {
                        bj_release(unit, j, &free);
                        j->state = BJ_WAIT_SLOT;
                        j->mark = now;
                    }
                } else if (h & HCINT_ACK) {
                    ULONG lag;

                    /* Accepted. See dwc2_split_xact for the late case: a
                     * start-split seen finishing one microframe after its
                     * slot went out at the END of the slot - count from the
                     * slot and do not wait again. */
                    j->acked = 1;
                    j->ss_uf = now;
                    if (j->ss_seq == 0xFF)
                        j->ss_seq = ss_next++;
                    if ((j->ss_uf & 7) == ((j->want + 1) & 7)) {
                        j->late = 1;
                        unit->du_SpxLate++;
                        j->ss_uf = (j->ss_uf - 1) & HFNUM_FRNUM_WRAP;
                    }
                    lag = dwc2_uf_since(j->ss_uf, j->arm_uf);
                    unit->du_SpxArmUf[j->arm_uf & 7]++;
                    unit->du_SpxSsLag[lag > 3 ? 3 : lag]++;
                    j->mark = j->late ? ((now - 1) & HFNUM_FRNUM_WRAP) : now;
                    j->state = BJ_CS_WAIT;
                } else if (h & (HCINT_NAK | HCINT_NYET)) {
                    /* TT busy: start again in the slot. */
                    if (++j->busy >= SSPLIT_BUSY_MAX) {
                        bj_finish(unit, j, &free, SPX_NAK, SPS_BUSY); left--;
                    } else {
                        bj_release(unit, j, &free);
                        j->state = BJ_WAIT_SLOT;
                        j->mark = now;
                    }
                } else {
                    bj_finish(unit, j, &free, SPX_FATAL, SPS_OTHER); left--;
                }
                break;

            case BJ_CS_WAIT:
                /* The first complete-split one microframe after the
                 * start-split (at once for a late one), and only in its turn
                 * - see cs_turn. */
                if (cs_turn(jobs, n, j, now, cs_uf)) {
                    cs_uf = now;
                    dwc2_chan_start_split(unit, j->ch, j->hcchar,
                                          j->splt | HCSPLT_COMPSPLT,
                                          j->dir_in ? j->hctsiz
                                                    : (j->hctsiz & ~HCTSIZ_XFERSIZE_MASK),
                                          j->dma_bus);
                    j->armed_at = now;
                    j->state = BJ_CS;
                }
                break;

            case BJ_CS:
                h = dwc2_rd(regs, HC_REG(j->ch, HCINT));
                if (!(h & HCINT_CHHLTD)) {
                    if (dwc2_uf_since(now, j->armed_at) > BATCH_HALT_UF) {
                        /*
                         * Too late for this transaction either way - but NOT
                         * an error. Seen in testing: the unit task held off
                         * for 200ms+ mid-batch, the channel had halted with
                         * ACK long before, and failing the poll as a host
                         * error sent hid.class towards giving up a wireless
                         * keyboard. A late batch is "no answer this time":
                         * poll again at the next interval, as for a NAK. A
                         * channel that truly never halts is stopped by
                         * bj_abort either way.
                         */
                        bj_note(unit, j, "no halt", now, start, stuck);
                        bj_abort(unit, j, &free, SPX_NAK, SPS_OTHER);
                        left--;
                    }
                    break;
                }
                dwc2_chan_collect(unit, j->ch, &j->res);
                j->cs_h = j->res.hcint;
                h = split_hcint(unit, j->cs_h, j->dir_in, TRUE);
                if (h & (HCINT_XFERCOMP | HCINT_NAK)) {
                    ULONG d = dwc2_uf_since(now, j->ss_uf);

                    unit->du_SpxAnsDelta[d > 15 ? 15 : d]++;
                }
                if (h & HCINT_XFERCOMP) {
                    bj_finish(unit, j, &free, SPX_OK, SPS_OK); left--;
                } else if (h & HCINT_STALL) {
                    bj_finish(unit, j, &free, SPX_STALL, SPS_OTHER); left--;
                } else if (h & (HCINT_AHBERR | HCINT_BBLERR)) {
                    bj_finish(unit, j, &free, SPX_FATAL, SPS_OTHER); left--;
                } else if ((h & HCINT_FRMOVRUN) && !(h & HCINT_XACTERR)) {
                    unit->du_SpxFrmOvrun++;
                    bj_finish(unit, j, &free, SPX_NAK, SPS_OTHER); left--;
                } else if (h & (HCINT_XACTERR | HCINT_FRMOVRUN | HCINT_DATATGLERR)) {
                    /* The whole transaction has to be started again. */
                    if (++j->xact >= XACT_MAX) {
                        bj_finish(unit, j, &free, SPX_XACT, SPS_XACT); left--;
                    } else {
                        bj_release(unit, j, &free);
                        j->state = BJ_WAIT_SLOT;
                        j->mark = now;
                    }
                } else if (h & HCINT_NYET) {
                    /* Not finished yet: ask again next microframe, inside
                     * the window, with a count beside it. */
                    if (dwc2_uf_since(now, j->ss_uf) > NYET_UFRAMES_PERIODIC ||
                        ++j->nyets >= NYET_MAX_PERIODIC) {
                        bj_finish(unit, j, &free, SPX_NAK, SPS_NYET); left--;
                    } else {
                        j->mark = now;
                        j->state = BJ_CS_WAIT;
                    }
                } else if (h & HCINT_NAK) {
                    bj_finish(unit, j, &free, SPX_NAK, SPS_DEVNAK); left--;
                } else {
                    bj_finish(unit, j, &free, SPX_FATAL, SPS_OTHER); left--;
                }
                break;
            }
        }
    }

    /* Accounting, as for a serial poll. */
    end = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
    total = dwc2_uf_since(end, start);
    if (total > 64)
        total = 64;                     /* a stopped or wrapped counter */
    if (first_arm == 0xFFFFFFFF) {
        unit->du_SpxSlotUf += total;
    } else {
        ULONG w = dwc2_uf_since(first_arm, start);

        if (w > total)
            w = total;
        unit->du_SpxSlotUf += w;
        unit->du_SpxXactUf += total - w;
    }
    unit->du_SpxPolls += n;
    for (i = 0; i < n; i++) {
        struct Dwc2SplitJob *j = &jobs[i];

        j->res.split_why = (UBYTE)(j->rc == SPX_OK ? SPS_OK : j->why);
        split_account(unit, j->rc, j->why, j->acked, j->ss_uf, j->late, j->nyets);
        log_split(unit, j->io, "int", j->rc, j->ss_h, j->cs_h, j->nyets);
        split_report(unit);
    }
    return total;
}

/*
 * One packet for control or bulk, retried until it is done or `deadline`
 * (ms clock) passes. Returns a UHIOERR code, 0 on success.
 */
BYTE dwc2_split_retry(struct DWC2Unit *unit, int ch, struct IOUsbHWReq *io,
                      ULONG hcchar, BOOL dir_in, ULONG hctsiz, ULONG dma_bus,
                      ULONG deadline, struct Dwc2ChanResult *res)
{
    ULONG naks = 0, setup_naks = 0;
    BOOL  setup = (hctsiz & HCTSIZ_PID_MASK) == HCTSIZ_PID_SETUP;

    for (;;) {
        int rc = dwc2_split_xact(unit, ch, io, hcchar, dir_in, FALSE, hctsiz,
                                 dma_bus, res);
        switch (rc) {
        case SPX_OK:    return 0;
        case SPX_STALL: return UHIOERR_STALL;
        case SPX_XACT:  return UHIOERR_TIMEOUT;
        case SPX_FATAL: return UHIOERR_HOSTERROR;
        default:        break;              /* SPX_NAK */
        }
        /*
         * A DEVICE NAKing a SETUP is a protocol error ("A function may not
         * respond to a SETUP token with either STALL or NAK", USB 2.0 8.5.3),
         * so the 2002 errata (Figure 11-49) makes it count towards the usual
         * three strikes instead of being retried until the request's timeout
         * - up to seconds of a dead device holding the unit task. A busy TT
         * refusing the START-split (SPS_BUSY) is not the device and is still
         * retried as before.
         */
        if (setup && res->split_why == SPS_DEVNAK && ++setup_naks >= 3)
            return UHIOERR_TIMEOUT;
        if ((LONG)(dwc2_now_ms(unit) - deadline) >= 0)
            return UHIOERR_NAKTIMEOUT;
        /* A few quick retries, then back off to 1ms: a device that is
         * simply not ready yet must not have the task spinning flat out. */
        if (++naks < 8)
            dwc2_wait_uframe(unit);
        else
            dwc2_delay_ms(unit, 1);
    }
}
