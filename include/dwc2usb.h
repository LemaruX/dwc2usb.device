/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dwc2usb.h - shared types for dwc2usb.device.
 *
 * A Poseidon USB host controller driver for the Synopsys DWC2 core on
 * BCM2837-family Raspberry Pi hardware (Pi 3, Pi Zero 2 W), running under
 * PiStorm/Emu68.
 */

#ifndef DWC2USB_H
#define DWC2USB_H

#include <reset_guard.h>
#include <exec/types.h>
#include <exec/libraries.h>
#include <exec/devices.h>
#include <exec/lists.h>
#include <exec/ports.h>
#include <exec/tasks.h>
#include <exec/semaphores.h>
#include <exec/errors.h>
#include <exec/interrupts.h>
#include <dos/dos.h>

#include "usbhw.h"

#define DWC2_DEVICE_NAME    "dwc2usb.device"

/* One DWC2 core per Pi, so one unit. The device base still carries a unit
 * table so a second controller would not require reshaping the base. */
#define DWC2_MAX_UNITS      1

/* BCM2837's DWC2 implements 8 host channels. */
#define DWC2_NUM_CHANNELS   8

struct DWC2Unit;

/*
 * The channel budget: 0 is control, then bulk, then periodic. Bulk gets more
 * than one channel so that a device which NAKs indefinitely (a network or
 * serial adapter waiting for traffic - the core retries a non-periodic NAK in
 * hardware, so its channel simply never halts) cannot lock out a second bulk
 * device such as mass storage.
 */
#define DWC2_BULK_FIRST_CH  1
#define DWC2_BULK_CHANS     2
#define DWC2_BULK_SLOTS     8

/*
 * Interrupt scheduling (src/xfer_intr.c). A pending interrupt request owns a
 * slot for its whole life but a channel only while an attempt is in flight.
 */
#define DWC2_INT_FIRST_CH   (DWC2_BULK_FIRST_CH + DWC2_BULK_CHANS)
/* The last two channels are reserved for isochronous: ONE PER STREAM, so two
 * streams can run at once. Only one packet of a stream is ever armed on the
 * hardware; the frames ahead of it are staged in memory - see
 * struct Dwc2IsoSlot. */
#define DWC2_ISO_CH0        (DWC2_NUM_CHANNELS - 2)
#define DWC2_ISO_CH1        (DWC2_NUM_CHANNELS - 1)
#define DWC2_INT_LAST_CH    DWC2_ISO_CH0
#define DWC2_INT_SLOTS      32
#define DWC2_INT_BUF        1024    /* per channel: one max-size HS packet */

struct Dwc2IntSlot {
    struct IOUsbHWReq  *io;         /* NULL = free                        */
    ULONG               due;        /* ms clock: next attempt             */
    ULONG               deadline;   /* ms clock: UHFF_NAKTIMEOUT expiry   */
    ULONG               started;    /* ms clock: current attempt began    */
    ULONG               xfer, pkts; /* current attempt's HCTSIZ numbers   */
    UBYTE               ch;         /* channel in use, 0xFF = none        */
    UBYTE               errs;       /* consecutive transaction errors     */
    UBYTE               irq;        /* this attempt's halt raises an interrupt */
    BOOL                has_deadline;
};

/*
 * A bulk transfer in progress (src/xfer_bulk.c). Like the interrupt slots,
 * a request owns one of these for its whole life but a channel only while a
 * chunk is actually on the bus, so the unit task is never inside a transfer
 * and every other device keeps being serviced between chunks.
 */
struct Dwc2BulkSlot {
    struct IOUsbHWReq  *io;         /* NULL = free                        */
    ULONG               done;       /* caller bytes completed             */
    ULONG               chunk;      /* caller bytes in the chunk in flight*/
    ULONG               xfer, pkts; /* what was programmed into HCTSIZ    */
    ULONG               started;    /* ms clock: chunk began              */
    ULONG               deadline;   /* ms clock: NAK timeout expiry       */
    UBYTE               ch;         /* channel in use, 0xFF = none        */
    UBYTE               errs;       /* consecutive transaction errors     */
    BOOL                has_deadline;
    BOOL                zlp_owed;   /* a terminating zero-length OUT left */
    BOOL                in_zlp;     /* the chunk in flight IS that packet */
    BOOL                direct;     /* OUT chunk DMA'd from the caller's
                                       own buffer, not the bounce buffer */
};

/*
 * The control transfer in progress (src/xfer_ctrl.c).
 *
 * Control transfers queue on du_CtrlQueue and run ONE AT A TIME on channel 0,
 * a stage per service pass - SETUP, DATA, STATUS - so the unit task is never
 * inside one: each stage is advanced when its channel halts. Control
 * transfers to different devices could run on different channels at once;
 * one channel is enough here, because what had to stop was a control transfer
 * holding up bulk, interrupt and audio.
 */
struct Dwc2CtrlXfer {
    struct IOUsbHWReq  *io;         /* NULL = idle                        */
    APTR                buf;        /* the stage in flight: bounce buffer */
    ULONG               maplen;     /*   and its CachePreDMA length       */
    ULONG               dmaflags;
    ULONG               hcchar;     /* without the direction bit          */
    ULONG               mps, xfer;  /* IN data stage reserves whole packets */
    ULONG               actual;     /* data-stage bytes moved             */
    ULONG               pid;        /* split data stage: next DATA0/1     */
    ULONG               timeout;    /* ms, per stage (a whole split xfer) */
    ULONG               stage_end;  /* ms clock: this stage's deadline    */
    ULONG               retry_at;   /* ms clock: start the stage no sooner*/
    UWORD               wlen;
    UBYTE               stage;      /* CS_SETUP / CS_DATA / CS_STATUS     */
    UBYTE               attempt;    /* restarts from SETUP so far         */
    UBYTE               xacterr;    /* transaction errors this stage      */
    UBYTE               setup_naks; /* split: device NAKs to a SETUP      */
    UBYTE               quick;      /* split: NAK retries before backing off */
    BOOL                running;    /* a stage is on the channel          */
    BOOL                dir_in;
    BOOL                split;
};

/* Internal CLEAR_TT_BUFFER requests (xfer_ctrl.c), queued at the head of the
 * control queue so they never collide with a transfer on channel 0. */
#define DWC2_TT_REQS        4

/*
 * A real-time isochronous stream (src/xfer_iso.c).
 *
 * usbaudio.class registers one of these per direction with
 * UHCMD_ADDISOHANDLER, then starts and stops it; the driver pulls audio to
 * send (or pushes audio received) by calling the class's hooks, one buffer
 * per frame. Isochronous has NO handshake and NO retries: a frame that is
 * missed is gone, and is heard as a click.
 */
/*
 * Unit task priority, and the raised priority used WHILE AN ISO STREAM RUNS.
 *
 * 20 is the resting value. It deliberately sits level with input.device: at 25
 * the task outranks it, which fixed poll lateness outright but was imperceptible
 * for the mouse and makes a runaway loop take the whole machine down instead of
 * merely degrading it.
 *
 * Isochronous is the case that genuinely needs it. There is no way to queue
 * ahead on this core, so a packet missed is a hole in the audio - and being
 * merely WOKEN on time is not enough if the task then waits tens of
 * milliseconds for a time slice. The raise lasts only as long as audio is
 * actually playing.
 */
#define DWC2_TASK_PRI       20
/*
 * RAISED TO 25 WHILE A STREAM RUNS.
 *
 * At the resting priority, dragging a player window produced 60 MISSED FRAMES
 * with a real player - the staged queue running dry, because a window drag's
 * RTG blits starved this task for longer than the 12 staged frames (see
 * DWC2_ISO_SLOTS). That is a different fault from the class's stale replays,
 * and it is ours. (On an idle machine the raise makes no difference: nothing
 * is starving the task.)
 *
 * 25 because input.device is 20 and a window drag is done by Intuition's
 * handler in that task's context: at equal priority we merely round-robin with
 * the very work that is starving us, and AmigaOS gives equal priorities a
 * quantum of tens of milliseconds. One step above is enough to preempt it.
 *
 * The risk is real and unchanged - above input.device a runaway loop takes the
 * machine down rather than degrading it - but `SPIN_YIELD` in task.c already
 * bounds that: after 64 consecutive no-sleep passes the task sleeps regardless
 * of what the engines claim. And the raise lasts only while audio is actually
 * playing; iso_update_pri() puts it back the moment the stream stops.
 *
 * MEASURE AGAINST MISSED FRAMES (gap 4+), NOT SEAMS. Seams are the class's
 * fault and this cannot touch them.
 */
#define DWC2_TASK_PRI_ISO   25

/* Two, because that is how many channels are reserved for isochronous
 * (DWC2_ISO_CH0 and CH1, one per stream). iso_add() refuses a third with
 * UHIOERR_OUTOFMEMORY, so a larger number here only allocated staging buffers
 * for streams that could never run - 24KB of them. A sound card registers two
 * streams, OUT and the microphone IN, so two is also what the common case
 * needs. */
#define DWC2_ISO_STREAMS    2       /* concurrent iso endpoints */
#define DWC2_ISO_BUF        1024    /* per slot: one max-size packet */

/*
 * How many frames of audio are prepared ahead of the hardware.
 *
 * This is the slack that lets a late unit task cost nothing: the interrupt
 * server dispatches one staged packet per frame, so the task may miss this
 * many consecutive frames before the wire goes hungry.
 *
 * TWELVE, because that is what the class itself expects. usbaudio.class
 * advertises urti_OutPrefetch = 2048 bytes - about twelve frames at 44.1kHz -
 * and manages its ring assuming the driver runs that far ahead. At four we
 * read close to its write point and picked up data that was not the
 * continuation of what we had just sent; measured bad seams per 8000 packets
 * were 8/8/6 at depth two, 0/2/0 at four and 0/0/0 at twelve. The cost is
 * DWC2_ISO_BUF of DMA memory per slot per stream.
 *
 * Under CPU load the seam count rose at every depth alike (4 and 12 measured
 * the same), so depth was never the cause there: those clicks were a race in
 * the order the class's hook and its mixer ran, fixed by calling the hook
 * under Disable() (stream_pull in xfer_iso.c).
 */
/*
 * ADAPTIVE DEPTH. DWC2_ISO_SLOTS is now the ring's CAPACITY; how
 * many of those slots are kept filled is decided at run time:
 *
 *   - a stream starts at the session's learned depth, initially
 *     DWC2_ISO_DEPTH_MIN (12, everything above still holds for it);
 *   - if a refill finds DWC2_ISO_LOW_WATER or fewer packets still staged, the
 *     task was held off long enough to nearly starve the wire, and the learned
 *     depth steps up - 12 -> DWC2_ISO_DEPTH_MID (64) -> DWC2_ISO_SLOTS (128) -
 *     for the rest of the session (until the driver is unloaded); later
 *     streams prime straight to it;
 *   - growth is one extra packet per pass, never a burst; there is no
 *     shrinking, so it cannot oscillate.
 *
 * Why: on some setups any window drag stops task switching (Forbid()-like)
 * for up to 127ms. Twelve staged frames ran dry 136-335 times per drag test; a
 * fixed 64 cut it to 1 with no extra class replays. A fixed 64 for everyone
 * costs ~52ms of latency on machines that never stall; this pays it only where
 * it is needed, with no setting for the user to find. The same technique as an
 * adaptive jitter buffer.
 */
#define DWC2_ISO_SLOTS      128
#define DWC2_ISO_DEPTH_MIN  12
/* Middle step. Measured with a test that repeatedly holds off task
 * switching: 64 rides out 50ms stalls (3 gaps in 33 holds) but not 100ms ones
 * (31 in 30) - and window drags can reach 127ms - so a machine that still
 * nearly runs dry at 64 goes on to the full ring. */
#define DWC2_ISO_DEPTH_MID  64
#define DWC2_ISO_LOW_WATER  3

/*
 * How long the unit task may sleep on the TIMER while the SOF interrupt is
 * pacing it. The interrupt wakes it every frame, so this is only the safety
 * net for SOF stopping (interrupt mode off, or the storm guard tripping):
 * short enough that audio recovers, long enough that the timer costs nothing.
 */
#define DWC2_ISO_SOF_FALLBACK_MS    20

/*
 * One prepared packet. A stream owns DWC2_ISO_SLOTS of these and ONE hardware
 * channel: only one packet is ever armed on the core, and the rest wait in
 * memory until the interrupt server takes them, one per frame.
 *
 * A channel can hold one transfer, so with nothing staged behind it the task
 * would have to run inside the right millisecond, every millisecond, or a
 * frame goes out empty. Controllers with a descriptor list or a transfer ring
 * queue several frames ahead in HARDWARE; buffer-DMA gives us no such queue,
 * so the queue is kept in software here and drained on the frame clock. That
 * turns "be on time this millisecond" into "be on time within DWC2_ISO_SLOTS
 * milliseconds" - and a warbling sine was the sound of not managing it.
 */
struct Dwc2IsoSlot {
    struct IOUsbHWBufferReq br;     /* held until the packet has gone     */
    ULONG               xfer;       /* bytes programmed                   */
    /*
     * The channel registers, COMPUTED IN ADVANCE by the unit task so that the
     * interrupt server has only to write them. Everything expensive - calling
     * the class's hook, the memcpy, CachePreDMA - happens while preparing;
     * dispatch is four register writes. ODDFRM is NOT included: the server
     * sets it from HFNUM at the moment it arms.
     */
    ULONG               hcchar, hctsiz, hcdma;
    /* What the channel reported, captured by the server as it retires the
     * packet - the task reads these later, long after the registers have been
     * reused by the next packet. */
    ULONG               hcint, hctsiz_end;
    ULONG               hcint_begin;    /* two-part split: BEGIN's halt */
    ULONG               offset;     /* where this packet starts in the
                                     * class's buffer - captured when the
                                     * slot was filled, because the queue
                                     * separates that from the copy */
    UBYTE               state;      /* DWC2_SLOT_*                        */
};

/*
 * A prepared packet's life. The unit task moves FREE -> READY and
 * INFLIGHT -> FREE; the interrupt server moves READY -> INFLIGHT and nothing
 * else. One writer per transition is what makes this safe without a lock.
 */
#define DWC2_SLOT_FREE      0       /* nothing here; the task may fill it */
#define DWC2_SLOT_READY     1       /* prepared, waiting for a frame      */
#define DWC2_SLOT_INFLIGHT  2       /* armed on the channel               */
#define DWC2_SLOT_DONE      3       /* gone; waiting for the task to reap */

struct Dwc2IsoStream {
    struct IOUsbHWRTIso *rt;        /* NULL = free; also the identity the
                                     * stack passes back in iouh_Data     */
    struct IOUsbHWReq  *io;         /* the ADDISOHANDLER request's fields */
    UBYTE               addr, ep, dir_in, running;
    UWORD               mps;
    UWORD               interval;   /* frames (FS) or microframes (HS)    */
    ULONG               next_frame; /* frame number the next packet is due */
    ULONG               last_cycle; /* ms clock: last time a buffer moved  */
    /*
     * A SOFTWARE QUEUE OF PREPARED PACKETS, drained by the interrupt server
     * one per frame.
     *
     * Controllers with a descriptor list or a transfer ring queue ahead in
     * hardware - four to eight frames, or a ring holding the class's whole
     * 2048-byte prefetch - so a late driver costs nothing. This core has no
     * descriptor DMA and holds exactly one packet, which is why a missed pass was
     * heard as a hole in the audio. We cannot queue in hardware, so we queue
     * in software and let SOF do the draining: with DWC2_ISO_SLOTS staged, the
     * task may miss that many consecutive frames and the wire never notices.
     *
     * Three indices, and which side moves each one matters:
     *   tail - the task fills here          (task advances)
     *   head - the server dispatches here, and RETIRES the finished packet
     *          before moving on             (server advances)
     *   reap - the task collects here: cache ops and the class's done hook
     *                                        (task advances)
     *
     * `head` MUST be advanced by the server. Left to the task, the head slot
     * stays INFLIGHT until a task pass retires it and the wire rate is pinned
     * to the task rate - the queue buys nothing at all (measured: not one
     * packet at the correct one-frame spacing, 4254 of them three frames
     * apart). Only the cheap part belongs in the server;
     * only the slow part belongs in the task.
     */
    struct Dwc2IsoSlot  slot[DWC2_ISO_SLOTS];
    UBYTE               head, tail, reap;
    UBYTE               depth;      /* slots kept filled now (adaptive)   */
    UBYTE               staged;     /* filled and not yet reaped          */
    UBYTE               low_staged; /* lowest seen at a refill, this run  */
    UBYTE               ch;         /* one channel per stream: only ever one
                                     * packet of a stream is in flight       */
    /* The frame the NEXT packet is aimed at. Packets are armed one per frame
     * in strict succession, ahead of the hardware, so the wire never has a
     * gap even when a task pass is late. See stream_cycle. */

    /*
     * WHERE THE PACKETS ACTUALLY LANDED.
     *
     * Counting packets armed proves only that we called the hardware 1000
     * times a second; it says nothing about which frame each one went out in.
     * HCCHAR.ODDFRM is PARITY, so a packet armed a moment too late does not
     * slip by one frame, it slips by TWO - and the next one can then bunch up
     * behind it. A stream can therefore show a perfect packet count and still
     * be delivering 2,0,2,0 instead of 1,1,1,1, which is silence and doubled
     * data alternating - audible, and invisible to every counter we had.
     *
     * gap_hist[n] counts consecutive sends whose HFNUM differed by n; [4] is
     * "4 or more". A healthy full-speed stream is almost entirely gap_hist[1].
     */
    ULONG               last_send_frame;
    ULONG               gap_hist[5];

    /*
     * WHAT THE CLASS ACTUALLY HANDED US, every packet.
     *
     * gap_hist says the packets went out on time; it says nothing about what
     * was in them. A frame carrying a SHORT packet - or none at all because
     * the class had nothing ready that millisecond - is just as audible as a
     * missing frame, and the sampled dumps only ever looked at a dozen packets
     * out of five thousand.
     *
     * At 44.1kHz stereo 16-bit the only correct lengths are 176 and 180
     * (44 or 45 stereo frames). Anything else is a defect:
     *   [0] zero      the class had nothing - a silent frame
     *   [1] short     under 176 - a partial frame
     *   [2] 176       correct
     *   [3] 180       correct
     *   [4] other     over 180, including anything we clamped to mps
     */
    ULONG               len_hist[5];
    UWORD               len_min, len_max;
    ULONG               underruns;  /* hook gave a length but no buffer */

    /*
     * IS THE AUDIO CONTINUOUS ACROSS PACKET BOUNDARIES?
     *
     * Every other counter here checks packets one at a time - content,
     * length, which frame each went out in - and they all read perfect while
     * an occasional click is still audible. None of them can see a STEP
     * IN THE WAVEFORM between the last sample of one packet and the first of
     * the next: both packets are valid, the join is not.
     *
     * A 440Hz sine at 44.1kHz and amplitude ~8190 moves at most ~513 between
     * adjacent samples, so a join bigger than that is a discontinuity the
     * speaker reproduces as a click. jump_hist buckets |delta| across every
     * boundary; a handful of large ones per second is the fault we are after.
     */
    WORD                last_sample;
    BOOL                have_last_sample;
    ULONG               jump_hist[6];   /* <256 <512 <1k <2k <4k >=4k */
    ULONG               jump_max;

    /*
     * ...AND INSIDE EACH PACKET, not only at the seams.
     *
     * jump_hist only looks where one packet meets the next. AHI mixes in
     * 2048-sample blocks - about 46ms, roughly every 46 packets - so a step it
     * introduces at a block boundary lands in the MIDDLE of a packet almost
     * every time, exactly where nothing was looking. A recording of the output
     * showed an artifact at 21.2Hz and AHI's block rate is 21.5Hz, which is
     * the reason to check.
     *
     * Same threshold as the seams: for this tone ~401 counts between adjacent
     * samples is the most a continuous waveform can move.
     */
    ULONG               step_hist[6];
    ULONG               step_max;
    ULONG               step_worst_pkt;  /* which packet held the worst one */

    /* What the previous packet was copied from, so a bad seam can say what
     * actually went wrong rather than only that it happened. */
    APTR                prev_src;
    ULONG               prev_len;
    ULONG               seam_logged;

    /*
     * THE CLASS REPLAYING A BUFFER IT HAS NOT REMIXED YET.
     *
     * usbaudio.class keeps TWO buffers, not a ring. When one is exhausted its
     * request hook does `Cause(&nam_PlayerInt)` to schedule AHI's mixer, sets
     * nam_USBCount = 0, and then - in the same call - reloads
     * `ubr_Buffer = nam_USBBuffer[nam_NextBufR]`. But nam_NextBufR is written
     * ONLY inside that softint. If the mixer has
     * not run yet, the hook hands back the buffer we have just finished, and
     * the class reports nothing at all: no underrun, no flag.
     *
     * That is a jump back to the START OF THE BUFFER WE WERE ALREADY READING,
     * i.e. exactly one buffer length, and it is the full-amplitude click.
     *
     * NOTE WHAT DOES NOT IDENTIFY IT. The two buffers are at fixed addresses,
     * so an ordinary alternation from the higher to the lower is also a
     * "backward" jump - measured, 798 of 1500 switches, which is simply half
     * of them. Direction says nothing. The fault is switching to the buffer
     * we were ALREADY IN, which is why cur_base is tracked and compared.
     */
    ULONG               reloads;    /* hook handed back a new buffer     */
    ULONG               replays;    /* ...the SAME one again: stale      */
    LONG                replay_delta;   /* the most recent stale jump    */
    APTR                cur_base;   /* base of the buffer being read     */
    BOOL                primed;     /* channel's invariant regs written  */

    /* SPLIT ISOCHRONOUS OUT: the stream sits behind a high-speed hub's TT.
     * A packet of up to 188 bytes goes as ONE start-split (XACTPOS ALL); a
     * larger one as BEGIN + END (see split_part below). Isoc OUT has no
     * complete-split. The port runs at high speed, so HFNUM counts
     * MICROFRAMES here. */
    UBYTE               split;
    ULONG               hcsplt;     /* SPLTENA | ALL | hub addr | hub port */
    UWORD               split_frame;    /* last frame (HFNUM>>3) sent in  */
    BOOL                split_sent;     /* split_frame is valid           */
    ULONG               split_big;      /* packets > 188 bytes (48kHz)    */
    UWORD               split_logged;   /* start-split results logged     */
    /* A packet over 188 bytes (48kHz) goes as BEGIN + END start-splits in
     * consecutive microframes. split_part set = BEGIN is out, sent in
     * microframe split_uf, and END is due in the next one. */
    UBYTE               split_part;
    UBYTE               split_held;     /* BEGIN slipped two uframes      */
    /* The END armed AHEAD on the other iso channel, together with its BEGIN
     * (0xFF = none); see stream_dispatch. */
    UBYTE               split_end_ch;
    ULONG               split_slips;    /* ...how often (END still sent)  */
    ULONG               split_tgt_uf[8]; /* start-splits aimed at each uframe (measurement) */
    /* Did a split packet go out in the microframe it was armed for? Checked
     * at the next SOF: a channel that has not halted by then slipped. */
    UBYTE               chk;            /* 0 none, 1 ALL, 2 END           */
    UBYTE               chk_ch;         /* channel the checked packet is on */
    UWORD               chk_uf;
    ULONG               slips_all, slips_end;
    UWORD               split_uf;
    ULONG               split_two;      /* two-part packets started       */
    ULONG               split_lost;     /* END not sent: missed uframe or
                                         * BEGIN not accepted              */
    UWORD               lost_delta[4];  /* first ENDs not sent: uframes   */
    ULONG               lost_hcint[4];  /* since BEGIN, and its HCINT     */
    ULONG               lost_pkt[4];    /* ...and which packet (split_two) */

    /* The last buffer request, carried into the next hook call (see
     * stream_pull) - the class treats this as state, not a blank form. */
    struct IOUsbHWBufferReq last_req;

    /*
     * WHERE WE HAVE READ UP TO IN THE CLASS'S BUFFER.
     *
     * usbaudio.class hands back the SAME buffer pointer call after call and
     * expects the driver to advance through it. stream_pull() does that by
     * advancing ubr_Buffer before handing the request back, so the class is
     * told where we actually reached rather than having to infer it.
     *
     * Without it every packet was copied from the START of the buffer, so
     * consecutive frames carried IDENTICAL audio - proven in the log by
     * thirteen packets running with the same pointer and the same samples.
     * That put a discontinuity on every frame boundary, which a recording of
     * the output showed as a comb on the 1000Hz frame grid, 32dB LOUDER than
     * the tone itself. It is why three completely different waveforms all
     * sounded the same: what was audible was the repeat rate, not the audio.
     *
     * `offset` is unused: nothing sets it to anything but zero. It is left in
     * place because the copy path adds it harmlessly and that path is the one
     * piece of this driver with a hard per-frame deadline.
     */
    ULONG               offset;     /* vestigial: always 0, see above */
};

/*
 * When each periodic endpoint was last polled, kept ACROSS requests.
 *
 * Poseidon's classes resubmit an interrupt request the moment it completes,
 * so without this the next poll goes out immediately - the device has just
 * reported, NAKs, and the attempt is wasted. Behind a transaction translator
 * that waste is 0.4-1.25ms of spinning per delivered report. The endpoint's
 * interval is a property of the endpoint, not of one request.
 */
#define DWC2_EP_TRACK       32

struct Dwc2EpPoll {
    UBYTE               addr, ep, dir, used;
    ULONG               last;       /* ms clock of the last attempt */
};

/* Start microframe assigned to a FS/LS periodic endpoint behind a TT: see
 * split_slot() in src/split.c. */
struct Dwc2SplitSlot {
    UBYTE               hub, addr, ep, slot;    /* hub 0 = entry free */
    UWORD               cost;                   /* FS byte-times budgeted */
    UWORD               pad;
    ULONG               used;                   /* ms clock of the last poll */
};
#define DWC2_SPLIT_SLOT_TRACK 8

/*
 * ROM-ABLE: THE DRIVER HAS NO WRITABLE GLOBALS. A Kickstart ROM is read-only,
 * so every variable lives in the device base (allocated by Exec, in RAM) or in
 * the unit, and is reached through a pointer the code is given: the base in
 * a6 at the device vectors, the unit in tc_UserData / is_Data / the reset
 * guard's user data. SysBase is kept in the base and copied into the unit, and
 * every function that calls Exec loads it into a local named SysBase (the
 * proto headers' inline calls use that name). The build defines __NOLIBBASE__,
 * so a function that forgets the local fails to COMPILE rather than silently
 * reading address 4, which is chip RAM over the Amiga bus under PiStorm
 * (~2 us a read, measured). `make romcheck` fails on any .data or .bss.
 * The method was contributed by flype, here with SysBase kept in the base.
 */

/* The devicetree results bring-up records (src/unit.c). */
struct Dwc2Hw {
    UBYTE   stage;              /* how far bring-up got (Dwc2Diag) */
    BOOL    pi5_mode;           /* TRUE on BCM2712 (Pi 5 / CM5): 1:1 DMA, GIC */
    APTR    mbox;               /* mailbox registers */
    APTR    intc;               /* Pi 3 ARM interrupt controller */
    ULONG   gic_irq;            /* Pi 5 / CM5 GIC-400 INTID (0 = legacy intc) */
    ULONG   usbirq[3];          /* the USB node's "interrupts" cells */
    ULONG   usbirq_n;
};

/* The Pi-RAM windows from the devicetree /memory node (src/dma.c). */
#define DWC2_DMA_WINDOWS 8
struct Dwc2DmaWin {
    ULONG   lo[DWC2_DMA_WINDOWS], hi[DWC2_DMA_WINDOWS];
    ULONG   n;
    BOOL    read;               /* /memory has been read */
};

/* The RAM log (src/debug.c): a head that is never overwritten, then a ring.
 * Logging has no context to be given, so dwc2_log() finds this through its
 * public semaphore (first member: FindSemaphore returns its address). */
#define DWC2_LOG_SEMNAME    "dwc2usb.log"
#define DWC2_LOG_HEAD       4096
#define DWC2_LOG_RING       12288
struct Dwc2Log {
    struct SignalSemaphore sem;             /* MUST stay first */
    ULONG   head_len, ring_pos, dropped;
    BOOL    ring_wrapped;
    BOOL    line_start;                     /* LOGTIME builds */
    struct ExecBase *sysbase;
    UBYTE   head[DWC2_LOG_HEAD];
    UBYTE   ring[DWC2_LOG_RING];
};

struct DWC2Device
{
    struct Library          dd_Lib;
    BPTR                    dd_SegList;     /* handed back by Expunge; 0 = ROM */
    struct SignalSemaphore  dd_Lock;        /* guards dd_Units */
    struct DWC2Unit        *dd_Units[DWC2_MAX_UNITS];
    /* Quiesces the controller before an Amiga reset (Ctrl-Amiga-Amiga or
     * ColdReboot) - see dwc2_reset_quiesce. emu68-common, vendored. Installed
     * at the FIRST OPEN, not at init: at cold start from ROM keyboard.device
     * does not answer the guard's request yet and the guard busy-waits. */
    struct reset_guard      dd_ResetGuard;
    BOOL                    dd_GuardTried;  /* install attempted */
    BOOL                    dd_GuardOn;     /* installed: remove at expunge */

    /* Driver-wide state, kept here rather than in globals (see the ROM-ABLE
     * note above). */
    struct ExecBase        *dd_SysBase;
    struct DWC2Unit        *dd_Unit;        /* the active unit, NULL if none */
    UWORD                   dd_State;       /* UHSF_*, zero until bring-up */
    APTR                    dd_RegsBase;    /* DWC2 MMIO base */
    BOOL                    dd_HwReady;     /* bring-up attempted */
    struct Dwc2Hw           dd_Hw;
    struct Dwc2DmaWin       dd_Win;
    struct Dwc2Log          dd_Log;
};

/*
 * Per-controller state. Owned by the unit task; BeginIO only ever appends to
 * du_CmdPort, never touches hardware.
 */
struct DWC2Unit
{

    APTR                    du_Regs;        /* DWC2 MMIO base, NULL if none */

    /* ROM-able: the context every function reaches through the unit. */
    struct ExecBase        *du_SysBase;     /* copied from dd_SysBase */
    struct DWC2Device      *du_Dev;         /* back to the device base */
    struct Device          *du_TimerBase;   /* the unit task's timer.device */
    ULONG                   du_StuckLogged; /* dwc2_chan.c: log the first few */
    ULONG                   du_RacedLogged; /* dwc2_chan.c: log the first few */
    ULONG                   du_BjNoted;     /* split.c: batch notes logged */
    ULONG                   du_HwDumps;     /* dwc2_chan.c, HWDUMP builds */

    struct Task            *du_Task;
    APTR                    du_Stack;
    struct Task            *du_Creator;     /* signalled once the task is up */
    struct MsgPort         *du_CmdPort;     /* BeginIO -> task */

    UWORD                   du_State;       /* UHSF_* */

    /* Owned by the unit task: a timerequest's reply port has to belong to
     * the task that waits on it, so the task opens this itself. */
    struct MsgPort         *du_TimerPort;
    struct timerequest     *du_TimerReq;
    BOOL                    du_TimerOpen;

    /* The driver's clock (dwc2_now_ms). du_SysTimer is the Pi's system
     * timer, or NULL to fall back to GetSysTime (no devicetree: WinUAE). */
    APTR                    du_SysTimer;
    ULONG                   du_ClockOffset;     /* added to every reading */
    ULONG                   du_ClockT0, du_ClockSys0;  /* one-minute check */
    BOOL                    du_ClockChecked;

    /*
     * Controller-owned DMA bounce buffer: one cache-line-aligned block the
     * DWC2 reads and writes. Caller buffers are never handed to the
     * controller directly - they may be unaligned, odd-sized, or in RAM the
     * VideoCore bus cannot reach.
     */
    APTR                    du_DmaAlloc;    /* as returned by AllocMem */
    UBYTE                  *du_DmaBuf;      /* 64-byte aligned within it */

    /* Root hub emulation. The DWC2 core has a single physical port. */
    UBYTE                   du_RootAddr;    /* address assigned by SetAddress */
    UBYTE                   du_RootConfig;
    UWORD                   du_PortStatus;  /* UPSF_* */
    UWORD                   du_PortChange;  /* UPCF_*, sticky until cleared */
    struct List             du_RootHubInt;  /* queued status-change requests */
    BOOL                    du_ReportedConn;/* CONNECTION as last read by the stack */
    BOOL                    du_LastConn;    /* CONN at the previous port sample */
    BOOL                    du_PendingDisc; /* a disconnect the stack must see */
    BOOL                    du_CoreDisabled; /* core disabled the port itself: reset the core */
    ULONG                   du_IntBareHalt;  /* interrupt halts with no status bit */
    /*
     * The STACK asked for the port to be disabled (ClearPortFeature
     * PORT_ENABLE), so the enable-change that follows is expected and must
     * NOT be reported as a device fault. See rh_update_port.
     */
    BOOL                    du_PortDisableAsked;
    /*
     * The stack disabled the port and the core will not notice the device
     * leaving (see rh_watch_disabled), so the task watches the line state.
     * du_DisWatchSince is valid only while du_DisWatch is set.
     */
    BOOL                    du_DisWatch;
    ULONG                   du_DisWatchSince;   /* ms, when the disable was done */
    ULONG                   du_DisLastHprt;     /* last HPRT0 logged while watching */
    UBYTE                   du_DisSe0;          /* polls in a row that saw SE0 */

    /* Bulk bounce buffers, separate from the control one so a control
     * transfer can never land in the middle of bulk data: DWC2_BULK_SIZE per
     * bulk channel, indexed by (channel - DWC2_BULK_FIRST_CH). */
    APTR                    du_BulkAlloc;
    UBYTE                  *du_BulkBuf;     /* 64-byte aligned within it */
    struct Dwc2BulkSlot     du_BulkSlot[DWC2_BULK_SLOTS];
    struct Dwc2BulkSlot    *du_BulkChan[DWC2_NUM_CHANNELS];  /* in flight */
    ULONG                   du_BulkNext;    /* round-robin start point */
    ULONG                   du_BulkReqs;    /* requests submitted   */
    ULONG                   du_BulkDirect, du_BulkCopied; /* OUT chunks */
    ULONG                   du_BulkChunks;  /* chunks started       */
    ULONG                   du_BulkBytes;   /* caller bytes moved   */
    ULONG                   du_BulkLogged;  /* transfers logged in full so far */
    ULONG                   du_CtrlLogged;  /* likewise for control transfers */
    struct List             du_CtrlQueue;   /* control requests waiting       */
    struct Dwc2CtrlXfer     du_Ctrl;        /* the one on channel 0           */
    ULONG                   du_CtrlHold;    /* ms clock: SET_ADDRESS recovery */
    BOOL                    du_CtrlHoldOn;  /* du_CtrlHold is in force        */
    /* Free entries in the non-periodic / periodic transmit request queues
     * of an idle core, read when the unit starts (see rh_port_reset). */
    UBYTE                   du_NpQIdle, du_PQIdle;
    struct IOUsbHWReq       du_TtReq[DWC2_TT_REQS];
    UBYTE                   du_TtUsed[DWC2_TT_REQS];
    ULONG                   du_SplitLogged; /* likewise for split transactions */

    /*
     * Data toggles: one bit per (endpoint, direction) per device address,
     * bit (ep | dirIn<<4); 1 = DATA1 is next. See xfer_bulk.c for the only
     * rules that change them.
     */
    ULONG                   du_Toggle[128];

    /* Interrupt scheduler state. */
    struct Dwc2IsoStream    du_IsoStream[DWC2_ISO_STREAMS];
    APTR                    du_IsoAlloc;
    UBYTE                  *du_IsoBuf;     /* DWC2_ISO_BUF per slot, per stream */
    ULONG                   du_IsoFrames;   /* buffers cycled through the hooks */
    UBYTE                   du_IsoDepth;    /* learned staging depth, kept for
                                             * the session - see ISO_SLOTS  */
    ULONG                   du_IsoErrors;   /* packets that did not complete */
    ULONG                   du_IsoDumped;   /* OUT packets dumped to the log */
    ULONG                   du_IsoSeen;     /* OUT packets offered to the dump */
    struct Dwc2EpPoll       du_EpLast[DWC2_EP_TRACK];
    struct Dwc2IntSlot      du_IntSlot[DWC2_INT_SLOTS];
    struct Dwc2IntSlot     *du_IntChan[DWC2_NUM_CHANNELS];  /* in flight */
    ULONG                   du_IntNext;     /* round-robin start point */
    APTR                    du_IntAlloc;
    UBYTE                  *du_IntBuf;      /* DWC2_INT_BUF per periodic channel */
    APTR                    du_SplitAlloc;
    UBYTE                  *du_SplitBuf;    /* DWC2_SPLIT_JOBBUF per interrupt
                                               slot: batched split polls */
    ULONG                   du_IntLogged;
    ULONG                   du_IntStuckLogged;
    /* Transaction errors that came with ACK or NAK beside them (the error
     * count restarted), and toggle errors on a non-split interrupt IN taken
     * as a NAK. Counted, and the first few logged. */
    ULONG                   du_XactRestart;
    ULONG                   du_IntTglNak;

    /*
     * Periodic timing statistics - how smoothly periodic endpoints are
     * actually being serviced - since the driver was loaded. Lateness: how long after its due time an
     * interrupt attempt actually started. Gap: time between successive
     * data-bearing completions from the same device address.
     */
    ULONG                   du_LateHist[6]; /* <1, 1-2, 2-4, 4-8, 8-16, >=16 ms */
    ULONG                   du_LateMax;
    ULONG                   du_GapHist[6];  /* <6, 6-10, 10-14, 14-20, 20-40, >=40 */
    ULONG                   du_LastData[128];

    /* Report trace: the last 64 data-bearing interrupt IN completions, and
     * how many reports had a non-zero first byte (a mouse's button byte) -
     * the first few of those are also logged in full. */
    struct Dwc2Trace {
        ULONG  t;           /* ms clock */
        UBYTE  addr, ep, len, pad;
        UBYTE  data[8];
    }                       du_Trace[64];
    ULONG                   du_TraceNext;
    ULONG                   du_Byte0Count;

    /* How periodic split transactions ended (SPS_*), and the NYETs that
     * successful ones needed in total. */
    ULONG                   du_SpxStat[6];
    ULONG                   du_SpxNyetSum;
    /* Periodic split TIMING (measurement): microframe the start-split was
     * armed in; microframes from arming to its halt; microframes from the
     * start-split to the device's definitive answer (data or NAK), clipped at
     * 15. Printed every SPX_TIMING_EVERY. */
    ULONG                   du_SpxArmUf[8];
    ULONG                   du_SpxSsLag[4];
    ULONG                   du_SpxAnsDelta[16];
    ULONG                   du_SpxTimingN;
    /* Successful periodic splits where the toggle the controller left in
     * HCTSIZ differs from a plain software flip. */
    ULONG                   du_TglDiff;
    /* Outcome of periodic splits by the microframe their start-split went in
     * (X & 7): data, device NAK, NYET give-up. Reset at each iso stream start
     * and printed at its stop, to see whether mouse give-ups cluster where
     * they meet the audio's microframe-7 start-split. */
    ULONG                   du_SpxOkUf[8];
    ULONG                   du_SpxNakUf[8];
    ULONG                   du_SpxGiveUf[8];
    struct Dwc2SplitSlot    du_SplitSlot[DWC2_SPLIT_SLOT_TRACK];
    /* Split CPU budget (xfer_intr.c): microframes spent in periodic splits
     * in the current window, when the window began, and polls deferred
     * because a budget was spent. */
    ULONG                   du_SplitWinUf, du_SplitWinStart, du_SplitDeferred;
    /* An isochronous stream is running (set each interrupt-service pass):
     * periodic splits then run one at a time under the tighter audio CPU
     * budget, off the common 8ms grid, and without the frame-aimed wake
     * (xfer_intr.c). */
    UBYTE                   du_IsoActive;
    /* For the next periodic start-split only: 0 = aim at the next microframe
     * (ODDFRM from a fresh HFNUM read), 1 = even, 2 = odd (the slot's own
     * parity, so a late arm waits for the right parity instead of going out
     * one microframe late). Set and cleared by split.c. */
    UBYTE                   du_SplitParity;
    /* Slotted start-splits seen finishing one microframe after their slot
     * (sent at the very end of it), and how many of those then succeeded. */
    ULONG                   du_SpxLate, du_SpxLateOk;
    /* Complete-split INs ending in DATATGLERR (treated as a NAK), and split
     * halts with XACTERR beside a handshake (counted only, by direction). */
    ULONG                   du_SpxTglNak, du_SpxXactHsOut, du_SpxXactHsIn;
    ULONG                   du_SpxFrmOvrun;    /* split frame overruns, retried */
    /* Where periodic split time goes (measurement): microframes spent waiting
     * for the slot, and from arming the start-split to the end; polls per
     * service pass; reporting window. */
    ULONG                   du_SpxSlotUf, du_SpxXactUf, du_SpxPolls;
    ULONG                   du_SpxPerPass[5];
    ULONG                   du_SpxEntryUf[8];   /* batch start, uf in frame */
    ULONG                   du_FrameWakes;      /* frame-aimed sleeps used */
    /* ...and why it fell back: iso, channel busy, nothing split due later,
     * a non-split endpoint first, another engine's wake first. */
    ULONG                   du_FwWhy[5];
    ULONG                   du_SpxWinMs;

    /*
     * Where isochronous packets are DISPATCHED from: TRUE = the SOF interrupt
     * server, FALSE = the unit task. Switchable at run time with
     * DWC2CMD_SETISOISR so the interrupt-context path can be backed out on a
     * running machine, without a rebuild, if it ever misbehaves.
     */
    BOOL                    du_IsoIsrDispatch;

    /*
     * TRUE when the driver turned interrupt mode on ITSELF for a running
     * isochronous stream, so it knows to turn it off again afterwards - and
     * knows not to touch a setting chosen explicitly with IRQON.
     */
    BOOL                    du_IrqForIso;

    /* Interrupt mode (src/irq.c). On by default; DWC2CMD_SETIRQ switches it. */
    struct Interrupt        du_IrqServer;   /* INTB_EXTER (Pi 3) or gic400 (Pi 5) */
    APTR                    du_IrqIntc;     /* Pi 3 ARM interrupt controller */
    ULONG                   du_IrqBit;      /* USB's bit in its bank-1 regs */
    BOOL                    du_Pi5Mode;     /* BCM2712: 1:1 DMA + GIC-400 */
    ULONG                   du_GicIrq;      /* Pi 5 / CM5 GIC-400 INTID */
    struct Library         *du_GicBase;     /* open gic400.library while IRQ on */
    /* arm-intc.library, when it is there on the Pi 3 family: the USB server and
     * the pacer are then servers of that library on their own lines, and this
     * driver neither sits on INTB_EXTER nor writes the interrupt controller.
     * NULL = the original path. */
    struct Library         *du_AicBase;
    ULONG                   du_AicLine;     /* USB line, bank * 32 + bit */
    /* interrupt.library 2, when it is there and knows the board's interrupt
     * controller: tried before the others, on any board. The USB server and
     * the pacer are servers of that library, on lines it numbers from what
     * the devicetree says. NULL = one of the paths above. */
    struct Library         *du_IntBase;
    ULONG                   du_IntUsb;      /* the USB line's number there */
    ULONG                   du_IntPacer;    /* compare 3's, while the pacer is on */
    ULONG                   du_IrqSigMask;  /* the server wakes the task */
    volatile ULONG          du_IrqCount;    /* bumped by the server */
    ULONG                   du_IrqStormMark, du_IrqStormTime;
    volatile BOOL           du_IrqKilled;   /* server cut a stuck line off */
    BOOL                    du_IrqOn;
    /* Start-of-frame arming: the bus clock used to pace isochronous audio.
     * Armed only while a stream runs, because SOF fires every microframe -
     * see dwc2_irq_sof. */
    BOOL                    du_SofArmed;
    /* What GINTMSK holds, kept beside it so the server need not read it
     * back over the bus on every entry. Every GINTMSK write in irq.c
     * updates both, under Disable() outside the server. */
    volatile ULONG          du_GintMsk;
    /*
     * THE SYSTEM-TIMER PACER (src/irq.c). Behind a high-speed hub SOF fires
     * every microframe - 8000 interrupts a second - but a split stream only
     * acts in microframe 6 (and once more for a 48kHz END that could not
     * be armed ahead). While every running stream is a split stream, the
     * Pi's system timer compare 3 is aimed at those microframes instead and
     * SOF stays masked.
     *
     * WATCHDOG: SOF is masked while the pacer runs, so a compare that stops
     * firing (another program reprogramming C3) would silence the stream.
     * The task checks that du_PacerTicks moves; if it has not for
     * PACER_DEAD_MS, the pacer is retired for the life of the unit
     * (du_PacerDead) and SOF takes over.
     */
    struct Interrupt        du_PacerServer;
    volatile BOOL           du_PacerOn;
    volatile ULONG          du_PacerTicks;  /* pacer entries that were ours */
    ULONG                   du_PacerSeen;   /* du_PacerTicks at last check   */
    ULONG                   du_PacerSeenMs; /* when it last moved            */
    BOOL                    du_PacerDead;   /* stopped firing: SOF from now  */
    volatile ULONG          du_SofCount;
    /*
     * The server has masked the non-SOF sources in GINTMSK and is waiting for
     * the task to service them and call dwc2_irq_rearm(). SOF stays unmasked
     * throughout - that is the point; see the server.
     */
    volatile BOOL           du_IrqQuiet;
    /* Start-of-frame interrupts that never arrived: the gap between one SOF's
     * frame number and the last one's, minus one. Reset at stream start. */
    volatile ULONG          du_SofMissed;
#ifdef DWC2_SOF_GAPLOG
    /* TEST ONLY (`make device SOFGAPLOG=1`): every jump in the frame counter
     * between two SOF interrupts - when (Pi system timer, ms) and how many
     * (micro)frames were lost - written by the interrupt server, printed by
     * the task. To find what holds interrupts off during a plug event. */
    volatile ULONG          du_SofGapT[32];
    volatile UWORD          du_SofGapD[32];
    volatile ULONG          du_SofGapN;     /* entries written */
    ULONG                   du_SofGapShown; /* entries printed */
#endif
    volatile UWORD          du_SofLastFr;   /* 0xFFFF = none yet */
    /* High-speed port: SOF fires every microframe, but the task is woken on
     * SOF only once per FRAME (du_SofWakeFr = last frame woken in). */
    volatile BOOL           du_SofHs;
    volatile UWORD          du_SofWakeFr;
    volatile UWORD          du_StuckSeen;   /* consecutive "line up, no source" */

    /*
     * Where the unit task's time actually goes, in MICROFRAMES (125us) from
     * HFNUM - fine enough to see inside a single pass, which the millisecond
     * clock is not. Buckets: <1, 1-2, 2-4, 4-8, 8-32, >=32 microframes.
     */
    ULONG                   du_IntrUf[6], du_IntrUfMax;
    ULONG                   du_BulkUf[6], du_BulkUfMax;
    ULONG                   du_PassUf[6], du_PassUfMax;
};

/* Size of the control DMA bounce buffer. Control transfers are small; this is
 * also big enough for any single descriptor read. */
#define DWC2_DMA_SIZE       4096

/*
 * Bulk bounce buffer per channel, one chunk's worth: a whole number of
 * 512-byte high-speed packets. Larger transfers are carried through it in
 * pieces.
 *
 * 256K measured fastest of 16K to 512K for reads: +13% at 256K and +8% at 1M
 * block size over 64K, with writes unchanged. The core allows it - a 19-bit
 * transfer size and a 10-bit packet count; 64K was only ever a software
 * limit. Above 256K nothing more was gained. Throughput varies a lot between
 * identical runs (the storage device's own flash behaviour), so any change
 * here needs several runs to mean anything.
 */
#ifndef DWC2_BULK_SIZE                  /* TEST: make device BULKSIZE=n */
#define DWC2_BULK_SIZE      262144
#endif

/* src/task.c - millisecond sleep on the unit task's own timer. Only ever
 * called from the unit task. */
void dwc2_delay_ms(struct DWC2Unit *unit, ULONG ms);

/* src/task.c - a monotonic millisecond clock from the Pi's system timer
 * (wraps after ~49 days; compare with signed differences, and never against
 * a timestamp that was not set from this clock). Not affected by the Amiga's
 * date being set. Stateless, so safe from any context. */
ULONG dwc2_now_ms(struct DWC2Unit *unit);

/* src/dwc2_chan.c */
struct Dwc2ChanResult {
    ULONG   hcint;      /* accumulated HCINT bits                     */
    ULONG   hctsiz;     /* HCTSIZ after the channel halted (residual) */
    BOOL    timedout;   /* channel never halted within our bound      */
    UBYTE   split_why;  /* SPS_*: why dwc2_split_xact() ended (splits only) */
};

void dwc2_chan_init(APTR regs);
void dwc2_chan_start(struct DWC2Unit *unit, int ch, ULONG hcchar, ULONG hctsiz,
                     ULONG dma_bus);
BOOL dwc2_chan_halted(struct DWC2Unit *unit, int ch);
void dwc2_chan_collect(struct DWC2Unit *unit, int ch, struct Dwc2ChanResult *res);
void dwc2_chan_stop(struct DWC2Unit *unit, int ch, struct Dwc2ChanResult *res);
BOOL dwc2_chan_raced(struct DWC2Unit *unit, int ch,
                     const struct Dwc2ChanResult *res, ULONG mask);
void dwc2_chan_quiesce(struct DWC2Unit *unit);
#ifdef DWC2_HW_DUMP
void dwc2_hw_dump(struct DWC2Unit *unit, const char *why);
#define HW_DUMP(u, w) dwc2_hw_dump((u), (w))
#else
#define HW_DUMP(u, w) ((void)0)
#endif
void dwc2_chan_start_split(struct DWC2Unit *unit, int ch, ULONG hcchar,
                           ULONG hcsplt, ULONG hctsiz, ULONG dma_bus);
void dwc2_chan_run_split(struct DWC2Unit *unit, int ch, ULONG hcchar,
                         ULONG hcsplt, ULONG hctsiz, ULONG dma_bus,
                         ULONG timeout_ms, struct Dwc2ChanResult *res);

/* src/split.c - one downstream full/low-speed transaction through a
 * high-speed hub's transaction translator. Result codes: */
#define SPX_OK      0   /* transferred (res holds the final HCTSIZ)        */
#define SPX_NAK     1   /* device NAKed, or TT persistently busy: retry    */
#define SPX_STALL   2
#define SPX_XACT    3   /* repeated transaction errors: device not answering */
#define SPX_FATAL   4   /* channel/DMA problem; not worth retrying         */

/* Why a periodic split ended, for the statistics (du_SpxStat index). */
#define SPS_OK      0   /* data / done                                     */
#define SPS_DEVNAK  1   /* the device had nothing (CSPLIT NAK)             */
#define SPS_NYET    2   /* gave up on "not yet": the TT never answered     */
#define SPS_BUSY    3   /* the TT kept refusing the start-split            */
#define SPS_XACT    4   /* repeated transaction errors                     */
#define SPS_OTHER   5   /* stall / fatal                                   */
int  dwc2_split_xact(struct DWC2Unit *unit, int ch, struct IOUsbHWReq *io,
                     ULONG hcchar, BOOL dir_in, BOOL periodic, ULONG hctsiz,
                     ULONG dma_bus, struct Dwc2ChanResult *res);

/*
 * One periodic split in a batch (dwc2_split_batch). The caller fills the
 * first block - including the data buffer, already through CachePreDMA -
 * and reads `rc` and `res` back; the rest is the engine's own state.
 */
#define DWC2_SPLIT_BATCH 8      /* jobs in one batch at most */
#define DWC2_SPLIT_JOBBUF 64    /* FS/LS interrupt packets are <= 64 bytes */
struct Dwc2SplitJob {
    struct IOUsbHWReq  *io;
    ULONG               hcchar;     /* intr_hcchar(io)                       */
    ULONG               hctsiz;     /* XferSize | 1 packet | PID             */
    ULONG               dma_bus;    /* the job's own DMA buffer              */
    BOOL                dir_in;
    int                 rc;         /* SPX_*, when the batch returns         */
    struct Dwc2ChanResult res;
    /* engine state */
    UBYTE               state, want, ch, late, acked;
    UBYTE               ss_seq;     /* order the TT accepted start-splits */
    ULONG               splt, mark, armed_at, ss_uf, arm_uf, nyets, xact, busy;
    ULONG               ss_h, cs_h;
    int                 why;
};
ULONG dwc2_split_batch(struct DWC2Unit *unit, struct Dwc2SplitJob *jobs, int n,
                       ULONG chan_mask);
void dwc2_wait_uframe(struct DWC2Unit *unit);
void dwc2_split_forget(struct DWC2Unit *unit, UBYTE addr);
BYTE dwc2_split_retry(struct DWC2Unit *unit, int ch, struct IOUsbHWReq *io,
                      ULONG hcchar, BOOL dir_in, ULONG hctsiz, ULONG dma_bus,
                      ULONG deadline, struct Dwc2ChanResult *res);

/*
 * Does this request really need split transactions?
 *
 * Our root hub reports itself as a USB 2.0 hub with a TT, so Poseidon flags
 * any full/low-speed device on it with UHFF_SPLITTRANS and names the root hub
 * as the split hub. But the DWC2 root port speaks full and low speed natively:
 * a device DIRECTLY on it needs no split at all. Only a split whose hub is a
 * real external hub does. (Found on hardware: a full-speed keyboard on the
 * port was refused as a split and failed to enumerate.)
 */
static inline BOOL dwc2_needs_split(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    return (io->iouh_Flags & UHFF_SPLITTRANS) &&
           io->iouh_SplitHubAddr != unit->du_RootAddr;
}

/*
 * A low-speed device behind a FULL-speed hub (the root port running at full
 * speed, the request flagged low speed, no split). Reaching it needs PRE
 * preamble packets, and on hardware the very first such transaction made the
 * DWC2 disable its root port, killing every device on the bus - apparently
 * the core cannot generate PRE. Such requests are refused instead, so one
 * unreachable device cannot take the bus down. (Behind a HIGH-speed hub the
 * same device is reached with split transactions instead, which is fine.)
 */
BOOL dwc2_ls_behind_fs_hub(struct DWC2Unit *unit, struct IOUsbHWReq *io);

/*
 * Is the root port in a state where a transfer can be attempted at all?
 *
 * When the port goes down - anything unplugged, or the core disabling it -
 * every channel started against it halts instantly reporting nothing, the
 * frame counter stops, and the transfer engines grind through their retry
 * paths against hardware that will never answer, which has hung the machine.
 * So NOTHING may touch a channel unless this
 * says the port is connected and enabled; the root-hub poll, which reads
 * HPRT0 directly, is what notices it coming back.
 */
BOOL dwc2_port_usable(struct DWC2Unit *unit);

/* src/xfer_ctrl.c - asynchronous: submit queues the request, service()
 * advances the one on channel 0 a stage at a time. */
void dwc2_ctrl_init(struct DWC2Unit *unit);
void dwc2_control_xfer(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_xact_restart(struct DWC2Unit *unit, const char *what, ULONG hcint);
void dwc2_ctrl_service(struct DWC2Unit *unit);
LONG dwc2_ctrl_next_wake(struct DWC2Unit *unit);
void dwc2_ctrl_abort(struct DWC2Unit *unit, BOOL all);

/* src/xfer_bulk.c - the same shape as the interrupt scheduler: submit parks
 * the request in a slot, and service() moves it along one chunk at a time. */
void dwc2_bulk_init(struct DWC2Unit *unit);
void dwc2_bulk_submit(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_bulk_service(struct DWC2Unit *unit);
LONG dwc2_bulk_next_wake(struct DWC2Unit *unit);
void dwc2_bulk_abort(struct DWC2Unit *unit, BOOL all);
void dwc2_toggle_clear_dev(struct DWC2Unit *unit, UBYTE addr);
void dwc2_toggle_clear_ep(struct DWC2Unit *unit, UBYTE addr, UWORD windex);
BOOL dwc2_toggle_get(struct DWC2Unit *unit, UBYTE addr, UBYTE ep, BOOL dir_in);
void dwc2_toggle_set(struct DWC2Unit *unit, UBYTE addr, UBYTE ep, BOOL dir_in,
                     BOOL data1);

/* src/xfer_iso.c - real-time isochronous. Streams are registered and
 * started by the stack; the driver calls the class's hooks per frame. */
void dwc2_iso_init(struct DWC2Unit *unit);
void dwc2_iso_command(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_iso_stop_all(struct DWC2Unit *unit);
void dwc2_iso_service(struct DWC2Unit *unit);
/* Called from the INTERRUPT SERVER at start of frame - see xfer_iso.c. */
void dwc2_iso_dispatch(struct DWC2Unit *unit);
BOOL dwc2_iso_sof_skip(struct DWC2Unit *unit, UWORD fr);
BOOL dwc2_iso_pacer_ok(struct DWC2Unit *unit);
LONG dwc2_iso_end_uf(struct DWC2Unit *unit);
LONG dwc2_iso_next_wake(struct DWC2Unit *unit);

/* src/xfer_intr.c */
void dwc2_intr_init(struct DWC2Unit *unit);
void dwc2_intr_submit(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_intr_service(struct DWC2Unit *unit);
LONG dwc2_intr_next_wake(struct DWC2Unit *unit);
LONG dwc2_intr_wake_us(struct DWC2Unit *unit);
void dwc2_intr_abort(struct DWC2Unit *unit, BOOL all);

/* src/dma.c - DMA bus address for the DWC2's DMA engine (1:1 on BCM2712,
 * VideoCore 0xC0000000 alias on BCM2837), from the address CachePreDMA returned. */
ULONG dwc2_dma_bus(struct DWC2Unit *unit, APTR phys);
APTR  dwc2_dma_alloc(struct DWC2Device *dd, ULONG size);   /* in Pi RAM; release with FreeMem */
BOOL  dwc2_dma_reachable(struct DWC2Device *dd, APTR p, ULONG len);   /* wholly in Pi RAM? */
BOOL  dwc2_tt_error(BYTE err);
void  dwc2_tt_clear(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                    BOOL control, BOOL dir_in);

/*
 * A private io_Flags bit marking a request AbortIO has been asked to cancel.
 * Bit 7 is above the public IOF_* bits, which stop at IOB_QUICK (0).
 */
#define DWC2_IOF_ABORT  (1 << 7)

/* src/task.c */
struct DWC2Unit *dwc2_unit_create(struct DWC2Device *dd, APTR regs);
void dwc2_unit_destroy(struct DWC2Unit *unit);
void dwc2_finish(struct IOUsbHWReq *io, BYTE err);

/* src/roothub.c */
void dwc2_roothub_control(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_roothub_interrupt(struct DWC2Unit *unit, struct IOUsbHWReq *io);
void dwc2_roothub_poll(struct DWC2Unit *unit);
void dwc2_roothub_reset(struct DWC2Unit *unit);
void dwc2_roothub_flush(struct DWC2Unit *unit);
void dwc2_roothub_abort_marked(struct DWC2Unit *unit);
BYTE dwc2_roothub_set_port_feature(struct DWC2Unit *unit, UWORD feature);
BYTE dwc2_roothub_clear_port_feature(struct DWC2Unit *unit, UWORD feature);

/* src/query.c */
BYTE dwc2_query_device(struct IOUsbHWReq *io, UWORD state, BOOL pi5_mode);

/* src/unit.c */
struct Dwc2Info;
BOOL dwc2_hw_init(struct DWC2Device *dd, APTR *regs_out);
BOOL dwc2_core_reinit(struct DWC2Unit *unit);
void dwc2_fill_info(struct DWC2Device *dd, struct Dwc2Info *info);
void dwc2_clear_info(struct DWC2Device *dd);
void dwc2_hw_irq_source(struct DWC2Device *dd, APTR *intc, ULONG *bank1_bit);

/* src/irq.c - interrupt mode; all on the unit task */
BOOL dwc2_irq_enable(struct DWC2Unit *unit);
void dwc2_irq_disable(struct DWC2Unit *unit, const char *why);
void dwc2_irq_rearm(struct DWC2Unit *unit);
void dwc2_irq_sof(struct DWC2Unit *unit, BOOL on);

/* A millisecond sleep, supplied by whoever owns a timer. Lets code that must
 * wait on hardware do so by time rather than by a loop count, which means
 * nothing on Emu68. */
typedef void (*dwc2_wait_fn)(APTR ctx, ULONG ms);

/* src/mailbox.c */
BOOL dwc2_mbox_power_on_usb(struct ExecBase *SysBase, APTR mbox, ULONG *buf,
                            dwc2_wait_fn wait, APTR ctx);

/* ------------------------------------------------------------------ */
/* Freestanding runtime helpers (src/device.c).                        */
/*                                                                     */
/* -nostdlib drops libgcc as well as libc, so anything GCC open-codes  */
/* as a libcall has to exist here.                                     */
/* ------------------------------------------------------------------ */

void *memset(void *d, int c, unsigned long n);
void *memcpy(void *d, const void *s, unsigned long n);
/* Large copies on the unit task (bulk chunks): exec's CopyMem, through the
 * unit's SysBase, as the bulk engine always has. Small copies use memcpy. */
void  dwc2_copy(struct DWC2Unit *unit, void *d, const void *s, ULONG n);

/* ------------------------------------------------------------------ */
/* Logging (src/debug.c).                                              */
/*                                                                     */
/* Always on: the PiStorm target has no readable console, so the log    */
/* lives in RAM and Dwc2Diag reads it back. DBG=1 additionally mirrors  */
/* it to RawPutChar for capture under an emulator.                      */
/* ------------------------------------------------------------------ */

void  dwc2_log(const char *fmt, ...);
void  dwc2_reset_quiesce(struct DWC2Unit *unit);
ULONG dwc2_log_fetch(UBYTE *dst, ULONG max);
void  dwc2_log_init(struct DWC2Device *dd);   /* at device init */
void  dwc2_log_exit(struct DWC2Device *dd);   /* at expunge */

#define DBGF(...)   dwc2_log(__VA_ARGS__)

#endif /* DWC2USB_H */








