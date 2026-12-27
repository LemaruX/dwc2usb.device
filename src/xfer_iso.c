/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * xfer_iso.c - real-time isochronous transfers.
 *
 * This is the interface usbaudio.class actually uses. It never issues
 * UHCMD_ISOXFER; it registers a handler (UHCMD_ADDISOHANDLER), starts it,
 * and from then on the DRIVER pulls data to send, or pushes data received,
 * by calling hooks the class supplied. None of this is in the HCD autodoc;
 * the contract was reconstructed from what the stack and its classes do.
 *
 * What makes isochronous different from everything else here: there is NO
 * handshake and NO retry. A frame that is missed is simply gone, and on a
 * sound card it is heard as a click. So the engine's job is not to be
 * reliable - it cannot be - but to be ON TIME, every frame, for as long as
 * the stream runs.
 *
 * Each running stream gets one packet per USB frame on its own reserved
 * channel: ask the class for a buffer, put it on the bus, and hand the buffer
 * back through the matching *DoneHook once the packet has gone. Nothing waits
 * for the bus; the channel is collected on a later pass.
 *
 * PACING COMES FROM HFNUM, NOT FROM THE CLOCK. The card consumes exactly one
 * packet per frame, timed by the controller's oscillator. Scheduling on
 * GetSysTime lets the two drift, and the card's buffer slowly over- or
 * under-runs - heard as a wavering tone, not as clicks. See dwc2_iso_service.
 *
 * A STREAM MUST KEEP CYCLING EVEN WHEN IT CANNOT SEND. Registering a stream
 * and then not returning buffers does not play silence - it HANGS whatever is
 * playing, because the class waits for buffers that never come back and the
 * application's DoIO() never returns, hard enough to need a reboot. So when
 * the port is unusable the buffer is still handed straight back.
 *
 * Behind a HIGH-SPEED hub a full-speed device needs split isochronous. OUT is
 * start-split only (no complete-split, no handshake), so each frame's packet
 * goes from the SOF interrupt as one SSPLIT carrying up to 188 bytes (44.1kHz
 * stereo 16-bit), or as BEGIN + END start-splits in consecutive microframes
 * for up to 376 bytes (48kHz). IN would need complete-splits and is refused.
 * With no transaction translator in the path - directly on the root port, or
 * behind a full-speed hub - nothing changes.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <utility/hooks.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

/*
 * Call one of the class's hooks.
 *
 * CallHookPkt() lives in amiga.lib, which a -nostdlib build does not link, so
 * the call is made directly: h_Entry(hook in A0, object in A2, message in
 * A1). Getting this wrong corrupts the STACK'S state, not ours, so it is
 * written once, here.
 *
 * The object is nominally the handler; usbaudio.class takes its context from
 * hook->h_Data and ignores the object entirely, but it is passed correctly
 * regardless.
 */
typedef void (*Dwc2HookFunc)(struct Hook *hook asm("a0"), APTR obj asm("a2"),
                             APTR msg asm("a1"));

static void call_hook(struct Hook *hook, APTR obj, APTR msg)
{
    if (hook && hook->h_Entry)
        ((Dwc2HookFunc)hook->h_Entry)(hook, obj, msg);
}

/* A running stream cycles at least this often whatever the frame pacing
 * says - see the watchdog in dwc2_iso_service. */
#define ISO_WATCHDOG_MS     20

/* Most bytes one isochronous start-split may carry (USB 2.0 11.18.4). */
#define DWC2_SPLIT_MAX      188

static void iso_update_pri(struct DWC2Unit *unit);
static void iso_update_irq(struct DWC2Unit *unit);

/* ------------------------------------------------------------------ */

void dwc2_iso_init(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_ISO_STREAMS; i++)
        unit->du_IsoStream[i].rt = NULL;
    unit->du_IsoDepth = DWC2_ISO_DEPTH_MIN;
}

static struct Dwc2IsoStream *stream_find(struct DWC2Unit *unit, APTR rt)
{
    ULONG i;

    for (i = 0; i < DWC2_ISO_STREAMS; i++)
        if (unit->du_IsoStream[i].rt == (struct IOUsbHWRTIso *)rt)
            return &unit->du_IsoStream[i];
    return NULL;
}

static BYTE iso_add(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct IOUsbHWRTIso *rt = (struct IOUsbHWRTIso *)io->iouh_Data;
    struct Dwc2IsoStream *s = NULL;
    ULONG i;

    if (!rt)
        return UHIOERR_BADPARAMS;
    if (io->iouh_MaxPktSize == 0 || io->iouh_MaxPktSize > 1024 ||
        io->iouh_DevAddr == 0 || io->iouh_DevAddr > 127 ||
        io->iouh_Endpoint == 0 || io->iouh_Endpoint > 15)
        return UHIOERR_BADPARAMS;

    /*
     * Behind a high-speed hub's transaction translator this is SPLIT
     * isochronous. OUT is start-split only - one SSPLIT per frame carrying the
     * packet (two for a 48kHz one), no complete-split, no waiting - so it
     * goes from the SOF interrupt like any other packet. IN (a microphone)
     * needs complete-splits and is not supported - but it is refused at
     * START, not here.
     * usbaudio.class registers the record stream alongside playback whenever
     * it opens a mode, and starts it only to record (AHISF_RECORD), so
     * refusing the registration fails PLAYBACK too ("Could not allocate RT Iso
     * Handler", measured).
     */
    if (stream_find(unit, rt))
        return UHIOERR_BADPARAMS;               /* already registered */

    for (i = 0; i < DWC2_ISO_STREAMS; i++)
        if (!unit->du_IsoStream[i].rt) {
            s = &unit->du_IsoStream[i];
            break;
        }
    if (!s) {
        DBGF("iso: all %ld streams busy\n", (LONG)DWC2_ISO_STREAMS);
        return UHIOERR_OUTOFMEMORY;
    }

    s->rt       = rt;
    s->io       = io;
    s->addr     = (UBYTE)io->iouh_DevAddr;
    s->ep       = (UBYTE)io->iouh_Endpoint;
    s->dir_in   = (io->iouh_Dir == UHDIR_IN) ? 1 : 0;
    s->mps      = (UWORD)io->iouh_MaxPktSize;
    s->interval = io->iouh_Interval ? (UWORD)io->iouh_Interval : 1;
    s->running  = 0;
    s->next_frame = 0;
    /*
     * ONE CHANNEL PER STREAM, so two concurrent streams never arm the same
     * hardware channel and overwrite each other's registers. Only one packet
     * of a stream is ever in flight - the queue ahead of it lives in memory -
     * so a stream needs exactly one channel, and each gets its own.
     */
    s->ch = (UBYTE)(DWC2_ISO_CH0 + (s - unit->du_IsoStream));
    if (s->ch > DWC2_ISO_CH1)
        return UHIOERR_OUTOFMEMORY;         /* more streams than channels */

    s->head = s->tail = s->reap = 0;
    for (i = 0; i < DWC2_ISO_SLOTS; i++)
        s->slot[i].state = DWC2_SLOT_FREE;

    /*
     * START THE CARRIED-FORWARD REQUEST EMPTY. This is not tidiness.
     *
     * The buffer request is carried forward across hook calls (see
     * stream_pull), which is correct WITHIN a registration. But our stream
     * slots are pooled and reused, so without this the first hook call of a
     * new registration would hand the class back the ubr_Buffer POINTER FROM
     * THE PREVIOUS STREAM - memory the class has since freed. Carry state
     * within a registration, never across one: every pooled field is stale
     * until something writes it.
     */
    memset(&s->last_req, 0, sizeof(s->last_req));
    s->offset = 0;

    s->split = dwc2_needs_split(unit, io) ? 1 : 0;
    s->hcsplt = s->split
        ? (HCSPLT_SPLTENA | HCSPLT_XACTPOS_ALL |
           (((ULONG)io->iouh_SplitHubAddr & 0x7F) << HCSPLT_HUBADDR_SHIFT) |
           ((ULONG)io->iouh_SplitHubPort & HCSPLT_PRTADDR_MASK))
        : 0;
    s->split_sent = FALSE;
    s->split_big = 0;
    s->split_logged = 0;
    s->split_part = 0;
    s->split_two = s->split_lost = 0;
    s->split_held = 0;
    s->split_end_ch = 0xFF;
    s->split_slips = 0;
    memset(s->split_tgt_uf, 0, sizeof(s->split_tgt_uf));
    s->chk = 0;
    s->slips_all = s->slips_end = 0;
    if (s->split)
        DBGF("iso add addr=%ld ep=%ld: SPLIT via hub %ld port %ld\n",
             (LONG)s->addr, (LONG)s->ep, (LONG)io->iouh_SplitHubAddr,
             (LONG)io->iouh_SplitHubPort);

    DBGF("iso add addr=%ld ep=%ld %s mps=%ld iv=%ld prefetch=%ld\n",
         (LONG)s->addr, (LONG)s->ep, (ULONG)(s->dir_in ? "IN " : "OUT"),
         (LONG)s->mps, (LONG)s->interval, rt->urti_OutPrefetch);
    return 0;
}

static BYTE iso_rem(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2IsoStream *s = stream_find(unit, io->iouh_Data);

    if (!s)
        return UHIOERR_BADPARAMS;

    DBGF("iso rem addr=%ld ep=%ld\n", (LONG)s->addr, (LONG)s->ep);

    /*
     * Removed while still RUNNING - Poseidon always stops a stream first, but
     * nothing guarantees it. Stop the channel so nothing is left armed, and
     * drop the staged slots WITHOUT calling the class's hooks: it is removing
     * the handler and may free those buffers now. Then put the task priority
     * and interrupt mode back, which iso_stop would otherwise have done.
     */
    if (s->running) {
        struct Dwc2ChanResult res;
        int k;

        s->running = 0;
        DBGF("iso rem ep=%ld: still running - stopped here\n", (LONG)s->ep);
        for (k = 0; k < DWC2_ISO_SLOTS; k++) {
            if (s->slot[k].state == DWC2_SLOT_INFLIGHT && unit->du_Regs) {
                if (s->split_end_ch != 0xFF)
                    dwc2_chan_stop(unit, s->split_end_ch, &res);
                dwc2_chan_stop(unit, s->ch, &res);
            }
            s->slot[k].state = DWC2_SLOT_FREE;
        }
        s->head = s->tail = s->reap = 0;
        s->rt = NULL;
        iso_update_irq(unit);
        iso_update_pri(unit);
    }
    s->running = 0;
    s->rt = NULL;
    /* Drop the class's buffer pointer the moment the stream goes away: it
     * owns that memory and may free it now. See iso_add. */
    memset(&s->last_req, 0, sizeof(s->last_req));
    return 0;
}

/*
 * Ask the class for one frame's worth of data (OUT) or somewhere to put it
 * (IN). Returns the length the class offered; zero means it has nothing this
 * frame, which for audio means silence rather than an error.
 */
static ULONG stream_pull(struct DWC2Unit *unit, struct Dwc2IsoStream *s,
                         struct IOUsbHWBufferReq *br)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR  expect;
    struct IOUsbHWRTIso *rt = s->rt;

    /*
     * CARRY THE PREVIOUS REQUEST FORWARD. The structure handed to the hook
     * is the one it last filled in, with only the frame number reset:
     *
     *     *bufreq = saved;   ... call hook ...   saved = *bufreq;
     *
     * Zeroing the whole structure before every call would tell the class
     * nothing about what it had handed over last time. The class treats this
     * as a conversation with state, not a blank form.
     */
    *br = s->last_req;

    /*
     * ZERO ON THE REQUEST HOOK. A real frame number belongs on the DONE
     * hooks and the IN paths, not here: the class is being asked for data,
     * not told when it went out. Audio measured fine with the live frame
     * counter too, so this is convention rather than a measured difference.
     */
    br->ubr_Frame = 0;
    br->ubr_Flags = 0;

    /*
     * ASK FOR A SIZE, rather than echoing back whatever the class last gave.
     *
     * Set ubr_Length to the size we want before calling, clamp if the class
     * returns more, and treat a length with no buffer as an underrun. That is
     * better defined than handing the class its own last answer and hoping.
     *
     * One packet is the most a frame can carry, so mps is the ceiling. If the
     * class ever reads this as "give me exactly this much" rather than "this
     * is my limit", the len_hist counters say so immediately: 176/180 is
     * 44.1kHz, a run of 200s would be 50kHz and wrong.
     */
    /*
     * ASK FOR ONE FRAME. Asking for the class's full prefetch allowance
     * (urti_OutPrefetch, 2048 here) was tried, to see whether it would hand
     * over a contiguous block we could slice ourselves, so that we
     * would never walk across its ring wrap.
     *
     * IT RETURNS ONE FRAME REGARDLESS: 176:4503 180:500 other:0, min 176 max
     * 180, with 2048 requested. usbaudio.class does not do blocks over this
     * ABI whatever size is asked for, so there is nothing to be gained by
     * asking for more than one frame.
     */
    br->ubr_Length = s->mps;

    expect = br->ubr_Buffer;        /* where we asked it to carry on from */

    /*
     * CALL THE HOOK WITH INTERRUPTS OFF, so the class's mixer cannot run
     * in the middle of it.
     *
     * At a buffer boundary usbaudio.class Cause()s its mixer softint and a few
     * instructions later reads nam_NextBufR, which only the mixer updates. If
     * the mixer always runs before that read, playback is clean with no
     * latency; if it always runs after, playback is clean one buffer (20ms)
     * behind. Flipping between the two replays a buffer (before -> after) or
     * skips one (after -> before) - the clicks, in pairs 20ms apart.
     *
     * Called from inside an interrupt, the hook always runs with the level-1
     * mixer held off until afterwards: always "after", never a flip. From a
     * task on Emu68 the order is random - a pending interrupt is only taken
     * between JIT blocks, and PiStorm samples Paula's IPL asynchronously.
     * Disable() gives the interrupt-context order.
     *
     * The hook is interrupt-safe by contract (it is designed to be called in
     * interrupt context) and short: arithmetic plus a Cause(), legal here.
     */
    Disable();
    call_hook(s->dir_in ? rt->urti_InReqHook : rt->urti_OutReqHook, rt, br);
    Enable();

    /*
     * DID THE CLASS SWITCH BUFFERS, AND DID IT GO BACKWARDS?
     *
     * We handed it the continuation pointer; if it came back different, the
     * class reloaded. A reload that moves BACKWARDS is it replaying a buffer
     * whose remix has not finished - see the note in dwc2usb.h. Measured, not
     * assumed: this counter is what attributes the clicks.
     */
    if (expect && br->ubr_Buffer && br->ubr_Buffer != expect) {
        s->reloads++;
        if (br->ubr_Buffer == s->cur_base) {
            /* Back to the start of the buffer we were already reading: the
             * mixer softint has not run, so this is the previous 19ms of
             * audio about to be sent again. */
            s->replays++;
            s->replay_delta = (LONG)((ULONG)br->ubr_Buffer - (ULONG)expect);
        } else {
            s->cur_base = br->ubr_Buffer;   /* a genuine switch */
        }
    } else if (!s->cur_base) {
        s->cur_base = br->ubr_Buffer;       /* first packet of the stream */
    }

    s->last_req = *br;

    /* A length with nothing behind it is an underrun, not a packet. */
    if (br->ubr_Length && !br->ubr_Buffer) {
        s->underruns++;
        br->ubr_Length = 0;
    }
    if (br->ubr_Length > s->mps)
        br->ubr_Length = s->mps;        /* one frame is one packet here */

    /*
     * ADVANCE THE POINTER WE HAND BACK.
     *
     * Keeping the cursor as a separate offset instead means the class always
     * sees the SAME base pointer and cannot tell how much we have consumed;
     * "carry on from where you were" is inferred from pointer EQUALITY. That
     * breaks the moment the class hands the same address back for different
     * data, and it was measurable: over
     * 8000 packets, seven SEAMS jumped by up to 6294 counts - the waveform
     * leaping nearly full amplitude - while every one of 697861 transitions
     * INSIDE the packets stayed under 512. About one audible click a second.
     *
     * Advancing the pointer before handing it back tells the class where we
     * actually reached, and it decides for itself whether to continue or to
     * switch buffers. No inference, no aliasing. Poseidon's documented
     * "automatically increases" contract requires the host driver to retain
     * and advance this cursor.
     */
    if (s->last_req.ubr_Buffer)
        s->last_req.ubr_Buffer += br->ubr_Length;
    s->offset = 0;

    /* Record what the class RETURNED, before the clamp above can hide it.
     * 176/180 is 44.1kHz; a zero, a short packet or a run of anything else
     * is a defect, and this is the only place it would be visible. */
    if (!s->dir_in) {
        ULONG n = s->last_req.ubr_Length;

        if (n == 0)             s->len_hist[0]++;
        else if (n < 176)       s->len_hist[1]++;
        else if (n == 176)      s->len_hist[2]++;
        else if (n == 180)      s->len_hist[3]++;
        else                    s->len_hist[4]++;

        if (!s->len_max || n > s->len_max) s->len_max = (UWORD)n;
        if (!s->len_min || n < s->len_min) s->len_min = (UWORD)n;
    }

    (void)unit;
    return br->ubr_Length;
}

/*
 * Hand a buffer back to the class through its done hook, as sent (OUT) or
 * filled (IN). Also used when a packet cannot go out (no usable bus), so the
 * stream keeps turning over instead of stalling the application.
 */
static void stream_done(struct DWC2Unit *unit, struct Dwc2IsoStream *s,
                        struct IOUsbHWBufferReq *br)
{
    struct IOUsbHWRTIso *rt = s->rt;

    (void)unit;
    call_hook(s->dir_in ? rt->urti_InDoneHook : rt->urti_OutDoneHook, rt, br);
}

/* Each slot has its own DMA buffer: two packets can be in the core's periodic
 * FIFO at once, so they must never share memory. */
static UBYTE *stream_buf(struct DWC2Unit *unit, struct Dwc2IsoStream *s, int k)
{
    ULONG idx = (ULONG)(s - unit->du_IsoStream) * DWC2_ISO_SLOTS + (ULONG)k;

    return unit->du_IsoBuf + idx * DWC2_ISO_BUF;
}

/*
 * What are we actually sending?
 *
 * Every counter in this driver measures TRANSMISSION, not sound - a muted
 * card and a correctly driven one both report a clean 5001 frames. The only
 * way to tell whether the audio itself is right is to look at the bytes. A
 * 459Hz square wave at 44.1kHz 16-bit is a run of identical positive samples
 * then identical negative ones, which is unmistakable in hex; noise, silence
 * or a stale buffer are equally unmistakable.
 */
/*
 * SAMPLE THE WHOLE STREAM, NOT ONLY ITS OPENING.
 *
 * The first few packets are the least representative there are - the class
 * is still filling its ring and the mixer may still be fading in - and reading
 * "0 flips" from them says nothing about the 5000 that follow. A truncated
 * sample is a BIASED sample, not a smaller one.
 *
 * So: a run of ISO_DUMP_MAX consecutive packets taken from ISO_DUMP_START,
 * well into the stream. If the audio is right at the start and wrong later -
 * or right throughout - this is what shows it.
 */
/*
 * CONSECUTIVE packets, because repeated audio is invisible to a spot check.
 *
 * If the class returns the same buffer for several packets, consecutive
 * packets carry identical audio - heard as a comb on the 1000Hz frame grid.
 * A spot check cannot see that; a run of consecutive packets can.
 */
/*
 * WHY A CONSECUTIVE RUN AND NOT A STRIDE. 44.1kHz cannot fit a whole number of
 * stereo frames into a 1ms packet, so the class alternates 176 and 180 bytes
 * on a pattern repeating every 10 - and a stride of, say, 500 is a multiple of
 * 10, so it lands on the same phase every time and makes the stream look like
 * a constant 176 bytes at 44000Hz. Any stride sharing a factor with the
 * signal's period measures the phase, not the signal.
 */
#define ISO_DUMP_START      600     /* well past AHI's silent fade-in */
#define ISO_DUMP_MAX        28

static void dump_packet(struct DWC2Unit *unit, struct Dwc2IsoStream *s,
                        const UBYTE *b, ULONG len, APTR src)
{
    ULONG i, samples = len / 2, flips = 0;
    LONG prev = 0, peak = 0;

    if (samples < 4 || unit->du_IsoDumped >= ISO_DUMP_MAX)
        return;

    /*
     * A CONSECUTIVE RUN FROM THE MIDDLE OF THE STREAM.
     *
     * Not the opening packets: those are AHI's fade-in and are all zeros, so
     * they cannot show whether consecutive packets carry repeated audio -
     * which is the question. Start once the tone is properly under way.
     */
    unit->du_IsoSeen++;
    if (unit->du_IsoSeen < ISO_DUMP_START ||
        unit->du_IsoSeen >= ISO_DUMP_START + ISO_DUMP_MAX)
        return;
    unit->du_IsoDumped++;

    /*
     * Count polarity changes across the whole packet rather than printing a
     * few bytes: with one packet per millisecond, flips per packet IS the
     * frequency - each full cycle is two flips, so f = flips * 500 Hz. That
     * turns "does this sound right" into a number.
     *
     * Samples are little-endian 16-bit signed, which is what the dump of raw
     * bytes showed (00E7 = -6400, 0019 = +6400).
     */
    for (i = 0; i < samples; i++) {
        LONG v = (LONG)(WORD)(b[i * 2] | (b[i * 2 + 1] << 8));

        if (v > peak)  peak = v;
        if (-v > peak) peak = -v;
        if (i && ((v < 0) != (prev < 0)))
            flips++;
        prev = v;
    }

    /*
     * The first four samples are printed as signed values as well. "0 flips"
     * on its own cannot tell silence from a stuck buffer from a DC offset,
     * and those three mean very different things.
     */
    DBGF("iso out #%ld ep=%ld src=%08lx: %ld bytes, %ld flips"
         " (~%ldHz), peak %ld, first %ld %ld %ld %ld\n",
         (LONG)unit->du_IsoSeen, (LONG)s->ep, (ULONG)src, (LONG)len,
         (LONG)flips, (LONG)(flips * 500), peak,
         (LONG)(WORD)(b[0] | (b[1] << 8)), (LONG)(WORD)(b[2] | (b[3] << 8)),
         (LONG)(WORD)(b[4] | (b[5] << 8)), (LONG)(WORD)(b[6] | (b[7] << 8)));
}

/*
 * PREPARE one packet - on the unit task, never in interrupt context.
 *
 * Everything expensive happens here: calling the class's hook for the audio,
 * copying it into the slot's DMA buffer, CachePreDMA, and working out the
 * three channel registers. The slot is then READY, and the interrupt server
 * has only to write those registers at a start of frame.
 *
 * That division is the whole point. The hooks may allocate memory and must not
 * run at interrupt level; the dispatch must happen on the frame clock. Doing
 * both in the task meant a task that was late by one frame left that frame
 * empty on the wire - which is what the audio fault turned out to be.
 */
static void slot_prepare(struct DWC2Unit *unit, struct Dwc2IsoStream *s, int k)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2IsoSlot *sl = &s->slot[k];
    struct IOUsbHWReq *io = s->io;
    UBYTE *buf = stream_buf(unit, s, k);
    ULONG flags = s->dir_in ? 0 : DMA_ReadFromRAM;
    ULONG xfer, maplen, hcchar;
    APTR  phys;

    xfer = s->dir_in ? s->mps : sl->br.ubr_Length;
    if (xfer > DWC2_ISO_BUF)
        xfer = DWC2_ISO_BUF;

    /* One start-split carries at most 188 bytes. 44.1kHz stereo 16-bit is
     * 176/180 and goes as one (ALL); 48kHz (192) goes as BEGIN + END in two
     * consecutive microframes - see stream_dispatch. More than two pieces
     * (MID) is not implemented: send an empty packet and say so once, rather
     * than truncating the audio into noise. */
    if (s->split && xfer > 2 * DWC2_SPLIT_MAX) {
        if (s->split_big++ == 0)
            DBGF("iso addr=%ld ep=%ld: %ld-byte packet behind a hub needs a"
                 " split in more than two parts - not supported\n",
                 (LONG)s->addr, (LONG)s->ep, xfer);
        xfer = 0;
    }

    if (!s->dir_in && xfer && sl->br.ubr_Buffer) {
        /* ubr_Buffer already points where we had reached in the class's
         * buffer (stream_pull advances it); sl->offset is always 0. */
        memcpy(buf, (UBYTE *)sl->br.ubr_Buffer + sl->offset, xfer);
        dump_packet(unit, s, buf, xfer,
                    (UBYTE *)sl->br.ubr_Buffer + sl->offset);

        /*
         * MEASURE THE JOIN between this packet and the previous one.
         *
         * Everything else here checks packets individually and reads perfect
         * while a click is still audible. A step in the waveform at the
         * boundary is invisible to all of it: both packets are valid audio,
         * the seam between them is not. See jump_hist in struct
         * Dwc2IsoStream for why ~513 is the threshold that matters.
         */
        if (xfer >= 2) {
            WORD first = (WORD)(buf[0] | (buf[1] << 8));
            WORD last  = (WORD)(buf[xfer - 2] | (buf[xfer - 1] << 8));

            if (s->have_last_sample) {
                LONG d = (LONG)first - (LONG)s->last_sample;
                ULONG a = (ULONG)(d < 0 ? -d : d);
                ULONG i = (a < 256) ? 0 : (a < 512) ? 1 : (a < 1024) ? 2
                        : (a < 2048) ? 3 : (a < 4096) ? 4 : 5;

                s->jump_hist[i]++;
                if (a > s->jump_max)
                    s->jump_max = a;

                /*
                 * A seam bigger than the waveform can move is a click. Say
                 * where both packets came from: a pointer that went backwards,
                 * repeated, or skipped is the whole answer.
                 */
                if (a > 512 && s->seam_logged < 8) {
                    APTR here = (APTR)((UBYTE *)sl->br.ubr_Buffer + sl->offset);

                    s->seam_logged++;
                    DBGF("iso SEAM jump %ld at packet %ld:"
                         " prev src=%08lx len=%ld -> now src=%08lx len=%ld"
                         " (delta %ld)\n",
                         (LONG)a, (LONG)unit->du_IsoFrames,
                         (ULONG)s->prev_src, (LONG)s->prev_len,
                         (ULONG)here, (LONG)xfer,
                         (LONG)((ULONG)here - (ULONG)s->prev_src));
                }
            }
            s->last_sample = last;
            s->have_last_sample = TRUE;
            s->prev_src = (APTR)((UBYTE *)sl->br.ubr_Buffer + sl->offset);
            s->prev_len = xfer;

            /*
             * Now walk the whole packet. A step here is a discontinuity the
             * CLASS handed us, since nothing of ours touches the middle of a
             * packet - we memcpy it verbatim. See step_hist.
             */
            {
                ULONG n = xfer / 2, k;
                WORD  prev = (WORD)(buf[0] | (buf[1] << 8));

                for (k = 1; k < n; k++) {
                    WORD  v = (WORD)(buf[k * 2] | (buf[k * 2 + 1] << 8));
                    LONG  d = (LONG)v - (LONG)prev;
                    ULONG a = (ULONG)(d < 0 ? -d : d);
                    ULONG i = (a < 256) ? 0 : (a < 512) ? 1 : (a < 1024) ? 2
                            : (a < 2048) ? 3 : (a < 4096) ? 4 : 5;

                    s->step_hist[i]++;
                    if (a > s->step_max) {
                        s->step_max = a;
                        s->step_worst_pkt = unit->du_IsoFrames;
                    }
                    prev = v;
                }
            }
        }
    }

    hcchar = ((ULONG)s->mps & HCCHAR_MPS_MASK) |
             ((ULONG)s->ep << HCCHAR_EPNUM_SHIFT) |
             HCCHAR_EPTYPE_ISO |
             /* split: MC/EC is the immediate-retry count, 3 for split isoc;
              * else one per frame */
             (s->split ? HCCHAR_MULTICNT_3 : HCCHAR_MULTICNT_1) |
             ((ULONG)s->addr << HCCHAR_DEVADDR_SHIFT) |
             (s->dir_in ? HCCHAR_EPDIR_IN : 0);
    if (io && (io->iouh_Flags & UHFF_LOWSPEED))
        hcchar |= HCCHAR_LSDEV;

    sl->xfer = xfer;
    maplen   = xfer ? xfer : 4;
    phys = CachePreDMA(buf, &maplen, flags);

    /*
     * One packet, always DATA0 - an isochronous endpoint at this rate carries
     * no toggle. ODDFRM is deliberately NOT set here: the interrupt server
     * fills it in from HFNUM when it actually arms the channel, so the packet
     * is aimed at the frame after the one it is dispatched in.
     */
    sl->hcchar = hcchar;
    sl->hctsiz = xfer | (1UL << HCTSIZ_PKTCNT_SHIFT) | HCTSIZ_PID_DATA0;
    sl->hcdma  = dwc2_dma_bus(unit, phys);
    sl->hcint_begin = 0;
    sl->state  = DWC2_SLOT_READY;
}

/*
 * DISPATCH one prepared packet - called from the interrupt server at SOF.
 *
 * This runs at interrupt level, so it does the absolute minimum: check that a
 * prepared packet is waiting and the channel is free, then write the registers
 * that slot_prepare() worked out. No hooks, no copying, no allocation.
 *
 * Returns TRUE if a packet was launched.
 */
static BOOL stream_dispatch(struct DWC2Unit *unit, struct Dwc2IsoStream *s)
{
    struct Dwc2IsoSlot *sl = &s->slot[s->head];
    APTR regs = unit->du_Regs;
    ULONG hcchar, hcint = 0, fr = 0, tgt = 0;
    BOOL two = FALSE;

    /*
     * MEASUREMENT: did the last ALL packet or END go out in the microframe it
     * was aimed at (chk_uf)? Checked at the first SOF after that microframe -
     * not at chk_uf itself, nor the one before it, where an END armed ahead is
     * still waiting its turn.
     */
    if (s->chk) {
        ULONG f = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

        if (f != s->chk_uf && f != ((s->chk_uf - 1) & HFNUM_FRNUM_WRAP)) {
            if (!(dwc2_rd(regs, HC_REG(s->chk_ch, HCINT)) & HCINT_CHHLTD)) {
                if (s->chk == 1)
                    s->slips_all++;
                else
                    s->slips_end++;
            }
            s->chk = 0;
        }
    }

    /*
     * THE SECOND HALF OF A TWO-PART SPLIT (48kHz), ARMED AHEAD.
     *
     * The BEGIN was armed one microframe AHEAD, aimed at split_uf. The SOF of
     * split_uf therefore arrives with the BEGIN normally already sent and
     * halted - a 188-byte high-speed OUT takes a few microseconds at the start
     * of the microframe - and that is when the END is armed, aimed at
     * split_uf + 1. It is queued in the core before that microframe begins and
     * reaches the TT at its very start.
     *
     * Why ahead: arming the END at the SOF of its OWN microframe puts it on
     * the wire tens of microseconds into a 125us microframe - after the
     * interrupt latency. The TT is by then forwarding the BEGIN's 188 bytes
     * and waiting for the rest, and a late END empties it mid-packet. The
     * card discards the packet: an audible click, and invisible here, because
     * the END still "completed". Heard as "a lot of artifacts" at 48kHz while
     * 44.1kHz (one ALL split) was clean, with every counter perfect.
     *
     * A missed microframe or a refused BEGIN costs this one packet (counted
     * in split_lost) and the slot is retired as usual at the next frame.
     */
    if (s->split_part) {
        fr = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
        if (fr == ((s->split_uf - 1) & HFNUM_FRNUM_WRAP))
            return FALSE;               /* the BEGIN's turn has not come */
        hcint = dwc2_rd(regs, HC_REG(s->ch, HCINT));

        /*
         * THE BEGIN SLIPPED. ODDFRM names a parity, not a microframe: armed a
         * fraction too late, the core holds it for the next microframe of the
         * same parity - two later. It shows as a channel that has done nothing
         * in its own microframe. Expect it two on and send the END after
         * that, provided the END still lands in microframe 6 or earlier. Once
         * only - a second slip is not this.
         */
        if (fr == s->split_uf && !(hcint & HCINT_CHHLTD) && !s->split_held &&
            ((s->split_uf + 3) & 7) <= 6) {
            s->split_held = 1;
            s->split_uf = (UWORD)((s->split_uf + 2) & HFNUM_FRNUM_WRAP);
            s->split_slips++;
            return FALSE;
        }
        s->split_part = 0;
        if (fr != s->split_uf ||
            !(hcint & HCINT_CHHLTD) || !(hcint & (HCINT_ACK | HCINT_XFERCOMP))) {
            if (s->split_lost < 4) {
                s->lost_delta[s->split_lost] =
                    (UWORD)((fr - s->split_uf) & HFNUM_FRNUM_WRAP);
                s->lost_hcint[s->split_lost] = hcint;
                s->lost_pkt[s->split_lost] = s->split_two;
            }
            s->split_lost++;
            return FALSE;
        }
        sl->hcint_begin = hcint;
        dwc2_wr(regs, HC_REG(s->ch, HCINT), 0xFFFFFFFFUL);
        dwc2_wr(regs, HC_REG(s->ch, HCSPLT),
                (s->hcsplt & ~HCSPLT_XACTPOS_ALL) | HCSPLT_XACTPOS_END);
        dwc2_wr(regs, HC_REG(s->ch, HCTSIZ),
                (sl->xfer - DWC2_SPLIT_MAX) | (1UL << HCTSIZ_PKTCNT_SHIFT) |
                HCTSIZ_PID_DATA0);
        dwc2_wr(regs, HC_REG(s->ch, HCDMA), sl->hcdma + DWC2_SPLIT_MAX);
        hcchar = sl->hcchar & ~(HCCHAR_ODDFRM | HCCHAR_CHDIS);
        if (!(fr & 1))                  /* aimed at the NEXT microframe */
            hcchar |= HCCHAR_ODDFRM;
        dwc2_wr(regs, HC_REG(s->ch, HCCHAR), hcchar | HCCHAR_CHENA);
        s->chk = 2;
        s->chk_ch = s->ch;
        s->chk_uf = (UWORD)((fr + 1) & HFNUM_FRNUM_WRAP);
        return TRUE;
    }

    /*
     * RETIRE the packet that has gone, and move on - here, not in the task.
     * Marking it DONE hands the slow part (CachePostDMA and the class's done
     * hook) to the task while freeing this position immediately, so the next
     * frame's packet can go out on the next frame rather than waiting for a
     * task pass.
     */
    if (sl->state == DWC2_SLOT_INFLIGHT && s->split_end_ch != 0xFF) {
        /* A two-part packet with its END on the other channel is done when
         * both halves have halted. An END that never halts (a BEGIN that
         * slipped behind it, or a vanished port) must not hold the stream:
         * two microframes past its target the packet is retired anyway and
         * counted lost; the channel is only reused once it is idle (see
         * below). */
        ULONG hb = dwc2_rd(regs, HC_REG(s->ch, HCINT));

        if (hb & HCINT_CHHLTD) {
            ULONG he = dwc2_rd(regs, HC_REG(s->split_end_ch, HCINT));
            ULONG f = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

            if ((he & HCINT_CHHLTD) || dwc2_uf_since(f, s->chk_uf) >= 2) {
                if (!(he & HCINT_CHHLTD) ||
                    !(hb & (HCINT_ACK | HCINT_XFERCOMP))) {
                    if (s->split_lost < 4) {
                        s->lost_delta[s->split_lost] =
                            (UWORD)dwc2_uf_since(f, s->chk_uf);
                        s->lost_hcint[s->split_lost] = hb;
                        s->lost_pkt[s->split_lost] = s->split_two;
                    }
                    s->split_lost++;
                }
                sl->hcint_begin = hb;
                sl->hcint = (he & HCINT_CHHLTD) ? he : hb;
                sl->hctsiz_end = dwc2_rd(regs, HC_REG(s->split_end_ch, HCTSIZ));
                s->split_end_ch = 0xFF;
                sl->state = DWC2_SLOT_DONE;
                s->head = (UBYTE)((s->head + 1) % DWC2_ISO_SLOTS);
                sl = &s->slot[s->head];
            }
        }
    } else if (sl->state == DWC2_SLOT_INFLIGHT &&
        ((hcint = dwc2_rd(regs, HC_REG(s->ch, HCINT))) & HCINT_CHHLTD)) {
        sl->hcint = hcint;              /* read once: MMIO here is a bus
                                         * transaction to the Pi, not a load */
        sl->hctsiz_end = dwc2_rd(regs, HC_REG(s->ch, HCTSIZ));
        sl->state = DWC2_SLOT_DONE;
        s->head = (UBYTE)((s->head + 1) % DWC2_ISO_SLOTS);
        sl = &s->slot[s->head];
    }

    if (sl->state != DWC2_SLOT_READY)
        return FALSE;               /* nothing staged - the task fell behind */

    /*
     * SPLIT: behind a high-speed hub SOF fires every MICROFRAME, but the card
     * still takes one packet per FRAME. The start-split normally goes in
     * microframe 7 of the previous frame (see below); otherwise at the first
     * chance in the frame - not "microframe 0 exactly", so a late interrupt
     * does not lose the frame - and never in microframe 6.
     */
    if (s->split) {
        fr = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
        two = sl->xfer > DWC2_SPLIT_MAX;

        /* A two-part packet's BEGIN is armed AHEAD, aimed at the next
         * microframe (see the END handling above), and its END goes one
         * after that - so the BEGIN's target must be no later than 4. That
         * target, not the current microframe, decides which frame the packet
         * belongs to: arming at microframe 7 serves the next frame. */
        tgt = two ? ((fr + 1) & HFNUM_FRNUM_WRAP) : fr;

        /*
         * Start-split in MICROFRAME 7 OF THE PREVIOUS FRAME: splits are
         * active at "microframe 0 minus 1" (EHCI's S-mask bit 0 is likewise
         * the bus's uframe 7, as H-frames lead B-frames by one microframe).
         * The TT can then start the FS packet at the very beginning of its
         * frame. Armed AHEAD at uframe 6's SOF; uframe 7's SOF still catches
         * it late; 0-5 fall back to sending in the current frame so a late
         * interrupt never loses the frame. The spec forbids an SSPLIT in
         * uframe 6 only (11.18.4).
         *
         * Proven by ear: a hub that clicked at 48kHz with the start-split in
         * uframe 0 played clean with it in uframe 7, in two blind A/B trials,
         * both orders.
         */
        if ((fr & 7) == 6)
            tgt = (fr + 1) & HFNUM_FRNUM_WRAP;          /* aimed at uframe 7 */
        else if ((fr & 7) == 7)
            tgt = two ? HFNUM_FRNUM_WRAP + 1 : fr;      /* late: ALL only */
        if (tgt > HFNUM_FRNUM_WRAP)
            return FALSE;
        if ((tgt & 7) != 7 && (tgt & 7) > (two ? 4UL : 5UL))
            return FALSE;
        {
            /* The FRAME the packet belongs to: a uframe-7 split serves the
             * next one. (tgt + 1) >> 3 gives that and equals tgt >> 3 for
             * targets 0-6. */
            UWORD pf = (UWORD)(((tgt + 1) & HFNUM_FRNUM_WRAP) >> 3);

            if (s->split_sent && pf == s->split_frame)
                return FALSE;
            s->split_frame = pf;
        }
        s->split_sent = TRUE;
    }

    dwc2_wr(regs, HC_REG(s->ch, HCINT), 0xFFFFFFFFUL);

    /*
     * HCINTMSK and HCSPLT NEVER CHANGE for a stream's own channel - it is
     * claimed for the life of the stream, and HCSPLT is either zero or this
     * stream's fixed hub/port start-split. Writing them every frame cost two MMIO
     * writes a millisecond inside a level-6 handler for nothing. `primed` is
     * cleared whenever the channel could have been disturbed (stream start,
     * and a port reset, which quiesces every channel).
     */
    if (!s->primed) {
        dwc2_wr(regs, HC_REG(s->ch, HCINTMSK), 0);
        dwc2_wr(regs, HC_REG(s->ch, HCSPLT), s->hcsplt);
        s->primed = TRUE;
    }

    if (s->split) {
        /* HCSPLT's position field differs between a whole packet (ALL) and
         * the BEGIN of a two-part one, so it is written per packet. */
        dwc2_wr(regs, HC_REG(s->ch, HCSPLT), two
                ? ((s->hcsplt & ~HCSPLT_XACTPOS_ALL) | HCSPLT_XACTPOS_BEGIN)
                : s->hcsplt);
    }
    dwc2_wr(regs, HC_REG(s->ch, HCTSIZ), two
            ? (DWC2_SPLIT_MAX | (1UL << HCTSIZ_PKTCNT_SHIFT) | HCTSIZ_PID_DATA0)
            : sl->hctsiz);
    dwc2_wr(regs, HC_REG(s->ch, HCDMA), sl->hcdma);

    /*
     * AIM AT THE FRAME WE ARE IN. We are called from the SOF interrupt, so
     * that frame has only just begun and the whole millisecond is available.
     *
     * Aiming at the NEXT frame halves the rate, and exactly: dispatch at SOF N
     * transmits in N+1, so at SOF N+1 the packet is still on the wire and
     * nothing can be retired or launched; only at N+2 does the cycle repeat.
     * Measured 4994 of 4998 packets two frames apart, and the tone played for
     * twice its length.
     *
     * Aiming at the current frame from the TASK is different: it arms at
     * arbitrary moments, often with the frame nearly over and no room left,
     * and measured 1139 of 5000 packets discarded. Same register, different
     * circumstance.
     */
    hcchar = sl->hcchar & ~(HCCHAR_ODDFRM | HCCHAR_CHDIS);
    /*
     * A two-part BEGIN keeps the target chosen above. Re-reading HFNUM here
     * and adding one disagreed with it whenever the microframe ticked in
     * between, so the frame accounting and the parity named different
     * microframes (measured: 7 packets doubled up or skipped per 5000). If the
     * tick has already happened, the target IS the current microframe and the
     * core sends it at once - parity matches "now".
     */
    /* A whole packet armed AHEAD (at uframe 6 for uframe 7) must carry its
     * target's parity too, exactly like a two-part BEGIN. */
    if (two || (s->split && tgt != fr))
        fr = tgt;
    else {
        fr = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
        /*
         * NEVER A START-SPLIT IN MICROFRAME 6 (USB 2.0 11.18.4 rule 1: "The TT
         * response to this start-split is undefined"). The re-read above can
         * land there when microframe 5 ticks over in between - measured once
         * in ~6000 packets. Aim it at microframe 7 instead, the slot the
         * normal timing uses, and count it against the frame that serves.
         */
        if (s->split && (fr & 7) == 6) {
            fr = (fr + 1) & HFNUM_FRNUM_WRAP;
            s->split_frame = (UWORD)(((fr + 1) & HFNUM_FRNUM_WRAP) >> 3);
        }
    }
    if (fr & 1)
        hcchar |= HCCHAR_ODDFRM;

    dwc2_wr(regs, HC_REG(s->ch, HCCHAR), hcchar | HCCHAR_CHENA);
    sl->state = DWC2_SLOT_INFLIGHT;
    if (s->split)
        s->split_tgt_uf[fr & 7]++;
    if (s->split && !two) {
        s->chk = 1;
        s->chk_ch = s->ch;
        s->chk_uf = (UWORD)fr;
    }
    if (two) {
        /*
         * THE END ARMED NOW, ON THE OTHER ISO CHANNEL, aimed at the microframe
         * after the BEGIN's. Both halves are then queued in the core before
         * the BEGIN's microframe starts, and the core sends them in
         * consecutive microframes with no interrupt in between - so the END
         * reaches the TT at the very start of its microframe whatever the
         * interrupt latency. Only while the other stream is not running and
         * its channel is idle, and only if the BEGIN's microframe has not
         * begun yet: a BEGIN that slipped would otherwise go AFTER its END.
         * Otherwise the END is armed at the BEGIN's microframe, as below.
         */
        struct Dwc2IsoStream *o = &unit->du_IsoStream[s == unit->du_IsoStream];
        UBYTE och = (UBYTE)(DWC2_ISO_CH0 + (s == unit->du_IsoStream));
        ULONG now = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;

        s->split_held = 0;
        s->split_uf = (UWORD)fr;
        s->split_two++;
        if (!(o->rt && o->running) &&
            now == ((fr - 1) & HFNUM_FRNUM_WRAP) &&
            !(dwc2_rd(regs, HC_REG(och, HCCHAR)) & HCCHAR_CHENA)) {
            ULONG ec = sl->hcchar & ~(HCCHAR_ODDFRM | HCCHAR_CHDIS);

            if ((fr + 1) & 1)
                ec |= HCCHAR_ODDFRM;
            dwc2_wr(regs, HC_REG(och, HCINT), 0xFFFFFFFFUL);
            dwc2_wr(regs, HC_REG(och, HCINTMSK), 0);
            dwc2_wr(regs, HC_REG(och, HCSPLT),
                    (s->hcsplt & ~HCSPLT_XACTPOS_ALL) | HCSPLT_XACTPOS_END);
            dwc2_wr(regs, HC_REG(och, HCTSIZ),
                    (sl->xfer - DWC2_SPLIT_MAX) | (1UL << HCTSIZ_PKTCNT_SHIFT) |
                    HCTSIZ_PID_DATA0);
            dwc2_wr(regs, HC_REG(och, HCDMA), sl->hcdma + DWC2_SPLIT_MAX);
            dwc2_wr(regs, HC_REG(och, HCCHAR), ec | HCCHAR_CHENA);
            o->primed = FALSE;      /* its channel's registers are ours now */
            s->split_part = 0;
            s->split_end_ch = och;
            s->chk = 2;
            s->chk_ch = och;
            s->chk_uf = (UWORD)((fr + 1) & HFNUM_FRNUM_WRAP);
        } else {
            /* The microframe the BEGIN is aimed at - one ahead, the parity
             * just written - so the END is armed at its SOF and goes in the
             * next. */
            s->split_part = 1;
            s->split_end_ch = 0xFF;
        }
    }

    /* Frame spacing of what actually reaches the wire. With dispatch on the
     * frame clock this should be almost entirely gap 1.
     *
     * A split packet is counted by the frame it SERVES, not the one it was
     * armed in: a start-split armed in microframe 6 or 7 serves the next
     * frame, and one armed late in microframes 0-5 still serves its own.
     * Counted by the arming frame, such a late but on-time packet would
     * show as a false "gap 2 then gap 0". */
    {
        ULONG now = dwc2_rd(regs, HFNUM) & HFNUM_FRNUM_WRAP;
        ULONG wrap = HFNUM_FRNUM_WRAP, gap;

        if (s->split) {
            now = s->split_frame;
            wrap >>= 3;
        }
        gap = (now - s->last_send_frame) & wrap;

        if (s->last_send_frame || s->gap_hist[1]) {
            if (gap > 4)
                gap = 4;
            s->gap_hist[gap]++;
        }
        s->last_send_frame = now;
    }
    return TRUE;
}

/*
 * Called by the interrupt server on every start of frame. One packet per
 * running stream per frame, straight from the staged queue.
 */
void dwc2_iso_dispatch(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];

        if (s->rt && s->running)
            (void)stream_dispatch(unit, s);
    }
}

/*
 * HIGH-SPEED SOF: MOST MICROFRAMES HAVE NOTHING TO DO.
 *
 * Behind a high-speed hub SOF arrives every microframe, but a split stream
 * acts only in microframes 6 and 7 (the start-split goes in 7), while a
 * slip check or a 48kHz END is due, or when its frame's packet has not gone
 * yet (the late fallback in microframes 0-5). Anything else returns at once
 * without a register access. A stream that is NOT split on a high-speed port
 * (a high-speed device) needs every microframe and is never skipped.
 *
 * Called from the interrupt server: memory reads only.
 */
BOOL dwc2_iso_sof_skip(struct DWC2Unit *unit, UWORD fr)
{
    ULONG i;

    if ((fr & 7) >= 6)
        return FALSE;
    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];

        if (!s->rt || !s->running)
            continue;
        if (!s->split || s->split_part || s->chk)
            return FALSE;
        if (!s->split_sent || s->split_frame != (UWORD)(fr >> 3))
            return FALSE;
    }
    return TRUE;
}

/* TRUE when at least one stream runs and every running stream is a split
 * stream: then the system-timer pacer can stand in for SOF (src/irq.c). */
BOOL dwc2_iso_pacer_ok(struct DWC2Unit *unit)
{
    ULONG i;
    BOOL any = FALSE;

    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];

        if (!s->rt || !s->running)
            continue;
        if (!s->split)
            return FALSE;
        any = TRUE;
    }
    return any;
}

/*
 * The microframe a two-part packet's END is waiting for - the BEGIN's own
 * microframe, at whose start the END is armed for the next one - or -1 when
 * none is. Streams arm their BEGINs together, so the first one found serves.
 * For the pacer, which must wake there because no SOF will.
 */
LONG dwc2_iso_end_uf(struct DWC2Unit *unit)
{
    ULONG i;
    LONG best = -1;

    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];

        if (s->rt && s->running && s->split_part && best < 0)
            best = (LONG)s->split_uf;
    }
    return best;
}

/* The packet has gone (or failed): hand the buffer back to the class. */
static void stream_collect(struct DWC2Unit *unit, struct Dwc2IsoStream *s,
                           int k, struct Dwc2ChanResult *res)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2IsoSlot *sl = &s->slot[k];
    UBYTE *buf = stream_buf(unit, s, k);
    ULONG flags = s->dir_in ? 0 : DMA_ReadFromRAM;
    ULONG maplen = sl->xfer ? sl->xfer : 4;

    CachePostDMA(buf, &maplen, flags);

    if (s->dir_in) {
        /* What actually arrived, copied into the buffer the class gave us.
         * Only a completed packet counts: after a transaction error, babble
         * or a frame overrun the bounce buffer may hold a partial packet,
         * and the class gets an empty frame instead (Synopsys programming
         * model, isochronous IN in DMA mode). */
        ULONG got = (res->hcint & HCINT_XFERCOMP)
                  ? sl->xfer - (res->hctsiz & HCTSIZ_XFERSIZE_MASK) : 0;

        if (got > sl->br.ubr_Length)
            got = sl->br.ubr_Length;
        if (got && sl->br.ubr_Buffer)
            memcpy(sl->br.ubr_Buffer, buf, got);
        sl->br.ubr_Length = got;
    }

    /* What a start-split halts with is the first thing to learn about split
     * isochronous on this core: log the first few. ACK is the TT accepting. */
    if (s->split && s->split_logged < 16) {
        s->split_logged++;
        DBGF("iso split ep=%ld: hcint=%08lx hctsiz=%08lx len=%ld begin=%08lx\n",
             (LONG)s->ep, res->hcint, res->hctsiz, (LONG)sl->xfer,
             sl->hcint_begin);
    }
    if (!(res->hcint & (s->split ? (HCINT_XFERCOMP | HCINT_ACK)
                                 : HCINT_XFERCOMP)))
        unit->du_IsoErrors++;

    stream_done(unit, s, &sl->br);
}

/*
 * One frame for one stream.
 *
 * Collect whichever slots have finished, then refill every free staging slot,
 * up to DWC2_ISO_SLOTS ahead of the hardware. That staging is what lets a late
 * pass cost nothing: the interrupt server keeps draining the queue one packet
 * per frame while the task is away.
 *
 * The done hook runs only once a packet has actually gone - "done" means
 * SENT. Calling it earlier was measured and made things 20x worse.
 */
static ULONG stream_cycle(struct DWC2Unit *unit, struct Dwc2IsoStream *s)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Dwc2ChanResult res;
    ULONG got = 0, armed = 0;
    int n;

    /*
     * RETIRE the head slot once its packet has gone, then advance the queue.
     *
     * Disable() around the state change because the interrupt server reads
     * exactly this slot's state to decide whether to dispatch. The section is
     * a handful of instructions; every other transition has a single writer,
     * which is what keeps the rest of this lock-free.
     */
    for (;;) {
        struct Dwc2IsoSlot *sl = &s->slot[s->reap];
        BOOL done;

        Disable();
        done = (sl->state == DWC2_SLOT_DONE);
        Enable();

        if (!done)
            break;

        /* The server already captured what the channel said; the registers
         * themselves belong to a later packet by now. */
        res.hcint  = sl->hcint;
        res.hctsiz = sl->hctsiz_end;
        res.timedout = FALSE;
        stream_collect(unit, s, (int)s->reap, &res);

        Disable();
        sl->state = DWC2_SLOT_FREE;
        s->reap = (UBYTE)((s->reap + 1) % DWC2_ISO_SLOTS);
        Enable();
        if (s->staged)
            s->staged--;
    }

    /*
     * ADAPT THE DEPTH (see DWC2_ISO_SLOTS). Only while running: at priming the
     * queue is empty by definition. `staged` here is what is still queued for
     * the wire after reaping - if it has fallen to the low-water mark, this
     * task was held off long enough to nearly starve the stream, and the
     * session's depth goes to the full ring. Then grow toward it by one slot
     * per pass, so the extra packets are pulled one frame at a time.
     */
    if (s->running) {
        if (s->staged < s->low_staged)
            s->low_staged = s->staged;
        /* Step up only once the current target has actually been reached,
         * so one stall that drains the queue while it is still growing does
         * not skip straight past the middle step. */
        if (s->staged <= DWC2_ISO_LOW_WATER &&
            s->depth >= unit->du_IsoDepth &&
            unit->du_IsoDepth < DWC2_ISO_SLOTS) {
            UBYTE next = (unit->du_IsoDepth < DWC2_ISO_DEPTH_MID)
                         ? DWC2_ISO_DEPTH_MID : DWC2_ISO_SLOTS;

            DBGF("iso depth ep=%ld: only %ld frames left staged - raising the"
                 " depth from %ld to %ld for this session\n", (LONG)s->ep,
                 (LONG)s->staged, (LONG)unit->du_IsoDepth, (LONG)next);
            unit->du_IsoDepth = next;
        }
        if (s->depth < unit->du_IsoDepth)
            s->depth++;
    }

    /*
     * REFILL the queue as far ahead as it will go.
     *
     * This is the part that buys the slack: every slot filled here is another
     * frame the task may miss entirely without the wire going hungry. Filling
     * ahead is what a controller with a descriptor list or a transfer ring
     * does in hardware - eight frames of descriptors, or a ring holding the
     * class's whole 2048-byte prefetch - so the class expects to be asked
     * ahead and is happy to be.
     *
     * This is NOT the same as arming TWO PACKETS ON TWO CHANNELS at once,
     * which fails badly (measured: 501 of 742 packets did not complete,
     * against 1 in 10004 for one deep, immediately audible). HCCHAR.ODDFRM is
     * one bit of PARITY, not a frame number - it can say "some odd frame",
     * never "frame N+1 specifically" - so the second packet competes for the
     * same dispatch slot as the first.
     * Genuine multi-frame queueing in hardware needs descriptor DMA, which
     * GHWCFG4 says this core does not have.
     *
     * Here only ONE packet is ever armed on the hardware; the rest wait in
     * memory until the interrupt server takes them, one per frame.
     */
    /*
     * WHY ONE PACKET PER PASS MATTERS.
     *
     * Each iteration calls the class's hook for the next buffer, and the class
     * is fed in real time by AHI's mixer. Asking for several frames back to
     * back therefore asks for audio the mixer may not have written yet - and
     * the class does not refuse, it just hands back a pointer, which at its
     * ring wrap is where the audio stops being the continuation of what we
     * just sent. That is the full-amplitude click.
     *
     * Measured, idle, 440Hz sine: waking the task every frame (so a pass
     * normally stages exactly ONE packet) gives 2.0 bad seams per 8000. Waking
     * it a quarter as often, so each pass staged several, gave 18.8 - on an
     * idle machine, as bad as a saturated CPU. Burst size is what matters, not
     * how far ahead the queue is overall, which is why changing
     * DWC2_ISO_SLOTS from 12 to 4 made no difference at all.
     *
     * At steady state a pass has one slot free. A cap below the ring size was
     * also tried (2 per pass, under CPU load) and measured no different, so
     * the loop is bounded only by the ring.
     */
    for (n = 0; n < DWC2_ISO_SLOTS; n++) {
        struct Dwc2IsoSlot *sl = &s->slot[s->tail];

        if (sl->state != DWC2_SLOT_FREE || s->staged >= s->depth)
            break;                          /* queue full, or deep enough */

        got += stream_pull(unit, s, &sl->br);
        sl->offset = s->offset;         /* fixed now; the copy happens later */

        if (dwc2_port_usable(unit) && unit->du_IsoBuf) {
            slot_prepare(unit, s, (int)s->tail);
            s->tail = (UBYTE)((s->tail + 1) % DWC2_ISO_SLOTS);
            s->staged++;
            armed++;
        } else {
            /* No usable bus: hand the buffer straight back so whatever is
             * playing keeps flowing rather than hanging on us. */
            stream_done(unit, s, &sl->br);
            break;
        }
    }

    return armed ? (got ? got : 1) : 0;
}

static BYTE iso_start(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2IsoStream *s = stream_find(unit, io->iouh_Data);
    ULONG got, i;

    if (!s)
        return UHIOERR_BADPARAMS;
    if (!dwc2_port_usable(unit))
        return UHIOERR_USBOFFLINE;
    if (s->split && s->dir_in) {        /* see iso_add */
        DBGF("iso addr=%ld ep=%ld: split isochronous IN (recording behind a"
             " hub) is not supported; connect the device directly\n",
             (LONG)s->addr, (LONG)s->ep);
        return UHIOERR_HOSTERROR;
    }

    s->head = s->tail = s->reap = 0;
    for (i = 0; i < DWC2_ISO_SLOTS; i++)
        s->slot[i].state = DWC2_SLOT_FREE;
    /* The other stream may have an END armed on this channel (see
     * stream_dispatch); it gives way to this stream. That stream retires
     * the packet on its own once the END is overdue. */
    if (unit->du_Regs &&
        (dwc2_rd(unit->du_Regs, HC_REG(s->ch, HCCHAR)) & HCCHAR_CHENA)) {
        struct Dwc2ChanResult res;

        dwc2_chan_stop(unit, s->ch, &res);
    }
    s->staged = 0;
    s->depth = unit->du_IsoDepth;       /* what this session has learned */
    s->low_staged = 0xFF;

    /*
     * ZERO THE COUNTERS THE STOP MESSAGE REPORTS. They are unit-level, and
     * left running across plays they add several plays together. A counter
     * printed as if it described one run must be reset at the start of that
     * run.
     */
    unit->du_IsoFrames = 0;
    unit->du_SofMissed = 0;
    memset(unit->du_SpxOkUf, 0, sizeof(unit->du_SpxOkUf));
    /* The task-timing histograms too, so a dump taken after a stream shows
     * the stream alone (a run measured from load mixed in the minutes
     * before the tone and could not be attributed). */
    memset(unit->du_LateHist, 0, sizeof(unit->du_LateHist));
    unit->du_LateMax = 0;
    memset(unit->du_IntrUf, 0, sizeof(unit->du_IntrUf));
    memset(unit->du_BulkUf, 0, sizeof(unit->du_BulkUf));
    memset(unit->du_PassUf, 0, sizeof(unit->du_PassUf));
    unit->du_IntrUfMax = unit->du_BulkUfMax = unit->du_PassUfMax = 0;
    unit->du_SplitDeferred = 0;
    memset(unit->du_SpxNakUf, 0, sizeof(unit->du_SpxNakUf));
    memset(unit->du_SpxGiveUf, 0, sizeof(unit->du_SpxGiveUf));
    unit->du_IsoErrors = 0;
    unit->du_IsoSeen   = 0;
    unit->du_IsoDumped = 0;

    s->last_send_frame = 0;
    s->split_sent = FALSE;
    s->split_logged = 0;
    s->split_part = 0;
    s->split_two = s->split_lost = 0;
    s->split_held = 0;
    s->split_end_ch = 0xFF;
    s->split_slips = 0;
    memset(s->split_tgt_uf, 0, sizeof(s->split_tgt_uf));
    s->chk = 0;
    s->slips_all = s->slips_end = 0;
    s->gap_hist[0] = s->gap_hist[1] = s->gap_hist[2] = 0;
    s->gap_hist[3] = s->gap_hist[4] = 0;
    s->len_hist[0] = s->len_hist[1] = s->len_hist[2] = 0;
    s->len_hist[3] = s->len_hist[4] = 0;
    s->len_min = s->len_max = 0;
    s->underruns = 0;
    s->reloads = s->replays = 0;
    s->replay_delta = 0;
    s->cur_base = NULL;
    s->primed = FALSE;
    s->have_last_sample = FALSE;
    s->jump_max = 0;
    s->jump_hist[0] = s->jump_hist[1] = s->jump_hist[2] = 0;
    s->jump_hist[3] = s->jump_hist[4] = s->jump_hist[5] = 0;
    s->step_max = s->step_worst_pkt = 0;
    s->prev_src = NULL;
    s->prev_len = s->seam_logged = 0;
    s->step_hist[0] = s->step_hist[1] = s->step_hist[2] = 0;
    s->step_hist[3] = s->step_hist[4] = s->step_hist[5] = 0;
    s->offset = 0;

    /* Fill the whole queue before the stream starts, so the very first frames
     * are already staged when the interrupt server begins draining it. One
     * call is enough now: stream_cycle() fills every free slot. */
    got = stream_cycle(unit, s);

    s->running    = 1;
    s->next_frame = dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP;
    s->last_cycle = dwc2_now_ms(unit);

    iso_update_irq(unit);   /* audio needs SOF; see iso_update_irq */
    iso_update_pri(unit);

    DBGF("iso start addr=%ld ep=%ld ch=%ld: hooks answered %ld bytes to prime"
         " %ld staged frames\n", (LONG)s->addr, (LONG)s->ep, (LONG)s->ch,
         got, (LONG)s->depth);
    return 0;
}

/*
 * Called from the task loop. For each running stream, once per interval on
 * the bus clock: collect the packets that have gone and refill the staging
 * queue (stream_cycle), and dispatch from here when SOF dispatch is off.
 */
void dwc2_iso_service(struct DWC2Unit *unit)
{
    ULONG now, ms, i;

    if (!unit->du_Regs)
        return;

    /*
     * PACED ON THE BUS CLOCK, NOT THE CPU CLOCK.
     *
     * The card consumes exactly one packet per USB frame, timed by the
     * controller's own oscillator. Scheduling on GetSysTime instead means the
     * two clocks drift, so over a few seconds its buffer slowly over- or
     * under-runs - which is heard as a wavering tone rather than as clicks.
     * HFNUM is that same oscillator's frame counter, so gating on it makes us
     * send exactly one packet per frame for as long as the stream runs.
     */
    now = dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP;
    ms  = dwc2_now_ms(unit);

    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];
        ULONG iv, delta;

        if (!s->rt || !s->running)
            continue;

        /*
         * Masked subtraction against the counter's REAL wrap (0x3FFF), not
         * the register field width. Using 0xFFFF here made every comparison
         * read "not yet" from the first wrap onwards, the stream stopped
         * sending, and the application hung waiting for buffers.
         *
         * More than half the range means the difference is really negative.
         */
        delta = (now - s->next_frame) & HFNUM_FRNUM_WRAP;
        if (delta > (HFNUM_FRNUM_WRAP >> 1)) {
            /*
             * WATCHDOG, and it is not optional.
             *
             * A running stream that stops cycling does not go quiet - it
             * HANGS the application, which waits forever for buffers that
             * never come back and cannot be broken out of. A scheduling
             * mistake - such as frame arithmetic against the wrong wrap
             * value - must not be able to cause that.
             *
             * So no matter what the pacing logic concludes, a running stream
             * cycles at least this often. The worst a broken schedule can
             * then cost is audio quality, never a wedged machine.
             */
            if ((LONG)(ms - s->last_cycle) < ISO_WATCHDOG_MS)
                continue;
            DBGF("iso addr=%ld ep=%ld: watchdog - no frame due for %ldms,"
                 " cycling anyway (now=%ld next=%ld)\n",
                 (LONG)s->addr, (LONG)s->ep, (LONG)(ms - s->last_cycle),
                 (LONG)now, (LONG)s->next_frame);
            s->next_frame = now;
        }
        s->last_cycle = ms;

        /* iouh_Interval is frames at full speed, microframes at high speed;
         * HFNUM counts in whichever unit the port is running. */
        iv = s->interval ? s->interval : 1;
        if (s->split)               /* frames, but HFNUM counts uframes */
            iv <<= 3;

        /* Count only what actually went on the bus. stream_cycle() returns
         * early when the previous packet has not halted yet, and counting
         * those made the frame total agree suspiciously exactly with the
         * playing time while saying nothing about what was really sent. */
        if (stream_cycle(unit, s))
            unit->du_IsoFrames++;

        /*
         * FALLBACK PATH. Normally the SOF interrupt server launches staged
         * packets, which is the only way to put one in every frame. When that
         * is switched off (DWC2CMD_SETISOISR 0) or interrupt mode is not on at
         * all, dispatch here instead so the stream still runs - worse, but
         * never silently dead.
         */
        if (!unit->du_IsoIsrDispatch || !unit->du_IrqOn)
            (void)stream_dispatch(unit, s);
        s->next_frame = (now + iv) & HFNUM_FRNUM_WRAP;
    }
}

/*
 * Task priority while audio plays: DWC2_TASK_PRI_ISO (25) while any stream
 * runs, DWC2_TASK_PRI (20) otherwise.
 *
 * A wake is only a request to run, and equal priorities share a quantum of
 * tens of milliseconds, so at 20 a window drag (done in input.device's
 * context, also 20) can starve the staging queue. See DWC2_TASK_PRI_ISO for
 * the numbers and the risk.
 */
/*
 * A SAFETY NET SO AUDIO ALWAYS HAS SOF.
 *
 * Isochronous needs the start-of-frame interrupt: without it the engine falls
 * back to the timer and a third of every frame goes out empty, which is a loud
 * buzz over the music. Interrupt mode is therefore enabled by default when the
 * unit task starts, so in normal use this function has nothing to do.
 *
 * It exists for the one case that would otherwise break audio silently:
 * interrupt mode turned OFF explicitly (Dwc2Diag ... IRQOFF) while a stream is
 * then started. Rather than play a buzz, SOF is switched on for the duration
 * of the stream and switched off again when the last one stops, which is what
 * du_IrqForIso records. A setting left ON is never touched. (Interrupt mode
 * does not hurt the mouse - see the note beside dwc2_irq_enable() in
 * task.c.)
 */
static void iso_update_irq(struct DWC2Unit *unit)
{
    BOOL want = (dwc2_iso_next_wake(unit) >= 0);

    if (want && !unit->du_IrqOn) {
        if (dwc2_irq_enable(unit)) {
            unit->du_IrqForIso = TRUE;
            DBGF("iso: interrupt mode on for the stream\n");
        }
    } else if (!want && unit->du_IrqForIso) {
        unit->du_IrqForIso = FALSE;
        dwc2_irq_disable(unit, "stream stopped");
        DBGF("iso: interrupt mode off again; nothing is playing\n");
    }
}

static void iso_update_pri(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    ULONG i;
    BYTE want = DWC2_TASK_PRI;

    for (i = 0; i < DWC2_ISO_STREAMS; i++)
        if (unit->du_IsoStream[i].rt && unit->du_IsoStream[i].running) {
            want = DWC2_TASK_PRI_ISO;
            break;
        }

    if (unit->du_Task && unit->du_Task->tc_Node.ln_Pri != want)
        SetTaskPri(unit->du_Task, (LONG)want);
}

/* How long the task may sleep before a running stream needs a buffer. */

/*
 * WHEN SOF IS PACING US, THE TIMER IS ONLY A SAFETY NET.
 *
 * Returning 1 here would arm a one-millisecond timer.device request every
 * frame while a stream runs: a SendIO and a WaitIO, message round trips to
 * another task, a THOUSAND times a second - to wake a task the SOF interrupt
 * is about to wake anyway. Pure duplication.
 *
 * So while the interrupt server is dispatching on the frame clock, ask for a
 * long timeout instead. The task still gets its pass every frame, from the
 * server's Signal, and still refills ONE slot per pass - which matters:
 * refilling several at once took idle seams from 2.0 to 18.8 per 8000 by
 * outrunning the class's mixer (see stream_cycle).
 *
 * The fallback is what makes it safe. If interrupt mode is off, or the storm
 * guard has switched it off, or the server stops for any reason, the task must
 * not sleep forever waiting for a signal that will never arrive - so it still
 * wakes, just slowly enough to cost nothing.
 */
LONG dwc2_iso_next_wake(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_ISO_STREAMS; i++)
        if (unit->du_IsoStream[i].rt && unit->du_IsoStream[i].running)
            return (unit->du_IrqOn && unit->du_IsoIsrDispatch)
                   ? DWC2_ISO_SOF_FALLBACK_MS : 1;
    return -1;
}

/*
 * Hand back every buffer the class has given us, and free the slots.
 *
 * "Every buffer the class gave us has to go back, or it waits for them for
 * ever" - and that applies just as much to teardown as to a clean stop.
 * Unloading the device waits for the unit task, so buffers left with us
 * would block it for as long as the class waits for them.
 *
 * Safe to call with the hardware already gone: a channel is only stopped when
 * there are registers to stop it with.
 */
static void stream_drain(struct DWC2Unit *unit, struct Dwc2IsoStream *s)
{
    struct Dwc2ChanResult res;
    int k;

    for (k = 0; k < DWC2_ISO_SLOTS; k++) {
        struct Dwc2IsoSlot *sl = &s->slot[k];

        if (sl->state == DWC2_SLOT_INFLIGHT) {
            if (unit->du_Regs) {
                if (s->split_end_ch != 0xFF)
                    dwc2_chan_stop(unit, s->split_end_ch, &res);
                dwc2_chan_stop(unit, s->ch, &res);
            } else {
                res.hcint = 0;
                res.hctsiz = 0;
                res.timedout = FALSE;
            }
            stream_collect(unit, s, k, &res);
        } else if (sl->state == DWC2_SLOT_READY ||
                   sl->state == DWC2_SLOT_DONE) {
            stream_done(unit, s, &sl->br);
        }
        sl->state = DWC2_SLOT_FREE;
    }
    s->head = s->tail = s->reap = 0;
}

static BYTE iso_stop(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct Dwc2IsoStream *s = stream_find(unit, io->iouh_Data);

    if (!s)
        return UHIOERR_BADPARAMS;

    /* Clear `running` FIRST, so the interrupt server stops dispatching from
     * this stream's queue before we start tearing it down. */
    s->running = 0;

    stream_drain(unit, s);

    DBGF("iso stop addr=%ld ep=%ld: %ld frames sent, %ld did not complete\n",
         (LONG)s->addr, (LONG)s->ep, unit->du_IsoFrames, unit->du_IsoErrors);

    /*
     * The distribution that matters. Anything much outside gap=1 means the
     * packets are not going out one per frame, however good the total count
     * looks - gap=0 is two packets in one frame, gap=2 is a frame with none.
     */
    DBGF("iso gaps ep=%ld: 0:%ld 1:%ld 2:%ld 3:%ld 4+:%ld\n",
         (LONG)s->ep, (LONG)s->gap_hist[0], (LONG)s->gap_hist[1],
         (LONG)s->gap_hist[2], (LONG)s->gap_hist[3], (LONG)s->gap_hist[4]);

    DBGF("iso lens ep=%ld: zero:%ld short:%ld 176:%ld 180:%ld other:%ld"
         " (min %ld max %ld) underruns:%ld\n",
         (LONG)s->ep, (LONG)s->len_hist[0], (LONG)s->len_hist[1],
         (LONG)s->len_hist[2], (LONG)s->len_hist[3], (LONG)s->len_hist[4],
         (LONG)s->len_min, (LONG)s->len_max, (LONG)s->underruns);

    if (s->split) {
        ULONG k;

        DBGF("iso split ep=%ld: two-part (BEGIN+END) %ld, END not sent %ld,"
             " BEGIN slipped and recovered %ld\n", (LONG)s->ep,
             (LONG)s->split_two, (LONG)s->split_lost, (LONG)s->split_slips);
        DBGF("iso split ep=%ld: not out by the next uframe - ALL %ld, END %ld\n",
             (LONG)s->ep, (LONG)s->slips_all, (LONG)s->slips_end);
        DBGF("iso split ep=%ld: aimed at uframe 0:%ld 1:%ld 2:%ld 3:%ld 4:%ld"
             " 5:%ld 6:%ld 7:%ld\n", (LONG)s->ep,
             (LONG)s->split_tgt_uf[0], (LONG)s->split_tgt_uf[1],
             (LONG)s->split_tgt_uf[2], (LONG)s->split_tgt_uf[3],
             (LONG)s->split_tgt_uf[4], (LONG)s->split_tgt_uf[5],
             (LONG)s->split_tgt_uf[6], (LONG)s->split_tgt_uf[7]);
        for (k = 0; k < s->split_lost && k < 4; k++)
            DBGF("  END not sent: packet %ld, %ld uframes after BEGIN,"
                 " BEGIN hcint=%08lx\n", (LONG)s->lost_pkt[k],
                 (LONG)s->lost_delta[k], s->lost_hcint[k]);
    }

    /*
     * The class switching buffers, and how often it went BACKWARDS.
     *
     * A backward switch is usbaudio.class replaying a buffer AHI's mixer has
     * not refilled yet (see the note in dwc2usb.h). If `replays` tracks the
     * bad-seam count, the clicks are that race and not this driver.
     */
    /*
     * Starts of frame that never reached the server. A missed SOF is a frame
     * with no packet however much is staged, so this separates "the SOF clock
     * was silenced" from "the staged queue ran dry" - both show as gap 4+.
     */
    DBGF("iso sof ep=%ld: missed %ld\n", (LONG)s->ep, unit->du_SofMissed);
    {
        /* Periodic splits (mouse, keyboard...) during this stream, by the
         * microframe their start-split went in. */
        ULONG *o = unit->du_SpxOkUf, *n = unit->du_SpxNakUf,
              *g = unit->du_SpxGiveUf;

        DBGF("iso periodic splits by start uframe: ok %ld/%ld/%ld/%ld/%ld/%ld"
             "/%ld/%ld  nak %ld/%ld/%ld/%ld/%ld/%ld/%ld/%ld\n",
             o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7],
             n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
        DBGF("iso periodic splits by start uframe: NYET give-up"
             " %ld/%ld/%ld/%ld/%ld/%ld/%ld/%ld\n",
             g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7]);
    }
    DBGF("iso depth ep=%ld: %ld staged (session %ld), lowest at a refill %ld\n",
         (LONG)s->ep, (LONG)s->depth, (LONG)unit->du_IsoDepth,
         (LONG)(s->low_staged == 0xFF ? 0 : s->low_staged));

    DBGF("iso reload ep=%ld: switches:%ld replays:%ld (last delta %ld)\n",
         (LONG)s->ep, (LONG)s->reloads, (LONG)s->replays,
         (LONG)s->replay_delta);

    /* The join between packets - see jump_hist. A clean stream is almost all
     * in the first bucket; large jumps are audible clicks. */
    DBGF("iso joins ep=%ld: <256:%ld <512:%ld <1k:%ld <2k:%ld <4k:%ld"
         " >=4k:%ld  (worst %ld)\n",
         (LONG)s->ep, (LONG)s->jump_hist[0], (LONG)s->jump_hist[1],
         (LONG)s->jump_hist[2], (LONG)s->jump_hist[3], (LONG)s->jump_hist[4],
         (LONG)s->jump_hist[5], (LONG)s->jump_max);

    DBGF("iso steps ep=%ld: <256:%ld <512:%ld <1k:%ld <2k:%ld <4k:%ld"
         " >=4k:%ld  (worst %ld at packet %ld)\n",
         (LONG)s->ep, (LONG)s->step_hist[0], (LONG)s->step_hist[1],
         (LONG)s->step_hist[2], (LONG)s->step_hist[3], (LONG)s->step_hist[4],
         (LONG)s->step_hist[5], (LONG)s->step_max, (LONG)s->step_worst_pkt);

    iso_update_irq(unit);       /* drop interrupt mode if audio enabled it */
    iso_update_pri(unit);       /* back to the resting priority */
    return 0;
}

/* Everything is going away: stop streaming, but leave the registrations to
 * be torn down by the stack so its own bookkeeping stays in step. */
void dwc2_iso_stop_all(struct DWC2Unit *unit)
{
    ULONG i;

    for (i = 0; i < DWC2_ISO_STREAMS; i++) {
        struct Dwc2IsoStream *s = &unit->du_IsoStream[i];

        s->running = 0;
        /* Return the class's buffers here too - see stream_drain. Skipping
         * this is what hung a teardown at twelve slots. */
        if (s->rt)
            stream_drain(unit, s);
    }

    /* Teardown reaches here without going through iso_stop, so drop both the
     * raised priority and the interrupt mode here too - neither must outlive
     * the audio. */
    iso_update_irq(unit);
    iso_update_pri(unit);
}

void dwc2_iso_command(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    BYTE err;

    io->iouh_Actual = 0;

    if (!unit->du_Regs) {
        dwc2_finish(io, UHIOERR_USBOFFLINE);
        return;
    }

    switch (io->iouh_Req.io_Command) {
    case UHCMD_ADDISOHANDLER: err = iso_add(unit, io);   break;
    case UHCMD_REMISOHANDLER: err = iso_rem(unit, io);   break;
    case UHCMD_STARTRTISO:    err = iso_start(unit, io); break;
    case UHCMD_STOPRTISO:     err = iso_stop(unit, io);  break;
    default:                  err = IOERR_NOCMD;         break;
    }

    /*
     * LOG EVERY REFUSAL. Logging only on the success path would leave a
     * command we turned down with no trace at all, and "no log line" would
     * mean both "never asked" and "asked and was refused" - for example,
     * whether the class ever tried to START a microphone stream.
     */
    if (err)
        DBGF("iso cmd %ld addr=%ld ep=%ld dir=%s REFUSED err=%ld\n",
             (LONG)io->iouh_Req.io_Command, (LONG)io->iouh_DevAddr,
             (LONG)io->iouh_Endpoint,
             (ULONG)((io->iouh_Dir == UHDIR_IN) ? "IN" : "OUT"), (LONG)err);

    dwc2_finish(io, err);
}







