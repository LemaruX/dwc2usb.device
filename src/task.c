/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * task.c - the unit task and its command queue.
 *
 * BeginIO never touches hardware and never blocks: it validates, clears
 * IOF_QUICK and posts the request here. This task owns the controller, so all
 * transfer state lives on one thread and a slow device can never block
 * another one's BeginIO. A driver that performs transfers inside BeginIO
 * instead lets one slow device starve every other.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <exec/tasks.h>
#include <exec/ports.h>
#include <exec/execbase.h>
#include <devices/timer.h>
#include <proto/exec.h>
#include <proto/timer.h>

#include "dwc2usb.h"
#include "dwc2diag.h"
#include "dwc2_regs.h"
#include "dt.h"

/*
 * Microframe clock, for measuring inside a single pass of the task loop.
 * HFNUM counts microframes (125us) and wraps at 16384, so differences must be
 * masked. Zero when there is no controller.
 */
static ULONG uf_now(struct DWC2Unit *unit)
{
    return unit->du_Regs ? (dwc2_rd(unit->du_Regs, HFNUM) & HFNUM_FRNUM_WRAP)
                         : 0;
}

/* Record a duration in microframes: <1, 1-2, 2-4, 4-8, 8-32, >=32. */
static void note_uf(ULONG *hist, ULONG *max, ULONG start, ULONG end)
{
    ULONG d = dwc2_uf_since(end, start);
    ULONG i;
    static const ULONG edges[5] = { 1, 2, 4, 8, 32 };

    for (i = 0; i < 5; i++)
        if (d < edges[i])
            break;
    hist[i]++;
    if (d > *max)
        *max = d;
}

/* The unit task's open timer.device (for GetSysTime, the clock's fallback
 * when there is no Pi timer) is unit->du_TimerBase, set once the task has
 * opened it. */

#define TASK_STACK_SIZE 8192
/*
 * Level with input.device, NOT above it.
 *
 * Priority 25 was measured and does fix real lateness: with the mouse moving,
 * polls starting >=16ms late went 709 -> 0 and the worst case 114ms -> 9ms,
 * because at 20 this task round-robins with input.device and Intuition's
 * handler, which are busy with exactly the events our own reports generate.
 *
 * It is still 20, because none of that was perceptible and the downside is
 * severe: at 25 any loop that fails to terminate takes the whole machine with
 * it instead of merely degrading it. (While audio plays the task is raised -
 * see DWC2_TASK_PRI_ISO.)
 */
#define TASK_PRIORITY   DWC2_TASK_PRI   /* resting priority; level with input.device */

static void unit_task_entry(void);

/*
 * NewList() lives in amiga.lib, which a -nostdlib build does not link, and it
 * is only three stores. AddTail/RemHead are real exec.library entry points
 * and are used as normal.
 */
static void init_list(struct List *l)
{
    l->lh_Head     = (struct Node *)&l->lh_Tail;
    l->lh_Tail     = NULL;
    l->lh_TailPred = (struct Node *)&l->lh_Head;
    l->lh_Type     = NT_UNKNOWN;
}

/*
 * Create the unit and its task. The task allocates its own message port,
 * because AllocSignal() only works in the context of the task that will own
 * the signal, then signals us that it is ready.
 */
struct DWC2Unit *dwc2_unit_create(struct DWC2Device *dd, APTR regs)
{
    struct ExecBase *SysBase = dd->dd_SysBase;
    struct DWC2Unit *unit;
    struct Task *task;
    APTR stack;

    unit = (struct DWC2Unit *)AllocMem(sizeof(*unit),
                                       MEMF_PUBLIC | MEMF_CLEAR);
    if (!unit)
        return NULL;
    unit->du_SysBase = SysBase;
    unit->du_Dev     = dd;

    task  = (struct Task *)AllocMem(sizeof(*task), MEMF_PUBLIC | MEMF_CLEAR);
    stack = AllocMem(TASK_STACK_SIZE, MEMF_PUBLIC | MEMF_CLEAR);
    if (!task || !stack) {
        if (task)  FreeMem(task, sizeof(*task));
        if (stack) FreeMem(stack, TASK_STACK_SIZE);
        FreeMem(unit, sizeof(*unit));
        return NULL;
    }

    unit->du_Regs   = regs;
    unit->du_Task   = task;
    if (regs) {
        unit->du_NpQIdle = (UBYTE)((dwc2_rd(regs, GNPTXSTS) >> 16) & 0xFF);
        unit->du_PQIdle  = (UBYTE)((dwc2_rd(regs, HPTXSTS) >> 16) & 0xFF);
    }
    unit->du_Stack  = stack;
    init_list(&unit->du_RootHubInt);

    /*
     * DMA bounce buffer. MEMF_FAST keeps it in Emu68's RAM, which the
     * VideoCore bus can reach - Chip RAM on the Amiga board is not. It is
     * aligned to a whole cache line so CachePostDMA's invalidate can never
     * discard a neighbour's data. Only needed with a controller present.
     */
    if (regs) {
        unit->du_DmaAlloc = dwc2_dma_alloc(dd, DWC2_DMA_SIZE + 64);
        if (unit->du_DmaAlloc)
            unit->du_DmaBuf = (UBYTE *)(((ULONG)unit->du_DmaAlloc + 63) & ~63UL);
        else
            DBGF("dwc2usb: no memory for DMA buffer\n");

        /* One bounce buffer per bulk channel, so chunks in flight on
         * different channels never share a cache line. */
        unit->du_BulkAlloc = dwc2_dma_alloc(dd, DWC2_BULK_SIZE * DWC2_BULK_CHANS + 64);
        if (unit->du_BulkAlloc)
            unit->du_BulkBuf = (UBYTE *)(((ULONG)unit->du_BulkAlloc + 63) & ~63UL);
        else
            DBGF("dwc2usb: no memory for bulk buffer\n");

        /* Isochronous packets are launched from the SOF interrupt by default;
         * DWC2CMD_SETISOISR moves that back to this task if it misbehaves. */
        unit->du_IsoIsrDispatch = TRUE;

        /* One max-packet DMA area per staged iso packet. */
        unit->du_IsoAlloc = dwc2_dma_alloc(dd, DWC2_ISO_BUF * DWC2_ISO_STREAMS *
                                           DWC2_ISO_SLOTS + 64);
        if (unit->du_IsoAlloc)
            unit->du_IsoBuf = (UBYTE *)(((ULONG)unit->du_IsoAlloc + 63) & ~63UL);

        /* One packet-sized DMA area per periodic channel, so attempts in
         * flight on different channels never share a cache line. */
        unit->du_IntAlloc = dwc2_dma_alloc(dd, DWC2_INT_BUF *
                                           (DWC2_NUM_CHANNELS - DWC2_INT_FIRST_CH) + 64);
        if (unit->du_IntAlloc)
            unit->du_IntBuf = (UBYTE *)(((ULONG)unit->du_IntAlloc + 63) & ~63UL);
        else
            DBGF("dwc2usb: no memory for interrupt buffers\n");

        /* One small DMA area per interrupt slot for batched split polls, so a
         * job does not depend on which channel it is given (split.c). */
        unit->du_SplitAlloc = dwc2_dma_alloc(dd, DWC2_SPLIT_JOBBUF * DWC2_INT_SLOTS + 64);
        if (unit->du_SplitAlloc)
            unit->du_SplitBuf = (UBYTE *)(((ULONG)unit->du_SplitAlloc + 63) & ~63UL);

        /* Where interrupt mode would take its interrupt from, if asked. */
        unit->du_Pi5Mode = dd->dd_Hw.pi5_mode;
        unit->du_GicIrq  = dd->dd_Hw.gic_irq;
        dwc2_hw_irq_source(dd, &unit->du_IrqIntc, &unit->du_IrqBit);
    }
    dwc2_intr_init(unit);
    dwc2_ctrl_init(unit);
    dwc2_bulk_init(unit);
    dwc2_iso_init(unit);

    /* Root hub answers at address 0 until the stack gives it one. */
    unit->du_RootAddr = 0;

    unit->du_Creator = FindTask(NULL);
    SetSignal(0, SIGF_SINGLE);

    task->tc_Node.ln_Type = NT_TASK;
    task->tc_Node.ln_Pri  = TASK_PRIORITY;
    task->tc_Node.ln_Name = (char *)DWC2_DEVICE_NAME;
    task->tc_SPLower      = stack;
    task->tc_SPUpper      = (APTR)((ULONG)stack + TASK_STACK_SIZE);
    task->tc_SPReg        = task->tc_SPUpper;
    task->tc_UserData     = unit;

    if (AddTask(task, (APTR)unit_task_entry, NULL) == NULL) {
        FreeMem(stack, TASK_STACK_SIZE);
        FreeMem(task, sizeof(*task));
        FreeMem(unit, sizeof(*unit));
        return NULL;
    }

    /* Wait for the task to publish its port before anyone can post to it. */
    Wait(SIGF_SINGLE);

    if (!unit->du_CmdPort) {
        DBGF("dwc2usb: unit task failed to start\n");
        return NULL;
    }

    DBGF("dwc2usb: unit task running\n");
    return unit;
}

/*
 * Finish a request. Every completion path goes through here so that a request
 * is replied exactly once. The classic failure in a driver of this shape is
 * an abort path that returns without replying, leaving the aborting task
 * waiting for ever; one funnel makes that unrepresentable.
 */
void dwc2_finish(struct IOUsbHWReq *io, BYTE err)
{
    /* Every request replied here was opened on us, so io_Device is our base
     * (internal requests, such as CLEAR_TT_BUFFER, never come here). */
    struct ExecBase *SysBase =
        ((struct DWC2Device *)io->iouh_Req.io_Device)->dd_SysBase;

    io->iouh_Req.io_Error = err;
    ReplyMsg(&io->iouh_Req.io_Message);
}

/*
 * A transfer type the engine cannot do yet. With no controller the honest
 * answer is USBOFFLINE. With one it is HOSTERROR: USBOFFLINE would tell the
 * stack the whole bus had gone, and TIMEOUT/NAKTIMEOUT/CRCERROR would count
 * towards Poseidon retiring a device that did nothing wrong.
 */
static void not_yet(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                    const char *what)
{
    if (!unit->du_Regs) {
        dwc2_finish(io, UHIOERR_USBOFFLINE);
        return;
    }
    DBGF("%s addr=%ld ep=%ld len=%ld: not implemented yet\n", (ULONG)what,
         (LONG)io->iouh_DevAddr, (LONG)io->iouh_Endpoint, io->iouh_Length);
    io->iouh_Actual = 0;
    dwc2_finish(io, UHIOERR_HOSTERROR);
}

static void handle_command(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    /* AbortIO marks requests rather than cancelling them itself; honour that
     * before doing any work. */
    if (io->iouh_Req.io_Flags & DWC2_IOF_ABORT) {
        dwc2_finish(io, IOERR_ABORTED);
        return;
    }

    switch (io->iouh_Req.io_Command) {
    case UHCMD_USBRESET:
    case CMD_RESET:
        dwc2_roothub_reset(unit);
        unit->du_State = UHSF_OPERATIONAL;
        unit->du_Dev->dd_State = unit->du_State;
        io->iouh_State = unit->du_State;
        dwc2_finish(io, 0);
        break;

    case UHCMD_USBOPER:
    case UHCMD_USBRESUME:
        unit->du_State = UHSF_OPERATIONAL;
        unit->du_Dev->dd_State = unit->du_State;
        io->iouh_State = unit->du_State;
        dwc2_finish(io, 0);
        break;

    case UHCMD_USBSUSPEND:
        unit->du_State = UHSF_SUSPENDED;
        unit->du_Dev->dd_State = unit->du_State;
        io->iouh_State = unit->du_State;
        dwc2_finish(io, 0);
        break;

    case CMD_FLUSH:
        dwc2_roothub_flush(unit);
        dwc2_intr_abort(unit, TRUE);
        dwc2_ctrl_abort(unit, TRUE);
        dwc2_bulk_abort(unit, TRUE);
        dwc2_finish(io, 0);
        break;

    case DWC2CMD_GETTRACE:
        /* Diagnostics: the report trace ring, oldest first. */
        if (!io->iouh_Data || io->iouh_Length < sizeof(struct Dwc2TraceDump)) {
            dwc2_finish(io, IOERR_BADLENGTH);
            break;
        }
        {
            struct Dwc2TraceDump *d = (struct Dwc2TraceDump *)io->iouh_Data;
            ULONG n = unit->du_TraceNext < 64 ? unit->du_TraceNext : 64, i;

            d->now   = dwc2_now_ms(unit);
            d->count = n;
            d->byte0 = unit->du_Byte0Count;
            for (i = 0; i < n; i++)
                memcpy(&d->e[i],
                       &unit->du_Trace[(unit->du_TraceNext - n + i) & 63],
                       sizeof(d->e[i]));
            io->iouh_Actual = sizeof(*d);
        }
        dwc2_finish(io, 0);
        break;

    case DWC2CMD_SETISOISR:
        /* Diagnostics / escape hatch: dispatch iso packets from the SOF
         * interrupt server (1) or from this task (0). See xfer_iso.c. */
        unit->du_IsoIsrDispatch = io->iouh_Length ? TRUE : FALSE;
        io->iouh_Actual = unit->du_IsoIsrDispatch ? 1 : 0;
        DBGF("iso dispatch: %s\n",
             (ULONG)(unit->du_IsoIsrDispatch ? "SOF interrupt" : "unit task"));
        dwc2_finish(io, 0);
        break;

    case DWC2CMD_SETIRQ:
        /* Diagnostics: interrupt mode on or off (src/irq.c). */
        if (io->iouh_Length)
            dwc2_irq_enable(unit);
        else
            dwc2_irq_disable(unit, "requested");
        io->iouh_Actual = unit->du_IrqOn ? 1 : 0;
        dwc2_finish(io, 0);
        break;

    case UHCMD_CONTROLXFER:
        if (io->iouh_DevAddr == unit->du_RootAddr)
            dwc2_roothub_control(unit, io);
        else
            dwc2_control_xfer(unit, io);
        break;

    case UHCMD_INTXFER:
        if (io->iouh_DevAddr == unit->du_RootAddr) {
            /* May complete later, when a port change actually happens. */
            DBGF("rh int  ep=%ld len=%ld flags=%04lx (queued if idle)\n",
                 (ULONG)io->iouh_Endpoint, io->iouh_Length,
                 (ULONG)io->iouh_Flags);
            dwc2_roothub_interrupt(unit, io);
        } else {
            /* Pending until the device answers; see xfer_intr.c. */
            dwc2_intr_submit(unit, io);
        }
        break;

    case UHCMD_BULKXFER:
        dwc2_bulk_submit(unit, io);
        break;

    case UHCMD_ADDISOHANDLER:
    case UHCMD_REMISOHANDLER:
    case UHCMD_STARTRTISO:
    case UHCMD_STOPRTISO:
        dwc2_iso_command(unit, io);
        break;

    case UHCMD_ISOXFER:
        not_yet(unit, io, "iso");
        break;

    default:
        DBGF("unhandled cmd %ld\n", (ULONG)io->iouh_Req.io_Command);
        dwc2_finish(io, IOERR_NOCMD);
        break;
    }
}

/*
 * Millisecond sleep on the task's own timer. Only valid on the unit task:
 * the timerequest's reply port belongs to it.
 */
void dwc2_delay_ms(struct DWC2Unit *unit, ULONG ms)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    if (!unit->du_TimerOpen || ms == 0)
        return;

    unit->du_TimerReq->tr_node.io_Command = TR_ADDREQUEST;
    unit->du_TimerReq->tr_time.tv_secs    = ms / 1000;
    unit->du_TimerReq->tr_time.tv_micro   = (ms % 1000) * 1000;
    DoIO((struct IORequest *)unit->du_TimerReq);
}

/*
 * THE DRIVER'S CLOCK.
 *
 * Not GetSysTime, which is the Amiga's settable date: Date, a battery-clock
 * reload or an NTP client moves it, and every deadline in the driver would
 * move with it. It reads the Pi's 1MHz system timer, which nothing on the
 * Amiga can set.
 *
 * Raw microseconds in 32 bits wrap every 71.6 minutes, but this driver keeps
 * timestamps that can sit for hours (an idle endpoint's last poll), so it
 * keeps milliseconds, which wrap every 49.7 days. CLO alone cannot give that -
 * CLO/1000 wraps at 4294967, not at 2^32 - so the full 64-bit count is read
 * and divided by 1000 with one 68040 64/32 divu.l (no libgcc for a 64-bit
 * divide). Reducing the high word mod 1000 first is exact modulo 2^32 and
 * keeps the quotient below 2^32, so the divide cannot overflow.
 *
 * Nothing is stored between calls, so a long idle sleep cannot lose time and
 * it is safe from any context.
 */
static ULONG systime_ms(struct DWC2Unit *unit)
{
    struct Device *TimerBase = unit->du_TimerBase;
    struct timeval tv;

    GetSysTime(&tv);
    return tv.tv_secs * 1000 + tv.tv_micro / 1000;
}

static ULONG us64_to_ms(ULONG hi, ULONG lo)
{
    ULONG rem = hi % 1000;

    __asm__ ("divu.l %2,%0:%1" : "+d" (rem), "+d" (lo) : "d" (1000UL) : "cc");
    return lo;
}

static ULONG pi_timer_ms(APTR st)
{
    ULONG hi, lo, hi2;
    ULONG i;

    /* CHI, CLO, CHI: if the high word moved, CLO wrapped between the reads.
     * Bounded, as every hardware loop here must be. */
    hi = dwc2_rd(st, 0x08);
    for (i = 0; i < 4; i++) {
        lo  = dwc2_rd(st, 0x04);
        hi2 = dwc2_rd(st, 0x08);
        if (hi2 == hi)
            break;
        hi = hi2;
    }
    return us64_to_ms(hi, lo);
}

ULONG dwc2_now_ms(struct DWC2Unit *unit)
{
    if (unit->du_SysTimer)
        return pi_timer_ms(unit->du_SysTimer) + unit->du_ClockOffset;
    if (!unit->du_TimerOpen)
        return 0;
    return systime_ms(unit) + unit->du_ClockOffset;
}

/* Find the Pi timer, prove the conversion, and (test builds only) start the
 * count near a wrap so a whole session crosses it. Runs once, on the unit
 * task, after the timer device is open and before anything reads the clock. */
static void clock_init(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    APTR dt = OpenResource((CONST_STRPTR)"devicetree.resource");
    APTR st = dt ? dwc2_dt_find_systimer(dt) : NULL;

    unit->du_SysTimer    = NULL;
    unit->du_ClockOffset = 0;
    if (st) {
        /* Known answers: 2^32us = 4294967ms; (1000*2^32-1)us = 2^32-1 ms;
         * 1000*2^32us wraps to 0. A wrong divide must not be trusted. */
        ULONG a = us64_to_ms(1, 0), b = us64_to_ms(999, 0xFFFFFFFFUL),
              c = us64_to_ms(1000, 0), d = us64_to_ms(0, 1999);

        if (a == 4294967UL && b == 0xFFFFFFFFUL && c == 0 && d == 1)
            unit->du_SysTimer = st;
        DBGF("dwc2usb: clock: pi timer at 0x%08lx, self-test %s "
             "(%lu %lu %lu %lu)\n", (ULONG)st,
             unit->du_SysTimer ? (ULONG)"ok" : (ULONG)"FAILED", a, b, c, d);
    } else {
        DBGF("dwc2usb: clock: no pi timer, using GetSysTime\n");
    }

#ifdef DWC2_CLOCK_START
    /* TEST ONLY (`make device CLOCKSTART=n`): never ship. */
    unit->du_ClockOffset = (ULONG)(DWC2_CLOCK_START) - dwc2_now_ms(unit);
    DBGF("dwc2usb: clock: TEST start at %lu ms\n", dwc2_now_ms(unit));
#endif

    unit->du_ClockT0      = dwc2_now_ms(unit);
    unit->du_SpxWinMs     = unit->du_ClockT0;   /* "split time" log window */
    unit->du_ClockSys0    = unit->du_TimerOpen ? systime_ms(unit) : 0;
    unit->du_ClockChecked = !(unit->du_SysTimer && unit->du_TimerOpen);
}

/* Once, a minute in: how far each clock moved. They should agree to within a
 * few ms unless the date was set in that minute. */
static void clock_check(struct DWC2Unit *unit)
{
    ULONG pi = dwc2_now_ms(unit) - unit->du_ClockT0;

    if (unit->du_ClockChecked || pi < 60000)
        return;
    unit->du_ClockChecked = TRUE;
    DBGF("dwc2usb: clock: first minute: pi timer %lu ms, GetSysTime %ld ms\n",
         pi, (LONG)(systime_ms(unit) - unit->du_ClockSys0));
}

/*
 * How often to look at the root port while hub.class is waiting for a change.
 * There is no interrupt, so without this a device being plugged in would
 * never be noticed. It only runs while a status-change request is queued, so
 * an idle bus costs nothing.
 */
#define PORT_POLL_MS    50

/* Consecutive no-sleep passes of the unit task before it sleeps anyway,
 * whatever the transfer engines say they need. See the loop for why. */
#define SPIN_YIELD      64

/*
 * Open the task's timers. Two requests on two separate ports: one for
 * synchronous delays (DoIO) and one for the asynchronous port poll. Sharing a
 * port would let WaitIO on the delay swallow the signal for the poll's reply.
 */
static struct timerequest *open_timers(struct DWC2Unit *unit,
                                       struct MsgPort **pollport)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct timerequest *poll;

    unit->du_TimerPort = CreateMsgPort();
    *pollport = CreateMsgPort();
    if (!unit->du_TimerPort || !*pollport)
        return NULL;

    unit->du_TimerReq = (struct timerequest *)
        CreateIORequest(unit->du_TimerPort, sizeof(struct timerequest));
    poll = (struct timerequest *)
        CreateIORequest(*pollport, sizeof(struct timerequest));
    if (!unit->du_TimerReq || !poll)
        return NULL;

    if (OpenDevice((CONST_STRPTR)"timer.device", UNIT_MICROHZ,
                   (struct IORequest *)unit->du_TimerReq, 0))
        return NULL;
    unit->du_TimerOpen = TRUE;
    unit->du_TimerBase = unit->du_TimerReq->tr_node.io_Device;

    /* The poll request shares the open unit; only its reply port differs. */
    poll->tr_node.io_Device = unit->du_TimerReq->tr_node.io_Device;
    poll->tr_node.io_Unit   = unit->du_TimerReq->tr_node.io_Unit;
    return poll;
}

static void unit_task_entry(void)
{
    /* The one place with nothing to be given: a new task starts with no
     * arguments. One read of address 4 finds Exec; the unit, in tc_UserData,
     * carries everything else. */
    struct ExecBase *SysBase = *(struct ExecBase **)4UL;
    struct Task *self = FindTask(NULL);
    struct DWC2Unit *unit = (struct DWC2Unit *)self->tc_UserData;
    struct MsgPort *port, *pollport = NULL;
    struct timerequest *poll;
    ULONG portmask, pollmask = 0, poll_target = 0;
    ULONG spins = 0;            /* consecutive passes taken without sleeping */
    BOOL poll_armed = FALSE;
    ULONG rh_due = 0;       /* next root-port poll, ms; 0 = now */

    port = CreateMsgPort();
    if (!port) {
        /* Tell the creator we failed; du_CmdPort stays NULL. */
        Signal(unit->du_Creator, SIGF_SINGLE);
        /* Nothing to clean up here - the creator owns task and stack - so
         * simply park forever rather than returning into nothing. */
        for (;;)
            Wait(0);
    }

    /* A missing timer is survivable for the software root hub; hardware
     * work will then fail cleanly rather than hang. */
    poll = open_timers(unit, &pollport);
    if (!poll)
        DBGF("dwc2usb: unit task has no timer\n");
    else
        pollmask = 1UL << pollport->mp_SigBit;

    clock_init(unit);

    unit->du_CmdPort = port;
    portmask = 1UL << port->mp_SigBit;

    /* The interrupt server's wake-up. Allocated here because a signal
     * belongs to the task that allocates it. */
    {
        BYTE sig = AllocSignal(-1);
        unit->du_IrqSigMask = (sig >= 0) ? (1UL << sig) : 0;
    }

    /*
     * INTERRUPT MODE IS ON BY DEFAULT.
     *
     * Isochronous audio needs it: the engine dispatches one staged packet per
     * start-of-frame from inside the interrupt server, and without that it
     * falls back to a timer.device wake, which on this platform does not
     * return on a 1.000ms boundary - a third of every audio frame then goes
     * out empty, heard as a loud buzz.
     *
     * It does not hurt the mouse either. Measured on a fresh boot, same hub
     * and mouse, off against on:
     *
     *      gaps >=40ms   0.54% off   ->   0.15% ON
     *      give-ups/report   0.085   ->   0.029
     *      polls >=16ms late     0   ->   0   (max 15ms -> 11ms)
     *
     * (A measurement taken late in a long session is not comparable to a
     * fresh-boot baseline: the machine degrades. Reboot before measuring.)
     *
     * `Dwc2Diag <dev> IRQOFF` still turns it off, and the storm guard in
     * irq.c still switches it off by itself if interrupts ever run away.
     */
    if (unit->du_IrqSigMask)
        dwc2_irq_enable(unit);

    Signal(unit->du_Creator, SIGF_SINGLE);

    for (;;) {
        struct IOUsbHWReq *io;
        LONG wake = -1, w;
        LONG wake_us;
        ULONG sigs, pass_start, t0, t1, t2;

        clock_check(unit);

        /*
         * One timer serves everything that needs a wake-up without an
         * incoming request: the root-port poll while hub.class is waiting,
         * and the interrupt scheduler. Sleep until the earliest of them;
         * with neither pending, sleep until a request or abort arrives.
         */
        if (unit->du_Regs && !IsListEmpty(&unit->du_RootHubInt))
            wake = PORT_POLL_MS;
        w = dwc2_intr_next_wake(unit);
        if (w >= 0 && (wake < 0 || w < wake))
            wake = w;

        {
            LONG v = dwc2_iso_next_wake(unit);
            if (v >= 0 && (wake < 0 || v < wake))
                wake = v;
        }

        {
            LONG b = dwc2_bulk_next_wake(unit);
            if (b >= 0 && (wake < 0 || b < wake))
                wake = b;
        }

        {
            LONG c = dwc2_ctrl_next_wake(unit);
            if (c >= 0 && (wake < 0 || c < wake))
                wake = c;
        }

        /* The interrupt scheduler's wake is the earliest: time it from the
         * USB frame instead of whole milliseconds (see dwc2_intr_wake_us). */
        wake_us = -1;
        if (w >= 0 && w == wake) {
            wake_us = dwc2_intr_wake_us(unit);
            if (wake_us >= 0)
                wake = (wake_us + 999) / 1000;
        } else if (w >= 0) {
            unit->du_FwWhy[4]++;        /* another engine wakes us first */
        }

        /*
         * SAFETY NET. A wake of 0 means "there is work to start right now",
         * and the loop below then skips Wait() so a file copy runs chunk
         * after chunk. This task runs at priority 20, so if anything ever
         * asks for 0 forever - a bug, or hardware that halts every channel
         * instantly, which is exactly what a vanished root port does - it
         * would starve Intuition, the network and the machine with it.
         * Whatever the engines claim, take a real sleep
         * periodically so the rest of the system always gets air.
         */
        if (wake == 0 && ++spins >= SPIN_YIELD)
            wake = 1;
        if (wake != 0)
            spins = 0;

        /*
         * SOF IS ARMED ONLY WHILE AN ISOCHRONOUS STREAM IS RUNNING.
         *
         * It stays disabled for the periodic scheduler: there it
         * made no perceptible difference to the mouse, and with six periodic
         * endpoints it is armed nearly all the time - ~3600 passes a second,
         * about 90% of one core - which this task cannot afford at the same
         * priority as input.device.
         *
         * Isochronous is the opposite case, and needs it. An iso stream must
         * put exactly one packet in every single frame, and this core gives us
         * NO WAY TO QUEUE AHEAD: no descriptor DMA (GHWCFG4 bit 30 clear), so
         * at most one packet is ever pending. A controller with a hardware
         * transfer ring holds the class's whole prefetch - about eleven
         * frames - so software lateness never reaches the wire. We have no
         * such runway, so being late IS a hole in the audio.
         *
         * Timer-paced, the task is late constantly: measured at one packet per
         * ~1.35 frames, leaving a third of all frames empty. That is
         * timer.device granularity, not a scheduling bug - a 1ms wait does not
         * come back on a 1.000ms boundary. SOF is the same
         * clock the bus runs on, so it is the only wake source that can hold
         * the cadence.
         *
         * Cost is bounded here in a way it was not for the mouse: a full-speed
         * port raises SOF once per frame, 1000/s rather than 8000/s, and it is
         * armed only while audio is actually playing.
         *
         * NOTE this needs interrupt mode, which is on by default. If it has
         * been switched off (Dwc2Diag ... IRQOFF), dwc2_irq_sof() does nothing
         * and the engine falls back to the timer - so xfer_iso.c turns
         * interrupts back on for the duration of a stream.
         */
        dwc2_irq_sof(unit, dwc2_iso_next_wake(unit) >= 0);
        (void)w;

        /* The server leaves the non-SOF sources masked in GINTMSK until a
         * service pass unmasks them (the global enable stays on, so SOF keeps
         * firing). Everything from the last pass has now been handled, so
         * unmask before sleeping - otherwise an event that arrives while
         * we are in Wait() would not be delivered at all, and we would sleep
         * the full timer period for nothing. */
        dwc2_irq_rearm(unit);

        /* wake == 0 means "work is ready now", handled without the timer. */
        if (poll && wake > 0) {
            ULONG target = dwc2_now_ms(unit) + (ULONG)wake;

            /* Already armed, but for later than we now need: pull it in. */
            if (poll_armed && (LONG)(poll_target - target) > 0) {
                AbortIO((struct IORequest *)poll);
                WaitIO((struct IORequest *)poll);
                /* The aborted request was replied, which set the port's
                 * signal; WaitIO takes the message but leaves the signal, and
                 * the Wait() below would return at once for nothing. This
                 * port holds only this one request, so clearing it is safe. */
                SetSignal(0, pollmask);
                poll_armed = FALSE;
            }
            if (!poll_armed) {
                poll->tr_node.io_Command = TR_ADDREQUEST;
                poll->tr_time.tv_secs    = (ULONG)wake / 1000;
                poll->tr_time.tv_micro   = ((ULONG)wake % 1000) * 1000;
                if (wake_us >= 0) {
                    poll->tr_time.tv_secs  = (ULONG)wake_us / 1000000;
                    poll->tr_time.tv_micro = (ULONG)wake_us % 1000000;
                }
                SendIO((struct IORequest *)poll);
                poll_armed  = TRUE;
                poll_target = target;
            }
        }

        /*
         * CTRL_F is how AbortIO pokes us. It must be waited on: a root-hub
         * status-change request can legitimately sit queued forever, so an
         * abort is the only thing that will ever complete it, and missing the
         * wake-up leaves the aborting task waiting indefinitely.
         */
        /*
         * With bulk work ready to start there is nothing to wait FOR - the
         * next chunk can go now. Take whatever signals have arrived and carry
         * straight on, rather than arming a zero-length timer per chunk.
         */
        if (wake == 0)
            sigs = SetSignal(0, portmask | pollmask | unit->du_IrqSigMask |
                             SIGBREAKF_CTRL_F | SIGBREAKF_CTRL_C) &
                   (portmask | pollmask | unit->du_IrqSigMask |
                    SIGBREAKF_CTRL_F | SIGBREAKF_CTRL_C);
        else
            sigs = Wait(portmask | pollmask | unit->du_IrqSigMask |
                        SIGBREAKF_CTRL_F | SIGBREAKF_CTRL_C);

        /* CTRL_C: the last CloseDevice is shutting the unit down. */
        if (sigs & SIGBREAKF_CTRL_C)
            break;

        /* Everything from here to the end of the pass is WORK, not waiting:
         * this is the window that delays a periodic attempt. */
        pass_start = uf_now(unit);

        if (poll_armed && CheckIO((struct IORequest *)poll)) {
            WaitIO((struct IORequest *)poll);
            poll_armed = FALSE;
        }

        while ((io = (struct IOUsbHWReq *)GetMsg(port)) != NULL)
            handle_command(unit, io);

        /* Retire anything AbortIO marked while it sat on one of our
         * queues - both are places a request can wait indefinitely.
         * AbortIO sets the mark BEFORE signalling, so a sweep on every
         * CTRL_F cannot miss one, and the loop's frequent timer wake-ups
         * need not pay for it. */
        if (sigs & SIGBREAKF_CTRL_F) {
            dwc2_roothub_abort_marked(unit);
            dwc2_intr_abort(unit, FALSE);
            dwc2_ctrl_abort(unit, FALSE);
            dwc2_bulk_abort(unit, FALSE);
        }

        /*
         * THE ROOT PORT IS POLLED AT PORT_POLL_MS, NOT EVERY PASS.
         *
         * rh_update_port() reads HPRT0 and GINTSTS, and on PiStorm an MMIO
         * read is a bus transaction to the Pi rather than a load. Running it
         * in every pass cost two of them a millisecond while audio played, to
         * watch for an event that happens when somebody plugs a cable in.
         *
         * Nothing is lost: with interrupt mode on - the default - a port
         * change or a disconnect raises an interrupt that wakes this task, and
         * the poll then runs on that very pass because the interrupt makes it
         * due. The timed poll is the fallback for interrupt mode being off,
         * which is exactly what PORT_POLL_MS was introduced for.
         *
         * Only an interrupt other than SOF counts as an event: the server
         * masks those (du_IrqQuiet) until this pass has run. A start-of-frame
         * wake - every frame while audio plays - is not one.
         */
        if ((sigs & unit->du_IrqSigMask) && unit->du_IrqQuiet) {
            rh_due = 0;                     /* an event: look now */
        }

        /*
         * A WAKE BY START OF FRAME ALONE ONLY NEEDS THE AUDIO STAGED.
         *
         * While a stream runs the server wakes this task every frame. When
         * that is the only reason for the pass - no request, no abort, no
         * timer, no other interrupt (du_IrqQuiet), and no engine said it had
         * work ready (wake > 0) - stage the next packet and sleep again. The
         * other engines run on the pass their own wake-up causes.
         */
        if (unit->du_SofArmed && !unit->du_IrqQuiet && wake > 0 &&
            sigs == unit->du_IrqSigMask) {
            dwc2_iso_service(unit);
            note_uf(unit->du_PassUf, &unit->du_PassUfMax,
                    pass_start, uf_now(unit));
            continue;
        }
        {
            ULONG now_ms = dwc2_now_ms(unit);

            if (rh_due == 0 || (LONG)(now_ms - rh_due) >= 0) {
                dwc2_roothub_poll(unit);
                rh_due = now_ms + PORT_POLL_MS;
            }
        }

        /*
         * ISOCHRONOUS FIRST. It is the only engine here with a HARD deadline:
         * a packet that misses its frame is gone, because this core gives us
         * no way to queue ahead (no descriptor DMA). Interrupt and bulk both
         * tolerate being a millisecond late - a poll runs at its next interval
         * and a bulk chunk simply starts on the next pass.
         *
         * Running it last, behind the root-hub poll, the interrupt scheduler
         * and bulk, matters more than it sounds: a USB sound
         * card typically also presents an HID interface for its volume
         * buttons, so hid.class has us polling an interrupt endpoint on the
         * very same device, ahead of the audio, in every pass.
         */
        dwc2_iso_service(unit);

#ifdef DWC2_SOF_GAPLOG
        /* Print the interrupt server's record of lost starts of frame. The
         * ring holds 32; if more arrived since the last pass, say so. */
        while (unit->du_SofGapShown != unit->du_SofGapN) {
            ULONG i;

            if (unit->du_SofGapN - unit->du_SofGapShown > 32) {
                DBGF("sof gap: %ld entries overwritten\n",
                     unit->du_SofGapN - unit->du_SofGapShown - 32);
                unit->du_SofGapShown = unit->du_SofGapN - 32;
            }
            i = unit->du_SofGapShown & 31;
            DBGF("sof gap at %ld: %ld uframes lost\n", unit->du_SofGapT[i],
                 (ULONG)unit->du_SofGapD[i]);
            unit->du_SofGapShown++;
        }
#endif

        /* Collect finished interrupt attempts, start the due ones. */
        t0 = uf_now(unit);
        dwc2_intr_service(unit);
        t1 = uf_now(unit);
        note_uf(unit->du_IntrUf, &unit->du_IntrUfMax, t0, t1);

        /* Control: collect a finished stage, start the next stage or
         * transfer. Never inside a transfer - see xfer_ctrl.c. */
        dwc2_ctrl_service(unit);

        /* Same for bulk: collect finished chunks, start the next ones. */
        dwc2_bulk_service(unit);
        t2 = uf_now(unit);
        note_uf(unit->du_BulkUf, &unit->du_BulkUfMax, t1, t2);
        note_uf(unit->du_PassUf, &unit->du_PassUfMax, pass_start, t2);

        /* Everything the interrupt could have been about is now handled:
         * let the controller interrupt us again. */
        dwc2_irq_rearm(unit);
    }

    /*
     * Shutdown. Close the door first, so BeginIO stops posting to us, then
     * answer everything still here. Interrupt attempts in flight have their
     * channels STOPPED before their buffers are given back, so no DMA can
     * land in memory that is about to be freed.
     */
    {
        struct IOUsbHWReq *io;

        /* First of all: the interrupt must be off, and our server off the
         * chain, before anything it touches can be freed. */
        dwc2_irq_disable(unit, "unit closing");

        /* A stream still registered gets its channel stopped and the class's
         * staged buffers back, before any of it is freed. Poseidon normally
         * stops and removes streams before closing, so this is the safety
         * net for when it has not. */
        dwc2_iso_stop_all(unit);

        Forbid();
        unit->du_CmdPort = NULL;
        Permit();

        while ((io = (struct IOUsbHWReq *)GetMsg(port)) != NULL)
            dwc2_finish(io, IOERR_ABORTED);
        dwc2_roothub_flush(unit);
        dwc2_intr_abort(unit, TRUE);
        dwc2_ctrl_abort(unit, TRUE);
        dwc2_bulk_abort(unit, TRUE);

        if (poll_armed) {
            AbortIO((struct IORequest *)poll);
            WaitIO((struct IORequest *)poll);
        }
        if (unit->du_TimerOpen) {
            CloseDevice((struct IORequest *)unit->du_TimerReq);
            unit->du_TimerOpen = FALSE;
            unit->du_TimerBase = NULL;
        }
        if (poll)
            DeleteIORequest((struct IORequest *)poll);
        if (unit->du_TimerReq)
            DeleteIORequest((struct IORequest *)unit->du_TimerReq);
        if (pollport)
            DeleteMsgPort(pollport);
        if (unit->du_TimerPort)
            DeleteMsgPort(unit->du_TimerPort);
        DeleteMsgPort(port);

        DBGF("dwc2usb: unit task stopped\n");

        /*
         * Signal the closer and end under Forbid: the closer frees this
         * task's stack and structure, so it must not run until this task has
         * been removed - which happens as it returns, still forbidden.
         */
        Forbid();
        Signal(unit->du_Creator, SIGF_SINGLE);
    }
}

/*
 * Stop the unit task and free everything the unit owns. Called from the last
 * CloseDevice. Like the first OpenDevice this waits, breaking Exec's Forbid;
 * tolerated for the same reason.
 */
void dwc2_unit_destroy(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    if (!unit)
        return;

    if (unit->du_CmdPort) {
        unit->du_Creator = FindTask(NULL);
        SetSignal(0, SIGF_SINGLE);
        Signal(unit->du_Task, SIGBREAKF_CTRL_C);
        Wait(SIGF_SINGLE);
    }

    FreeMem(unit->du_Stack, TASK_STACK_SIZE);
    FreeMem(unit->du_Task, sizeof(struct Task));
    if (unit->du_DmaAlloc)
        FreeMem(unit->du_DmaAlloc, DWC2_DMA_SIZE + 64);
    if (unit->du_BulkAlloc)
        FreeMem(unit->du_BulkAlloc, DWC2_BULK_SIZE * DWC2_BULK_CHANS + 64);
    if (unit->du_IsoAlloc)
        FreeMem(unit->du_IsoAlloc,
                DWC2_ISO_BUF * DWC2_ISO_STREAMS * DWC2_ISO_SLOTS + 64);
    if (unit->du_IntAlloc)
        FreeMem(unit->du_IntAlloc,
                DWC2_INT_BUF * (DWC2_NUM_CHANNELS - DWC2_INT_FIRST_CH) + 64);
    if (unit->du_SplitAlloc)
        FreeMem(unit->du_SplitAlloc, DWC2_SPLIT_JOBBUF * DWC2_INT_SLOTS + 64);
    FreeMem(unit, sizeof(*unit));
}




