/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * device.c - Exec device shell for dwc2usb.device.
 *
 * ROMTag, auto-init, Open/Close/Expunge/BeginIO/AbortIO, plus the
 * freestanding runtime helpers a -nostdlib build has to supply itself.
 *
 * This file MUST be linked first: _start() has to land at text offset 0 so
 * that running the file from the CLI returns an error instead of executing
 * the ROMTag.
 */

#include <exec/resident.h>
#include <exec/nodes.h>
#include <exec/memory.h>
#include <exec/execbase.h>
#include <exec/errors.h>
#include <exec/io.h>
#include <proto/exec.h>

#define STR(s)  #s
#define XSTR(s) STR(s)

#ifndef DEVICE_VERSION
#define DEVICE_VERSION 0
#endif
#ifndef DEVICE_REVISION
#define DEVICE_REVISION 1
#endif
#ifndef DEVICE_DATE
#define DEVICE_DATE "01.01.2026"
#endif
#ifndef DEVICE_BUILD
#define DEVICE_BUILD "0000"
#endif

/*
 * Priority must leave devicetree.resource available by the time we init.
 * Emu68's resource opens at romboot (-40), so sit below it.
 */
#define DEVICE_PRIORITY (-42)

#define DWC2_VERSION_STR XSTR(DEVICE_VERSION) "." XSTR(DEVICE_REVISION)

#include "dwc2usb.h"
#include "dwc2diag.h"

/* No writable globals: see the ROM-ABLE note at struct DWC2Device. */

/*
 * A device with a ROMTag must begin with moveq #-1,d0 so that a user running
 * the file gets an error rather than a crash. Everything else in this file
 * stays textually below this, or it risks being emitted at offset 0 and
 * displacing the safety return.
 */
int __attribute__((no_reorder)) _start(void)
{
    return -1;
}

/*
 * RTF_COLDSTART: from a Kickstart ROM, Exec initialises the device at boot,
 * before poseidon.library (-44), so Poseidon finds it in the device list.
 * Init only sets up the base; the controller starts at the first open, as
 * from disk. Loaded from disk (OpenDevice), the flag is ignored.
 */
asm("romtag:                                \n"
    "       dc.w    "XSTR(RTC_MATCHWORD)"   \n"
    "       dc.l    romtag                  \n"
    "       dc.l    endcode                 \n"
    "       dc.b    "XSTR(RTF_AUTOINIT)"+"XSTR(RTF_COLDSTART)" \n"
    "       dc.b    "XSTR(DEVICE_VERSION)"  \n"
    "       dc.b    "XSTR(NT_DEVICE)"       \n"
    "       dc.b    "XSTR(DEVICE_PRIORITY)" \n"
    "       dc.l    _device_name            \n"
    "       dc.l    _device_id_string       \n"
    "       dc.l    _auto_init_tables       \n"
    "endcode:                               \n");

const char device_name[]      = DWC2_DEVICE_NAME;
/* Standard "name ver.rev (date)" form, so C:Version reads it; the build time
 * after it is what tells two builds from the same day apart. */
const char device_id_string[] = "$VER: dwc2usb.device " DWC2_VERSION_STR
                                " (" DEVICE_DATE ") build " DEVICE_BUILD;

/* ------------------------------------------------------------------ */
/* Freestanding runtime.
 *
 * -nostdlib means no libc and no libgcc. GCC still emits calls to memset,
 * memcpy and the integer helpers for things as innocuous as a struct
 * assignment or an array index over a struct whose size is not a power of
 * two. Supplying them retires the whole class of link failures rather than
 * chasing each provoking construct.
 * ------------------------------------------------------------------ */

ULONG __mulsi3(ULONG a, ULONG b)
{
    ULONG al = a & 0xFFFF, ah = a >> 16;
    ULONG bl = b & 0xFFFF, bh = b >> 16;
    ULONG lo, c1, c2;

    /* Native 16x16->32 multiplies. Writing these as C `*` inside the
     * function that implements `*` invites a recursive libcall. */
    asm("mulu.w %1,%0" : "=d"(lo) : "d"(bl), "0"(al));
    asm("mulu.w %1,%0" : "=d"(c1) : "d"(bh), "0"(al));
    asm("mulu.w %1,%0" : "=d"(c2) : "d"(bl), "0"(ah));
    return lo + ((c1 + c2) << 16);
}

ULONG __udivsi3(ULONG a, ULONG b)
{
    ULONG q = 0, r = 0;
    int i;

    if (b == 0)
        return 0xFFFFFFFFUL;    /* saturate rather than trap */

    for (i = 31; i >= 0; i--) {
        r = (r << 1) | ((a >> i) & 1UL);
        if (r >= b) {
            r -= b;
            q |= (1UL << i);
        }
    }
    return q;
}

ULONG __umodsi3(ULONG a, ULONG b)
{
    return a - __udivsi3(a, b) * b;
}

LONG __divsi3(LONG a, LONG b)
{
    int neg = 0;
    ULONG q;

    if (a < 0) { a = -a; neg ^= 1; }
    if (b < 0) { b = -b; neg ^= 1; }
    q = __udivsi3((ULONG)a, (ULONG)b);
    return neg ? -(LONG)q : (LONG)q;
}

LONG __modsi3(LONG a, LONG b)
{
    return a - __divsi3(a, b) * b;
}

/* The optimize attribute keeps GCC from turning these loops back into calls
 * to themselves (loop distribution recognises copy/fill loops). */
void * __attribute__((optimize("no-tree-loop-distribute-patterns")))
memset(void *d, int c, unsigned long n)
{
    UBYTE *p = (UBYTE *)d;
    while (n--) *p++ = (UBYTE)c;
    return d;
}

/*
 * Copies move longwords, four per turn: a byte loop costs ~1.7ms per 64K bulk
 * chunk, as long as the USB transfer itself. memcpy has no context to find
 * SysBase in (and the driver has no global one), so it copies by itself: the
 * 68040 (and Emu68) handle a misaligned longword, the destination is aligned
 * first, and the tail goes byte by byte. The bulk engine's large copies use
 * dwc2_copy() instead, which calls exec's CopyMem through the unit.
 */
void * __attribute__((optimize("no-tree-loop-distribute-patterns")))
memcpy(void *d, const void *s, unsigned long n)
{
    UBYTE *dp = (UBYTE *)d;
    const UBYTE *sp = (const UBYTE *)s;

    if (n >= 16) {
        ULONG *dl;
        const ULONG *sl;

        while ((ULONG)dp & 3) {
            *dp++ = *sp++;
            n--;
        }
        dl = (ULONG *)dp;
        sl = (const ULONG *)sp;
        while (n >= 16) {
            dl[0] = sl[0];
            dl[1] = sl[1];
            dl[2] = sl[2];
            dl[3] = sl[3];
            dl += 4;
            sl += 4;
            n -= 16;
        }
        while (n >= 4) {
            *dl++ = *sl++;
            n -= 4;
        }
        dp = (UBYTE *)dl;
        sp = (const UBYTE *)sl;
    }
    while (n--) *dp++ = *sp++;
    return d;
}

void dwc2_copy(struct DWC2Unit *unit, void *d, const void *s, ULONG n)
{
    struct ExecBase *SysBase = unit->du_SysBase;

    if (n >= 32)
        CopyMem((APTR)s, d, n);
    else
        memcpy(d, s, n);
}

/* ------------------------------------------------------------------ */
/* Device entry points                                                 */
/* ------------------------------------------------------------------ */

/* reset_guard's prepare callback - see dwc2_reset_quiesce (src/irq.c). The
 * user data is the device base. */
static void reset_prepare(APTR user)
{
    struct DWC2Device *dd = (struct DWC2Device *)user;

    dwc2_reset_quiesce(dd->dd_Unit);
}

/*
 * Exec calls this once, with SysBase in a6: from InitResident at boot for a
 * ROM copy (seg_list 0), or from the first OpenDevice for a disk copy. It
 * only sets up the base. The controller is started at the first open, and the
 * reset guard is installed there too (see struct DWC2Device).
 */
static struct Library __attribute__((used)) *
init_device(BPTR seg_list asm("a0"), struct Library *dev asm("d0"),
            struct ExecBase *SysBase asm("a6"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;

    /* Exec does not promise that MakeLibrary's allocation is zeroed: clear
     * everything after the Library structure it filled in. */
    memset((UBYTE *)dd + sizeof(struct Library), 0,
           sizeof(*dd) - sizeof(struct Library));

    dev->lib_Node.ln_Type = NT_DEVICE;
    dev->lib_Node.ln_Name = (char *)device_name;
    dev->lib_Flags        = LIBF_SUMUSED | LIBF_CHANGED;
    dev->lib_Version      = DEVICE_VERSION;
    dev->lib_Revision     = DEVICE_REVISION;
    dev->lib_IdString     = (APTR)device_id_string;
    dev->lib_OpenCnt      = 0;

    dd->dd_SysBase = SysBase;
    dd->dd_SegList = seg_list;
    InitSemaphore(&dd->dd_Lock);

    dwc2_log_init(dd);
    DBGF("dwc2usb: init (%s)\n", (ULONG)(seg_list ? "disk" : "ROM"));
    return dev;
}

static void __attribute__((used))
dev_open(struct Library *dev asm("a6"), struct IORequest *io asm("a1"),
         ULONG unitnum asm("d0"), ULONG flags asm("d1"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;

    (void)flags;

    io->io_Error = IOERR_OPENFAIL;
    io->io_Device = NULL;
    io->io_Unit = NULL;

    if (unitnum != 0)
        return;

    /*
     * Poseidon opens us with an IOUsbHWReq. Classic Poseidon on OS3 issues
     * the 90-byte V2 layout; anything shorter is not an HCD request at all
     * and must be refused before we write a single V2 field.
     */
    if (io->io_Message.mn_Length < IOUSBHWREQ_V2_SIZE)
        return;

    /*
     * The reset guard, once, at the first open: from a ROM, Init runs at cold
     * start, before keyboard.device answers the guard's request (it then
     * busy-waits). Failure is not fatal: the driver works, it just cannot
     * stop the controller across a reset.
     */
    if (!dd->dd_GuardTried) {
        dd->dd_GuardTried = TRUE;
        dd->dd_GuardOn = reset_guard_install(&dd->dd_ResetGuard, reset_prepare,
                                             dd, (CONST_STRPTR)device_name);
        if (!dd->dd_GuardOn)
            DBGF("dwc2usb: reset guard could not be installed\n");
    }

    /*
     * Bring the controller up on the first open. Exec holds a Forbid across
     * OpenDevice and the timed waits in here break it, which is tolerated but
     * is why this happens once rather than per open.
     *
     * A controller that will not start is not a reason to fail the open: the
     * device still answers UHCMD_QUERYDEVICE, and reporting a non-operational
     * state is how a Poseidon HCD says "no usable bus" without vanishing.
     */
    if (dev->lib_OpenCnt == 0 && !dd->dd_HwReady) {
        APTR regs = NULL;

        if (dwc2_hw_init(dd, &regs)) {
            dd->dd_RegsBase = regs;
            dd->dd_State    = UHSF_OPERATIONAL;
        }
        dd->dd_HwReady = TRUE;  /* attempted; do not retry on every open */

#ifdef DWC2_FORCE_OPERATIONAL
        /*
         * Emulator testing only (make device FORCEOP=1). Claim the bus is up
         * so Poseidon will enumerate the software root hub on a machine that
         * has no DWC2 at all. Never enable this in a build that goes near
         * real hardware - it asserts something untrue.
         */
        dd->dd_State = UHSF_OPERATIONAL;
        DBGF("dwc2usb: FORCE_OPERATIONAL build - bus state is a fiction\n");
#endif

        /*
         * The unit task is created even when no controller was found. The
         * root hub is pure software, so it stays exercisable (and testable)
         * on a machine with no DWC2; its single port simply never reports a
         * connection. Poseidon is still told the bus is not operational, so
         * it will not try to enumerate anything.
         */
        dd->dd_Unit = dwc2_unit_create(dd, regs);
        if (dd->dd_Unit)
            dd->dd_Unit->du_State = dd->dd_State;
    }

    if (!dd->dd_Unit)
        return;     /* no task, so nothing could ever be serviced */

    io->io_Device = (struct Device *)dev;
    io->io_Unit   = NULL;       /* single unit, addressed by a NULL pointer */
    io->io_Error  = 0;

    dev->lib_OpenCnt++;
    dev->lib_Flags &= (UBYTE)~LIBF_DELEXP;
}

static BPTR __attribute__((used))
dev_expunge(struct Library *dev asm("a6"));

/*
 * The last close shuts the unit down: its task stops, every pending request
 * is answered, every channel is stopped and its buffers freed. The next open
 * then brings the controller up from scratch. This is what lets a new build
 * be loaded without a reboot: AddUSBHardware ... REMOVE, then Avail FLUSH.
 */
static BPTR __attribute__((used))
dev_close(struct Library *dev asm("a6"), struct IORequest *io asm("a1"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;

    io->io_Device = NULL;
    io->io_Unit   = NULL;

    if (dev->lib_OpenCnt)
        dev->lib_OpenCnt--;

    if (dev->lib_OpenCnt == 0 && dd->dd_Unit) {
        dwc2_unit_destroy(dd->dd_Unit);
        dd->dd_Unit     = NULL;
        dd->dd_HwReady  = FALSE;
        dd->dd_State    = 0;
        dd->dd_RegsBase = NULL;
    }

    if (dev->lib_OpenCnt == 0 && (dev->lib_Flags & LIBF_DELEXP))
        return dev_expunge(dev);
    return 0;
}

/*
 * Free the device itself. Never waits - Exec may call this from its
 * low-memory handler - which is why all the waiting shutdown work is done in
 * the last close instead. Refused while anyone has us open, and always when
 * running from ROM (no seglist: nothing could load it again until a reboot).
 */
static BPTR __attribute__((used))
dev_expunge(struct Library *dev asm("a6"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;
    struct ExecBase *SysBase = dd->dd_SysBase;
    BPTR seg;

    if (dev->lib_OpenCnt || dd->dd_Unit || !dd->dd_SegList) {
        dev->lib_Flags |= LIBF_DELEXP;
        return 0;
    }

    /* If something patched ColdReboot after us, the reboot chain runs through
     * our trampoline and the code must stay resident. */
    if (dd->dd_GuardOn) {
        if (!reset_guard_remove(&dd->dd_ResetGuard)) {
            dev->lib_Flags |= LIBF_DELEXP;
            return 0;
        }
        dd->dd_GuardOn = FALSE;
    }

    dwc2_log_exit(dd);

    seg = dd->dd_SegList;
    Remove(&dev->lib_Node);
    FreeMem((UBYTE *)dev - dev->lib_NegSize,
            dev->lib_NegSize + dev->lib_PosSize);
    return seg;
}

static void __attribute__((used))
begin_io(struct Library *dev asm("a6"), struct IORequest *io0 asm("a1"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;
    struct ExecBase *SysBase = dd->dd_SysBase;
    struct IOUsbHWReq *io = (struct IOUsbHWReq *)io0;

    io->iouh_Req.io_Error = IOERR_NOCMD;

    switch (io->iouh_Req.io_Command) {
    case UHCMD_QUERYDEVICE:
        /* Answered here rather than on the task: it touches no hardware and
         * Poseidon issues it synchronously before anything else exists. */
        io->iouh_Req.io_Error = dwc2_query_device(io, dd->dd_State,
                                                  dd->dd_Hw.pi5_mode);
        break;

    case DWC2CMD_GETLOG:
        if (!io->iouh_Data || io->iouh_Length == 0) {
            io->iouh_Req.io_Error = IOERR_BADADDRESS;
        } else {
            io->iouh_Actual = dwc2_log_fetch((UBYTE *)io->iouh_Data,
                                             io->iouh_Length);
            io->iouh_Req.io_Error = 0;
        }
        break;

    case DWC2CMD_GETINFO:
        /*
         * Fields are only ever appended to struct Dwc2Info and a reader checks
         * di_Size, so a caller built against an older, smaller struct still
         * gets its part (contributed by flype): copy what fits instead of
         * refusing. A smaller buffer is filled through a temporary copy.
         */
        if (!io->iouh_Data || io->iouh_Length < sizeof(ULONG)) {
            io->iouh_Req.io_Error = IOERR_BADADDRESS;
        } else if (io->iouh_Length >= sizeof(struct Dwc2Info)) {
            dwc2_fill_info(dd, (struct Dwc2Info *)io->iouh_Data);
            io->iouh_Actual = sizeof(struct Dwc2Info);
            io->iouh_Req.io_Error = 0;
        } else {
            struct Dwc2Info *tmp = AllocMem(sizeof(*tmp), MEMF_ANY);

            if (!tmp) {
                io->iouh_Req.io_Error = IOERR_BADADDRESS;  /* no memory */
            } else {
                dwc2_fill_info(dd, tmp);
                memcpy(io->iouh_Data, tmp, io->iouh_Length);
                FreeMem(tmp, sizeof(*tmp));
                io->iouh_Actual = io->iouh_Length;
                io->iouh_Req.io_Error = 0;
            }
        }
        break;

    case DWC2CMD_CLEARINFO:
        dwc2_clear_info(dd);
        io->iouh_Actual = 0;
        io->iouh_Req.io_Error = 0;
        break;

    /*
     * Everything else is hardware work. Hand it to the unit task and return
     * immediately: BeginIO must never block, or one slow device stalls every
     * other device's submissions.
     */
    case UHCMD_USBRESET:
    case UHCMD_USBRESUME:
    case UHCMD_USBSUSPEND:
    case UHCMD_USBOPER:
    case UHCMD_CONTROLXFER:
    case UHCMD_INTXFER:
    case UHCMD_BULKXFER:
    case UHCMD_ISOXFER:
    case UHCMD_ADDISOHANDLER:
    case UHCMD_REMISOHANDLER:
    case UHCMD_STARTRTISO:
    case UHCMD_STOPRTISO:
    case CMD_RESET:
    case CMD_FLUSH:
    case DWC2CMD_SETIRQ:
    case DWC2CMD_SETISOISR:
    case DWC2CMD_GETTRACE:
        if (!dd->dd_Unit || !dd->dd_Unit->du_CmdPort) {
            io->iouh_Req.io_Error = UHIOERR_USBOFFLINE;
            break;
        }
        io->iouh_Actual = 0;
        io->iouh_Req.io_Flags &= (UBYTE)~(IOF_QUICK | DWC2_IOF_ABORT);
        io->iouh_Req.io_Error = 0;
        PutMsg(dd->dd_Unit->du_CmdPort, &io->iouh_Req.io_Message);
        return;     /* the task replies; do not reply here */

    default:
        break;
    }

    if (!(io->iouh_Req.io_Flags & IOF_QUICK))
        ReplyMsg(&io->iouh_Req.io_Message);
}

/*
 * AbortIO is a request, not a guarantee. Mark the request and poke the task,
 * which honours the flag at its own checkpoints; it never completes the
 * request here, because that would race with the task doing the same.
 */
static ULONG __attribute__((used))
abort_io(struct Library *dev asm("a6"), struct IORequest *io asm("a1"))
{
    struct DWC2Device *dd = (struct DWC2Device *)dev;
    struct ExecBase *SysBase = dd->dd_SysBase;

    Disable();
    io->io_Flags |= DWC2_IOF_ABORT;
    Enable();

    if (dd->dd_Unit && dd->dd_Unit->du_Task)
        Signal(dd->dd_Unit->du_Task, SIGBREAKF_CTRL_F);

    return 0;
}

static const ULONG device_vectors[] = {
    (ULONG)dev_open,
    (ULONG)dev_close,
    (ULONG)dev_expunge,
    0,                      /* ExtFunc: unused */
    (ULONG)begin_io,
    (ULONG)abort_io,
    (ULONG)-1
};

const ULONG auto_init_tables[4] = {
    sizeof(struct DWC2Device),
    (ULONG)device_vectors,
    0,
    (ULONG)init_device
};
