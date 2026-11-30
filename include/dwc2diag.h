/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dwc2diag.h - private diagnostic interface between dwc2usb.device and
 * the Dwc2Diag tool. Shared by both, so it must stay self-contained.
 *
 * This exists because the PiStorm target has no serial console: the driver
 * cannot print its bring-up trace anywhere a human can see. Instead it keeps
 * the log in RAM and records how far initialisation got, and the tool reads
 * both back on demand.
 *
 * These commands sit far above the Poseidon UHCMD_* range so they can never
 * collide with something the stack issues.
 */

#ifndef DWC2USB_DIAG_H
#define DWC2USB_DIAG_H

#include <exec/types.h>
#include <exec/io.h>

#define DWC2CMD_GETLOG      (CMD_NONSTD + 100)  /* iouh_Data <- log text */
#define DWC2CMD_GETINFO     (CMD_NONSTD + 101)  /* iouh_Data <- struct Dwc2Info */
#define DWC2CMD_SETIRQ      (CMD_NONSTD + 102)  /* iouh_Length 1 = on, 0 = off;
                                                   iouh_Actual <- resulting state */
#define DWC2CMD_GETTRACE    (CMD_NONSTD + 103)  /* iouh_Data <- struct Dwc2TraceDump */
/*
 * Isochronous dispatch: 1 = from the SOF interrupt server (default),
 * 0 = from the unit task. iouh_Actual <- resulting state.
 *
 * The ISR path is what keeps a packet in every frame; the task path is the
 * fallback if it ever misbehaves, so a bad interrupt-context change can be
 * backed out on the running machine without a rebuild.
 */
#define DWC2CMD_SETISOISR   (CMD_NONSTD + 104)

/* Zero the timing and traffic statistics (the ones GETINFO reports, plus the
 * split counters the log prints), so a test can be measured on its own. */
#define DWC2CMD_CLEARINFO   (CMD_NONSTD + 105)

/* The report trace ring, oldest first (see struct DWC2Unit). */
struct Dwc2TraceEntry {
    ULONG t;                /* ms clock */
    UBYTE addr, ep, len, pad;
    UBYTE data[8];
};
struct Dwc2TraceDump {
    ULONG now;              /* ms clock when dumped */
    ULONG count;            /* valid entries */
    ULONG byte0;            /* reports so far with a non-zero first byte */
    struct Dwc2TraceEntry e[64];
};

/*
 * How far dwc2_hw_init() got. Anything other than DWC2_STAGE_OK names the
 * step that failed, which is the whole point: on hardware with no console,
 * this is how we find out what went wrong.
 */
#define DWC2_STAGE_UNTRIED      0
#define DWC2_STAGE_NO_DTRES     1   /* devicetree.resource absent (not Emu68) */
#define DWC2_STAGE_NO_USB_NODE  2   /* no USB node in the devicetree         */
#define DWC2_STAGE_NO_MBOX_NODE 3   /* no mailbox node in the devicetree     */
#define DWC2_STAGE_NO_MEM       4   /* could not allocate mailbox buffer     */
#define DWC2_STAGE_NO_TIMER     5   /* timer.device would not open           */
#define DWC2_STAGE_POWER_FAILED 6   /* firmware refused to power the block   */
#define DWC2_STAGE_BAD_SNPSID   7   /* no DWC2 core at that address          */
#define DWC2_STAGE_RESET_FAILED 8   /* core soft reset did not complete      */
#define DWC2_STAGE_FIFO_FAILED  9   /* FIFO flush did not complete           */
#define DWC2_STAGE_OK           10

#define DWC2_INFOF_ATTEMPTED    0x00000001UL
#define DWC2_INFOF_OPERATIONAL  0x00000002UL

struct Dwc2Info
{
    ULONG di_Size;          /* sizeof(struct Dwc2Info), for versioning */
    ULONG di_Flags;
    ULONG di_Stage;
    ULONG di_RegsBase;
    ULONG di_MboxBase;
    /* Register snapshot, taken when the info request is served. All zero if
     * the register base was never established. */
    ULONG di_GSNPSID;
    ULONG di_GAHBCFG;
    ULONG di_GUSBCFG;
    ULONG di_GRSTCTL;
    ULONG di_HCFG;
    ULONG di_HPRT0;
    ULONG di_GINTSTS;
    ULONG di_HFNUM;
    /* Appended after the first release of this struct; check di_Size. */
    ULONG di_RootAddr;      /* address the virtual root hub answers on */

    /* Reported for diagnosis only: the Pi 3 family's ARM interrupt
     * controller and the USB node's "interrupts" cells from the
     * devicetree. Zero where not found. */
    ULONG di_IntcBase;
    ULONG di_UsbIrqCells;   /* how many of di_UsbIrq[] are valid */
    ULONG di_UsbIrq[3];
    ULONG di_IrqBasicPend;  /* +0x00 */
    ULONG di_IrqPend1;      /* +0x04  bank 1 = GPU IRQs 0-31 (USB is 9) */
    ULONG di_IrqPend2;      /* +0x08  bank 2 = GPU IRQs 32-63 */
    ULONG di_FiqCtl;        /* +0x0C */
    ULONG di_IrqEn1;        /* +0x10 */
    ULONG di_IrqEn2;        /* +0x14 */
    ULONG di_IrqEnBasic;    /* +0x18 */
    ULONG di_IrqOn;         /* interrupt mode currently on */
    ULONG di_IrqCount;      /* interrupts taken since it was turned on */
    /* Periodic timing statistics since load (see struct DWC2Unit). */
    ULONG di_LateHist[6];   /* attempt start after due: <1,1-2,2-4,4-8,8-16,>=16ms */
    ULONG di_LateMax;
    ULONG di_GapHist[6];    /* per-device report gaps: <6,6-10,10-14,14-20,20-40,>=40ms */
    /* Periodic split outcomes: ok, device NAK, NYET give-up, TT busy,
     * transaction errors, other; and total NYETs on successful ones. */
    ULONG di_SpxStat[6];
    ULONG di_SpxNyetSum;
    /* Core capability registers. GHWCFG4 bit 30 says whether this core can do
     * DESCRIPTOR DMA, in which it runs the periodic schedule itself instead of
     * software starting every transaction - the thing every other HCD gets
     * from its hardware and we currently emulate on the unit task. */
    ULONG di_GHWCFG2;
    ULONG di_GHWCFG3;
    ULONG di_GHWCFG4;
    ULONG di_SofCount;      /* start-of-frame interrupts taken */
    ULONG di_BulkReqs;
    ULONG di_BulkChunks;
    ULONG di_BulkBytes;
    /* Unit-task time, in microframes: <1,1-2,2-4,4-8,8-32,>=32 */
    ULONG di_IntrUf[6], di_IntrUfMax;
    ULONG di_BulkUf[6], di_BulkUfMax;
    ULONG di_PassUf[6], di_PassUfMax;
};

#endif /* DWC2USB_DIAG_H */
