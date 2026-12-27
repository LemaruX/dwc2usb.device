/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * Dwc2Diag - exercise dwc2usb.device from the Amiga side without Poseidon.
 *
 * Where Poseidon is not installed, this stands in for it: it opens the
 * device exactly as an HCD client would and issues the same requests, letting
 * the ABI surface be tested with no USB hardware present.
 *
 *   Dwc2Diag [devicename-or-path]
 *
 * Default device name is dwc2usb.device. OpenDevice() accepts a path, so
 *   Dwc2Diag PC0:DEVS/USBHardware/dwc2usb.device
 * tests a fresh build without installing it into DEVS:.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <exec/io.h>
#include <exec/errors.h>
#include <utility/tagitem.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <dos/datetime.h>
#include <exec/execbase.h>

#include <stdio.h>
#include <string.h>

#include "usbhw.h"
#include "dwc2diag.h"
#include "dt.h"

#define DEFAULT_DEVICE "dwc2usb.device"

static const char *stage_name(ULONG s)
{
    switch (s) {
    case DWC2_STAGE_UNTRIED:      return "not attempted";
    case DWC2_STAGE_NO_DTRES:     return "no devicetree.resource (not Emu68)";
    case DWC2_STAGE_NO_USB_NODE:  return "no USB node in devicetree";
    case DWC2_STAGE_NO_MBOX_NODE: return "no mailbox node in devicetree";
    case DWC2_STAGE_NO_MEM:       return "out of memory";
    case DWC2_STAGE_NO_TIMER:     return "timer.device would not open";
    case DWC2_STAGE_POWER_FAILED: return "firmware refused to power USB";
    case DWC2_STAGE_BAD_SNPSID:   return "no DWC2 core at that address";
    case DWC2_STAGE_RESET_FAILED: return "core soft reset failed";
    case DWC2_STAGE_FIFO_FAILED:  return "FIFO flush failed";
    case DWC2_STAGE_OK:           return "OK";
    default:                      return "unknown";
    }
}

/* List the set bits of a 32-bit interrupt bank as IRQ numbers. */
static void print_bits(ULONG v, int base)
{
    int i, any = 0;

    for (i = 0; i < 32; i++)
        if (v & (1UL << i)) {
            printf(" %d", base + i);
            any = 1;
        }
    if (!any)
        printf(" (none)");
}

/*
 * The Pi 3 family's ARM interrupt controller, reported read-only here.
 * An interrupt enabled here and routed to core 0 reaches the 68k as an
 * Amiga EXTER (level 6) interrupt through Emu68.
 */
static void dump_irq(const struct Dwc2Info *info)
{
    ULONG i;

    if (info->di_Size < sizeof(struct Dwc2Info))
        return;                     /* driver predates these fields */

    printf("--- interrupt controller (read only) ---\n");
    printf("  intc base = 0x%08lx\n", (unsigned long)info->di_IntcBase);
    printf("  USB node \"interrupts\" =");
    for (i = 0; i < info->di_UsbIrqCells && i < 3; i++)
        printf(" %lu", (unsigned long)info->di_UsbIrq[i]);
    if (!info->di_UsbIrqCells)
        printf(" (not found)");
    printf("\n");
    if (info->di_IntcBase) {
        printf("  enabled  bank1 (GPU 0-31): ");  print_bits(info->di_IrqEn1, 0);
        printf("\n  enabled  bank2 (GPU 32-63):"); print_bits(info->di_IrqEn2, 32);
        printf("\n  enabled  basic 0x%08lx   FIQ ctl 0x%08lx\n",
               (unsigned long)info->di_IrqEnBasic, (unsigned long)info->di_FiqCtl);
        printf("  pending  bank1:");  print_bits(info->di_IrqPend1, 0);
        printf("\n  pending  bank2:");  print_bits(info->di_IrqPend2, 32);
        printf("\n  pending  basic 0x%08lx\n", (unsigned long)info->di_IrqBasicPend);
        printf("  USB (GPU IRQ 9): %s, %s\n",
               (info->di_IrqEn1 & (1UL << 9)) ? "ENABLED" : "not enabled",
               (info->di_IrqPend1 & (1UL << 9)) ? "pending" : "not pending");
    } else if (info->di_UsbIrqCells == 1 && info->di_UsbIrq[0] >= 32) {
        printf("  controller: GIC-400 (BCM2712 SPI INTID %lu)\n",
               (unsigned long)info->di_UsbIrq[0]);
    }
    printf("  driver interrupt mode: %s, %lu interrupts taken\n",
           info->di_IrqOn ? "ON" : "off", (unsigned long)info->di_IrqCount);
    if (info->di_Size >= sizeof(struct Dwc2Info)) {
        printf("  start-of-frame wakes:  %lu\n",
               (unsigned long)info->di_SofCount);
        printf("  bulk: %lu requests, %lu chunks, %lu KB"
               " (%lu bytes/request, %lu bytes/chunk)\n",
               (unsigned long)info->di_BulkReqs,
               (unsigned long)info->di_BulkChunks,
               (unsigned long)(info->di_BulkBytes / 1024),
               (unsigned long)(info->di_BulkReqs
                   ? info->di_BulkBytes / info->di_BulkReqs : 0),
               (unsigned long)(info->di_BulkChunks
                   ? info->di_BulkBytes / info->di_BulkChunks : 0));
    }

    printf("--- periodic timing since load ---\n");
    printf("  poll start after due  <1ms %lu  1-2 %lu  2-4 %lu  4-8 %lu"
           "  8-16 %lu  >=16 %lu   (max %lums)\n",
           (unsigned long)info->di_LateHist[0], (unsigned long)info->di_LateHist[1],
           (unsigned long)info->di_LateHist[2], (unsigned long)info->di_LateHist[3],
           (unsigned long)info->di_LateHist[4], (unsigned long)info->di_LateHist[5],
           (unsigned long)info->di_LateMax);
    printf("  report gaps           <6ms %lu  6-10 %lu  10-14 %lu  14-20 %lu"
           "  20-40 %lu  >=40 %lu\n",
           (unsigned long)info->di_GapHist[0], (unsigned long)info->di_GapHist[1],
           (unsigned long)info->di_GapHist[2], (unsigned long)info->di_GapHist[3],
           (unsigned long)info->di_GapHist[4], (unsigned long)info->di_GapHist[5]);
    if (info->di_Size >= sizeof(struct Dwc2Info)) {
        static const char *what[3] = { "intr service ", "bulk service ",
                                       "whole pass   " };
        const ULONG *h[3];
        ULONG m[3], i, j;

        h[0] = info->di_IntrUf; m[0] = info->di_IntrUfMax;
        h[1] = info->di_BulkUf; m[1] = info->di_BulkUfMax;
        h[2] = info->di_PassUf; m[2] = info->di_PassUfMax;

        printf("--- unit task time, microframes (125us) ---\n");
        for (i = 0; i < 3; i++) {
            printf("  %s <1 %lu  1-2 %lu  2-4 %lu  4-8 %lu  8-32 %lu"
                   "  >=32 %lu   (max %lu uf = %lu.%02lums)\n", what[i],
                   (unsigned long)h[i][0], (unsigned long)h[i][1],
                   (unsigned long)h[i][2], (unsigned long)h[i][3],
                   (unsigned long)h[i][4], (unsigned long)h[i][5],
                   (unsigned long)m[i], (unsigned long)(m[i] / 8),
                   (unsigned long)((m[i] % 8) * 125 / 10));
            (void)j;
        }
    }

    printf("  periodic splits       ok %lu  device-NAK %lu  NYET-giveup %lu"
           "  TT-busy %lu  xact-err %lu  other %lu   (NYETs per ok: %lu.%02lu)\n",
           (unsigned long)info->di_SpxStat[0], (unsigned long)info->di_SpxStat[1],
           (unsigned long)info->di_SpxStat[2], (unsigned long)info->di_SpxStat[3],
           (unsigned long)info->di_SpxStat[4], (unsigned long)info->di_SpxStat[5],
           (unsigned long)(info->di_SpxStat[0] ? info->di_SpxNyetSum / info->di_SpxStat[0] : 0),
           (unsigned long)(info->di_SpxStat[0]
               ? (info->di_SpxNyetSum * 100 / info->di_SpxStat[0]) % 100 : 0));
}

static void dump_info(struct IOUsbHWReq *io)
{
    struct Dwc2Info info;
    LONG err;

    io->iouh_Req.io_Command = DWC2CMD_GETINFO;
    io->iouh_Data   = &info;
    io->iouh_Length = sizeof(info);
    io->iouh_Actual = 0;

    err = DoIO((struct IORequest *)io);
    if (err) {
        printf("\nDWC2CMD_GETINFO -> io_Error=%ld (device too old?)\n", (long)err);
        return;
    }

    printf("\n--- bring-up ---\n");
    printf("  stage      = %lu (%s)\n", (unsigned long)info.di_Stage,
           stage_name(info.di_Stage));
    printf("  attempted  = %s, operational = %s\n",
           (info.di_Flags & DWC2_INFOF_ATTEMPTED) ? "yes" : "no",
           (info.di_Flags & DWC2_INFOF_OPERATIONAL) ? "yes" : "no");
    printf("  regs base  = 0x%08lx\n", (unsigned long)info.di_RegsBase);
    printf("  mbox base  = 0x%08lx\n", (unsigned long)info.di_MboxBase);

    if (!info.di_RegsBase)
        return;

    /* The driver only reads registers once the core has been found alive;
     * below that stage the snapshot is empty, not a real reading of zero. */
    if (info.di_Stage < DWC2_STAGE_BAD_SNPSID) {
        printf("--- registers ---\n  (not read: bring-up stopped before the core"
               " was reachable)\n");
        return;
    }

    printf("--- registers ---\n");
    printf("  GSNPSID = 0x%08lx   GAHBCFG = 0x%08lx\n",
           (unsigned long)info.di_GSNPSID, (unsigned long)info.di_GAHBCFG);
    printf("  GUSBCFG = 0x%08lx   GRSTCTL = 0x%08lx\n",
           (unsigned long)info.di_GUSBCFG, (unsigned long)info.di_GRSTCTL);
    printf("  HCFG    = 0x%08lx   HFNUM   = 0x%08lx\n",
           (unsigned long)info.di_HCFG, (unsigned long)info.di_HFNUM);
    printf("  GINTSTS = 0x%08lx\n", (unsigned long)info.di_GINTSTS);

    if (info.di_Size >= sizeof(struct Dwc2Info)) {
        printf("  GHWCFG2 = 0x%08lx   GHWCFG3 = 0x%08lx\n",
               (unsigned long)info.di_GHWCFG2, (unsigned long)info.di_GHWCFG3);
        printf("  GHWCFG4 = 0x%08lx  [", (unsigned long)info.di_GHWCFG4);
        /* Bit 30 = descriptor DMA available: the core can run the periodic
         * schedule itself, as OHCI/EHCI/xHCI hardware does. Bit 31 = dynamic
         * FIFO sizing. Bits 25-26 = number of periodic channels. */
        printf(" DescDMA %s", (info.di_GHWCFG4 & 0x40000000UL) ? "YES" : "no");
        printf(", DynFifo %s", (info.di_GHWCFG4 & 0x80000000UL) ? "yes" : "no");
        printf(" ]\n");
    }
    printf("  HPRT0   = 0x%08lx", (unsigned long)info.di_HPRT0);

    if (info.di_HPRT0) {
        printf("  [");
        if (info.di_HPRT0 & 0x00000001UL) printf(" CONN");
        if (info.di_HPRT0 & 0x00000002UL) printf(" CONNDET");
        if (info.di_HPRT0 & 0x00000004UL) printf(" ENA");
        if (info.di_HPRT0 & 0x00000100UL) printf(" RESET");
        if (info.di_HPRT0 & 0x00001000UL) printf(" POWER");
        /* The speed field only means something with a device attached; when
         * disconnected it reads 0, which would otherwise decode as high. */
        if (info.di_HPRT0 & 0x00000001UL) {
            switch (info.di_HPRT0 & 0x00060000UL) {
            case 0x00000000UL: printf(" HIGH-SPEED"); break;
            case 0x00020000UL: printf(" FULL-SPEED"); break;
            case 0x00040000UL: printf(" LOW-SPEED");  break;
            default: break;
            }
        }
        printf(" ]");
    }
    printf("\n");

    dump_irq(&info);
}

/*
 * Issue a control transfer to the root hub, the way Poseidon would. This
 * exercises BeginIO -> unit task -> root hub -> reply for real, and needs no
 * USB hardware at all, because the root hub is synthesised in software.
 */
static LONG rh_control(struct IOUsbHWReq *io, UBYTE bmrt, UBYTE brequest,
                       UWORD value, UWORD index, APTR data, ULONG len)
{
    io->iouh_Req.io_Command = UHCMD_CONTROLXFER;
    io->iouh_Dir        = UHDIR_SETUP;
    io->iouh_DevAddr    = 0;
    io->iouh_Endpoint   = 0;
    io->iouh_MaxPktSize = 64;
    io->iouh_Data       = data;
    io->iouh_Length     = len;
    io->iouh_Actual     = 0;
    io->iouh_Flags      = 0;

    io->iouh_SetupData.bmRequestType = bmrt;
    io->iouh_SetupData.bRequest      = brequest;
    /* Setup fields are little-endian on the wire. */
    ((UBYTE *)&io->iouh_SetupData.wValue)[0]  = (UBYTE)(value & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wValue)[1]  = (UBYTE)(value >> 8);
    ((UBYTE *)&io->iouh_SetupData.wIndex)[0]  = (UBYTE)(index & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wIndex)[1]  = (UBYTE)(index >> 8);
    ((UBYTE *)&io->iouh_SetupData.wLength)[0] = (UBYTE)(len & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wLength)[1] = (UBYTE)((len >> 8) & 0xFF);

    return DoIO((struct IORequest *)io);
}

static void test_roothub(struct IOUsbHWReq *io)
{
    UBYTE buf[64];
    LONG err;
    int i;

    printf("\n--- root hub (software; no USB hardware needed) ---\n");

    err = rh_control(io, URTF_IN | URTF_STANDARD | URTF_DEVICE,
                     USR_GET_DESCRIPTOR, (UDT_DEVICE << 8), 0, buf, 18);
    printf("GET_DESCRIPTOR(device)  err=%ld actual=%lu\n",
           (long)err, (unsigned long)io->iouh_Actual);
    if (!err && io->iouh_Actual >= 18) {
        printf("  bLength=%u bDescriptorType=%u bcdUSB=%u.%02u\n",
               buf[0], buf[1], buf[3], buf[2]);
        printf("  bDeviceClass=%u %s, bMaxPacketSize0=%u, bNumConfigurations=%u\n",
               buf[4], (buf[4] == 9) ? "(HUB - correct)" : "(NOT a hub!)",
               buf[7], buf[17]);
    }

    err = rh_control(io, URTF_IN | URTF_STANDARD | URTF_DEVICE,
                     USR_GET_DESCRIPTOR, (UDT_CONFIGURATION << 8), 0, buf, 25);
    printf("GET_DESCRIPTOR(config)  err=%ld actual=%lu\n",
           (long)err, (unsigned long)io->iouh_Actual);
    if (!err && io->iouh_Actual >= 25) {
        printf("  wTotalLength=%u bNumInterfaces=%u\n",
               (unsigned)(buf[2] | (buf[3] << 8)), buf[4]);
        printf("  endpoint: addr=0x%02x attr=0x%02x maxpkt=%u interval=%u\n",
               buf[20], buf[21], (unsigned)(buf[22] | (buf[23] << 8)), buf[24]);
    }

    err = rh_control(io, URTF_IN | URTF_CLASS | URTF_DEVICE,
                     USR_GET_DESCRIPTOR, (UDT_HUB << 8), 0, buf, 9);
    printf("GET_DESCRIPTOR(hub)     err=%ld actual=%lu\n",
           (long)err, (unsigned long)io->iouh_Actual);
    if (!err && io->iouh_Actual >= 9)
        printf("  bDescLength=%u bDescriptorType=0x%02x bNbrPorts=%u\n",
               buf[0], buf[1], buf[2]);

    err = rh_control(io, URTF_IN | URTF_CLASS | URTF_OTHER,
                     USR_GET_STATUS, 0, 1, buf, 4);
    printf("GET_PORT_STATUS(1)      err=%ld actual=%lu\n",
           (long)err, (unsigned long)io->iouh_Actual);
    if (!err && io->iouh_Actual >= 4) {
        unsigned st = (unsigned)(buf[0] | (buf[1] << 8));
        unsigned ch = (unsigned)(buf[2] | (buf[3] << 8));
        printf("  wPortStatus=0x%04x wPortChange=0x%04x%s\n", st, ch,
               (st & 1) ? " [DEVICE CONNECTED]" : " [nothing connected]");
    }

    /* SET_ADDRESS must move the hub off address 0 so a real device can be
     * enumerated there. */
    err = rh_control(io, URTF_OUT | URTF_STANDARD | URTF_DEVICE,
                     USR_SET_ADDRESS, 1, 0, NULL, 0);
    printf("SET_ADDRESS(1)          err=%ld\n", (long)err);

    /* Address 0 should now be unclaimed: with no hardware the driver reports
     * the bus offline rather than pretending the hub is still there. */
    err = rh_control(io, URTF_IN | URTF_STANDARD | URTF_DEVICE,
                     USR_GET_DESCRIPTOR, (UDT_DEVICE << 8), 0, buf, 18);
    printf("  addr 0 after move:    err=%ld (%s)\n", (long)err,
           (err == UHIOERR_USBOFFLINE) ? "offline - correct, hub moved away"
                                       : "unexpected");

    /* Put it back so repeated runs behave identically. */
    io->iouh_DevAddr = 1;
    io->iouh_Req.io_Command = UHCMD_CONTROLXFER;
    io->iouh_SetupData.bmRequestType = URTF_OUT | URTF_STANDARD | URTF_DEVICE;
    io->iouh_SetupData.bRequest = USR_SET_ADDRESS;
    ((UBYTE *)&io->iouh_SetupData.wValue)[0] = 0;
    ((UBYTE *)&io->iouh_SetupData.wValue)[1] = 0;
    io->iouh_Data = NULL;
    io->iouh_Length = 0;
    DoIO((struct IORequest *)io);

    (void)i;
}

static void dump_log(struct IOUsbHWReq *io)
{
    /* Head + ring in the driver is 16K; room for that and the gap marker. */
    static UBYTE logbuf[17 * 1024];
    LONG err;

    io->iouh_Req.io_Command = DWC2CMD_GETLOG;
    io->iouh_Data   = logbuf;
    io->iouh_Length = sizeof(logbuf);
    io->iouh_Actual = 0;

    err = DoIO((struct IORequest *)io);
    if (err) {
        printf("\nDWC2CMD_GETLOG -> io_Error=%ld\n", (long)err);
        return;
    }

    printf("\n--- driver log (%lu bytes) ---\n",
           (unsigned long)io->iouh_Actual);
    if (io->iouh_Actual)
        printf("%s", (char *)logbuf);
    else
        printf("(empty)\n");
}

/*
 * Exec's IOERR_* codes are negative and Poseidon's UHIOERR_* are positive, so
 * the sign picks the namespace.
 */
static const char *err_name(LONG e)
{
    switch (e) {
    case 0:                     return "OK";
    /* Exec */
    case IOERR_OPENFAIL:        return "IOERR_OPENFAIL";
    case IOERR_ABORTED:         return "IOERR_ABORTED";
    case IOERR_NOCMD:           return "IOERR_NOCMD";
    case IOERR_BADLENGTH:       return "IOERR_BADLENGTH";
    case IOERR_BADADDRESS:      return "IOERR_BADADDRESS";
    case IOERR_UNITBUSY:        return "IOERR_UNITBUSY";
    /* Poseidon */
    case UHIOERR_USBOFFLINE:    return "UHIOERR_USBOFFLINE";
    case UHIOERR_NAK:           return "UHIOERR_NAK";
    case UHIOERR_HOSTERROR:     return "UHIOERR_HOSTERROR";
    case UHIOERR_STALL:         return "UHIOERR_STALL";
    case UHIOERR_PKTTOOLARGE:   return "UHIOERR_PKTTOOLARGE";
    case UHIOERR_TIMEOUT:       return "UHIOERR_TIMEOUT";
    case UHIOERR_OVERFLOW:      return "UHIOERR_OVERFLOW";
    case UHIOERR_CRCERROR:      return "UHIOERR_CRCERROR";
    case UHIOERR_RUNTPACKET:    return "UHIOERR_RUNTPACKET";
    case UHIOERR_NAKTIMEOUT:    return "UHIOERR_NAKTIMEOUT";
    case UHIOERR_BADPARAMS:     return "UHIOERR_BADPARAMS";
    case UHIOERR_OUTOFMEMORY:   return "UHIOERR_OUTOFMEMORY";
    case UHIOERR_BABBLE:        return "UHIOERR_BABBLE";
    default:                    return "?";
    }
}

/* A control transfer to any address, set up the way Poseidon does it. */
static LONG usb_control(struct IOUsbHWReq *io, UWORD addr, UWORD mps,
                        UWORD flags, UBYTE bmrt, UBYTE brequest, UWORD value,
                        UWORD index, APTR data, ULONG len)
{
    io->iouh_Req.io_Command = UHCMD_CONTROLXFER;
    io->iouh_Dir        = UHDIR_SETUP;
    io->iouh_DevAddr    = addr;
    io->iouh_Endpoint   = 0;
    io->iouh_MaxPktSize = mps;
    io->iouh_Flags      = flags;
    io->iouh_NakTimeout = 1000;         /* what Poseidon uses to enumerate */
    io->iouh_Data       = data;
    io->iouh_Length     = len;
    io->iouh_Actual     = 0;
    io->iouh_ExtError   = 0;

    io->iouh_SetupData.bmRequestType = bmrt;
    io->iouh_SetupData.bRequest      = brequest;
    ((UBYTE *)&io->iouh_SetupData.wValue)[0]  = (UBYTE)(value & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wValue)[1]  = (UBYTE)(value >> 8);
    ((UBYTE *)&io->iouh_SetupData.wIndex)[0]  = (UBYTE)(index & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wIndex)[1]  = (UBYTE)(index >> 8);
    ((UBYTE *)&io->iouh_SetupData.wLength)[0] = (UBYTE)(len & 0xFF);
    ((UBYTE *)&io->iouh_SetupData.wLength)[1] = (UBYTE)((len >> 8) & 0xFF);

    return DoIO((struct IORequest *)io);
}

static BOOL get_info(struct IOUsbHWReq *io, struct Dwc2Info *info)
{
    memset(info, 0, sizeof(*info));
    io->iouh_Req.io_Command = DWC2CMD_GETINFO;
    io->iouh_Data   = info;
    io->iouh_Length = sizeof(*info);
    return DoIO((struct IORequest *)io) == 0;
}

static unsigned port_status(struct IOUsbHWReq *io, UWORD rh, const char *when)
{
    UBYTE b[4];
    unsigned st, ch;
    LONG err;

    err = usb_control(io, rh, 64, 0, URTF_IN | URTF_CLASS | URTF_OTHER,
                      USR_GET_STATUS, 0, 1, b, 4);
    if (err) {
        printf("GET_PORT_STATUS %s: %s\n", when, err_name(err));
        return 0;
    }
    st = (unsigned)(b[0] | (b[1] << 8));
    ch = (unsigned)(b[2] | (b[3] << 8));
    printf("port %-12s status=%04x change=%04x [%s%s%s%s%s%s]\n", when, st, ch,
           (st & UPSF_PORT_CONNECTION) ? " CONNECTED" : " empty",
           (st & UPSF_PORT_ENABLE)     ? " ENABLED"   : "",
           (st & UPSF_PORT_HIGH_SPEED) ? " HIGH"      :
           (st & UPSF_PORT_LOW_SPEED)  ? " LOW"       :
           (st & UPSF_PORT_CONNECTION) ? " FULL"      : "",
           (ch & UPCF_PORT_CONNECTION) ? " C_CONN"    : "",
           (ch & UPCF_PORT_RESET)      ? " C_RESET"   : "",
           (ch & UPCF_PORT_ENABLE)     ? " C_ENABLE"  : "");
    return st;
}

/*
 * ENUM: do to the attached device exactly what hub.class does straight after
 * a connect - move the virtual root hub off address 0, reset the port, then
 * read the device descriptor of whatever answers at address 0. This is the
 * first real USB traffic the driver generates.
 */
static void enum_test(struct IOUsbHWReq *io)
{
    struct Dwc2Info info;
    UBYTE buf[64];
    UWORD rh, mps, flags = UHFF_NAKTIMEOUT;
    unsigned st;
    LONG err;
    int i;

    printf("\n--- ENUM: reset the port, read the attached device ---\n");

    if (!get_info(io, &info) || info.di_Stage != DWC2_STAGE_OK) {
        printf("controller not operational (stage %lu); nothing to enumerate\n",
               (unsigned long)info.di_Stage);
        return;
    }
    rh = (UWORD)info.di_RootAddr;

    /* The virtual root hub and a not-yet-addressed device both answer at
     * address 0, so the hub has to move first - just as the stack does it. */
    if (rh == 0) {
        err = usb_control(io, 0, 64, 0, URTF_OUT | URTF_STANDARD | URTF_DEVICE,
                          USR_SET_ADDRESS, 1, 0, NULL, 0);
        printf("root hub SET_ADDRESS(1): %s\n", err_name(err));
        if (err)
            return;
        rh = 1;
    }

    st = port_status(io, rh, "before reset");
    if (!(st & UPSF_PORT_CONNECTION)) {
        printf("nothing connected to the root port\n");
        return;
    }

    err = usb_control(io, rh, 64, 0, URTF_OUT | URTF_CLASS | URTF_OTHER,
                      USR_SET_FEATURE, UFS_PORT_RESET, 1, NULL, 0);
    printf("SET_PORT_FEATURE(RESET): %s\n", err_name(err));
    if (err)
        return;

    st = port_status(io, rh, "after reset");
    if (!(st & UPSF_PORT_ENABLE)) {
        printf("port did not enable after reset - stopping\n");
        return;
    }

    usb_control(io, rh, 64, 0, URTF_OUT | URTF_CLASS | URTF_OTHER,
                USR_CLEAR_FEATURE, UFS_C_PORT_RESET, 1, NULL, 0);

    if (st & UPSF_PORT_HIGH_SPEED) {
        flags |= UHFF_HIGHSPEED;
        mps = 64;           /* high-speed EP0 is always 64 */
    } else {
        if (st & UPSF_PORT_LOW_SPEED)
            flags |= UHFF_LOWSPEED;
        mps = 8;            /* the only size safe before we know better */
    }

    /* Every stack starts with an 8-byte read to learn bMaxPacketSize0. */
    memset(buf, 0, sizeof(buf));
    err = usb_control(io, 0, mps, flags, URTF_IN | URTF_STANDARD | URTF_DEVICE,
                      USR_GET_DESCRIPTOR, (UDT_DEVICE << 8), 0, buf, 8);
    printf("GET_DESCRIPTOR(device,8) @0: %s actual=%lu exterr=%04x\n",
           err_name(err), (unsigned long)io->iouh_Actual, io->iouh_ExtError);
    printf("  bytes:");
    for (i = 0; i < 8; i++)
        printf(" %02x", buf[i]);
    printf("\n");
    if (err)
        return;

    mps = buf[7] ? buf[7] : 8;

    memset(buf, 0, sizeof(buf));
    err = usb_control(io, 0, mps, flags, URTF_IN | URTF_STANDARD | URTF_DEVICE,
                      USR_GET_DESCRIPTOR, (UDT_DEVICE << 8), 0, buf, 18);
    printf("GET_DESCRIPTOR(device,18) @0: %s actual=%lu exterr=%04x\n",
           err_name(err), (unsigned long)io->iouh_Actual, io->iouh_ExtError);
    if (err || io->iouh_Actual < 18)
        return;

    printf("  bcdUSB=%x.%02x  class=%02x/%02x/%02x  MaxPacketSize0=%u\n",
           buf[3], buf[2], buf[4], buf[5], buf[6], buf[7]);
    printf("  VID=%04x PID=%04x bcdDevice=%x.%02x  configurations=%u\n",
           (unsigned)(buf[8] | (buf[9] << 8)),
           (unsigned)(buf[10] | (buf[11] << 8)),
           buf[13], buf[12], buf[17]);
    printf("  *** first real USB descriptor read through dwc2usb.device ***\n");
}

/*
 * Open with an explicitly sized request. Poseidon on OS3 issues the 90-byte
 * V2 layout, so the driver must accept that and refuse anything shorter.
 */
static LONG try_open(const char *name, UWORD len, struct MsgPort *port,
                     struct IOUsbHWReq **out)
{
    struct IOUsbHWReq *io;
    LONG err;

    io = (struct IOUsbHWReq *)CreateIORequest(port, len);
    if (!io) {
        printf("  CreateIORequest(%u) failed\n", (unsigned)len);
        return -1;
    }

    err = OpenDevice((CONST_STRPTR)name, 0, (struct IORequest *)io, 0);
    if (err) {
        DeleteIORequest((struct IORequest *)io);
        *out = NULL;
        return err;
    }

    *out = io;
    return 0;
}

static void dump_query(struct IOUsbHWReq *io)
{
    struct TagItem tags[10];
    ULONG val[9];               /* the driver writes THROUGH ti_Data */
    LONG err;
    int i = 0;

    /*
     * ti_Data is a POINTER to where the answer goes - "each taglist entry
     * holds a pointer to a longword (ULONG *)" (usbhardware.doc). Pass real
     * pointers, as Poseidon does: a test that reads ti_Data back would only
     * agree with a driver that makes the same mistake.
     */
    for (i = 0; i < 9; i++)
        val[i] = 0;

    i = 0;
    tags[i].ti_Tag = UHA_State;          tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Manufacturer;   tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_ProductName;    tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Description;    tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Copyright;      tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Version;        tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Revision;       tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_DriverVersion;  tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = UHA_Capabilities;   tags[i].ti_Data = (ULONG)&val[i]; i++;
    tags[i].ti_Tag = TAG_DONE;           tags[i].ti_Data = 0;

    io->iouh_Req.io_Command = UHCMD_QUERYDEVICE;
    io->iouh_Data = tags;
    io->iouh_Actual = 0;

    err = DoIO((struct IORequest *)io);

    printf("UHCMD_QUERYDEVICE -> io_Error=%ld (%s), iouh_Actual=%lu tags\n",
           (long)err, err_name(err), (unsigned long)io->iouh_Actual);

    if (err)
        return;

    printf("  UHA_State         = 0x%04lx%s\n", (unsigned long)val[0],
           (val[0] & UHSF_OPERATIONAL) ? " (OPERATIONAL)"
                                                : " (not operational)");
    printf("  UHA_Manufacturer  = %s\n",  (char *)val[1]);
    printf("  UHA_ProductName   = %s\n",  (char *)val[2]);
    printf("  UHA_Description   = %s\n",  (char *)val[3]);
    printf("  UHA_Copyright     = %s\n",  (char *)val[4]);
    printf("  UHA_Version       = %lu\n", (unsigned long)val[5]);
    printf("  UHA_Revision      = %lu\n", (unsigned long)val[6]);
    printf("  UHA_DriverVersion = 0x%lx\n", (unsigned long)val[7]);
    printf("  UHA_Capabilities  = 0x%08lx%s%s\n",
           (unsigned long)val[8],
           (val[8] & UHCF_USB20)   ? " USB20"   : "",
           (val[8] & UHCF_QUICKIO) ? " QUICKIO" : "");

    if (val[8] & UHCF_QUICKIO)
        printf("  *** QUICKIO advertised - BeginIO would be called from"
               " interrupts. This driver must never do that.\n");

    printf("  iouh_State written back = 0x%04x\n", io->iouh_State);
}

/*
 * Second argument selects the mode:
 *   SELFTEST ABI self-test, including a root-hub address-move test. Meant
 *           for an emulator with no controller. (No mode word prints usage.)
 *   LOG     diagnostics only, no transfers - safe while Poseidon owns the
 *           driver, since it does not disturb the stack's view of the hub.
 *   ENUM    reset the root port and read the attached device's descriptor.
 *   PROBE   say whether the driver is already resident, WITHOUT opening it,
 *           and which build. A resident device is used in preference to the
 *           file, so a new binary only loads once the old one has been
 *           closed by everyone and flushed (or after a reboot).
 */
enum { MODE_TASKS, MODE_ISOISR, MODE_ISOTASK,
       MODE_USAGE, MODE_FULL, MODE_LOG, MODE_ENUM, MODE_PROBE, MODE_IRQON, MODE_IRQOFF,
       MODE_TRACE, MODE_TTCLEAR, MODE_SUSPENDTEST, MODE_STAMP, MODE_SYSTEM,
       MODE_CLEAR, MODE_STACK };

/* Decimal argument, or -1 if missing or not a number. */
static LONG num_arg(int argc, char **argv, int i)
{
    LONG v = 0;
    const char *p;

    if (i >= argc || !argv[i][0])
        return -1;
    for (p = argv[i]; *p; p++) {
        if (*p < '0' || *p > '9')
            return -1;
        v = v * 10 + (*p - '0');
    }
    return v;
}

/* TRACE: the last 64 interrupt reports, newest last, with their age. */
static void dump_trace(struct IOUsbHWReq *io)
{
    static struct Dwc2TraceDump d;
    ULONG i, j;
    LONG err;

    io->iouh_Req.io_Command = DWC2CMD_GETTRACE;
    io->iouh_Data   = &d;
    io->iouh_Length = sizeof(d);
    io->iouh_Actual = 0;
    err = DoIO((struct IORequest *)io);
    if (err) {
        printf("DWC2CMD_GETTRACE -> io_Error=%ld\n", (long)err);
        return;
    }

    printf("\n--- last %lu reports (age in ms, newest last); %lu reports so far"
           " had a non-zero first byte ---\n",
           (unsigned long)d.count, (unsigned long)d.byte0);
    for (i = 0; i < d.count; i++) {
        struct Dwc2TraceEntry *e = &d.e[i];
        printf("  -%5lu  addr %2u ep %u len %2u :", (unsigned long)(d.now - e->t),
               e->addr, e->ep, e->len);
        for (j = 0; j < 8 && j < e->len; j++)
            printf(" %02x", e->data[j]);
        printf("%s\n", (e->len && e->data[0]) ? "   <- first byte set" : "");
    }
}

static int same_word(const char *a, const char *b)
{
    while (*a && *b) {
        char x = *a++, y = *b++;
        if (x >= 'a' && x <= 'z') x -= 32;
        if (y >= 'a' && y <= 'z') y -= 32;
        if (x != y)
            return 0;
    }
    return *a == *b;
}

/*
 * No mode word, or one we do not know, prints the usage and does NOTHING.
 * The self-test issues root-hub requests behind the running stack's back and
 * would disturb a working Poseidon, so it has to be asked for with SELFTEST.
 */
static int get_mode(int argc, char **argv)
{
    if (argc <= 2)
        return MODE_USAGE;
    if (same_word(argv[2], "SELFTEST"))
        return MODE_FULL;
    /* IRQON / IRQOFF: switch the driver's interrupt mode (on by default). */
    if (same_word(argv[2], "IRQON"))
        return MODE_IRQON;
    if (same_word(argv[2], "IRQOFF"))
        return MODE_IRQOFF;
    /* ISOISR / ISOTASK: where isochronous packets are launched from. */
    if (same_word(argv[2], "ISOISR"))
        return MODE_ISOISR;
    if (same_word(argv[2], "ISOTASK"))
        return MODE_ISOTASK;
    if (same_word(argv[2], "TASKS"))
        return MODE_TASKS;
    if (same_word(argv[2], "TRACE"))
        return MODE_TRACE;
    if (same_word(argv[2], "TTCLEAR"))
        return MODE_TTCLEAR;
    if (same_word(argv[2], "SUSPENDTEST"))
        return MODE_SUSPENDTEST;
    if (same_word(argv[2], "STAMP"))
        return MODE_STAMP;
    if (same_word(argv[2], "STACK"))
        return MODE_STACK;
    if (same_word(argv[2], "SYSTEM"))
        return MODE_SYSTEM;
    if (same_word(argv[2], "CLEAR"))
        return MODE_CLEAR;
    if (argv[2][0] == 'L' || argv[2][0] == 'l')
        return MODE_LOG;
    if (argv[2][0] == 'E' || argv[2][0] == 'e')
        return MODE_ENUM;
    if (argv[2][0] == 'P' || argv[2][0] == 'p')
        return MODE_PROBE;
    return MODE_USAGE;
}

/* The current date and time, as DateToStr gives them ("11-Oct-26",
 * "10:42:13"). */
static void now_strings(char *date, char *time)
{
    struct DateTime dt;

    DateStamp(&dt.dat_Stamp);
    dt.dat_Format  = FORMAT_DOS;
    dt.dat_Flags   = 0;
    dt.dat_StrDay  = NULL;
    dt.dat_StrDate = (STRPTR)date;
    dt.dat_StrTime = (STRPTR)time;
    date[0] = time[0] = '\0';
    DateToStr(&dt);
}

/* STAMP: a date and time usable in a file name, for the Dwc2Report script
 * (AmigaDOS Date has no format option, and its time contains colons). */
static int print_stamp(void)
{
    char date[LEN_DATSTRING], time[LEN_DATSTRING], *c;

    now_strings(date, time);
    for (c = time; *c; c++)
        if (*c == ':')
            *c = '.';
    printf("%s_%s\n", date, time);
    return 0;
}

/*
 * STACK: which USB stack is running - "neptune", "poseidon" or "none" - for
 * the Dwc2Report script, which then runs that stack's own list and log
 * commands. Only Exec's library list is looked at; nothing is opened, so a
 * stack that is not running is never started (a machine upgraded from
 * Poseidon to Neptune may still have both sets of commands in C:).
 */
static int print_stack(void)
{
    BOOL neptune, poseidon;

    Forbid();
    neptune  = FindName(&SysBase->LibList, (CONST_STRPTR)"neptune.library") != NULL;
    poseidon = FindName(&SysBase->LibList, (CONST_STRPTR)"poseidon.library") != NULL;
    Permit();
    printf("%s\n", neptune ? "neptune" : poseidon ? "poseidon" : "none");
    return 0;
}

/* First line of LOG and TRACE output: when it was captured and which driver
 * build answered, so a saved log identifies its own session. */
static void print_header(struct IOUsbHWReq *io)
{
    char date[LEN_DATSTRING], time[LEN_DATSTRING], id[80];
    struct Library *lib = (struct Library *)io->iouh_Req.io_Device;
    size_t n;

    now_strings(date, time);
    id[0] = '\0';
    if (lib && lib->lib_IdString) {
        strncpy(id, (const char *)lib->lib_IdString, sizeof(id) - 1);
        id[sizeof(id) - 1] = '\0';
        n = strlen(id);
        while (n && (id[n - 1] == '\n' || id[n - 1] == '\r'))
            id[--n] = '\0';
    }
    printf("captured %s %s, driver %s\n", date, time, id[0] ? id : "(no id)");
}

/*
 * SYSTEM: what the machine is, for a problem report - Emu68 build, Pi model,
 * Kickstart, CPU flags, and which Poseidon pieces are loaded. Read-only and
 * needs no driver: libraries are looked up by name and never opened (opening
 * poseidon.library would start Poseidon).
 */
static void dt_value(const UBYTE *v, ULONG len)
{
    /*
     * Text only if it starts with a printable character and never has two
     * NULs in a row (string lists are NUL-separated). Bytes alone are not
     * enough: a number such as 00 00 00 40 contains nothing but zeros and a
     * printable '@', and Emu68 1.1's m68k-jit-size would print as
     * ", , , @". A trailing NUL is NOT required: the Pi firmware's
     * strings have one, Emu68's own (idstring, git-hash, variant) do not.
     */
    ULONG i, printable = (len > 0 && v[0] >= 32 && v[0] <= 126);

    for (i = 0; printable && i < len; i++) {
        UBYTE c = v[i];

        if (c == 0) {
            if (i + 1 < len && v[i + 1] == 0)
                printable = 0;
        } else if (c < 32 || c > 126) {
            printable = 0;
        }
    }
    if (printable) {
        for (i = 0; i < len; i++) {
            if (v[i])
                putchar(v[i]);
            else if (i + 1 < len)
                printf(", ");
        }
        return;
    }
    if (len > 32) {                 /* e.g. Emu68's credits text */
        printf("(%lu bytes, not shown)", (unsigned long)len);
        return;
    }
    for (i = 0; i + 4 <= len; i += 4)
        printf("%s0x%08lx", i ? " " : "",
               (unsigned long)*(const ULONG *)(v + i));
    if (len % 4)
        printf(" (%lu bytes)", (unsigned long)len);
}

/* One property of a devicetree node, or every property when prop is NULL. */
static void dt_show(APTR dt, const char *node, const char *prop,
                    const char *label)
{
    APTR key = DT_OpenKey(dt, (CONST_STRPTR)node), p;

    if (!key) {
        printf("  %-22s (no %s node)\n", label ? label : node, node);
        return;
    }
    for (p = DT_GetProperty(dt, key, NULL); p; p = DT_GetProperty(dt, key, p)) {
        CONST_STRPTR name = DT_GetPropName(dt, p);

        if (!name || (prop && strcmp((const char *)name, prop)))
            continue;
        printf("  %-22s ", prop ? label : (const char *)name);
        dt_value((const UBYTE *)DT_GetPropValue(dt, p), DT_GetPropLen(dt, p));
        printf("\n");
        if (prop)
            break;
    }
    if (prop && !p)
        printf("  %-22s (not given)\n", label);
    DT_CloseKey(dt, key);
}

/* A library by its node name, if it is loaded; never opened. */
static void show_loaded(const char *name)
{
    struct Library *lib;
    char idstr[80], *e;
    UWORD ver = 0, rev = 0;

    idstr[0] = '\0';
    Forbid();
    lib = (struct Library *)FindName(&SysBase->LibList, (CONST_STRPTR)name);
    if (lib) {
        ver = lib->lib_Version;
        rev = lib->lib_Revision;
        if (lib->lib_IdString) {
            strncpy(idstr, (const char *)lib->lib_IdString, sizeof(idstr) - 1);
            idstr[sizeof(idstr) - 1] = '\0';
        }
    }
    Permit();
    if (!lib) {
        printf("  %-22s not loaded\n", name);
        return;
    }
    e = idstr + strlen(idstr);
    while (e > idstr && (e[-1] == '\n' || e[-1] == '\r'))
        *--e = '\0';
    printf("  %-22s %u.%u  %s\n", name, ver, rev, idstr);
}

/*
 * The running input.device. Old Poseidon installers put
 * "PsdLoadModule DEVS:input.device" in S:Startup-Sequence, which makes an
 * input.device 50.x (2003) reset-resident. On Kickstart 47 (OS 3.2) a cold
 * boot keeps the ROM's own, but every warm reset swaps the old one in, and
 * from then on the Amiga keyboard and USB HID input are dead (IND_ADDEVENT
 * is dropped) until a power cycle.
 */
static void show_input_device(void)
{
    struct Library *dev;
    UWORD ver = 0, rev = 0;

    Forbid();
    dev = (struct Library *)FindName(&SysBase->DeviceList,
                                     (CONST_STRPTR)"input.device");
    if (dev) {
        ver = dev->lib_Version;
        rev = dev->lib_Revision;
    }
    Permit();
    if (!dev) {
        printf("  %-22s not found\n", "input.device");
        return;
    }
    printf("  %-22s %u.%u\n", "input.device", ver, rev);
    if (ver >= 50 && SysBase->LibNode.lib_Version >= 47)
        printf("  WARNING: input.device %u is an old replacement, not the one\n"
               "  in this Kickstart. Probably loaded by a \"PsdLoadModule\n"
               "  DEVS:input.device\" line in S:Startup-Sequence (added by old\n"
               "  Poseidon installers). After a warm reset it stops the\n"
               "  keyboard and USB input working. Put a ; in front of that\n"
               "  line and switch the Amiga off and on.\n", ver);
}

static int print_system(void)
{
    APTR dt = OpenResource((CONST_STRPTR)"devicetree.resource");
    UWORD attn = SysBase->AttnFlags;

    printf("--- Emu68 ---\n");
    if (!dt) {
        printf("  no devicetree.resource - not running under Emu68\n");
    } else {
        dt_show(dt, "/emu68", NULL, NULL);
        printf("--- Raspberry Pi ---\n");
        dt_show(dt, "/", "model", "model");
        dt_show(dt, "/", "compatible", "compatible");
        dt_show(dt, "/system", "linux,revision", "board revision");
        dt_show(dt, "/memory", "reg", "memory (reg)");
    }
    printf("--- Amiga ---\n");
    printf("  %-22s %u.%u (SoftVer %u)\n", "exec.library",
           SysBase->LibNode.lib_Version, SysBase->LibNode.lib_Revision,
           SysBase->SoftVer);
    printf("  %-22s%s%s%s%s%s\n", "CPU flags",
           (attn & AFF_68060) ? " 68060" : "",
           (attn & AFF_68040) ? " 68040" : "",
           (attn & AFF_68030) ? " 68030" : "",
           (attn & AFF_68020) ? " 68020" : "",
           (attn & AFF_FPU40) ? " FPU40" :
           (attn & (AFF_68881 | AFF_68882)) ? " FPU" : "");
    show_input_device();
    printf("--- USB stack (only if loaded; nothing is opened) ---\n");
    show_loaded("poseidon.library");
    show_loaded("neptune.library");
    /* Poseidon 6.x and Neptune keep their classes out of Exec's library
     * list, and asking would mean opening the stack's library. The startup
     * log names each one with its version. */
    printf("  classes: see the \"Added class\" lines in PsdErrorlog\n"
           "           (USBErrorlog under Neptune)\n");
    return 0;
}

static int usage(void)
{
    printf("Usage: Dwc2Diag <device> <mode>\n"
           "  e.g. Dwc2Diag DEVS:USBHardware/dwc2usb.device PROBE\n"
           "\n"
           "  PROBE    which build is loaded (opens nothing)\n"
           "  LOG      bring-up stage, registers and the driver log\n"
           "  TRACE    the last 64 interrupt reports (mouse/keyboard data)\n"
           "  SYSTEM   Emu68 build, Pi model, Kickstart, loaded USB stack\n"
           "  STACK    which USB stack is running: neptune, poseidon or none\n"
           "  CLEAR    zero the timing and traffic statistics; then run your\n"
           "           test and read them with LOG\n"
           "\n"
           "  For developers - these can disturb a running Poseidon:\n"
           "  SELFTEST ENUM TASKS IRQON IRQOFF ISOISR ISOTASK STAMP\n"
           "  TTCLEAR <hub addr> <hub port> <dev addr> <ep>  send a hub the\n"
           "           CLEAR_TT_BUFFER the driver sends after a split error\n"
           "           (single-TT hubs: port 1)\n"
           "  SUSPENDTEST [roothub addr] [secs]  suspend, then resume, the\n"
           "           Pi's own USB port (default addr 1, 3 seconds)\n");
    return 5;
}

/* Look the device up in Exec's list by its node name only. Nothing is
 * opened, loaded or initialised. */
static int probe_resident(void)
{
    struct Library *lib;
    char idstr[80];
    UWORD ver = 0, rev = 0, opens = 0;

    idstr[0] = '\0';
    Forbid();
    lib = (struct Library *)FindName(&SysBase->DeviceList,
                                     (CONST_STRPTR)DEFAULT_DEVICE);
    if (lib) {
        ver   = lib->lib_Version;
        rev   = lib->lib_Revision;
        opens = lib->lib_OpenCnt;
        if (lib->lib_IdString) {
            strncpy(idstr, (const char *)lib->lib_IdString, sizeof(idstr) - 1);
            idstr[sizeof(idstr) - 1] = '\0';
        }
    }
    Permit();

    if (!lib) {
        printf("%s is NOT resident - the next open loads the binary from disk\n",
               DEFAULT_DEVICE);
        return 0;
    }
    /* The id string usually ends in CR/LF; keep the output on one line. */
    {
        size_t n = strlen(idstr);
        while (n && (idstr[n - 1] == '\n' || idstr[n - 1] == '\r'))
            idstr[--n] = '\0';
    }
    printf("%s IS resident: v%u.%u, open count %u\n  id: %s\n"
           "To load a different binary: close every user (AddUSBHardware ..."
           " REMOVE),\nthen Avail FLUSH. A copy in ROM cannot be unloaded;"
           " it needs a reboot.\n",
           DEFAULT_DEVICE, ver, rev, opens, idstr[0] ? idstr : "(none)");
    return 5;
}

/*
 * Count our unit tasks still linked into Exec's scheduler lists.
 *
 * Checks that a driver load/unload cycle leaves no task behind. The driver
 * calls AddTask with a NULL finalPC, which installs Exec's default finalizer
 * (it RemTask()s the task when its function returns), so the expected count
 * is ONE while the driver is loaded and ZERO after it has been removed.
 */
static int count_unit_tasks(void)
{
    struct ExecBase *sys = *(struct ExecBase **)4UL;
    struct Node *n;
    ULONG waiting = 0, ready = 0;

    Disable();
    for (n = sys->TaskWait.lh_Head; n->ln_Succ; n = n->ln_Succ)
        if (n->ln_Name && !strcmp(n->ln_Name, DEFAULT_DEVICE))
            waiting++;
    for (n = sys->TaskReady.lh_Head; n->ln_Succ; n = n->ln_Succ)
        if (n->ln_Name && !strcmp(n->ln_Name, DEFAULT_DEVICE))
            ready++;
    Enable();

    printf("\"%s\" tasks in Exec's lists: %lu waiting, %lu ready, %lu total\n",
           DEFAULT_DEVICE, (unsigned long)waiting, (unsigned long)ready,
           (unsigned long)(waiting + ready));
    printf("  expected: 1 while the driver is loaded, 0 after REMOVE+FLUSH.\n");
    printf("  more than that means a load/unload cycle is leaving a task\n"
           "  behind, which would slow the scheduler a little more each time.\n");
    return 0;
}

int main(int argc, char **argv)
{
    const char *name = (argc > 1) ? argv[1] : DEFAULT_DEVICE;
    int mode = get_mode(argc, argv);
    struct MsgPort *port;
    struct IOUsbHWReq *io = NULL;
    struct Dwc2Info info;
    LONG err;

    if (mode == MODE_USAGE)
        return usage();
    if (mode == MODE_PROBE)
        return probe_resident();
    if (mode == MODE_TASKS)
        return count_unit_tasks();
    if (mode == MODE_STAMP)
        return print_stamp();
    if (mode == MODE_STACK)
        return print_stack();
    if (mode == MODE_SYSTEM)
        return print_system();

    printf("Dwc2Diag: device \"%s\"\n", name);
    printf("sizeof(struct IOUsbHWReq) = %lu (expect 104)\n\n",
           (unsigned long)sizeof(struct IOUsbHWReq));

    port = CreateMsgPort();
    if (!port) {
        printf("CreateMsgPort failed\n");
        return 20;
    }

    if (mode != MODE_FULL) {
        err = try_open(name, IOUSBHWREQ_V2_SIZE, port, &io);
        if (err || !io) {
            printf("open failed, err=%ld (%s)\n", (long)err, err_name(err));
            DeleteMsgPort(port);
            return 20;
        }
        print_header(io);
        if (mode == MODE_ISOISR || mode == MODE_ISOTASK) {
            io->iouh_Req.io_Command = DWC2CMD_SETISOISR;
            io->iouh_Data   = NULL;
            io->iouh_Length = (mode == MODE_ISOISR) ? 1 : 0;
            io->iouh_Actual = 0;
            err = DoIO((struct IORequest *)io);
            printf("DWC2CMD_SETISOISR(%s) -> io_Error=%ld, iso packets now\n"
                   "  launched from %s\n",
                   (mode == MODE_ISOISR) ? "isr" : "task", (long)err,
                   io->iouh_Actual ? "the SOF interrupt" : "the unit task");
        }
        if (mode == MODE_CLEAR) {
            io->iouh_Req.io_Command = DWC2CMD_CLEARINFO;
            io->iouh_Data   = NULL;
            io->iouh_Length = 0;
            io->iouh_Actual = 0;
            err = DoIO((struct IORequest *)io);
            if (err)
                printf("DWC2CMD_CLEARINFO -> io_Error=%ld (device too old?)\n",
                       (long)err);
            else
                printf("Statistics cleared. Now do the test, then run LOG.\n");
        }
        if (mode == MODE_IRQON || mode == MODE_IRQOFF) {
            io->iouh_Req.io_Command = DWC2CMD_SETIRQ;
            io->iouh_Data   = NULL;
            io->iouh_Length = (mode == MODE_IRQON) ? 1 : 0;
            io->iouh_Actual = 0;
            err = DoIO((struct IORequest *)io);
            printf("DWC2CMD_SETIRQ(%s) -> io_Error=%ld, interrupt mode now %s\n",
                   (mode == MODE_IRQON) ? "on" : "off", (long)err,
                   io->iouh_Actual ? "ON" : "off");
        }
        if (mode == MODE_SUSPENDTEST) {
            /* Suspend the ROOT port, wait, resume it - through the root hub
             * at the address Poseidon gave it, as hub.class would. Each step
             * prints wPortStatus / wPortChange. */
            LONG rh = num_arg(argc, argv, 3), secs = num_arg(argc, argv, 4);
            UBYTE st[4];
            int step;
            static const char *what[] = { "before", "suspended", "resumed" };

            if (rh < 1 || rh > 127)
                rh = 1;
            if (secs < 1 || secs > 30)
                secs = 3;
            for (step = 0; step < 3; step++) {
                if (step == 1)
                    err = usb_control(io, (UWORD)rh, 64, UHFF_HIGHSPEED,
                                      0x23, 3, 2, 1, NULL, 0);  /* SET SUSPEND */
                if (step == 2)
                    err = usb_control(io, (UWORD)rh, 64, UHFF_HIGHSPEED,
                                      0x23, 1, 2, 1, NULL, 0);  /* CLEAR = resume */
                if (step && err)
                    printf("  request failed: err=%ld (%s)\n", (long)err,
                           err_name(err));
                err = usb_control(io, (UWORD)rh, 64, UHFF_HIGHSPEED,
                                  0xA3, 0, 0, 1, st, 4);        /* GET_STATUS */
                printf("port %-9s err=%ld status=%04lx change=%04lx%s\n",
                       what[step], (long)err,
                       (unsigned long)(st[0] | (st[1] << 8)),
                       (unsigned long)(st[2] | (st[3] << 8)),
                       ((st[0] | (st[1] << 8)) & 0x0004) ? " [SUSPENDED]" : "");
                if (step == 1)
                    Delay(secs * 50);
            }
            CloseDevice((struct IORequest *)io);
            DeleteIORequest((struct IORequest *)io);
            DeleteMsgPort(port);
            return 0;
        }
        if (mode == MODE_TTCLEAR) {
            /* The same request dwc2_tt_clear() builds (xfer_ctrl.c): bulk
             * or control endpoint ep of device dev, behind hub port. A hub
             * that accepts it answers err=0; nothing else changes, since a
             * TT holding no transaction for that endpoint has nothing to
             * clear. Control endpoint, so type 0 in bits 11-12. */
            LONG hub = num_arg(argc, argv, 3), hport = num_arg(argc, argv, 4);
            LONG dev = num_arg(argc, argv, 5), ep = num_arg(argc, argv, 6);

            if (hub < 1 || hub > 127 || hport < 1 || dev < 1 || dev > 127 ||
                ep < 0 || ep > 15) {
                printf("TTCLEAR needs <hub addr> <hub port> <dev addr> <ep>\n");
            } else {
                UWORD value = (UWORD)(ep | (dev << 4));
                int dir;

                for (dir = 0; dir < 2; dir++) {
                    UWORD v = value | (dir ? 0x8000 : 0);
                    err = usb_control(io, (UWORD)hub, 64, UHFF_HIGHSPEED,
                                      0x23, 8, v, (UWORD)hport, NULL, 0);
                    printf("CLEAR_TT_BUFFER hub=%ld port=%ld wValue=%04lx -> "
                           "err=%ld (%s)\n", (long)hub, (long)hport,
                           (unsigned long)v, (long)err, err_name(err));
                }
            }
            CloseDevice((struct IORequest *)io);
            DeleteIORequest((struct IORequest *)io);
            DeleteMsgPort(port);
            return 0;
        }
        if (mode == MODE_TRACE) {
            /* Just the report trace: the rest would push it off screen. */
            dump_trace(io);
            CloseDevice((struct IORequest *)io);
            DeleteIORequest((struct IORequest *)io);
            DeleteMsgPort(port);
            return 0;
        }
        dump_info(io);
        if (mode == MODE_ENUM) {
            enum_test(io);
            dump_info(io);      /* registers again, after the reset */
        }
        dump_log(io);
        CloseDevice((struct IORequest *)io);
        DeleteIORequest((struct IORequest *)io);
        DeleteMsgPort(port);
        return 0;
    }

    /* A too-short request must be refused: it has no room for the V2 fields
     * the driver writes. */
    printf("open with 76-byte (V1) request ... ");
    err = try_open(name, IOUSBHWREQ_V1_SIZE, port, &io);
    if (err && !io) {
        printf("refused, err=%ld (%s)  <- correct\n", (long)err, err_name(err));
    } else {
        printf("ACCEPTED  <- WRONG, driver would write past the request\n");
        CloseDevice((struct IORequest *)io);
        DeleteIORequest((struct IORequest *)io);
        io = NULL;
    }

    /* The layout classic Poseidon actually issues. */
    printf("open with 90-byte (V2) request ... ");
    err = try_open(name, IOUSBHWREQ_V2_SIZE, port, &io);
    if (err || !io) {
        printf("FAILED, err=%ld (%s)\n", (long)err, err_name(err));
        printf("\nDevice did not open. Is it loaded? Try passing a full path.\n");
        DeleteMsgPort(port);
        return 20;
    }
    printf("opened\n");

    printf("  io_Device = 0x%08lx, io_Unit = 0x%08lx\n\n",
           (unsigned long)io->iouh_Req.io_Device,
           (unsigned long)io->iouh_Req.io_Unit);

    dump_query(io);

    /* An unimplemented command must report IOERR_NOCMD, not hang. */
    io->iouh_Req.io_Command = UHCMD_BULKXFER;
    err = DoIO((struct IORequest *)io);
    printf("\nUHCMD_BULKXFER (unimplemented) -> io_Error=%ld (%s)\n",
           (long)err, err_name(err));

    /* The interesting part on hardware: how far bring-up got, and why. */
    dump_info(io);

    /* The root-hub test moves the hub off address 0 and back again. With a
     * real controller a device may be sitting at address 0, so only do it on
     * a machine without one. */
    if (get_info(io, &info) && info.di_Stage == DWC2_STAGE_OK)
        printf("\ncontroller present: root-hub address test skipped"
               " (use ENUM to talk to the attached device)\n");
    else
        test_roothub(io);

    dump_log(io);

    CloseDevice((struct IORequest *)io);
    DeleteIORequest((struct IORequest *)io);
    DeleteMsgPort(port);

    printf("\nDone.\n");
    return 0;
}

