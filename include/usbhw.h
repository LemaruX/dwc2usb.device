/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * usbhw.h - Poseidon USB Host Controller Driver (HCD) ABI.
 *
 * Independently written from the published Poseidon HCD interface contract
 * (usbhardware.doc autodocs) for dwc2usb.device. Field names and layout are
 * dictated by the ABI and must match exactly; every offset is asserted at
 * compile time below.
 *
 * Layout note: m68k-amigaos-gcc aligns all types to 2 bytes, so the struct is
 * densely packed with no padding. iouh_NakTimeout at offset 58 is therefore a
 * 4-byte-unaligned ULONG, which is legal and expected on this ABI.
 */

#ifndef DWC2USB_USBHW_H
#define DWC2USB_USBHW_H

#include <exec/types.h>
#include <exec/io.h>
#include <devices/timer.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Setup packet (USB 2.0 ch. 9). All multi-byte fields little-endian.  */
/* ------------------------------------------------------------------ */

struct UsbSetupData
{
    UBYTE bmRequestType;
    UBYTE bRequest;
    UWORD wValue;               /* little endian */
    UWORD wIndex;               /* little endian */
    UWORD wLength;              /* little endian */
};

/* ------------------------------------------------------------------ */
/* The HCD request structure.                                         */
/*                                                                     */
/* Three historical versions exist, distinguished by io_Message.mn_Length: */
/*   V1 = 76 bytes, V2 = 90 bytes, V3 = 104 bytes.                     */
/* Classic Poseidon on AmigaOS 3.x issues V2. Never touch a V3 field   */
/* unless mn_Length proves it is present.                              */
/* ------------------------------------------------------------------ */

struct IOUsbHWReq
{
    /* --- V1 --- */
    struct IORequest    iouh_Req;               /*  0 */
    UWORD               iouh_Flags;             /* 32  UHFF_*                     */
    UWORD               iouh_State;             /* 34  UHSF_*                     */
    UWORD               iouh_Dir;               /* 36  UHDIR_*                    */
    UWORD               iouh_DevAddr;           /* 38  0..127                     */
    UWORD               iouh_Endpoint;          /* 40  0..15                      */
    UWORD               iouh_MaxPktSize;        /* 42                             */
    ULONG               iouh_Actual;            /* 44  driver-written             */
    ULONG               iouh_Length;            /* 48                             */
    APTR                iouh_Data;              /* 52  may be odd/unaligned       */
    UWORD               iouh_Interval;          /* 56  ms (FS/LS) or 125us (HS)   */
    ULONG               iouh_NakTimeout;        /* 58  ms; see UHFF_NAKTIMEOUT    */
    struct UsbSetupData iouh_SetupData;         /* 62                             */
    APTR                iouh_UserData;          /* 70  stack-owned, do not touch  */
    UWORD               iouh_ExtError;          /* 74  driver-written             */
    /* --- V2 --- */
    UWORD               iouh_Frame;             /* 76                             */
    UWORD               iouh_SplitHubAddr;      /* 78  TT hub address             */
    UWORD               iouh_SplitHubPort;      /* 80  TT hub port (1-based)      */
    APTR                iouh_DriverPrivate1;    /* 82  ours                       */
    APTR                iouh_DriverPrivate2;    /* 86  ours                       */
    /* --- V3 --- */
    UWORD               iouh_RootPort;          /* 90                             */
    UBYTE               iouh_SS_MaxBurst;       /* 92                             */
    UBYTE               iouh_SS_Mult;           /* 93                             */
    UWORD               iouh_SS_BytesPerInterval; /* 94                           */
    ULONG               iouh_RouteString;       /* 96                             */
    UWORD               iouh_StreamID;          /* 100                            */
    UWORD               iouh_PowerPolicy;       /* 102                            */
};

#define IOUSBHWREQ_V1_SIZE      76
#define IOUSBHWREQ_V2_SIZE      90
#define IOUSBHWREQ_V3_SIZE      104

/*
 * The ABI is fixed; a mismatch here means the compiler is padding differently
 * and every register we program from these fields would be wrong. Fail loudly
 * at build time rather than on hardware.
 */
#define DWC2_ASSERT_OFF(field, off) \
    _Static_assert(offsetof(struct IOUsbHWReq, field) == (off), \
                   "IOUsbHWReq." #field " must be at offset " #off)

DWC2_ASSERT_OFF(iouh_Req,                 0);
DWC2_ASSERT_OFF(iouh_Flags,              32);
DWC2_ASSERT_OFF(iouh_State,              34);
DWC2_ASSERT_OFF(iouh_Dir,                36);
DWC2_ASSERT_OFF(iouh_DevAddr,            38);
DWC2_ASSERT_OFF(iouh_Endpoint,           40);
DWC2_ASSERT_OFF(iouh_MaxPktSize,         42);
DWC2_ASSERT_OFF(iouh_Actual,             44);
DWC2_ASSERT_OFF(iouh_Length,             48);
DWC2_ASSERT_OFF(iouh_Data,               52);
DWC2_ASSERT_OFF(iouh_Interval,           56);
DWC2_ASSERT_OFF(iouh_NakTimeout,         58);
DWC2_ASSERT_OFF(iouh_SetupData,          62);
DWC2_ASSERT_OFF(iouh_UserData,           70);
DWC2_ASSERT_OFF(iouh_ExtError,           74);
DWC2_ASSERT_OFF(iouh_Frame,              76);
DWC2_ASSERT_OFF(iouh_SplitHubAddr,       78);
DWC2_ASSERT_OFF(iouh_SplitHubPort,       80);
DWC2_ASSERT_OFF(iouh_DriverPrivate1,     82);
DWC2_ASSERT_OFF(iouh_DriverPrivate2,     86);
DWC2_ASSERT_OFF(iouh_RootPort,           90);
DWC2_ASSERT_OFF(iouh_SS_MaxBurst,        92);
DWC2_ASSERT_OFF(iouh_SS_Mult,            93);
DWC2_ASSERT_OFF(iouh_SS_BytesPerInterval, 94);
DWC2_ASSERT_OFF(iouh_RouteString,        96);
DWC2_ASSERT_OFF(iouh_StreamID,          100);
DWC2_ASSERT_OFF(iouh_PowerPolicy,       102);

_Static_assert(sizeof(struct UsbSetupData) == 8, "UsbSetupData must be 8 bytes");
_Static_assert(sizeof(struct IOUsbHWReq) == IOUSBHWREQ_V3_SIZE,
               "IOUsbHWReq must be 104 bytes");

/* ------------------------------------------------------------------ */
/* Commands                                                            */
/* ------------------------------------------------------------------ */

#define UHCMD_QUERYDEVICE       (CMD_NONSTD + 0)
#define UHCMD_USBRESET          (CMD_NONSTD + 1)
#define UHCMD_USBRESUME         (CMD_NONSTD + 2)
#define UHCMD_USBSUSPEND        CMD_STOP
#define UHCMD_USBOPER           CMD_START
#define UHCMD_CONTROLXFER       (CMD_NONSTD + 3)
#define UHCMD_ISOXFER           (CMD_NONSTD + 4)
#define UHCMD_INTXFER           (CMD_NONSTD + 5)
#define UHCMD_BULKXFER          (CMD_NONSTD + 6)
#define UHCMD_ADDISOHANDLER     (CMD_NONSTD + 7)
#define UHCMD_REMISOHANDLER     (CMD_NONSTD + 8)
#define UHCMD_STARTRTISO        (CMD_NONSTD + 9)
#define UHCMD_STOPRTISO         (CMD_NONSTD + 10)

/* ------------------------------------------------------------------ */
/* io_Error values.                                                    */
/*                                                                     */
/* Poseidon scores these against a per-device "dead count": TIMEOUT +3, */
/* NAKTIMEOUT +2, CRCERROR +1, and retires the device past 19. Never    */
/* return a timeout we are not certain of.                             */
/* ------------------------------------------------------------------ */

#define UHIOERR_NO_ERROR        0
#define UHIOERR_USBOFFLINE      1
#define UHIOERR_NAK             2
#define UHIOERR_HOSTERROR       3
#define UHIOERR_STALL           4
#define UHIOERR_PKTTOOLARGE     5
#define UHIOERR_TIMEOUT         6
#define UHIOERR_OVERFLOW        7
#define UHIOERR_CRCERROR        8
#define UHIOERR_RUNTPACKET      9
#define UHIOERR_NAKTIMEOUT      10
#define UHIOERR_BADPARAMS       11
#define UHIOERR_OUTOFMEMORY     12
#define UHIOERR_BABBLE          13

/* iouh_Dir */
#define UHDIR_SETUP             0
#define UHDIR_OUT               1
#define UHDIR_IN                2

/* iouh_Flags */
#define UHFB_LOWSPEED           0
#define UHFB_HIGHSPEED          1
#define UHFB_NOSHORTPKT         2
#define UHFB_NAKTIMEOUT         3
#define UHFB_ALLOWRUNTPKTS      4
#define UHFB_SPLITTRANS         5
#define UHFB_MULTI_1            6
#define UHFB_MULTI_2            7
#define UHFS_THINKTIME          8       /* 2-bit field */
#define UHFB_HUB                10
#define UHFB_TT_MULTI           11
#define UHFB_SUPERSPEED         15

#define UHFF_LOWSPEED           (1 << UHFB_LOWSPEED)
#define UHFF_HIGHSPEED          (1 << UHFB_HIGHSPEED)
#define UHFF_NOSHORTPKT         (1 << UHFB_NOSHORTPKT)
#define UHFF_NAKTIMEOUT         (1 << UHFB_NAKTIMEOUT)
#define UHFF_ALLOWRUNTPKTS      (1 << UHFB_ALLOWRUNTPKTS)
#define UHFF_SPLITTRANS         (1 << UHFB_SPLITTRANS)
#define UHFF_MULTI_1            (1 << UHFB_MULTI_1)
#define UHFF_MULTI_2            (1 << UHFB_MULTI_2)
#define UHFF_MULTI_3            (UHFF_MULTI_1 | UHFF_MULTI_2)
#define UHFF_HUB                (1 << UHFB_HUB)
#define UHFF_TT_MULTI           (1 << UHFB_TT_MULTI)
#define UHFF_SUPERSPEED         (1 << UHFB_SUPERSPEED)

#define UHTT_8                  0
#define UHTT_16                 1
#define UHTT_24                 2
#define UHTT_32                 3

/* iouh_State / UHA_State */
#define UHSB_OPERATIONAL        0
#define UHSB_RESUMING           1
#define UHSB_SUSPENDED          2
#define UHSB_RESET              3

#define UHSF_OPERATIONAL        (1 << UHSB_OPERATIONAL)
#define UHSF_RESUMING           (1 << UHSB_RESUMING)
#define UHSF_SUSPENDED          (1 << UHSB_SUSPENDED)
#define UHSF_RESET              (1 << UHSB_RESET)

/* ------------------------------------------------------------------ */
/* UHCMD_QUERYDEVICE tags                                              */
/* ------------------------------------------------------------------ */

#define UHA_Dummy               (TAG_USER  + 0x4711)
#define UHA_State               (UHA_Dummy + 0x01)
#define UHA_Manufacturer        (UHA_Dummy + 0x10)
#define UHA_ProductName         (UHA_Dummy + 0x11)
#define UHA_Version             (UHA_Dummy + 0x12)
#define UHA_Revision            (UHA_Dummy + 0x13)
#define UHA_Description         (UHA_Dummy + 0x14)
#define UHA_Copyright           (UHA_Dummy + 0x15)
#define UHA_DriverVersion       (UHA_Dummy + 0x20)
#define UHA_Capabilities        (UHA_Dummy + 0x21)
/* Poseidon 6.x / Emu68 addition: recommended DMA buffer alignment in bytes
 * (0 = none). massstorage.class 6.x hands it to its mounter, which then sets
 * the mount's de_BufMemType and de_Mask. */
#define UHA_DMAAlignment        (UHA_Dummy + 0x25)
#define UHA_PrepareEndpoint     (UHA_Dummy + 0x22)
#define UHA_DestroyEndpoint     (UHA_Dummy + 0x23)

/*
 * Capabilities. QUICKIO is deliberately never advertised: it permits Poseidon
 * to call BeginIO/AbortIO from interrupt context, which this driver's task
 * based design cannot satisfy.
 */
#define UHCB_USB20              0
#define UHCB_ISO                1
#define UHCB_RT_ISO             2
#define UHCB_QUICKIO            3
#define UHCB_USB2OTG            4
#define UHCB_USB30              31

#define UHCF_USB20              (1UL << UHCB_USB20)
#define UHCF_ISO                (1UL << UHCB_ISO)
#define UHCF_RT_ISO             (1UL << UHCB_RT_ISO)
#define UHCF_QUICKIO            (1UL << UHCB_QUICKIO)
#define UHCF_USB2OTG            (1UL << UHCB_USB2OTG)
#define UHCF_USB30              (1UL << UHCB_USB30)

/* ------------------------------------------------------------------ */
/* USB 2.0 chapter 9 / chapter 11 constants used by root hub emulation */
/* ------------------------------------------------------------------ */

/* bmRequestType */
#define URTF_OUT                0x00
#define URTF_IN                 0x80
#define URTF_STANDARD           0x00
#define URTF_CLASS              0x20
#define URTF_VENDOR             0x40
#define URTF_DEVICE             0x00
#define URTF_INTERFACE          0x01
#define URTF_ENDPOINT           0x02
#define URTF_OTHER              0x03

/* Standard requests */
#define USR_GET_STATUS          0x00
#define USR_CLEAR_FEATURE       0x01
#define USR_SET_FEATURE         0x03
#define USR_SET_ADDRESS         0x05
#define USR_GET_DESCRIPTOR      0x06
#define USR_SET_DESCRIPTOR      0x07
#define USR_GET_CONFIGURATION   0x08
#define USR_SET_CONFIGURATION   0x09
#define USR_GET_INTERFACE       0x0a
#define USR_SET_INTERFACE       0x0b
#define USR_SYNCH_FRAME         0x0c

/* Standard feature selectors */
#define UFS_ENDPOINT_HALT       0x00
#define UFS_DEVICE_REMOTE_WAKEUP 0x01
#define UFS_TEST_MODE           0x02

/* Descriptor types */
#define UDT_DEVICE              0x01
#define UDT_CONFIGURATION       0x02
#define UDT_STRING              0x03
#define UDT_INTERFACE           0x04
#define UDT_ENDPOINT            0x05
#define UDT_DEVICE_QUALIFIER    0x06
#define UDT_OTHERSPEED_QUALIFIER 0x07
#define UDT_HUB                 0x29

/* Hub class port feature selectors (USB 2.0 s11.24.2) */
#define UFS_PORT_CONNECTION     0
#define UFS_PORT_ENABLE         1
#define UFS_PORT_SUSPEND        2
#define UFS_PORT_OVER_CURRENT   3
#define UFS_PORT_RESET          4
#define UFS_PORT_POWER          8
#define UFS_PORT_LOW_SPEED      9
#define UFS_C_PORT_CONNECTION   16
#define UFS_C_PORT_ENABLE       17
#define UFS_C_PORT_SUSPEND      18
#define UFS_C_PORT_OVER_CURRENT 19
#define UFS_C_PORT_RESET        20
#define UFS_PORT_TEST           21
#define UFS_PORT_INDICATOR      22

/* wPortStatus bits (USB 2.0 s11.24.2.7.1) */
#define UPSF_PORT_CONNECTION    0x0001
#define UPSF_PORT_ENABLE        0x0002
#define UPSF_PORT_SUSPEND       0x0004
#define UPSF_PORT_OVER_CURRENT  0x0008
#define UPSF_PORT_RESET         0x0010
#define UPSF_PORT_POWER         0x0100
#define UPSF_PORT_LOW_SPEED     0x0200
#define UPSF_PORT_HIGH_SPEED    0x0400
#define UPSF_PORT_TEST          0x0800
#define UPSF_PORT_INDICATOR     0x1000

/* wPortChange bits (USB 2.0 s11.24.2.7.2) */
#define UPCF_PORT_CONNECTION    0x0001
#define UPCF_PORT_ENABLE        0x0002
#define UPCF_PORT_SUSPEND       0x0004
#define UPCF_PORT_OVER_CURRENT  0x0008
#define UPCF_PORT_RESET         0x0010

/* ------------------------------------------------------------------ */
/* Real-time isochronous                                               */
/* ------------------------------------------------------------------ */

/*
 * The interface usbaudio.class actually uses. It reaches the HCD as
 * UHCMD_ADDISOHANDLER / STARTRTISO / STOPRTISO / REMISOHANDLER, with
 * iouh_Data pointing at one of these; plain UHCMD_ISOXFER is never issued by
 * that class, so implementing only ISOXFER would achieve nothing.
 *
 * NONE of this is in the HCD autodoc - the layout is taken from what the
 * stack and its classes actually do, and written out here rather than
 * vendored, as with the rest of this header.
 *
 * NOTE: a newer "context" HCD ABI exists elsewhere in which the iso hooks are
 * carried by a `struct USBIsoHooks` with its own uih_* fields and a
 * NSCMD_USB_REGISTER_HOOKS command. That is a DIFFERENT and incompatible
 * interface, however similar it looks; classic Poseidon never issues it.
 */
struct IOUsbHWRTIso
{
    struct Node        *urti_Node;          /* the HCD's own linkage      */
    struct Hook        *urti_InReqHook;     /* give me somewhere to put IN data */
    struct Hook        *urti_OutReqHook;    /* give me OUT data to send   */
    struct Hook        *urti_InDoneHook;    /* that IN buffer is filled   */
    struct Hook        *urti_OutDoneHook;   /* that OUT buffer has gone   */
    ULONG               urti_OutPrefetch;   /* max bytes we may run ahead */
    APTR                urti_DriverPrivate1;
    APTR                urti_DriverPrivate2;
};

/*
 * Passed to each hook as the message (A1). The hook fills in the buffer and
 * length; the frame number is ours unless the hook overrides it.
 */
struct IOUsbHWBufferReq
{
    UBYTE              *ubr_Buffer;
    ULONG               ubr_Length;
    UWORD               ubr_Frame;
    UWORD               ubr_Flags;
};

/* ubr_Flags: the hook has more to hand over for this frame (scatter/gather),
 * so call it again before sending. */
#define UBFB_CONTBUFFER         0
#define UBFF_CONTBUFFER         (1 << UBFB_CONTBUFFER)

_Static_assert(sizeof(struct IOUsbHWRTIso) == 32,
               "IOUsbHWRTIso must be 32 bytes");
_Static_assert(sizeof(struct IOUsbHWBufferReq) == 12,
               "IOUsbHWBufferReq must be 12 bytes");
_Static_assert(offsetof(struct IOUsbHWBufferReq, ubr_Length) == 4,
               "ubr_Length at 4");
_Static_assert(offsetof(struct IOUsbHWBufferReq, ubr_Frame) == 8,
               "ubr_Frame at 8");
_Static_assert(offsetof(struct IOUsbHWRTIso, urti_OutPrefetch) == 20,
               "urti_OutPrefetch at 20");

#endif /* DWC2USB_USBHW_H */
