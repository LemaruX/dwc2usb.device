/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * roothub.c - the virtual root hub.
 *
 * A Poseidon HCD must present its controller's root port as a USB hub that
 * the stack can enumerate like any other: descriptors on EP0, hub and port
 * class requests, and a status-change interrupt endpoint.
 *
 * The important design point: when no port change is pending, the
 * status-change interrupt request is QUEUED and completed later. It is never answered with a fabricated
 * all-zero report, and never timed out. Poseidon scores UHIOERR_TIMEOUT
 * against the device and retires it after enough of them, so inventing
 * timeouts to keep a poll loop moving eventually kills the hub.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

/* Descriptors are byte arrays so the little-endian fields are explicit and
 * no structure packing assumptions are involved. */

static const UBYTE rh_dev_desc[18] = {
    18,                 /* bLength            */
    UDT_DEVICE,         /* bDescriptorType    */
    0x00, 0x02,         /* bcdUSB      2.00   */
    0x09,               /* bDeviceClass: hub  */
    0x00,               /* bDeviceSubClass    */
    0x01,               /* bDeviceProtocol: single TT */
    64,                 /* bMaxPacketSize0    */
    0x00, 0x00,         /* idVendor           */
    0x00, 0x00,         /* idProduct          */
    0x00, 0x01,         /* bcdDevice   1.00   */
    1,                  /* iManufacturer      */
    2,                  /* iProduct           */
    0,                  /* iSerialNumber      */
    1                   /* bNumConfigurations */
};

#define RH_CONFIG_LEN 25

static const UBYTE rh_cfg_desc[RH_CONFIG_LEN] = {
    /* Configuration */
    9, UDT_CONFIGURATION,
    RH_CONFIG_LEN, 0x00,    /* wTotalLength      */
    1,                      /* bNumInterfaces    */
    1,                      /* bConfigurationValue */
    0,                      /* iConfiguration    */
    0xC0,                   /* bmAttributes: self-powered. NOT remote
                             * wakeup: a device's resume signalling is not
                             * passed up (USB 2.0 Table 9-10). */
    0,                      /* bMaxPower         */
    /* Interface */
    9, UDT_INTERFACE,
    0,                      /* bInterfaceNumber  */
    0,                      /* bAlternateSetting */
    1,                      /* bNumEndpoints     */
    0x09,                   /* bInterfaceClass: hub */
    0x00, 0x00,             /* subclass, protocol */
    0,                      /* iInterface        */
    /* Endpoint: interrupt IN 1 */
    7, UDT_ENDPOINT,
    0x81,                   /* bEndpointAddress  */
    0x03,                   /* bmAttributes: interrupt */
    0x01, 0x00,             /* wMaxPacketSize 1  */
    12                      /* bInterval         */
};

/* One port, 2ms power-on to power-good.
 *
 * wHubCharacteristics 0x0009 (USB 2.0 Table 11-13): D1..D0 = 01 individual
 * port power switching, D4..D3 = 01 individual over-current protection, TT
 * think time 8 FS bit times. That matches the core: HPRT0 has a port power
 * bit and per-port over-current status and change bits. (0x0008, ganged
 * power, would be equivalent for a single port.) */
static const UBYTE rh_hub_desc[9] = {
    9,                  /* bDescLength        */
    UDT_HUB,            /* bDescriptorType    */
    1,                  /* bNbrPorts          */
    0x09, 0x00,         /* wHubCharacteristics: see above */
    1,                  /* bPwrOn2PwrGood (2ms units) */
    0,                  /* bHubContrCurrent   */
    0x00,               /* DeviceRemovable    */
    0xFF                /* PortPwrCtrlMask    */
};

static const UBYTE rh_str_lang[4] = { 4, UDT_STRING, 0x09, 0x04 };

/* UTF-16LE, as USB string descriptors require. */
static const UBYTE rh_str_mfr[] = {
    18, UDT_STRING,
    'B',0, 'r',0, 'o',0, 'a',0, 'd',0, 'c',0, 'o',0, 'm',0
};

static const UBYTE rh_str_prod[] = {
    22, UDT_STRING,
    'D',0, 'W',0, 'C',0, '2',0, ' ',0, 'H',0, 'u',0, 'b',0, ' ',0, ' ',0
};

/* ------------------------------------------------------------------ */

static UWORD le16(const UBYTE *p)
{
    return (UWORD)(p[0] | (p[1] << 8));
}

static void put_le16(UBYTE *p, UWORD v)
{
    p[0] = (UBYTE)(v & 0xFF);
    p[1] = (UBYTE)(v >> 8);
}

/*
 * Copy a reply into the caller's buffer, never more than it asked for.
 *
 * A reply shorter than requested is UHIOERR_RUNTPACKET unless the caller set
 * UHFF_ALLOWRUNTPKTS - the same rule the real control engine applies
 * (xfer_ctrl.c), so the root hub and real devices behave identically. The
 * stack sets the flag itself whenever it deliberately over-asks.
 */
static BYTE rh_reply_data(struct IOUsbHWReq *io, const UBYTE *src, ULONG len)
{
    /* What was asked for is wLength; iouh_Length is only the buffer's size.
     * Never exceed either. */
    ULONG want = le16((const UBYTE *)&io->iouh_SetupData.wLength);

    if (want > io->iouh_Length)
        want = io->iouh_Length;

    if (!io->iouh_Data)
        return UHIOERR_BADPARAMS;

    if (len > want)
        len = want;

    memcpy(io->iouh_Data, src, len);
    io->iouh_Actual = len;

    if (len < want && !(io->iouh_Flags & UHFF_ALLOWRUNTPKTS))
        return UHIOERR_RUNTPACKET;

    return 0;
}

/*
 * A PORT THE STACK DISABLED. Poseidon sends ClearPortFeature(PORT_ENABLE) on
 * every eject, and on this core a high-speed port disabled that way stops
 * tracking the connection: pull the device and CONN stays set, no
 * DISCONNINT, and a new device raises no CONNDET either (measured: HPRT0
 * 00001001 with nothing attached, 00001401 with a hub). Hub.class is then
 * never told, and the port is dead until the driver is reloaded.
 *
 * A real hub does not go blind here. USB 2.0 11.5.1.4: a disabled port
 * "switches to full-speed terminations", "the duration of any SE0 received
 * on the port is timed", and normal disconnect detection starts 4ms after
 * entering the state. That is what this does with the line state, which
 * the core keeps tracking: an attached device holds D+ (or D-) up once it
 * has dropped out of high speed; both low (SE0) means it has gone.
 *
 * On SE0 the core's own connection detection is re-armed by cycling port
 * power - or, if CONN is still set after that, by resetting the core, as
 * dwc2_core_reinit() already does for a port left busy - and the disconnect
 * is reported. The next device is then seen by the hardware as usual.
 */
#define DISWATCH_SETTLE_MS  100     /* spec: 4ms before detection starts */
#define DISWATCH_SE0_POLLS  2       /* SE0 on this many polls in a row */
#define PORT_POWER_CYCLE_MS 20

static void rh_watch_disabled(struct DWC2Unit *unit, ULONG hprt)
{
    APTR regs = unit->du_Regs;

    /* A port reset, or the core noticing the unplug by itself, ends it. */
    if ((hprt & (HPRT_ENA | HPRT_RST)) || !(hprt & HPRT_CONN)) {
        unit->du_DisWatch = FALSE;
        return;
    }
    if (hprt != unit->du_DisLastHprt) {
        DBGF("rh: disabled port, HPRT0 %08lx\n", hprt);
        unit->du_DisLastHprt = hprt;
    }
    if (dwc2_now_ms(unit) - unit->du_DisWatchSince < DISWATCH_SETTLE_MS)
        return;
    if (hprt & HPRT_LNSTS_MASK) {
        unit->du_DisSe0 = 0;        /* still attached */
        return;
    }
    if (++unit->du_DisSe0 < DISWATCH_SE0_POLLS)
        return;

    DBGF("rh: device left the disabled port (HPRT0 %08lx)\n", hprt);
    dwc2_wr(regs, HPRT0, dwc2_hprt_safe(regs) & ~HPRT_PWR);
    dwc2_delay_ms(unit, PORT_POWER_CYCLE_MS);
    dwc2_wr(regs, HPRT0, dwc2_hprt_safe(regs) | HPRT_PWR);
    dwc2_delay_ms(unit, PORT_POWER_CYCLE_MS);
    hprt = dwc2_rd(regs, HPRT0);
    DBGF("rh: after a port power cycle HPRT0 %08lx\n", hprt);
    if (hprt & HPRT_CONN) {
        DBGF("rh: connection still latched - resetting the core\n");
        dwc2_core_reinit(unit);
        hprt = dwc2_rd(regs, HPRT0);
    }
    /* The disconnect is reported here, once: drop what the re-arm itself
     * latched so it is not reported a second time. */
    dwc2_wr(regs, GINTSTS, GINTSTS_DISCONNINT);
    dwc2_wr(regs, HPRT0, dwc2_hprt_safe(regs) |
                         (hprt & (HPRT_CONNDET | HPRT_ENACHG | HPRT_OVRCHG)));
    unit->du_LastConn = (hprt & HPRT_CONN) ? TRUE : FALSE;
    unit->du_PortStatus &= (UWORD)~UPSF_PORT_CONNECTION;
    unit->du_PortChange |= UPCF_PORT_CONNECTION;
    unit->du_PendingDisc = TRUE;
    unit->du_DisWatch = FALSE;
}

/*
 * Refresh the cached port status from HPRT0. Without hardware there is no
 * port, so the cached state simply stays "nothing connected" - which lets the
 * whole root hub be exercised on a machine with no DWC2 at all.
 */
static void rh_update_port(struct DWC2Unit *unit)
{
    ULONG hprt;
    UWORD status = 0;

    if (!unit->du_Regs)
        return;

    hprt = dwc2_rd(unit->du_Regs, HPRT0);

    if (hprt & HPRT_CONN)   status |= UPSF_PORT_CONNECTION;
    if (hprt & HPRT_ENA)    status |= UPSF_PORT_ENABLE;
    if (hprt & HPRT_SUSP)   status |= UPSF_PORT_SUSPEND;
    if (hprt & HPRT_OVRCUR) status |= UPSF_PORT_OVER_CURRENT;
    if (hprt & HPRT_RST)    status |= UPSF_PORT_RESET;
    if (hprt & HPRT_PWR)    status |= UPSF_PORT_POWER;

    switch (hprt & HPRT_SPD_MASK) {
    case HPRT_SPD_LOW:  status |= UPSF_PORT_LOW_SPEED;  break;
    case HPRT_SPD_HIGH: status |= UPSF_PORT_HIGH_SPEED; break;
    default: break;     /* full speed has no status bit */
    }

    unit->du_PortStatus = status;

    /*
     * DISCONNECTS. The DWC2 does not flag them in HPRT0 - CONNDET is set on
     * connect only - but in GINTSTS.DISCONNINT. Missing that was a real bug
     * on hardware: an unplugged mouse was reported only as "port disabled",
     * hub.class never removed it, and the replugged mouse was then ignored
     * because a device was still on record for the port. The level of CONN
     * is watched as well, in case the interrupt bit was already consumed.
     */
    BOOL disc = FALSE;
    {
        ULONG gint = dwc2_rd(unit->du_Regs, GINTSTS);
        BOOL  conn = (hprt & HPRT_CONN) ? TRUE : FALSE;

        if ((gint & GINTSTS_DISCONNINT) || (unit->du_LastConn && !conn)) {
            disc = TRUE;
            if (gint & GINTSTS_DISCONNINT)
                dwc2_wr(unit->du_Regs, GINTSTS, GINTSTS_DISCONNINT); /* W1C */
            unit->du_PortChange |= UPCF_PORT_CONNECTION;
            unit->du_PendingDisc = TRUE;
            DBGF("rh: disconnect (HPRT0 %08lx)%s\n", hprt,
                 (ULONG)(conn ? " - and already reconnected" : ""));
            HW_DUMP(unit, "disc");
        }
        unit->du_LastConn = conn;
    }

    /*
     * Change bits are sticky in the hub model but write-1-to-clear in HPRT0,
     * so latch them here and acknowledge the hardware immediately, or they
     * would be reported forever.
     */
    if (hprt & (HPRT_CONNDET | HPRT_ENACHG | HPRT_OVRCHG)) {
        if (hprt & HPRT_CONNDET) unit->du_PortChange |= UPCF_PORT_CONNECTION;
        /* C_PORT_ENABLE means the port was DISABLED by an error. An enable
         * change that left the port enabled (a reset completing) is not
         * that event, and nor is a disable the stack asked for: USB 2.0
         * 11.24.2.7.2.2 sets it "as a result of a Port Error condition" and
         * "not ... on any other changes to PORT_ENABLE". */
        if ((hprt & HPRT_ENACHG) && !(hprt & HPRT_ENA) &&
            !unit->du_PortDisableAsked) {
            unit->du_PortChange |= UPCF_PORT_ENABLE;

            /*
             * The core disabled the port itself (babble or a port error)
             * with the device still attached. Nothing on the bus can work
             * until the port is reset, and hub.class only clears
             * C_PORT_ENABLE - seen on hardware, where the bus then stayed
             * dead. Reporting it as an unplug followed by a replug makes
             * hub.class remove the device, then reset and re-enumerate.
             *
             * BUT ONLY WHEN THE CORE DID IT UNASKED. A stack that disables
             * the port deliberately - ClearPortFeature(PORT_ENABLE), which is
             * what ejecting or disabling a device does - produces exactly the
             * same register signature: enable-change set, enable clear, the
             * device still physically connected. Treating that as a fault
             * made an ejected device come straight back, re-enumerated,
             * with a new unit number - eject a CD drive and UCD0 plus UCD1
             * appear.
             */
            /* Port babble: "the core does not send any more tokens after
             * it has detected a port babble condition" - the application
             * must check it was not overcurrent, then soft-reset the core
             * (Synopsys programming model). Done at the next port reset.
             * An UNPLUG also drops the enable unasked, and is not a fault:
             * only a port still connected, with no disconnect seen, counts -
             * or every replug on the root port would reset the core. */
            if (!(hprt & HPRT_OVRCUR) && (hprt & HPRT_CONN) && !disc)
                unit->du_CoreDisabled = TRUE;
            if (hprt & HPRT_CONN) {
                unit->du_PortChange |= UPCF_PORT_CONNECTION;
                unit->du_PendingDisc = TRUE;
                DBGF("rh: core disabled the root port (HPRT0 %08lx);"
                     " reporting a reconnect so the stack resets it\n", hprt);
            }
        }
        if (hprt & HPRT_OVRCHG)  unit->du_PortChange |= UPCF_PORT_OVER_CURRENT;

        /* One disable, one exemption: anything later is a real fault. */
        if ((hprt & HPRT_ENACHG) && !(hprt & HPRT_ENA))
            unit->du_PortDisableAsked = FALSE;

        /* Acknowledge exactly the bits we just took, leaving the rest of the
         * register untouched (see the HPRT0 warning in dwc2_regs.h). */
        dwc2_wr(unit->du_Regs, HPRT0,
                dwc2_hprt_safe(unit->du_Regs) |
                (hprt & (HPRT_CONNDET | HPRT_ENACHG | HPRT_OVRCHG)));
    }

    if (unit->du_DisWatch)
        rh_watch_disabled(unit, hprt);
}

/*
 * See the comment on the declaration: no transfer engine may start a channel
 * unless this is TRUE. Read straight from HPRT0 rather than from our cached
 * port status, because the point is to catch the hardware going away between
 * one pass and the next.
 */
BOOL dwc2_port_usable(struct DWC2Unit *unit)
{
    ULONG hprt;

    if (!unit->du_Regs)
        return FALSE;

    hprt = dwc2_rd(unit->du_Regs, HPRT0);
    /* A SUSPENDED port is enabled but carries no traffic: anything started
     * on it fails and counts against the device. Requests wait for the
     * resume, exactly as they wait for a port that is down. */
    return (hprt & HPRT_CONN) && (hprt & HPRT_ENA) && !(hprt & HPRT_SUSP)
           ? TRUE : FALSE;
}

BOOL dwc2_ls_behind_fs_hub(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    if (!unit->du_Regs || !(io->iouh_Flags & UHFF_LOWSPEED) ||
        dwc2_needs_split(unit, io))
        return FALSE;

    /* A low-speed device directly on the port makes the port low speed. */
    return (dwc2_rd(unit->du_Regs, HPRT0) & HPRT_SPD_MASK) != HPRT_SPD_LOW;
}

/* ------------------------------------------------------------------ */
/* Control transfers                                                   */
/* ------------------------------------------------------------------ */

static BYTE rh_standard(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                        UBYTE bmrt, UBYTE brequest, UWORD value, UWORD length)
{
    UBYTE buf[4];

    switch (brequest) {
    case USR_GET_DESCRIPTOR:
        switch (value >> 8) {
        case UDT_DEVICE:
            return rh_reply_data(io, rh_dev_desc, sizeof(rh_dev_desc));
        case UDT_CONFIGURATION:
            return rh_reply_data(io, rh_cfg_desc, sizeof(rh_cfg_desc));
        case UDT_STRING:
            switch (value & 0xFF) {
            case 0: return rh_reply_data(io, rh_str_lang, sizeof(rh_str_lang));
            case 1: return rh_reply_data(io, rh_str_mfr,  sizeof(rh_str_mfr));
            case 2: return rh_reply_data(io, rh_str_prod, sizeof(rh_str_prod));
            default: return UHIOERR_STALL;
            }
        default:
            return UHIOERR_STALL;
        }

    case USR_SET_ADDRESS:
        /* From here on the hub answers at the address the stack chose, and
         * address 0 is free again for a real device being enumerated. */
        unit->du_RootAddr = (UBYTE)(value & 0x7F);
        io->iouh_Actual = 0;
        return 0;

    case USR_SET_CONFIGURATION:
        unit->du_RootConfig = (UBYTE)(value & 0xFF);
        io->iouh_Actual = 0;
        return 0;

    case USR_GET_CONFIGURATION:
        buf[0] = unit->du_RootConfig;
        return rh_reply_data(io, buf, 1);

    case USR_GET_STATUS:
        /* Self-powered, no remote wakeup armed. */
        buf[0] = 0x01;
        buf[1] = 0x00;
        return rh_reply_data(io, buf, 2);

    case USR_SET_FEATURE:
    case USR_CLEAR_FEATURE:
        io->iouh_Actual = 0;
        return 0;

    default:
        (void)bmrt; (void)length;
        return UHIOERR_STALL;
    }
}

static BYTE rh_class(struct DWC2Unit *unit, struct IOUsbHWReq *io,
                     UBYTE bmrt, UBYTE brequest, UWORD value, UWORD index)
{
    UBYTE buf[4];

    switch (brequest) {
    case USR_GET_DESCRIPTOR:
        return rh_reply_data(io, rh_hub_desc, sizeof(rh_hub_desc));

    case USR_GET_STATUS:
        if ((bmrt & 0x1F) == URTF_OTHER) {
            /* GetPortStatus: status word then change word, both LE. */
            UWORD st;

            if (index != 1)
                return UHIOERR_STALL;
            rh_update_port(unit);
            st = unit->du_PortStatus;

            /*
             * hub.class removes a device only when it sees the change WITH
             * the port reading disconnected; a change on a port that reads
             * connected, with the old device still on record, is ignored
             * (the hub class's connection-change handling). So
             * after a disconnect, the stack is shown the port empty once,
             * even if a device is already back. Clearing C_CONNECTION then
             * finds the port connected and re-raises the change, and the new
             * device is added in a second pass.
             */
            if (unit->du_PendingDisc) {
                unit->du_PendingDisc = FALSE;
                st &= (UWORD)~(UPSF_PORT_CONNECTION | UPSF_PORT_ENABLE |
                               UPSF_PORT_LOW_SPEED | UPSF_PORT_HIGH_SPEED);
            }

            put_le16(&buf[0], st);
            put_le16(&buf[2], unit->du_PortChange);
            if (unit->du_PortChange)
                DBGF("rh: port status %04lx change %04lx\n", (ULONG)st,
                     (ULONG)unit->du_PortChange);

            /* What the stack now believes; see UFS_C_PORT_CONNECTION. */
            unit->du_ReportedConn = (st & UPSF_PORT_CONNECTION) ? TRUE : FALSE;
            return rh_reply_data(io, buf, 4);
        }
        /* GetHubStatus: no local power or over-current problems. */
        buf[0] = buf[1] = buf[2] = buf[3] = 0;
        return rh_reply_data(io, buf, 4);

    case USR_SET_FEATURE:
        if ((bmrt & 0x1F) != URTF_OTHER || index != 1)
            return UHIOERR_STALL;
        return dwc2_roothub_set_port_feature(unit, value);

    case USR_CLEAR_FEATURE:
        if ((bmrt & 0x1F) != URTF_OTHER) {
            io->iouh_Actual = 0;
            return 0;       /* hub features: nothing to clear */
        }
        if (index != 1)
            return UHIOERR_STALL;
        return dwc2_roothub_clear_port_feature(unit, value);

    default:
        return UHIOERR_STALL;
    }
}

void dwc2_roothub_control(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    UBYTE bmrt     = io->iouh_SetupData.bmRequestType;
    UBYTE brequest = io->iouh_SetupData.bRequest;
    UWORD value    = le16((const UBYTE *)&io->iouh_SetupData.wValue);
    UWORD index    = le16((const UBYTE *)&io->iouh_SetupData.wIndex);
    UWORD length   = le16((const UBYTE *)&io->iouh_SetupData.wLength);
    BYTE err;

    io->iouh_Actual = 0;

    if ((bmrt & 0x60) == URTF_CLASS)
        err = rh_class(unit, io, bmrt, brequest, value, index);
    else if ((bmrt & 0x60) == URTF_STANDARD)
        err = rh_standard(unit, io, bmrt, brequest, value, length);
    else
        err = UHIOERR_STALL;

    /* Logged so that a capture of a real Poseidon enumeration shows exactly
     * which requests the stack issues, and which of them we refused. */
    DBGF("rh ctrl %02lx %02lx val=%04lx idx=%04lx len=%ld -> err=%ld act=%ld\n",
         (ULONG)bmrt, (ULONG)brequest, (ULONG)value, (ULONG)index,
         (ULONG)length, (LONG)err, io->iouh_Actual);

    dwc2_finish(io, err);
}

/* Reset timing. USB 2.0 asks for at least 50ms of reset at a root port
 * (TDRSTR) and 10ms recovery (TRSTRCY); these are comfortably above both, and
 * match what this core is known to need in practice. */
#define PORT_RESET_MS       100
#define PORT_RECOVERY_MS    40
/* Resume: K driven for at least 20ms (TDRSMDN, 7.1.7.7); 40 for margin.
 * Then 10ms of recovery (TRSMRCY) before the device is used. */
#define PORT_RESUME_MS          40
#define PORT_RESUME_RECOVERY_MS 10

/*
 * Reset the root port.
 *
 * The DWC2 does NOT end the reset by itself: software asserts PRTRST, holds
 * it, and clears it. Waiting for the core to clear the bit would wait for
 * ever.
 *
 * This blocks the unit task for ~140ms. Acceptable: a root port reset is rare,
 * and nothing can use the bus while it is in progress anyway.
 */
static BYTE rh_port_reset(struct DWC2Unit *unit)
{
    APTR regs = unit->du_Regs;
    ULONG hprt;

    unit->du_DisWatch = FALSE;          /* a reset re-enables the port */
    HW_DUMP(unit, "reset");
    /*
     * A channel still enabled, or a transmit request queue not empty, at the
     * start of a port reset is left over from a device that vanished
     * mid-transfer (a hub pulled out) - see dwc2_core_reinit(). Clear the
     * core first, or the next device may never be reached.
     */
    {
        int  ch;
        BOOL stuck = FALSE;

        for (ch = 0; ch < DWC2_NUM_CHANNELS; ch++)
            if (dwc2_rd(regs, HC_REG(ch, HCCHAR)) & HCCHAR_CHENA)
                stuck = TRUE;
        if (((dwc2_rd(regs, GNPTXSTS) >> 16) & 0xFF) != unit->du_NpQIdle ||
            ((dwc2_rd(regs, HPTXSTS) >> 16) & 0xFF) != unit->du_PQIdle)
            stuck = TRUE;
        if (unit->du_CoreDisabled) {
            unit->du_CoreDisabled = FALSE;
            DBGF("rh: the core disabled the port itself - resetting the core\n");
            dwc2_core_reinit(unit);
        } else if (stuck) {
            DBGF("rh: controller left busy by the last device (GNPTXSTS %08lx"
                 " HPTXSTS %08lx) - resetting the core\n",
                 dwc2_rd(regs, GNPTXSTS), dwc2_rd(regs, HPTXSTS));
            dwc2_core_reinit(unit);
        }
    }
    dwc2_wr(regs, HPRT0, dwc2_hprt_safe(regs) | HPRT_PWR | HPRT_RST);
    dwc2_delay_ms(unit, PORT_RESET_MS);

    /* HPRT_SAFE_NORST also drops PRTRST, releasing the reset. */
    dwc2_wr(regs, HPRT0, (dwc2_rd(regs, HPRT0) & HPRT_SAFE_NORST) | HPRT_PWR);
    dwc2_delay_ms(unit, PORT_RECOVERY_MS);

    hprt = dwc2_rd(regs, HPRT0);
    DBGF("rh: port reset done, HPRT0 %08lx%s\n", hprt,
         (ULONG)((hprt & HPRT_ENA) ? " (enabled)" : " (NOT enabled)"));

    dwc2_chan_quiesce(unit);
    HW_DUMP(unit, "after reset");

    /*
     * Frame interval for the speed the device negotiated: a 125us
     * microframe at high speed, a 1ms frame at full/low speed, counted in
     * PHY clocks (60MHz: GUSBCFG PHYIF=0, an 8-bit UTMI+ interface). It is
     * rewritten on every port enable rather than trusting the core to have
     * done it; with a HS value left in place, a FS/LS device would get frames
     * 8x too short. Both values are logged so the core's own choice is seen.
     *
     * DELIBERATELY 7500/60000, NOT clocks - 1. The core counts HFIR+1 clocks,
     * so the exact values would be 7499/59999; 7500 makes frames 137ppm long
     * (measured: 7998.9 microframes a second against the BCM timer) - well
     * inside the 500ppm USB allows. 7499 was tried and measured no better.
     * Each split batch's wake is aimed at a microframe from HFNUM
     * (dwc2_intr_wake_us), so the drift does not decide where batches land;
     * 7500 is kept as the measured, working value.
     */
    if (hprt & HPRT_ENA) {
        ULONG hfir = dwc2_rd(regs, HFIR);
        ULONG frint = ((hprt & HPRT_SPD_MASK) == HPRT_SPD_HIGH) ? 7500 : 60000;

        dwc2_wr(regs, HFIR, (hfir & 0xFFFF0000UL) | frint);
        DBGF("rh: HFIR %08lx -> %08lx\n", hfir, dwc2_rd(regs, HFIR));
    }

    /*
     * The reset enables the port, and the core flags that as an enable
     * change. In hub terms that is part of the reset - C_PORT_ENABLE means
     * "disabled by an error" - so acknowledge it quietly and report only
     * C_PORT_RESET.
     */
    if (hprt & HPRT_ENACHG)
        dwc2_wr(regs, HPRT0, dwc2_hprt_safe(regs) | HPRT_ENACHG);

    unit->du_PortChange |= UPCF_PORT_RESET;
    return 0;
}

BYTE dwc2_roothub_set_port_feature(struct DWC2Unit *unit, UWORD feature)
{
    ULONG hprt;

    switch (feature) {
    case UFS_PORT_RESET:
        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        return rh_port_reset(unit);

    case UFS_PORT_POWER:
        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        hprt = dwc2_hprt_safe(unit->du_Regs);
        dwc2_wr(unit->du_Regs, HPRT0, hprt | HPRT_PWR);
        return 0;

    case UFS_PORT_SUSPEND:
    {
        ULONG ms;

        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        hprt = dwc2_hprt_safe(unit->du_Regs);
        dwc2_wr(unit->du_Regs, HPRT0, hprt | HPRT_SUSP);
        /*
         * The core sets PRTSUSP some time AFTER the write, not at once:
         * measured reading clear straight afterwards. Until it reads set, the
         * port guard (dwc2_port_usable) thinks the port is live, and a poll
         * started in that gap runs into a bus with no SOFs and never halts.
         * So wait for the bit, bounded by count as well as time; the task
         * is blocked meanwhile, so nothing can start a transfer.
         */
        for (ms = 0; ms < 10; ms++) {
            if (dwc2_rd(unit->du_Regs, HPRT0) & HPRT_SUSP)
                break;
            dwc2_delay_ms(unit, 1);
        }
        DBGF("rh: port suspend %s after ~%ldms, HPRT0 %08lx\n",
             (ULONG)((dwc2_rd(unit->du_Regs, HPRT0) & HPRT_SUSP)
                     ? "took effect" : "NOT confirmed"),
             (LONG)ms, dwc2_rd(unit->du_Regs, HPRT0));
        return 0;
    }

    default:
        return 0;   /* indicators and test mode: accepted, nothing to do */
    }
}

BYTE dwc2_roothub_clear_port_feature(struct DWC2Unit *unit, UWORD feature)
{
    ULONG hprt;

    switch (feature) {
    case UFS_C_PORT_CONNECTION:
        unit->du_PortChange &= (UWORD)~UPCF_PORT_CONNECTION;
        /*
         * C_CONNECTION is one bit, so an unplug and a replug that both land
         * before the stack acknowledges the first merge into one - and this
         * clear would silently eat the second. Seen on hardware: swapping a
         * keyboard for a mouse, the mouse was never enumerated. If the port
         * is not in the state the stack last read, it changed since: say so.
         */
        rh_update_port(unit);
        if (((unit->du_PortStatus & UPSF_PORT_CONNECTION) ? TRUE : FALSE) !=
            unit->du_ReportedConn) {
            unit->du_PortChange |= UPCF_PORT_CONNECTION;
            DBGF("rh: connection changed again since last read; re-raised\n");
        }
        return 0;
    case UFS_C_PORT_ENABLE:
        unit->du_PortChange &= (UWORD)~UPCF_PORT_ENABLE;
        return 0;
    case UFS_C_PORT_SUSPEND:
        unit->du_PortChange &= (UWORD)~UPCF_PORT_SUSPEND;
        return 0;

    case UFS_PORT_SUSPEND:
        /*
         * RESUME. Clearing PORT_SUSPEND "causes a host-initiated resume"
         * (USB 2.0 11.24.2.7.1.3): the port drives K for a nominal 20ms
         * (11.5.1.10), then returns to Enabled, and C_PORT_SUSPEND is set.
         * The sequence: set PRTRES and clear PRTSUSP in one write, hold
         * 40ms, clear PRTRES. We never gate the PHY clocks on suspend, so
         * there is nothing to ungate first. Then the 10ms resume recovery
         * (TRSMRCY, 7.1.7.7) before anything talks to the device. If the port
         * is not suspended this is a no-op, as the spec says.
         */
        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        hprt = dwc2_hprt_safe(unit->du_Regs);
        if (!(hprt & HPRT_SUSP))
            return 0;
        dwc2_wr(unit->du_Regs, HPRT0, (hprt | HPRT_RES) & ~HPRT_SUSP);
        dwc2_delay_ms(unit, PORT_RESUME_MS);
        dwc2_wr(unit->du_Regs, HPRT0, dwc2_hprt_safe(unit->du_Regs) &
                ~(HPRT_RES | HPRT_SUSP));
        dwc2_delay_ms(unit, PORT_RESUME_RECOVERY_MS);
        unit->du_PortChange |= UPCF_PORT_SUSPEND;
        DBGF("rh: port resumed, HPRT0 %08lx\n", dwc2_rd(unit->du_Regs, HPRT0));
        return 0;
    case UFS_C_PORT_OVER_CURRENT:
        unit->du_PortChange &= (UWORD)~UPCF_PORT_OVER_CURRENT;
        return 0;
    case UFS_C_PORT_RESET:
        unit->du_PortChange &= (UWORD)~UPCF_PORT_RESET;
        return 0;

    case UFS_PORT_ENABLE:
        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        /* PORT_ENA is write-1-to-DISABLE, so this is the one case where
         * setting the bit in a write is what turns the port off. */
        /* Remember that THIS disable was asked for, so the enable-change it
         * raises is not mistaken for a port fault - see rh_update_port. */
        unit->du_PortDisableAsked = TRUE;
        dwc2_wr(unit->du_Regs, HPRT0,
                dwc2_hprt_safe(unit->du_Regs) | HPRT_ENA);
        /* ...and watch for the device leaving - see rh_watch_disabled. */
        unit->du_DisWatchSince = dwc2_now_ms(unit);
        unit->du_DisLastHprt = 0;
        unit->du_DisSe0 = 0;
        unit->du_DisWatch = TRUE;
        return 0;

    case UFS_PORT_POWER:
        if (!unit->du_Regs)
            return UHIOERR_USBOFFLINE;
        hprt = dwc2_hprt_safe(unit->du_Regs) & ~HPRT_PWR;
        dwc2_wr(unit->du_Regs, HPRT0, hprt);
        return 0;

    default:
        return 0;
    }
}

/* ------------------------------------------------------------------ */
/* Status-change interrupt endpoint                                    */
/* ------------------------------------------------------------------ */

/*
 * Complete `io` with the port-change bitmap. Bit n is set for port n, so a
 * change on our single port 1 is bit 1.
 */
static void rh_deliver_change(struct IOUsbHWReq *io)
{
    UBYTE bitmap = 0x02;

    if (io->iouh_Data && io->iouh_Length >= 1) {
        *(UBYTE *)io->iouh_Data = bitmap;
        io->iouh_Actual = 1;
        dwc2_finish(io, 0);
    } else {
        dwc2_finish(io, UHIOERR_BADPARAMS);
    }
}

void dwc2_roothub_interrupt(struct DWC2Unit *unit, struct IOUsbHWReq *io)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    if (io->iouh_Endpoint != 1) {
        dwc2_finish(io, UHIOERR_STALL);
        return;
    }

    rh_update_port(unit);

    if (unit->du_PortChange) {
        rh_deliver_change(io);
        return;
    }

    /*
     * Nothing to report yet. Queue the request and complete it when a change
     * actually occurs. Do NOT invent an empty report and do NOT time out:
     * Poseidon counts timeouts against the device and will eventually declare
     * the hub dead.
     */
    AddTail(&unit->du_RootHubInt, (struct Node *)io);
}

/*
 * Called from the task loop. Refreshes the cached port status and completes
 * any queued status-change request once something has actually changed.
 */
void dwc2_roothub_poll(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io;

    if (!unit->du_Regs)
        return;

    rh_update_port(unit);

    if (!unit->du_PortChange)
        return;

    while ((io = (struct IOUsbHWReq *)RemHead(&unit->du_RootHubInt)) != NULL)
        rh_deliver_change(io);
}

/*
 * The stack is starting over (UHCMD_USBRESET). Forget the hub's address and
 * configuration, and the change bits the old view had not yet collected.
 *
 * A device that is still plugged in must then be reported as a fresh
 * connection. The hardware's own CONNDET may already have been latched and
 * acknowledged before the reset, and without this the new hub.class would
 * never be told something is attached.
 */
void dwc2_roothub_reset(struct DWC2Unit *unit)
{
    unit->du_RootAddr     = 0;
    unit->du_RootConfig   = 0;
    unit->du_PortChange   = 0;
    unit->du_ReportedConn = FALSE;     /* the new stack has read nothing */
    /* A reset starts the port's story again: never carry an unused disable
     * exemption across it, or a later genuine port fault would be excused. */
    unit->du_PortDisableAsked = FALSE;
    unit->du_DisWatch = FALSE;

    rh_update_port(unit);
    unit->du_PendingDisc = FALSE;      /* ...and has no device to remove */
    if (unit->du_PortStatus & UPSF_PORT_CONNECTION)
        unit->du_PortChange |= UPCF_PORT_CONNECTION;
}

/* Abort every queued status-change request; used by CMD_FLUSH. */
void dwc2_roothub_flush(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct IOUsbHWReq *io;

    while ((io = (struct IOUsbHWReq *)RemHead(&unit->du_RootHubInt)) != NULL)
        dwc2_finish(io, IOERR_ABORTED);
}

/*
 * Complete any queued request that AbortIO has marked.
 *
 * This is essential, not housekeeping: a status-change request can sit on the
 * queue indefinitely by design, so when Poseidon aborts one - which it does
 * when hardware is removed - nothing else would ever reply to it, and the
 * caller waits forever (AddUSBHardware REMOVE hangs).
 */
void dwc2_roothub_abort_marked(struct DWC2Unit *unit)
{
    struct ExecBase *SysBase = unit->du_SysBase;
    struct Node *node, *next;

    for (node = unit->du_RootHubInt.lh_Head;
         (next = node->ln_Succ) != NULL;
         node = next) {
        struct IOUsbHWReq *io = (struct IOUsbHWReq *)node;
        BOOL aborted;

        Disable();
        aborted = (io->iouh_Req.io_Flags & DWC2_IOF_ABORT) ? TRUE : FALSE;
        Enable();

        if (aborted) {
            Remove(node);
            DBGF("rh int  aborted\n");
            dwc2_finish(io, IOERR_ABORTED);
        }
    }
}
