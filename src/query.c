/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * query.c - UHCMD_QUERYDEVICE.
 *
 * Answered synchronously inside BeginIO: it touches no hardware and Poseidon
 * issues it with DoIO() at stack startup, before anything else.
 */

#include <exec/types.h>
#include <exec/io.h>
#include <utility/tagitem.h>

#include "dwc2usb.h"

static const char dwc2_manufacturer[] = "Broadcom";
static const char dwc2_product[]      = "BCM2837 DWC2";
static const char dwc2_product_pi5[]  = "BCM2712 DWC2";
static const char dwc2_description[]  = "USB 2.0 Host Controller (DWC2)";
static const char dwc2_copyright[]    = "Open source";

/*
 * Walk a tag list by hand rather than opening utility.library. NextTagItem()
 * is the usual route, but a device has no business holding a library base
 * just to iterate a handful of tags, and the control tags are trivial.
 */
static struct TagItem *dwc2_next_tag(struct TagItem **state)
{
    struct TagItem *ti = *state;

    if (!ti)
        return NULL;

    for (;;) {
        switch (ti->ti_Tag) {
        case TAG_DONE:
            *state = NULL;
            return NULL;

        case TAG_MORE:
            ti = (struct TagItem *)ti->ti_Data;
            if (!ti) {
                *state = NULL;
                return NULL;
            }
            continue;

        case TAG_IGNORE:
            ti++;
            continue;

        case TAG_SKIP:
            /* ti_Data counts the items to skip, beyond the TAG_SKIP itself. */
            ti += 1 + (LONG)ti->ti_Data;
            continue;

        default:
            *state = ti + 1;
            return ti;
        }
    }
}

/*
 * Store one answer.
 *
 * ti_Data is a POINTER to the caller's longword, not a field to overwrite:
 * "Each taglist entry holds a pointer to a longword (ULONG *), as usually,
 * and the corresponding data is also written as an ULONG" (usbhardware.doc,
 * UHCMD_QUERYDEVICE). Poseidon builds its list as `tag->ti_Data = &caps`
 * and then reads `caps`.
 *
 * Writing the value into ti_Data instead leaves the caller reading an
 * uninitialised local: UHCF_RT_ISO would be advertised, Poseidon would never
 * see it, and usbaudio.class would be told "your HW controller driver does
 * not support realtime iso transfers".
 */
static void answer(struct TagItem *ti, ULONG value)
{
    ULONG *out = (ULONG *)ti->ti_Data;

    /*
     * Only ever write through a pointer we have a reason to trust. An odd
     * address is not a longword pointer on the 68k under any circumstances,
     * so treat it as a caller we have misunderstood and write nothing rather
     * than corrupt whatever it really points at.
     */
    if (!out || ((ULONG)out & 1))
        return;

    *out = value;
}

/*
 * Returns an io_Error value. Tags we implement are answered through the
 * caller's pointer; UNKNOWN TAGS ARE LEFT UNTOUCHED - see the default case
 * below for why writing through them was a wild write.
 */
BYTE dwc2_query_device(struct IOUsbHWReq *io, UWORD state, BOOL pi5_mode)
{
    struct TagItem *list = (struct TagItem *)io->iouh_Data;
    struct TagItem *ti;
    ULONG count = 0;

    if (!list)
        return IOERR_BADADDRESS;

    while ((ti = dwc2_next_tag(&list)) != NULL) {
        switch (ti->ti_Tag) {
        case UHA_State:
            answer(ti, (ULONG)state);
            io->iouh_State = state;
            break;

        case UHA_Manufacturer:
            answer(ti, (ULONG)dwc2_manufacturer);
            break;

        case UHA_ProductName:
            answer(ti, (ULONG)(pi5_mode ? dwc2_product_pi5 : dwc2_product));
            break;

        case UHA_Description:
            answer(ti, (ULONG)dwc2_description);
            break;

        case UHA_Copyright:
            answer(ti, (ULONG)dwc2_copyright);
            break;

        case UHA_Version:
            answer(ti, (ULONG)DEVICE_VERSION);
            break;

        case UHA_Revision:
            answer(ti, (ULONG)DEVICE_REVISION);
            break;

        case UHA_DriverVersion:
            answer(ti, (ULONG)0x200);  /* HCD ABI level, not our version */
            break;

        case UHA_Capabilities:
            /*
             * USB 2.0, plus isochronous. QUICKIO is deliberately withheld: it
             * lets Poseidon call BeginIO/AbortIO from interrupt context,
             * which a task-based driver cannot honour.
             *
             * BOTH iso bits are needed, and they are not the same thing:
             * UHCF_ISO covers plain UHCMD_ISOXFER, while UHCF_RT_ISO is the
             * real-time handler interface - and psdAllocRTIso() checks
             * specifically for UHCF_RT_ISO, refusing with "Your HW controller
             * driver does not support realtime iso transfers" if it is
             * absent. usbaudio.class uses only the real-time interface, so
             * without this bit it never reaches us at all.
             *
             * UHCF_ISO MUST STAY, although UHCMD_ISOXFER is not implemented
             * (only the four real-time commands are). psdAllocRTIso() gets
             * its pipe from psdAllocPipe(), which refuses ANY isochronous
             * endpoint unless UHCF_ISO is set - "Your HW controller driver
             * does not support iso transfers". Dropping it to stop
             * over-claiming would break all audio. A class issuing plain
             * UHCMD_ISOXFER gets UHIOERR_HOSTERROR; implementing it is the
             * honest fix if one ever does.
             */
            answer(ti, (ULONG)(UHCF_USB20 | UHCF_ISO | UHCF_RT_ISO));
            break;

        /* UHA_DMAAlignment is deliberately NOT answered: bulk IN is bounced
         * and bulk OUT needs only 4-byte alignment, which we check per chunk.
         * Answering it was measured to change nothing for us, and a 64-byte
         * answer makes Poseidon 6.x's mounter set a de_Mask that slows fat95
         * and FFS badly. */

        default:
            /*
             * AN UNKNOWN TAG IS LEFT ALONE, not answered with zero: ti_Data
             * is only a pointer to a longword for the tags we actually know.
             * For anything else it may be a flag, a count or a small integer,
             * and writing through it is a WILD WRITE to an arbitrary address.
             *
             * Poseidon's own startup query never exposed it - it passes real
             * pointers for the handful of tags it asks about - but Trident
             * queries far more, and writing zeros through its tags hangs the
             * machine.
             * A caller initialises its own variables; a driver has no business
             * writing through a pointer whose meaning it does not know.
             */
            break;
        }
        count++;
    }

    io->iouh_Actual = count;
    return 0;
}

