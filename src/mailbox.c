/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * mailbox.c - BCM2835 firmware property channel.
 *
 * The DWC2 block may come out of reset powered down; the VideoCore firmware
 * has to be asked to turn it on before any register read returns anything
 * real.
 *
 * The mailbox registers and the property buffer are both little-endian, so
 * everything is byte-swapped. The buffer must be 16-byte aligned (the low
 * nibble of the mailbox word is the channel) and reachable by VideoCore.
 *
 * THIS MAILBOX IS SHARED. Other drivers, the VideoCore RTG layer and Emu68
 * itself may all use it on a live system. So this code never drains the mailbox "to be safe" -
 * that would silently consume another driver's reply - and it only accepts a
 * reply that names our own buffer.
 */

#include <exec/types.h>
#include <exec/memory.h>
#include <proto/exec.h>

#include "dwc2usb.h"
#include "dwc2_regs.h"

/* Mailbox registers, relative to the mailbox base. */
#define MBOX_OFF_READ       0x00
#define MBOX_OFF_STATUS     0x18
#define MBOX_OFF_WRITE      0x20

#define MBOX_FULL           0x80000000UL
#define MBOX_EMPTY          0x40000000UL
#define MBOX_CHAN_PROPERTY  8

#define PROP_REQUEST        0x00000000UL
#define PROP_RESP_SUCCESS   0x80000000UL
#define PROP_TAG_GET_POWER  0x00020001UL
#define PROP_TAG_SET_POWER  0x00028001UL
#define PROP_END            0x00000000UL

#define POWER_DEV_USB_HCD   3
#define POWER_STATE_ON      0x00000001UL
#define POWER_STATE_WAIT    0x00000002UL    /* request: wait for stable power */
#define POWER_STATE_NODEV   0x00000002UL    /* response: no such device       */

/*
 * How long to wait for the firmware. Bounded by TIME, not by loop count: a
 * count means nothing on Emu68, where the 68k loop runs at ARM speed, and the
 * SET_POWER request deliberately asks the firmware to wait for the power
 * domain to settle before it answers.
 */
#define MBOX_REPLY_MS       1000
#define MBOX_FAST_SPINS     20000   /* spin briefly before sleeping */

/* Access pattern as dwc2_rd/dwc2_wr (include/dwc2_regs.h). */
static inline ULONG mbox_rd(APTR mbox, ULONG off)
{
    ULONG v = *(volatile ULONG *)((UBYTE *)mbox + off);

    __asm__ volatile ("move.l %0,%0" : "+d"(v) : : "cc");
    return __builtin_bswap32(v);
}

static inline void mbox_wr(APTR mbox, ULONG off, ULONG val)
{
    *(volatile ULONG *)((UBYTE *)mbox + off) = __builtin_bswap32(val);
    __asm__ volatile ("nop" : : : "memory");
}

static void put_le32(ULONG *buf, int index, ULONG val)
{
    buf[index] = __builtin_bswap32(val);
}

static ULONG get_le32(const ULONG *buf, int index)
{
    return __builtin_bswap32(buf[index]);
}

/* Wait until `bit` in the status register reaches the wanted state, spinning
 * briefly and then sleeping a millisecond at a time. Returns ms waited, or
 * MBOX_REPLY_MS on timeout. */
static ULONG mbox_wait_status(APTR mbox, ULONG bit, BOOL want_set,
                              dwc2_wait_fn wait, APTR ctx)
{
    ULONG ms, spins;

    for (ms = 0; ms < MBOX_REPLY_MS; ms++) {
        for (spins = 0; spins < MBOX_FAST_SPINS; spins++) {
            BOOL set = (mbox_rd(mbox, MBOX_OFF_STATUS) & bit) ? TRUE : FALSE;
            if (set == want_set)
                return ms;
        }
        wait(ctx, 1);
    }
    return MBOX_REPLY_MS;
}

/*
 * One property-channel round trip on `buf` (already filled, `len` bytes).
 * Returns TRUE if the firmware answered this buffer.
 */
static BOOL mbox_call(struct ExecBase *SysBase, APTR mbox, ULONG *buf, ULONG len,
                      dwc2_wait_fn wait, APTR ctx)
{
    ULONG maplen = len;
    ULONG addr, word, ms, foreign = 0;
    APTR phys;
    BOOL ok = FALSE;

    phys = CachePreDMA(buf, &maplen, 0);

    /*
     * The firmware accepts a plain CPU address here; CachePreDMA is needed
     * only for cache maintenance, and on this platform returns the buffer's
     * own address anyway. Both are logged so any difference between them is
     * visible rather than assumed.
     */
    addr = (ULONG)buf;
    word = (addr & ~0x0FUL) | MBOX_CHAN_PROPERTY;
    DBGF("mbox: buf=%08lx CachePreDMA=%08lx map=%lu\n",
         addr, (ULONG)phys, maplen);

    if (mbox_wait_status(mbox, MBOX_FULL, FALSE, wait, ctx) >= MBOX_REPLY_MS) {
        DBGF("mbox: write side stayed FULL for %ldms\n", (LONG)MBOX_REPLY_MS);
        goto out;
    }

    mbox_wr(mbox, MBOX_OFF_WRITE, word);

    for (ms = 0; ms < MBOX_REPLY_MS; ) {
        ULONG waited = mbox_wait_status(mbox, MBOX_EMPTY, FALSE, wait, ctx);
        ULONG reply;

        ms += waited;
        if (waited >= MBOX_REPLY_MS)
            break;

        reply = mbox_rd(mbox, MBOX_OFF_READ);
        if (reply == word) {
            DBGF("mbox: reply after ~%lums\n", ms);
            ok = TRUE;
            break;
        }

        /* Not ours. Another driver's reply has now been consumed and it will
         * not get it back - unavoidable without a shared lock, but worth
         * knowing about if it ever happens. */
        foreign++;
        DBGF("mbox: foreign reply %08lx (expected %08lx)\n", reply, word);
    }

    if (!ok)
        DBGF("mbox: no reply for %08lx within %ldms (%lu foreign)\n",
             word, (LONG)MBOX_REPLY_MS, foreign);

out:
    maplen = len;
    CachePostDMA(buf, &maplen, 0);
    return ok;
}

/* Fill a one-tag power message: GET or SET for the USB HCD. */
static void build_power_msg(ULONG *buf, ULONG tag, ULONG state)
{
    put_le32(buf, 0, 8 * 4);            /* total size          */
    put_le32(buf, 1, PROP_REQUEST);
    put_le32(buf, 2, tag);
    put_le32(buf, 3, 8);                /* value buffer size   */
    put_le32(buf, 4, 0);                /* request             */
    put_le32(buf, 5, POWER_DEV_USB_HCD);
    put_le32(buf, 6, state);
    put_le32(buf, 7, PROP_END);
}

/*
 * Ask the firmware to power up the USB host controller, checking first
 * whether it is already on. `buf` must be 64-byte aligned (one cache line) and
 * DMA-reachable. Returns TRUE if the block is powered afterwards.
 */
BOOL dwc2_mbox_power_on_usb(struct ExecBase *SysBase, APTR mbox, ULONG *buf,
                            dwc2_wait_fn wait, APTR ctx)
{
    ULONG state;

    /* Read-only first: learn whether the mailbox works at all, and whether
     * USB is already powered, before changing anything. */
    build_power_msg(buf, PROP_TAG_GET_POWER, 0);
    if (!mbox_call(SysBase, mbox, buf, 8 * 4, wait, ctx)) {
        DBGF("dwc2usb: GET_POWER got no reply\n");
        return FALSE;
    }

    state = get_le32(buf, 6);
    DBGF("dwc2usb: GET_POWER resp=%08lx state=%08lx\n", get_le32(buf, 1), state);

    if (state & POWER_STATE_NODEV) {
        DBGF("dwc2usb: firmware says USB HCD does not exist\n");
        return FALSE;
    }

    if (state & POWER_STATE_ON) {
        DBGF("dwc2usb: USB already powered\n");
        return TRUE;
    }

    build_power_msg(buf, PROP_TAG_SET_POWER, POWER_STATE_ON | POWER_STATE_WAIT);
    if (!mbox_call(SysBase, mbox, buf, 8 * 4, wait, ctx)) {
        DBGF("dwc2usb: SET_POWER got no reply\n");
        return FALSE;
    }

    state = get_le32(buf, 6);
    DBGF("dwc2usb: SET_POWER resp=%08lx state=%08lx\n", get_le32(buf, 1), state);

    if (get_le32(buf, 1) != PROP_RESP_SUCCESS)
        return FALSE;

    return (state & POWER_STATE_ON) ? TRUE : FALSE;
}
