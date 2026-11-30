/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * dwc2_regs.h - Synopsys DWC2 register map as implemented on BCM2837.
 *
 * ENDIANNESS: the BCM peripherals are little-endian and the 68k is big-endian,
 * so every register access byte-swaps. A raw move.l to these addresses reads
 * or writes a scrambled value. All access goes through dwc2_rd/dwc2_wr.
 */

#ifndef DWC2USB_REGS_H
#define DWC2USB_REGS_H

#include <exec/types.h>

/* ---- Global registers ---- */
#define GOTGCTL         0x000
#define GOTGINT         0x004
#define GAHBCFG         0x008
#define GUSBCFG         0x00C
#define GRSTCTL         0x010
#define GINTSTS         0x014
#define GINTMSK         0x018
#define GRXSTSR         0x01C
#define GRXSTSP         0x020
#define GRXFSIZ         0x024
#define GNPTXFSIZ       0x028
#define GNPTXSTS        0x02C
#define GSNPSID         0x040
#define GHWCFG1         0x044
#define GHWCFG2         0x048
#define GHWCFG3         0x04C
#define GHWCFG4         0x050
#define HPTXFSIZ        0x100

/* ---- Host registers ---- */
#define HCFG            0x400
#define HFIR            0x404
#define HFNUM           0x408
#define HPTXSTS         0x410
#define HAINT           0x414
#define HAINTMSK        0x418
#define HPRT0           0x440

/* ---- Per-channel registers: HC_BASE + n * HC_STRIDE ---- */
#define HC_BASE         0x500
#define HC_STRIDE       0x20
#define HCCHAR          0x00
#define HCSPLT          0x04
#define HCINT           0x08
#define HCINTMSK        0x0C
#define HCTSIZ          0x10
#define HCDMA           0x14

#define HC_REG(n, r)    (HC_BASE + (n) * HC_STRIDE + (r))

#define PCGCCTL         0xE00

/* ---- GAHBCFG ---- */
#define GAHBCFG_GLBL_INTR_EN    0x00000001
#define GAHBCFG_DMA_EN          0x00000020
#define GAHBCFG_WAIT_AXI        0x00000010

/* ---- GRSTCTL ---- */
#define GRSTCTL_CSFTRST         0x00000001
#define GRSTCTL_RXFFLSH         0x00000010
#define GRSTCTL_TXFFLSH         0x00000020
#define GRSTCTL_TXFNUM_ALL      0x00000400
#define GRSTCTL_AHBIDLE         0x80000000

/* ---- GUSBCFG ---- */
#define GUSBCFG_ULPI_EXT_VBUS   0x00040000
#define GUSBCFG_TERM_SEL_DL     0x00400000
#define GUSBCFG_SRP_CAP         0x00000100
#define GUSBCFG_HNP_CAP         0x00000200

/* ---- HCFG ---- */
#define HCFG_FSLSPCLKSEL_MASK   0x00000003
#define HCFG_FSLSPCLKSEL_30_60  0x00000000
#define HCFG_FSLSPCLKSEL_48     0x00000001
#define HCFG_FSLSSUPP           0x00000004

/*
 * ---- HPRT0 ----
 *
 * This register is a minefield: PORT_ENA is write-1-to-DISABLE, and CONNDET,
 * ENACHG and OVRCHG are write-1-to-clear. A naive read-modify-write therefore
 * disables the port and eats pending change bits. Always mask through
 * HPRT_SAFE_MASK (or HPRT_SAFE_NORST, which additionally holds reset off)
 * before writing.
 */
#define HPRT_CONN               0x00000001
#define HPRT_CONNDET            0x00000002
#define HPRT_ENA                0x00000004
#define HPRT_ENACHG             0x00000008
#define HPRT_OVRCUR             0x00000010
#define HPRT_OVRCHG             0x00000020
#define HPRT_RES                0x00000040
#define HPRT_SUSP               0x00000080
#define HPRT_RST                0x00000100
#define HPRT_LNSTS_MASK         0x00000C00  /* line state: bit 10 D+, bit 11 D- */
#define HPRT_PWR                0x00001000
#define HPRT_SPD_MASK           0x00060000
#define HPRT_SPD_HIGH           0x00000000
#define HPRT_SPD_FULL           0x00020000
#define HPRT_SPD_LOW            0x00040000

#define HPRT_SAFE_MASK          0xFFFFFFD1UL
#define HPRT_SAFE_NORST         0xFFFFFED1UL

/* ---- HCCHAR ---- */
#define HCCHAR_MPS_MASK         0x000007FF
#define HCCHAR_EPNUM_SHIFT      11
#define HCCHAR_EPDIR_IN         0x00008000
#define HCCHAR_LSDEV            0x00020000
#define HCCHAR_EPTYPE_CTRL      0x00000000
#define HCCHAR_EPTYPE_ISO       0x00040000
#define HCCHAR_EPTYPE_BULK      0x00080000
#define HCCHAR_EPTYPE_INTR      0x000C0000
#define HCCHAR_MULTICNT_SHIFT   20
#define HCCHAR_MULTICNT_1       0x00100000
#define HCCHAR_MULTICNT_3       0x00300000
#define HCCHAR_MULTICNT_MASK    0x00300000
#define HCCHAR_DEVADDR_SHIFT    22
#define HCCHAR_ODDFRM           0x20000000
#define HCCHAR_CHDIS            0x40000000
#define HCCHAR_CHENA            0x80000000

/* ---- HCSPLT ---- */
#define HCSPLT_PRTADDR_MASK     0x0000007F
#define HCSPLT_HUBADDR_SHIFT    7
#define HCSPLT_XACTPOS_MID      0x00000000
#define HCSPLT_XACTPOS_END      0x00004000
#define HCSPLT_XACTPOS_BEGIN    0x00008000
#define HCSPLT_XACTPOS_ALL      0x0000C000
#define HCSPLT_COMPSPLT         0x00010000
#define HCSPLT_SPLTENA          0x80000000

/* ---- HCINT / HCINTMSK ---- */
#define HCINT_XFERCOMP          0x00000001
#define HCINT_CHHLTD            0x00000002
#define HCINT_AHBERR            0x00000004
#define HCINT_STALL             0x00000008
#define HCINT_NAK               0x00000010
#define HCINT_ACK               0x00000020
#define HCINT_NYET              0x00000040
#define HCINT_XACTERR           0x00000080
#define HCINT_BBLERR            0x00000100
#define HCINT_FRMOVRUN          0x00000200
#define HCINT_DATATGLERR        0x00000400
#define HCINT_ERROR_MASK        0x0000078C

/* ---- HCTSIZ ---- */
#define HCTSIZ_XFERSIZE_MASK    0x0007FFFF
#define HCTSIZ_PKTCNT_SHIFT     19
#define HCTSIZ_PKTCNT_MASK      0x1FF80000
#define HCTSIZ_PID_MASK         0x60000000
#define HCTSIZ_PID_DATA0        0x00000000
#define HCTSIZ_PID_DATA2        0x20000000
#define HCTSIZ_PID_DATA1        0x40000000
#define HCTSIZ_PID_SETUP        0x60000000

/* ---- GINTSTS ---- */
#define GINTSTS_SOF             0x00000008  /* start of (micro)frame */
#define GINTSTS_PRTINT          0x01000000
#define GINTSTS_HCHINT          0x02000000
#define GINTSTS_DISCONNINT      0x20000000

/* ---- HFNUM ---- */
#define HFNUM_FRNUM_MASK        0x0000FFFF
/*
 * What the frame counter actually COUNTS TO before wrapping: an 11-bit frame
 * number plus a 3-bit microframe. The register field is 16 bits wide, but it
 * never holds more than this - a parked counter reads 0x...3fff.
 *
 * Use this, not HFNUM_FRNUM_MASK, for any "has frame X been reached yet"
 * arithmetic. Comparing modulo 0xFFFF works until the counter wraps at
 * 0x3FFF, at which point the difference looks enormous and "not yet" becomes
 * permanent - which stalled an isochronous stream and hung the player.
 */
#define HFNUM_FRNUM_WRAP        0x00003FFF
/* Bits 31:16: PHY clocks left in the current (micro)frame (60MHz UTMI). */
#define HFNUM_FRREM_SHIFT       16

/*
 * Microframes from `then` to `now`, both HFNUM frame numbers masked with
 * HFNUM_FRNUM_WRAP. The counter can also read a microframe or so LOWER than
 * a moment before (seen as "armed -3 uf ago"), and plain modular
 * subtraction turns that into ~16380 - a healthy split abandoned as hopelessly
 * late. A difference of more than half the range therefore counts as 0.
 * Never the only bound on a loop: a stopped counter reads 0 here for ever.
 */
static inline unsigned long dwc2_uf_since(unsigned long now, unsigned long then)
{
    unsigned long d = (now - then) & HFNUM_FRNUM_WRAP;

    return (d > (HFNUM_FRNUM_WRAP >> 1)) ? 0 : d;
}

/* ------------------------------------------------------------------ */
/* Accessors. Byte-swapping is not optional; see the note at the top.  */
/* ------------------------------------------------------------------ */

/*
 * Peripheral access pattern from Michal Schulz (Emu68), passed on by flype
 * with his arm-intc.library work: the Emu68 JIT can merge two moves that
 * follow each other into one ARM access, so every register access is followed
 * by an instruction that keeps it apart. After a read, move.l Dn,Dn (changes
 * nothing, costs nothing measurable); after a write, a nop, which under Emu68
 * is also a full barrier (the write has reached the device before what
 * follows). Used by every MMIO accessor in the driver: dwc2_rd/wr, mbox_rd/wr
 * (src/mailbox.c) and get_time() (third_party/emu68-common/shim/timing.h).
 */
static inline ULONG dwc2_rd(APTR base, ULONG off)
{
    ULONG v = *(volatile ULONG *)((UBYTE *)base + off);

    __asm__ volatile ("move.l %0,%0" : "+d"(v) : : "cc");
    return __builtin_bswap32(v);
}

static inline void dwc2_wr(APTR base, ULONG off, ULONG val)
{
    *(volatile ULONG *)((UBYTE *)base + off) = __builtin_bswap32(val);
    __asm__ volatile ("nop" : : : "memory");
}

/* Read HPRT0 with the write-1-to-clear and write-1-to-disable bits removed,
 * ready to be OR'd with whatever is actually intended and written back. */
static inline ULONG dwc2_hprt_safe(APTR base)
{
    return dwc2_rd(base, HPRT0) & HPRT_SAFE_MASK;
}

#endif /* DWC2USB_REGS_H */
