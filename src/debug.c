/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/*
 * debug.c - logging with no console.
 *
 * The PiStorm target has no serial we can read, so the log is always kept in
 * a RAM buffer that Dwc2Diag can read back (DWC2CMD_GETLOG). When built with
 * DBG=1 it is *additionally* written to RawPutChar, which an emulator can
 * capture.
 *
 * The log has two parts. The HEAD keeps the earliest output and is never
 * overwritten: bring-up happens once, at the start, and must survive. After
 * it fills, output goes to a RING that keeps the most recent bytes, because
 * what matters then is whatever just went wrong. Bytes the ring overwrites
 * are counted, so a gap is always marked rather than silently spliced.
 */

#include <exec/types.h>
#include <exec/execbase.h>
#include <proto/exec.h>
#include <stdarg.h>

#include "dwc2usb.h"

/* The log lives in the device base (struct Dwc2Log): see the ROM-ABLE note
 * at struct DWC2Device. Logging has no context to be given, so dwc2_log()
 * finds it by the name of its public semaphore. Never on the interrupt path. */

#ifdef DWC2_DEBUG
/* RawPutChar is exec LVO -516. The NDK declares no prototype for it, so it is
 * called through the jump table by hand rather than inventing a declaration
 * the linker cannot match. */
static void raw_putchar(struct ExecBase *SysBase, UBYTE c)
{
    register struct ExecBase *base asm("a6") = SysBase;
    register ULONG ch asm("d0") = (ULONG)c;

    asm volatile ("jsr -516(%%a6)"
                  : "+r"(ch)
                  : "r"(base)
                  : "d1", "a0", "a1", "cc", "memory");
}
#endif

/*
 * RawDoFmt's output hook: character in d0, putChData in a3 - here the log
 * itself (RawDoFmt hands a3 back unchanged on every call as long as the hook
 * leaves it alone). The stream is NUL-terminated and that NUL must not be
 * stored.
 */
static void __attribute__((used))
log_putch(UBYTE c asm("d0"), struct Dwc2Log *lg asm("a3"))
{
    if (!c)
        return;

#ifdef DWC2_DEBUG
    raw_putchar(lg->sysbase, c);
#endif

    if (lg->head_len < DWC2_LOG_HEAD) {
        lg->head[lg->head_len++] = c;
        return;
    }

    if (lg->ring_wrapped)
        lg->dropped++;
    lg->ring[lg->ring_pos++] = c;
    if (lg->ring_pos == DWC2_LOG_RING) {
        lg->ring_pos = 0;
        lg->ring_wrapped = TRUE;
    }
}

/* Append up to `n` bytes to dst[*pos], stopping at `max`. */
static void put_bytes(UBYTE *dst, ULONG *pos, ULONG max, const UBYTE *src,
                      ULONG n)
{
    if (*pos >= max)
        return;
    if (n > max - *pos)
        n = max - *pos;
    memcpy(dst + *pos, src, n);
    *pos += n;
}

/* Decimal, for the gap marker; RawDoFmt is not reentrant into our own hook. */
static ULONG fmt_ulong(UBYTE *out, ULONG v)
{
    UBYTE tmp[10];
    ULONG n = 0, i;

    do {
        tmp[n++] = (UBYTE)('0' + v % 10);
        v /= 10;
    } while (v && n < sizeof(tmp));
    for (i = 0; i < n; i++)
        out[i] = tmp[n - 1 - i];
    return n;
}

/* At device init (SysBase in the base already): make the log findable. */
void dwc2_log_init(struct DWC2Device *dd)
{
    struct ExecBase *SysBase = dd->dd_SysBase;
    struct Dwc2Log *lg = &dd->dd_Log;

    lg->sysbase    = SysBase;
    lg->line_start = TRUE;
    lg->sem.ss_Link.ln_Name = (char *)DWC2_LOG_SEMNAME;
    lg->sem.ss_Link.ln_Pri  = 0;
    AddSemaphore(&lg->sem);         /* initialises it too */
}

/* At expunge, before the base is freed. */
void dwc2_log_exit(struct DWC2Device *dd)
{
    struct ExecBase *SysBase = dd->dd_SysBase;

    RemSemaphore(&dd->dd_Log.sem);
}

/* SysBase for the two context-free entry points below: one read of address 4
 * per call (chip RAM, ~2us under PiStorm) - fine off the hot paths. */
static inline struct ExecBase *log_sysbase(void)
{
    return *(struct ExecBase **)4UL;
}

#ifdef DWC2_LOG_TIME
#include "timing.h"
/* TEST ONLY (`make device LOGTIME=1`): every log call that starts a line is
 * prefixed with milliseconds from the Pi's free-running system timer, to time
 * a teardown stage by stage. Pi only - the address does not exist on WinUAE. */
#endif

void dwc2_log(const char *fmt, ...)
{
    struct ExecBase *SysBase = log_sysbase();
    struct Dwc2Log *lg;
    va_list args;

    /* Logging is not reentrant; a device can be opened from several tasks, so
     * keep the buffer index consistent. Forbid is cheap and this is not on any
     * hot path. FindSemaphore needs it too. */
    Forbid();
    lg = (struct Dwc2Log *)FindSemaphore((CONST_STRPTR)DWC2_LOG_SEMNAME);
    if (!lg) {
        Permit();
        return;
    }
#ifdef DWC2_LOG_TIME
    if (lg->line_start) {
        UBYTE t[12];
        ULONG n = fmt_ulong(t, get_time() / 1000), i;

        log_putch('@', lg);
        for (i = 0; i < n; i++)
            log_putch(t[i], lg);
        log_putch(' ', lg);
    }
    {
        const char *e = fmt;

        while (*e)
            e++;
        lg->line_start = (e > fmt && e[-1] == '\n');
    }
#endif
    va_start(args, fmt);
    RawDoFmt((CONST_STRPTR)fmt, args, (void (*)())log_putch, lg);
    va_end(args);
    Permit();
}

/*
 * Copy the log out for Dwc2Diag: the head, a marker if the ring has lost
 * anything, then the ring from oldest to newest. Returns the number of bytes
 * written, always NUL-terminated.
 */
ULONG dwc2_log_fetch(UBYTE *dst, ULONG max)
{
    static const UBYTE gap1[] = "\n...... ";
    static const UBYTE gap2[] = " bytes overwritten ......\n";
    struct ExecBase *SysBase = log_sysbase();
    struct Dwc2Log *lg;
    UBYTE num[10];
    ULONG pos = 0, lim;

    if (!dst || max == 0)
        return 0;
    lim = max - 1;

    Forbid();
    lg = (struct Dwc2Log *)FindSemaphore((CONST_STRPTR)DWC2_LOG_SEMNAME);
    if (lg) {
        put_bytes(dst, &pos, lim, lg->head, lg->head_len);

        if (lg->ring_wrapped) {
            put_bytes(dst, &pos, lim, gap1, sizeof(gap1) - 1);
            put_bytes(dst, &pos, lim, num, fmt_ulong(num, lg->dropped));
            put_bytes(dst, &pos, lim, gap2, sizeof(gap2) - 1);
            put_bytes(dst, &pos, lim, lg->ring + lg->ring_pos,
                      DWC2_LOG_RING - lg->ring_pos);
        }
        put_bytes(dst, &pos, lim, lg->ring, lg->ring_pos);
    }
    dst[pos] = '\0';

    Permit();

    return pos;
}
