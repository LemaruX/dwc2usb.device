# SPDX-License-Identifier: MPL-2.0
# Copyright (c) 2026 Leigh "Lemaru" Russ
#
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
# mulcheck.awk - `make mulcheck`: guard against an Emu68 JIT bug.
#
# Emu68 before 1.1 translates MULU.L/MULS.L with a 64-bit ARM multiply
# (umull/smull) into the register that receives the low 32 bits, and leaves
# the UPPER half of that ARM register holding the high part of the product.
# Everything that only reads the low 32 bits is unaffected, but a right shift
# or rotate of that register afterwards can bring the stale upper bits down
# (reported by flype; fixed in Emu68 1.1). Most users still run Emu68 1.0.7.
#
# The dirty register is the destination of the 32-bit form (`mulu.l <ea>,Dl`)
# and the LOW register of the 64-bit form (`mulu.l <ea>,Dh,Dl` in objdump's
# spelling). The high register of the 64-bit form is written by a clean
# 64-bit shift and is safe - that is what GCC's divide-by-constant uses.
#
# For each multiply this follows the dirty register through the rest of its
# basic block (up to 24 instructions; a label, branch, jump or return ends the
# block). It FAILS if a right shift or rotate of that register comes before a
# full 32-bit overwrite of it (move.l/moveq/clr.l to the register, or another
# multiply into it). Conservative: an indirect path it cannot follow is not
# checked, so the window covers straight-line code only.
#
# Input: m68k-amigaos-objdump -d output. Exit status 1 on a finding.

function last_operand(ops,    n, a) {
    n = split(ops, a, ",")
    return a[n]
}

function report(why) {
    printf "FAIL: %s: %s\n      %s: %s  (%s)\n", mul_addr, mul_text, addr, text, why
    bad++
}

BEGIN { bad = 0; muls = 0; dirty = "" }

# A label line ("000011cc <_name>:") starts a new block.
/^[0-9a-f]+ <.*>:$/ { dirty = ""; next }

{
    if (split($0, f, "\t") < 3)
        next
    addr = f[1]; gsub(/[ :]/, "", addr)
    text = f[3]; sub(/[ \t]+$/, "", text)
    op = text; sub(/[ \t].*$/, "", op)
    ops = text; sub(/^[^ \t]+[ \t]*/, "", ops)
    dst = last_operand(ops)

    if (dirty != "") {
        steps++
        if (op ~ /^(lsr|asr|ror|roxr)/ && dst == dirty)
            report("right shift/rotate of the register a 32-bit multiply left dirty")
        if (op ~ /^(b[a-z]+|db[a-z]+|jmp|jsr|rts|rte|rtd|rtr)(\.[bwls])?$/ || steps >= 24)
            dirty = ""
        else if (dst == dirty && (op ~ /^(move\.l|moveq|movel|clr\.l)$/))
            dirty = ""
    }

    if (op ~ /^mul[us]\.l$/) {
        muls++
        mul_addr = addr; mul_text = text
        dirty = dst          # 32-bit form: Dl; 64-bit form (<ea>,Dh,Dl): Dl as well
        steps = 0
    }
}

END {
    if (bad) {
        printf "mulcheck: %d finding(s) in %d 32-bit multiplies\n", bad, muls
        exit 1
    }
    printf "ok:   %d 32-bit multiplies, none followed by a right shift of its dirty register\n", muls
}
