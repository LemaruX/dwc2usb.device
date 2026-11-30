#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
# Copyright (c) 2026 Leigh "Lemaru" Russ
#
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
# romcheck.sh OBJDUMP BINARY - `make romcheck`: the driver must be ROM-able.
# A Kickstart ROM is read-only, so the module may have no writable section:
# fails if .data or .bss is present with a non-zero size.
objdump="$1"
bin="$2"
bad=0
for sec in .data .bss; do
    size=$("$objdump" -h "$bin" | awk -v s="$sec" '$2 == s { print $3 }')
    if [ -n "$size" ] && [ "$((0x$size))" -ne 0 ]; then
        echo "FAIL: $bin has $sec of 0x$size bytes - a ROM-able driver needs none"
        bad=1
    fi
done
[ "$bad" -eq 0 ] && echo "ok:   $bin has no .data and no .bss (ROM-able)"
exit "$bad"
