/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/* dwc2usb shim for emu68-common's memory.h: reset_guard.c needs memset only,
 * which src/device.c supplies under -nostdlib. */
#ifndef DWC2_SHIM_MEMORY_H
#define DWC2_SHIM_MEMORY_H
void *memset(void *dst, int c, unsigned long n);
#endif
