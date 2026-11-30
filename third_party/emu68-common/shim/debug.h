/*
 * SPDX-License-Identifier: MPL-2.0
 * Copyright (c) 2026 Leigh "Lemaru" Russ
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

/* dwc2usb shim for emu68-common's debug.h: reset_guard's diagnostics are
 * dropped (the driver keeps its own log). */
#ifndef DWC2_SHIM_DEBUG_H
#define DWC2_SHIM_DEBUG_H
#define Kprintf(...) ((void)0)
#endif
