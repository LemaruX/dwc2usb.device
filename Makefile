# SPDX-License-Identifier: MPL-2.0
# Copyright (c) 2026 Leigh "Lemaru" Russ
#
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
# dwc2usb.device - Poseidon USB host controller driver for the DWC2 core on
# Raspberry Pi 3 / Pi Zero 2 W under PiStorm/Emu68.
#
# Toolchain: bebbo's amiga-gcc (m68k-amigaos-gcc) in /opt/amiga.
#
#   make device           build/dwc2usb.device (disk and Kickstart ROM alike)
#   make device DBG=1     + serial trace via RawDoFmt/RawPutChar
#   make romcheck         ROMTag stub at offset 0, no .data and no .bss
#   make fpucheck         no FPU instructions in anything built
#   make mulcheck         no Emu68 <1.1 MULU.L/MULS.L hazard
#   make tools            the diagnostic and test tools (tools/*.c), if present
#   make srczip           the source package, from the committed tree
#   make clean

CC     := /opt/amiga/bin/m68k-amigaos-gcc
NM     := /opt/amiga/bin/m68k-amigaos-nm
BUILD  := build
SRC    := src
TOOLS  := tools

VERSION  := 0
REVISION := 13
DATE     := $(shell date +%d.%m.%Y)
# Build time goes into the id string, so two builds from one day can be told
# apart (a new binary only loads once the old one has been unloaded).
BUILDTIME := $(shell date +%H%M)

# include/ carries our own headers plus the Poseidon HCD ABI, which the NDK
# does not ship.
INCLUDE := -Iinclude -I$(SRC) -Ithird_party/emu68-common -Ithird_party/emu68-common/shim

# -m68040: Emu68 is the only target, so there is no reason to cap lower.
# -msoft-float: this driver does no floating point at all, and soft-float
# removes any chance of the compiler emitting FPU instructions in code that
# may run in contexts where the FPU frame is not ours to disturb.
# -nostdlib/-nostartfiles: hand-rolled Resident/auto-init, no libnix devinit.o
# (see src/device.c).
#
# ROM-ABLE: no writable globals at all - see the note at struct
# DWC2Device in include/dwc2usb.h. __NOLIBBASE__ removes the proto headers'
# global SysBase/TimerBase declarations, so a function that calls Exec without
# loading a local SysBase from the device base or unit does not compile. (The
# vendored emu68-common reset guard reads address 4 through its own
# EXEC_BASE_NAME; it only runs when installing, removing and at a reset.)
DEV_CFLAGS := -nostdlib -nostartfiles -O2 -Wall -Wextra -Werror \
              -fomit-frame-pointer -m68040 -msoft-float $(INCLUDE) \
              -D__NOLIBBASE__= \
              -DDEVICE_VERSION=$(VERSION) -DDEVICE_REVISION=$(REVISION) \
              -DDEVICE_DATE=\"$(DATE)\" -DDEVICE_BUILD=\"$(BUILDTIME)\"

ifdef DBG
DEV_CFLAGS += -DDWC2_DEBUG
endif

# FORCEOP=1 makes the driver claim the bus is operational even with no
# controller present, so Poseidon will enumerate the software root hub under
# an emulator such as WinUAE. EMULATOR TESTING ONLY - this asserts something
# untrue and must never be used for a build that goes near real hardware.
ifdef FORCEOP
DEV_CFLAGS += -DDWC2_FORCE_OPERATIONAL
endif

# SPLITNARROW=1: TEST ONLY - periodic complete-splits only at X+2..X+4, as the
# spec schedules them. Measured worse than the default wide window
# when audio shares the hub (see NYET_UFRAMES_PERIODIC in src/split.c).
ifdef SPLITNARROW
DEV_CFLAGS += -DDWC2_SPLIT_NARROW
endif
# PACERSTOP=1: TEST ONLY - the system-timer pacer stops after ~3000 ticks, to
# show the watchdog handing audio back to SOF. Never ship it.
ifdef PACERSTOP
DEV_CFLAGS += -DDWC2_PACER_STOP
endif
# SOFGAPLOG=1: TEST ONLY - log every lost start of frame with its time (Pi only).
ifdef SOFGAPLOG
DEV_CFLAGS += -DDWC2_SOF_GAPLOG
endif
# HWDUMP=1: TEST ONLY - log the controller's state (channels, request queues)
# at each root-port disconnect, port reset and failed SETUP. Never ship it.
ifdef HWDUMP
DEV_CFLAGS += -DDWC2_HW_DUMP
endif
# LOGTIME=1: TEST ONLY - millisecond timestamps on driver log lines (Pi only).
ifdef LOGTIME
DEV_CFLAGS += -DDWC2_LOG_TIME
endif
# NOFRAMEWAKE=1: TEST ONLY - sleep in whole milliseconds before a split batch
# instead of aiming the wake at a microframe, for A/B.
ifdef NOFRAMEWAKE
DEV_CFLAGS += -DDWC2_NO_FRAME_WAKE
endif
# RRSKIP=1: TEST ONLY - advance the interrupt scheduler's round-robin start
# after every request started (skipping the next slot), for A/B.
ifdef RRSKIP
DEV_CFLAGS += -DDWC2_RR_SKIP
endif
# CSONE=1: TEST ONLY - one split complete-split in flight at a time.
ifdef CSONE
DEV_CFLAGS += -DDWC2_CS_ONE_IN_FLIGHT
endif
# CLOCKSTART=n: TEST ONLY - start the driver's ms clock at n (e.g. 2147183647
# = 5 minutes before the signed half-way point, 4294667295 = 5 minutes before
# the 32-bit wrap), so a session crosses it. Never ship it.
ifdef CLOCKSTART
DEV_CFLAGS += -DDWC2_CLOCK_START=$(CLOCKSTART)UL
endif
# BULKSIZE=n: TEST ONLY - bulk chunk / bounce buffer size per channel (default
# 65536), for throughput A/B.
ifdef BULKSIZE
DEV_CFLAGS += -DDWC2_BULK_SIZE=$(BULKSIZE)
endif
# BULKCOPY=1: TEST ONLY - always copy OUT chunks through the bounce buffer
# for A/B against DMA straight from the caller.
ifdef BULKCOPY
DEV_CFLAGS += -DDWC2_BULK_ALWAYS_COPY
endif
# SPLITSERIAL=1: TEST ONLY - interrupt split polls one at a time instead of
# batched per pass (split.c dwc2_split_batch).
ifdef SPLITSERIAL
DEV_CFLAGS += -DDWC2_SPLIT_SERIAL
endif
# FORCEIV=n: TEST ONLY - poll every interrupt endpoint at most n ms apart, to
# recreate a heavy split load on a light setup. Never ship it.
ifdef FORCEIV
DEV_CFLAGS += -DDWC2_FORCE_IV=$(FORCEIV)
endif

# device.c MUST come first: its _start()/romtag has to land at text offset 0,
# and whatever is linked first is what runs if someone executes the file.
DEV_SRCS := $(SRC)/device.c $(SRC)/query.c $(SRC)/devtree.c $(SRC)/mailbox.c $(SRC)/unit.c $(SRC)/debug.c $(SRC)/task.c $(SRC)/roothub.c $(SRC)/dwc2_chan.c $(SRC)/xfer_ctrl.c $(SRC)/xfer_bulk.c $(SRC)/xfer_intr.c $(SRC)/xfer_iso.c $(SRC)/split.c $(SRC)/irq.c $(SRC)/dma.c third_party/emu68-common/reset_guard.c
DEV_BIN  := $(BUILD)/dwc2usb.device

# -noixemul selects libnix; do NOT also pass -mcrt=nix20 - they are two
# spellings of the same choice and giving both links ncrt0.o twice
# ("multiple definition of `start'").
TOOL_CFLAGS := -O2 -Wall -Wextra -m68020 -msoft-float -noixemul $(INCLUDE)
TOOL_BIN    := $(BUILD)/Dwc2Diag

# Where `make deploy` copies the build. Set it for your own machine either on
# the command line (make deploy DEPLOY_DIR=...) or in an untracked config.mk.
-include config.mk
DEPLOY_DIR ?= $(HOME)/AmigaTemp

OBJDUMP := /opt/amiga/bin/m68k-amigaos-objdump
HEADERS := $(wildcard include/*.h)

.PHONY: all device tools clean deploy romcheck fpucheck mulcheck srczip

all: device tools

device: $(DEV_BIN)
tools:  $(TOOL_BIN)

$(BUILD):
	mkdir -p $(BUILD)

$(DEV_BIN): $(DEV_SRCS) $(HEADERS) | $(BUILD)
	$(CC) $(DEV_CFLAGS) -o $@ $(DEV_SRCS)
	@echo "=== $@ ==="
	@ls -la $@

# The ROMTag safety stub must be the first thing in the text segment.
romcheck: $(DEV_BIN)
	@$(NM) -n $(DEV_BIN) | head -5
	@sh $(TOOLS)/romcheck.sh $(OBJDUMP) $(DEV_BIN)

# No binary built here may contain a single FPU instruction: nothing needs
# floating point, and FPU code in the interrupt server would corrupt the
# interrupted program's FPU registers (Exec does not save them for
# interrupts). -msoft-float should guarantee that; this proves it. Checks the mnemonic column only - matching the whole line would
# false-positive on hex encoding words such as ffae/fffc.
# Any mnemonic beginning with f is an FPU instruction (no integer 68k mnemonic
# starts with f), which also catches the 68040's single- and double-precision
# forms such as fsadd, fdadd, fdmul and fdmove.
# The tool binaries are checked when they have been built (`make tools`).
fpucheck: $(DEV_BIN)
	@for f in $(DEV_BIN) $(TOOL_BIN) $(TEST_BINS); do \
	    [ -f $$f ] || continue; \
	    n=$$($(OBJDUMP) -d $$f 2>/dev/null | awk -F'\t' 'NF>=3 {split($$3,a," "); print a[1]}' \
	        | grep -ciE '^f'); \
	    if [ "$$n" -ne 0 ]; then echo "FAIL: $$f contains $$n FPU instructions"; exit 1; fi; \
	    echo "ok:   $$f has no FPU instructions"; \
	done

# Emu68 before 1.1 leaves a 32-bit MULU.L/MULS.L's destination register with a
# stale upper half that a following right shift can bring down. Fails if the
# driver has that pattern. See tools/mulcheck.awk. Usage: make mulcheck
# (MULCHECK_BIN=<file> checks another binary, e.g. a planted test object).
MULCHECK_BIN ?= $(DEV_BIN)
mulcheck: $(MULCHECK_BIN)
	@$(OBJDUMP) -d $(MULCHECK_BIN) | awk -f $(TOOLS)/mulcheck.awk

$(TOOL_BIN): $(TOOLS)/dwc2diag.c $(HEADERS) | $(BUILD)
	$(CC) $(TOOL_CFLAGS) -o $@ $<
	@ls -la $@

# Developer test tools, kept outside the published source: built with
# `make testtools` when tools/testtools.mk is present.
-include $(TOOLS)/testtools.mk

deploy: device
	mkdir -p "$(DEPLOY_DIR)/DEVS/USBHardware"
	cp -f $(DEV_BIN) "$(DEPLOY_DIR)/DEVS/USBHardware/"
	@if [ -f $(TOOL_BIN) ]; then mkdir -p "$(DEPLOY_DIR)/C"; cp -f $(TOOL_BIN) "$(DEPLOY_DIR)/C/"; fi
	@echo "deployed to $(DEPLOY_DIR)"

# The source package, from the COMMITTED tree (git archive), as an allow-list:
# only these paths go in, so a new private file can never leak by being
# forgotten. Commit first; uncommitted edits are not included.
SRC_PKG_FILES := LICENSE BUILDING.md Makefile include src third_party \
                 tools/romcheck.sh tools/mulcheck.awk tools/dwc2diag.c \
                 tools/Dwc2Report tools/Dwc2Report.info
SRC_ZIP := $(BUILD)/dwc2usb-$(VERSION).$(REVISION)-source.zip
srczip: | $(BUILD)
	git archive --format=zip --prefix=dwc2usb-src/ -o $(SRC_ZIP) HEAD $(SRC_PKG_FILES)
	@ls -la $(SRC_ZIP)

clean:
	rm -rf $(BUILD)
