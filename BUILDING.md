# Building dwc2usb.device

dwc2usb.device is a Poseidon/Neptune USB host controller driver (HCD) for the
Synopsys DWC2 USB core in the Raspberry Pi 3 family (Pi 3B, 3B+, 3A+,
Zero 2 W) and the Pi 5 / CM5, running AmigaOS under PiStorm with Emu68. One
binary works on all of them, both loaded from `DEVS:USBHardware` and placed in
a Kickstart ROM.

This file is for people who want to build it or read the code. To install and
use the driver, see [README.md](README.md).


## Toolchain

bebbo's amiga-gcc (`m68k-amigaos-gcc`, GCC 6.5) with the AmigaOS NDK headers
it installs, in `/opt/amiga`. On Windows it runs under WSL. Nothing else is
needed: the driver is built with `-nostdlib` and supplies the few runtime
helpers it uses itself.


## Building

```sh
make               # build/dwc2usb.device and build/Dwc2Diag
make device        # the driver only
make tools         # Dwc2Diag only
make clean
```

Checks, run on every release build:

```sh
make romcheck      # ROMTag safety stub at offset 0; no .data, no .bss (ROM-able)
make fpucheck      # no FPU instructions (see "No floating point" below)
make mulcheck      # no MULU.L/MULS.L pattern that Emu68 before 1.1 gets wrong
```

`make device DBG=1` also writes the driver log to `RawPutChar`, for capture
under an emulator. The driver always keeps its log in RAM, where
`Dwc2Diag dwc2usb.device LOG` reads it back, so no serial cable is needed on
real hardware.

Other switches are listed at the top of the `Makefile`. They exist for testing
and comparison only; release builds use none of them. `FORCEOP=1` in
particular makes the driver claim a working bus with no controller, for
testing the Poseidon interface under an emulator, and must never be used on
real hardware.


## Layout

- `src/` - the driver. `device.c` must be linked first: its ROMTag safety stub
  has to sit at offset 0.
- `include/` - driver headers, the DWC2 register map (`dwc2_regs.h`) and the
  Poseidon HCD interface (`usbhw.h`, written from the autodocs).
- `third_party/emu68-common/` - the reset guard from emu68-common, unmodified,
  under its own licence (`MPL-2.0 OR GPL-2.0+`), plus dwc2usb's own small
  shims for the headers it includes.
- `tools/dwc2diag.c` - Dwc2Diag, the diagnostic tool shipped with the driver.
- `tools/Dwc2Report` (+ `.info`) - the AmigaDOS script that collects a problem
  report.
- `tools/romcheck.sh`, `tools/mulcheck.awk` - the build checks above.


## Notes for reading the code

- **No floating point.** Nothing in the driver needs it, and FPU code in the
  interrupt server would corrupt the interrupted program's FPU registers
  (Exec does not save them for interrupts). Everything is built with
  `-msoft-float`, and `fpucheck` fails on any FPU instruction.
- **ROM-able.** The driver has no writable globals: all state lives in the
  device base or the unit, and `romcheck` fails on any `.data` or `.bss`. It is
  `RTF_COLDSTART` at priority -42, so a ROM copy is set up before
  `poseidon.library`; the controller starts at the first open, the reset guard
  is installed there too, and a ROM copy never expunges. See the ROM-ABLE note
  at `struct DWC2Device` in `include/dwc2usb.h`.
- **Registers are little-endian.** Every DWC2 register access goes through
  `dwc2_rd`/`dwc2_wr`, which byte-swap; never touch the registers directly.
- **One unit task does all the work.** `BeginIO` only queues requests; the
  task in `src/task.c` runs the transfer engines (`xfer_ctrl.c`,
  `xfer_bulk.c`, `xfer_intr.c`, `xfer_iso.c`, `split.c`). The interrupt server
  in `src/irq.c` wakes it and dispatches isochronous packets at start of frame.
- **Every loop that waits on hardware is bounded by time and by a count.** The
  USB frame counter stops when the port goes away, so a loop bounded by it
  alone would never end.


## Licence

Mozilla Public License 2.0 - see [LICENSE](LICENSE). The vendored
emu68-common files keep their own licence, stated in each file.


## Thanks

- flype: the ROM-able design, and the register access pattern from Michal
  Schulz (Emu68). His arm-intc.library:
  https://github.com/flype44/arm-intc.library
- Rondoval: emu68-common, whose reset guard this driver uses.
- Michal Schulz: Emu68 and devicetree.resource.
