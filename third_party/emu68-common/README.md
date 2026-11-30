# Vendored from emu68-common

`reset_guard.c` and `reset_guard.h` are copied UNMODIFIED from emu68-common
(`MPL-2.0 OR GPL-2.0+`, see `LICENSE` and the SPDX header in each file). They
remain under that licence; the rest of dwc2usb is not affected by it.

`shim/` holds dwc2usb's own minimal stand-ins for the three emu68-common headers
`reset_guard.c` includes (`memory.h`, `timing.h`, `debug.h`), so the rest of that
library does not have to be built. They are part of dwc2usb (MPL-2.0, see the
header in each file and `LICENSE` at the top of the source).

Update by copying the two files again from upstream; do not edit them here.
