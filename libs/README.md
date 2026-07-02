# libs/ — project-local libraries

The graphics core that used to live here (`packgfx`, `rm690b0`) grew into its own
library: **[NanoGFX](https://github.com/MoonFingerRF/NanoGFX)** — the 2 px/byte
PackCanvas with RLE fused into drawing, the PackRLE codec, PackFlush dirty-band
frame flushing, the dual-parity text blitter, and the RM690B0 split-polling QSPI
driver. NanoPFD consumes it as a normal Arduino library (`build.sh` stages a
sibling `../NanoGFX` checkout into the build's isolated sketchbook), and all
graphics optimizations land THERE now.

What remains here is NanoPFD-specific hardware glue:

## sy6970 — charger PMIC essentials

[`sy6970/SY6970.h`](sy6970/SY6970.h) — the three calls that matter on SY6970/BQ25896
boards: `disableWatchdog()` (else the panel rail resets every ~40 s), `enableBatteryADC()`,
`readVbat()`. I2C via a caller-supplied `TwoWire` — it shares the sensor/touch bus, so
all traffic must stay on the sensor task.
