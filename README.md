<div align="center">

# NanoPFD

**A pocket-sized glass cockpit — a Primary Flight Display + moving-map Navigation Display that runs on a single ESP32-S3 and a small Waveshare or LilyGO screen.**

<img src="docs/combined.svg" width="280" alt="NanoPFD combined PFD + ND display"/>

<p align="center">
  <a href="https://www.paypal.com/donate/?business=D7CRFDQZ8LNKA&amp;no_recurring=0&amp;item_name=Pay+for+my+silly+projects&amp;currency_code=USD">
    <img src="https://img.shields.io/badge/%E2%9D%A4%20Donate-Pay%20for%20my%20silly%20projects-0070BA?style=for-the-badge&amp;logo=paypal&amp;logoColor=white" alt="Donate with PayPal" height="42"/>
  </a>
</p>

<sub>NanoPFD is free &amp; open source. If it's useful or fun, <a href="https://www.paypal.com/donate/?business=D7CRFDQZ8LNKA&amp;no_recurring=0&amp;item_name=Pay+for+my+silly+projects&amp;currency_code=USD"><b>chip in via PayPal</b></a> to help fund more open hardware. 🙏</sub>

</div>

NanoPFD turns an inexpensive ESP32-S3 dev display and a handful of I²C sensors into a
self-contained **EFIS**: a real attitude indicator with airspeed and altitude tapes on top, and
a heading-up moving map of nearby airports, navaids and airspace below — all rendered from
scratch on the microcontroller at **30+ fps**, with the WiFi configurator and both Remote ID
receivers running at the same time. No PC or phone required.

> ⚠️ **Experimental / educational project.** NanoPFD is a hobby build, **not** a certified
> instrument. Do **not** rely on it for actual flight, navigation, or any safety-of-life use.

| Primary Flight Display | Navigation Display |
|:---:|:---:|
| <img src="docs/pfd.svg" width="380" alt="PFD"/> | <img src="docs/nd.svg" width="380" alt="ND"/> |

**Two form factors** — one combined panel, or a dual-screen build:

<table>
<tr>
<td align="center" width="34%"><img src="docs/combined.svg" width="190" alt="Single combined panel"/></td>
<td align="center" width="66%"><img src="docs/dual.svg" width="460" alt="Dual display"/></td>
</tr>
<tr>
<td align="center"><sub><b>Single panel</b> — BOARD_D <i>(recommended)</i> / BOARD_C<br/>PFD over ND on one screen</sub></td>
<td align="center"><sub><b>Dual display</b> — BOARD_A<br/>PFD + ND on two 1.69″ screens (or PFD only)</sub></td>
</tr>
</table>

---

## Hardware

Pick one display configuration in [`config.h`](config.h) (set exactly one of
`BOARD_A` / `BOARD_C` / `BOARD_D` to `1`). All three use an ESP32-S3 with **8 MB octal PSRAM +
16 MB flash** and the **same sensors**; only the screen(s) differ.

| Build | Display / MCU | Interface | Layout | Typical FPS |
|---|---|---|---|---|
| **BOARD_D** *(recommended)* | [LilyGO T4-S3](https://amzn.to/3T65cXc) — 2.41″ 450×600 AMOLED (RM690B0) | QSPI | PFD + ND on one panel | ≈33–35 |
| **BOARD_A** *(recommended — small builds)* | [Waveshare ESP32-S3-LCD-1.69](https://amzn.to/4g6EG9R) (MCU + PFD, 240×280 ST7789) **+** *(optional)* [Waveshare 1.69″ LCD Module](https://amzn.to/4gbLXVY) (ND) | dual SPI | Two screens (or **PFD only**) | PFD ≈38 / ND ≈14 |
| **BOARD_C** | [Waveshare ESP32-S3-Touch-LCD-2.8B](https://amzn.to/4f8DstD) — 480×640 IPS (ST7701S) | RGB-parallel | PFD + ND on one panel | ≈13 |

### Bill of materials

The sensors are identical on every build (all I²C / Qwiic, except the GPS, which is UART):

| Part | Role | Buy on Amazon |
|---|---|---|
| **GY-912** — ICM-20948 + BMP388 combo | IMU **and** barometer in one (recommended); auto-detected | [GY-912 10DOF](https://amzn.to/4wf9Ksz) |
| *(or)* **BNO085** 9-DOF IMU **+ BMP390** baro | attitude/heading + pressure altitude | [BNO085](https://amzn.to/4gcoOTd) · [BMP390](https://amzn.to/4vulCHk) |
| **MS4525DO** airspeed kit | airspeed tape — includes pitot tube, tubing & cable | [MS4525DO + pitot](https://amzn.to/4aYrErr) |
| **Matek SAM-M10Q** u-blox M10 GPS (UART) | map centre, ground speed/track, lat/lon | [SAM-M10Q](https://amzn.to/4vCDAHS) |
| Qwiic cables + jumper wire | I²C bus + GPS UART | [Qwiic kit](https://amzn.to/4oS9q0x) |

> 🔗 **Affiliate disclosure:** the links above are Amazon affiliate links — they cost you
> nothing extra and help fund the project. ❤️
>
> 💡 The IMU and barometer are **auto-detected at boot** (BNO085 → ICM-20948 → the boards'
> onboard QMI8658; BMP390 or the GY-912's BMP388). The QMI8658 has no magnetometer, so use a
> BNO085 or GY-912 for a live compass. If your mounting reads inverted/rotated, fix it in the
> portal (orientation flips + SET LEVEL) — no reflashing needed.

---

## Building & flashing

Requirements: [`arduino-cli`](https://arduino.github.io/arduino-cli/) + the Espressif ESP32
core **3.3.6** (3.3.7–3.3.10 break ESP32-S3 BLE — the Bluetooth Remote ID receiver won't start;
[arduino-esp32 #12357](https://github.com/espressif/arduino-esp32/issues/12357)). Octal PSRAM
must be enabled (`PSRAM=opi`).

```bash
# 1. ESP32 core (pinned)
arduino-cli core install esp32:esp32@3.3.6

# 2. Libraries
arduino-cli lib install "Adafruit BNO08x" "Adafruit BMP3XX Library" \
  "Adafruit GPS Library" "Adafruit GFX Library" "Adafruit BusIO" \
  "Adafruit Unified Sensor" "GFX Library for Arduino" \
  "SparkFun 9DoF IMU Breakout - ICM 20948 - Arduino Library"

# 3. NanoGFX — the graphics library — as a SIBLING checkout of this repo
git clone https://github.com/MoonFingerRF/NanoGFX ../NanoGFX

# 4. Pick your board in config.h (exactly one of BOARD_A / BOARD_C / BOARD_D = 1)

# 5. Build + flash (wrapper reproduces the exact toolchain; NOFLASH=1 = compile only)
./build.sh /dev/cu.usbmodemXXXX
```

To regenerate the aeronautical chart for your area (OurAirports + Natural Earth + OSM →
[`chart_data.h`](chart_data.h)):

```bash
python3 tools/build_chart_data.py --lat 39.10 --lon -84.51 --radius-km 120
```

---

## Using it

**Reading the displays** — everything is laid out like a real EFIS and the two annotated
legends below label every element (both images are rendered by the actual firmware code):

<div align="center">
<img src="docs/pfd_legend.svg" alt="Annotated Primary Flight Display" width="100%"/>
<img src="docs/nd_legend.svg" alt="Annotated Navigation Display" width="100%"/>
</div>

**Altimeter (Kollsman) setting** — tap the **`BOOT`/`IO0` button**: +0.01 inHg per tap, hold to
scroll; wraps 31.00 → 28.00. Shown above the altitude tape; also settable from the portal.

**Map zoom** — pinch or tap the touch screen to move through the zoom ladder (125 m – 2560 km).
The range readout is top-left; it turns orange in the magnified "field" mode (opt-in setting).

**The web configurator** — join the **`NanoPFD`** WiFi network, open `http://192.168.4.1`:
live settings (orientation + any-angle SET LEVEL mounting trim, colour palette, a switchable
attitude symbol — classic delta wings or open-centre split brackets, units, V-speeds, smoothing),
a **flight-plan editor** (tap a chart-matched moving map that mirrors the
ND's own layers and colours, routes draw on the ND in yellow),
and a **flight log** with live once-a-second plots of the last 30 minutes (GPS speed, airspeed,
altitude, g) plus CSV download. Full guide: **[docs/CONFIG_PORTAL.md](docs/CONFIG_PORTAL.md)**.

**Remote ID traffic** — the otherwise-idle radios passively receive FAA Remote ID /
OpenDroneID broadcasts (BLE + WiFi): nearby drones appear as orange dots with altitude on the
ND, and the orange `PROXIMITY` flag lights when any target is heard.

---

## Under the hood (the short version)

- **One graphics library for every board.** All rendering goes through
  [NanoGFX](https://github.com/MoonFingerRF/NanoGFX): a 4-bit packed palette canvas (half
  the RAM — it's what lets the frame canvases share internal SRAM with WiFi + BLE) whose
  lines live as run-lists until content demotes them, so most of the frame *compresses
  itself while being drawn* (`PackRLE`, a 15-color RLE with the 16th nibble as the run
  escape; provable worst case = flat size), plus dirty-band flushing — only the rows that
  changed ever reach the panel.
- **Two-core pipeline.** One core draws + encodes the PFD and pushes the previous frame; the
  other draws + encodes the ND — which is **skipped entirely** on frames where nothing it
  shows has changed (heading quantized to a sub-pixel 0.25°, position to ~0.3 m).
- **One pipeline for every panel type**: draw → encode → dirty-row flush, with only the
  last step differing — split-polling QSPI RGB332 for the AMOLED (NanoGFX `RM690B0`),
  dirty rows decoded straight into the scanned LCD_CAM framebuffer for the 2.8B, and
  split-polling SPI RGB565 for the dual 1.69″ pair (NanoGFX `ST7789`).
- **The map is a per-LOD pyramid** generated offline (one dataset per zoom level, each with
  its own simplification), grid-culled so a frame only touches what's on screen, with
  segments clipped to the compass circle analytically before rasterizing.
- **Sensors run at ~200–380 Hz** on their own task; heading comes from the fused quaternion's
  nose-axis azimuth (continuous through full rolls), and the mounting trim/orientation all
  apply at runtime via the portal.
- The README pictures are **real renders**: `tools/svggen` compiles the actual drawers on the
  host against an SVG-recording canvas; the portal screenshots are headless-browser captures
  of the real page.

---

## Repository layout

```
InstrumentPanel.ino     entry point: tasks, shared state, palette, telemetry
config.h                board selection, pins, layout, tuning defaults
instrument_drawer.ino   the PFD + ND renderers
IMU.ino GPS.ino ASI.ino ICM.ino    sensor drivers + fusion
CombinedDisplay.ino       BOARD_C (ST7701S RGB / LCD_CAM)
CombinedDisplayAmoled.ino BOARD_D (RM690B0 QSPI AMOLED)
Touch.cpp/.h  map_zoom.cpp/.h      touch + zoom ladder / field mode
WebConfig.ino FlightPlan.ino FlightLog.ino RemoteID.cpp   portal, routes, log, RID
MyCanvas8.h             binds the project canvas to the NanoGFX library
libs/                   project-local hardware glue (SY6970 PMIC); graphics live in NanoGFX
chart_data.h chart_cull.h          generated chart pyramid + grid cull
tools/build_chart_data.py          chart generator   ·   tools/svggen: doc renders
docs/                   README/portal images (generated, not hand-drawn) + portal guide
```

---

<div align="center">
<sub>Built for the ESP32-S3 · rendered entirely on-device · <strong>experimental, not for real-world flight</strong></sub>
</div>
