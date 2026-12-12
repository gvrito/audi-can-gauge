# Audi-Style ESP32-S3 Gauge Cluster

A compact, swipeable gauge cluster for a **466 x 466, 1.43-inch AMOLED**. It combines the project's ESP32-S3 display setup with gauge, acceleration-timer, and read-only diagnostics pages.

| Platform | Display | Framework |
|---|---|---|
| ESP32-S3 | 1.43-inch QSPI AMOLED, 466 x 466 | ESP-IDF 5.5.6, LVGL 8.3.11 |

## Contents

- [Features](#features)
- [Gauge pages](#gauge-pages)
- [Vehicle data](#vehicle-data)
- [Pin map](#pin-map)
- [UART output](#uart-output)
- [Build and flash](#build-and-flash)
- [Project layout](#project-layout)
- [Notes and limitations](#notes-and-limitations)

## Features

- Black, white, and red Audi-inspired styling.
- Horizontal touch swiping between three gauge pages and two utility pages.
- Double-tap the boost page to switch its lower readout between gasoline-equivalent AFR and lambda.
- Startup screen with the supplied Audi-rings image, followed by a fade to the gauges.
- VW MLB CAN decoding for vehicle speed, charge pressure, and temperatures.
- Engine speed, gear, and measured/target lambda queried from the engine ECU using Mode 22 diagnostics.
- Redline arc and flashing red screen background at **6000 RPM**.
- Flashing warnings:
  - Oil temperature above **130 °C**.
  - AFR above **13.0** (lambda above **0.884**) while boost is above **7 PSI**.
- CAN-speed odometer accumulation saved to NVS.
- Automatic 0–100 km/h acceleration timer using the CAN speed signal.
- Read-only engine ECU diagnostics for stored, pending, permanent, and UDS fault codes.
- Two UART transmit outputs with the existing 26-byte gauge packet format.

GPS and GPS-dependent lap timing are not included.

## Gauge pages

| Position | Page | Display |
|---|---|---|
| Gauge page | **RPM / Gear** | Large centered gear number with an unnumbered **0–7000 RPM** progress arc; the background flashes solid red at or above **6000 RPM** |
| Gauge page | **Boost / AFR** | Half-dial, red needle, PSI scale from **-15 to 30**, plus measured AFR/lambda and target |
| Gauge page | **Temperatures** | Coolant dial (**70–120 °C**) and oil dial (**60–140 °C**) |
| Utility page | **0–100 km/h** | Arms below **1 km/h**, starts when speed reaches **1 km/h**, and finishes at **100 km/h**; requires a valid CAN speed signal |
| Utility page | **Diagnostics** | Reads engine ECU stored, pending, permanent, and UDS fault codes; it does not clear codes |

For a display-only tachometer test, long-press the RPM/gear page to simulate a 1–2–3 pull. It holds in third gear until you long-press again; simulated values do not affect vehicle data or UART output.

The acceleration timer starts automatically after the vehicle stops and begins moving. The diagnostics page scans when opened; its scan button can request another read.

Double-tap anywhere on the boost page to switch between AFR and lambda. AFR is calculated as `lambda x 14.7`, assuming gasoline stoichiometry; target AFR is converted the same way. The boost scale marks are **-15, -7, 0, 7, 15, 22, and 30 PSI**.

The temperature gauges use the owner's CNCD 2.0 TFSI references: coolant is typically around **85–107 °C** and may be reduced toward **85 °C** under higher load; oil is typically **90–110 °C**, can reach **110–120 °C** during harder driving, is hot at **120–130 °C**, and is worth investigating above **130 °C**. These are operating guides, not ECU warning limits. The coolant dial uses blue from **70–75 °C** and red from **110 °C**; the oil dial uses blue below **80 °C** and red from **120 °C**, while its value flashes only above **130 °C**.

## Vehicle data

### VW MLB CAN

The ESP32-S3 TWAI peripheral connects to the vehicle through an **external CAN transceiver**; do not connect the MCU pins directly to CAN-H/CAN-L. The firmware scans **1 Mbps, 500 kbps, 250 kbps, and 125 kbps**, then defaults to 500 kbps if it cannot detect traffic.

The decoder currently handles these standard 8-byte frames:

| CAN ID | Signal | Conversion and use |
|---|---|---|
| `0x100` (`ESP_01`) | Vehicle speed, bits 32-47 | `raw * 0.01 km/h`; used for odometer accumulation |
| `0x104` (`Motor_02`) | CAN gear, bits 49-52 | `0` is neutral; `1-6` are forward gears; retained separately for testing |
| `0x105` (`Motor_03`) | CAN engine speed, bits 16-31 | `raw * 0.25 RPM`; retained separately for testing when the quality bit at bit 15 is clear |
| `0x107` (`Motor_04`) | Charge pressure, bits 39-47 | `raw * 0.01 bar`; subtracts a nominal 1 bar, then converts to PSI |
| `0x640` (`Motor_07`) | Oil temperature, bits 16-23 | `raw - 60 °C`; converted to °F internally and shown in °C |
| `0x640` (`Motor_07`) | Coolant temperature, bits 24-31 | `raw * 0.75 - 48 °C`; converted to °F for the UART payload |

The original [VW MLB signal database](main/canbus/protocols/vw_mlb.json) remains in the repository as a reference; it is not embedded or parsed at runtime. The firmware uses a small dedicated decoder in [main/canbus/canbus.c](main/canbus/canbus.c).

### Lambda and target lambda

The supplied Simos 18-family Mode 22 parameter set defines:

| Signal | Mode 22 DID | Conversion |
|---|---:|---|
| Engine speed | `0xF40C` | unsigned 16-bit value / 4 (RPM) |
| Gear | `0x210F` | unsigned 16-bit value, expected range 0–6 |
| Measured lambda | `0x10C0` | unsigned 16-bit value / 1024 |
| Target lambda | `0xF444` | unsigned 16-bit value / 32768 |

The firmware sends read-only UDS ReadDataByIdentifier requests (`0x22`) to engine ECU CAN ID `0x7E0` and accepts replies from `0x7E8` through `0x7EF`. It polls the four DIDs in turn, marks readings unavailable when responses stop for more than six seconds, and logs missing or negative responses. The gauge displays RPM and gear from CAN by default; Mode 22 RPM and gear are retained in separate fields for testing.

These four DIDs and their scaling come from a [Simos 18 parameter set](https://github.com/mxmrsn/vw-can-sniffer/blob/main/tools/vwdiag/data/simos18_parameters_22.csv), matching this vehicle's Simos 18 ECU. They are ECU-specific, not a platform-wide MQB/MLB specification, so verify responses against the installed ECU software. The engine diagnostic address pair `0x7E0`/`0x7E8` is also used in a [VW diagnostic address reference](https://github.com/mxmrsn/vw-can-sniffer/blob/main/tools/vwdiag/vw.py). The `0x22` request and `0x62` positive-response framing follows [UDS/ISO-TP](https://www.csselectronics.com/pages/uds-protocol-tutorial-unified-diagnostic-services).

CAN is configured for active operation so ECU requests and DTC scans can run. ECU requests are single-shot; if the CAN transmit-error counter reaches 64, diagnostic transmissions are paused for the remainder of the session to protect broadcast gauge reception.

The existing boost warning is retained as a lambda threshold of **0.884** with boost above **7 PSI**, equivalent to AFR 13.0 assuming gasoline stoichiometry of 14.7:1. The screen can display either lambda directly or gasoline-equivalent AFR; the existing UART packet format has no target-lambda field.

## Pin map

These are the GPIO assignments in the firmware. Confirm they are available on the specific ESP32-S3 module and carrier board before wiring.

| Function | GPIO / configuration |
|---|---|
| LCD QSPI chip select | GPIO 9 |
| LCD QSPI clock | GPIO 10 |
| LCD QSPI data | GPIO 11-14 |
| LCD reset | GPIO 21 |
| Touch controller | FT3168; I2C SDA 47, SCL 48 |
| CAN TX / RX | GPIO 43 / GPIO 44 |
| UART 1 TX | GPIO 17 |
| UART 2 TX | GPIO 18 |

The primary ESP-IDF console is routed to the ESP32-S3 USB Serial/JTAG controller so it does not conflict with CAN. Use the board's native USB Serial/JTAG connection for the application console; a USB-to-UART bridge connected to GPIO43/44 cannot be used for CAN and UART console simultaneously.

The display startup code recognizes SH8601 and CO5300 panel IDs. The touch controller is configured for a 466 x 466 display.

## UART output

Both UART ports transmit at **2,000,000 baud** (approximately 50 packets per second), with no receive pin configured. Each packet is 26 bytes:

1. Start byte `0xA5`
2. Sequence byte
3. Packed gauge payload
4. CRC-16/CCITT

The payload retains the existing field order and scaling: oil temperature (°F x 10), coolant temperature (°F x 10), oil pressure (PSI x 10), fuel pressure (PSI x 10), fuel level (percent x 10), AFR (x 10), boost (PSI x 10), lap time (ms), and lap delta (ms). Oil pressure is sent as zero because it is not used. The AFR slot is populated as lambda x 14.7 (gasoline-equivalent AFR); target lambda is not part of this packet. Fuel and lap-time values are currently sent as zero because those sources are not implemented.

## Build and flash

Use the **ESP-IDF 5.5.6** environment with the target set to `esp32s3`. From an ESP-IDF terminal, connect the monitor to the board's native USB Serial/JTAG port:

```powershell
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board's serial port. In VS Code, the ESP-IDF extension's **Build**, **Flash**, and **Monitor** commands can be used instead.

The project uses a custom partition table with a 3 MB factory application partition. The LVGL display setup and panel initialization are configured in [main/example_qspi_with_ram.c](main/example_qspi_with_ram.c).

## Project layout

| Path | Purpose |
|---|---|
| `main/example_qspi_with_ram.c` | AMOLED, LVGL, touch, and startup initialization |
| `main/tach_ui/` | Gauge pages, fonts, and startup image |
| `main/canbus/canbus.c` | CAN bitrate detection and VW MLB signal decoding |
| `main/canbus/protocols/vw_mlb.json` | Reference signal database; not loaded by firmware |
| `main/cluster_app.c` | Gauge display updates, rev-limit controls, and session peak views |
| `main/cluster_telemetry.c` | CAN-to-gauge data mapping, odometer updates, and UART packets |
| `main/acceleration_timer.c` | 0–100 km/h timer state and display text |
| `main/diagnostics_page.c` | Read-only DTC display formatting |
| `main/odometer/` | NVS-backed distance storage |
| `components/touch_bsp/` | FT3168 I2C touch-controller support |
| `components/read_lcd_id_bsp/` | LCD controller ID detection |

## Notes and limitations

- Charge pressure is treated as absolute pressure and converted to gauge PSI by subtracting a fixed **1 bar**. This is a nominal atmospheric reference, not a live barometric correction; verify the reading against the vehicle.
- Engine speed, gear, and lambda values require the engine ECU to support Mode 22 DIDs `0xF40C`, `0x210F`, `0x10C0`, and `0xF444`.
- Oil pressure, fuel pressure, fuel level, and lap timing are not shown on the current pages.
- Odometer distance is accumulated and persisted in NVS but is not displayed on these pages.
- ECU diagnostic requests use single-shot CAN transmissions; vehicle ECU responses and DTC scans still need to be verified on the actual vehicle.
- The project has been build-verified, but CAN values, touch behavior, and sensor calibration should be checked on the actual vehicle and display hardware.
