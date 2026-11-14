# Audi-Style ESP32-S3 Gauge Cluster

A compact, swipeable gauge cluster for a **466 x 466, 1.43-inch AMOLED**. It combines the project's ESP32-S3 display setup with a minimal two-page interface for boost, AFR, oil pressure, and oil temperature.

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
- Horizontal touch swiping between two gauge pages.
- Startup screen with the supplied Audi-rings image, followed by a fade to the gauges.
- VW MLB CAN decoding for vehicle speed, oil pressure, charge pressure, and temperatures.
- Wideband AFR input through the ESP32-S3 ADC.
- Flashing warnings:
  - Oil pressure below **10 PSI**.
  - Oil temperature below **30 °C** or above **110 °C**.
  - AFR above **13.0** while boost is above **7 PSI**.
- CAN-speed odometer accumulation saved to NVS.
- Two UART transmit outputs with the existing 26-byte gauge packet format.

GPS and GPS-dependent lap timing are not included.

## Gauge pages

| Page | Upper half | Lower half |
|---|---|---|
| **Boost / AFR** | Half-dial, red needle, PSI scale from **-15 to 30** | Large numeric AFR value |
| **Oil** | Large numeric oil pressure in **PSI** | Large numeric oil temperature in **°C** |

The boost scale marks are **-15, -7, 0, 7, 15, 22, and 30 PSI**. Oil values are numeric; they do not use arcs.

## Vehicle data

### VW MLB CAN

The ESP32-S3 TWAI peripheral connects to the vehicle through an **external CAN transceiver**; do not connect the MCU pins directly to CAN-H/CAN-L. The firmware scans **1 Mbps, 500 kbps, 250 kbps, and 125 kbps**, then defaults to 500 kbps if it cannot detect traffic.

The decoder currently handles these standard 8-byte frames:

| CAN ID | Signal | Conversion and use |
|---|---|---|
| `0x100` (`ESP_01`) | Vehicle speed, bits 32-47 | `raw * 0.01 km/h`; used for odometer accumulation |
| `0x107` (`Motor_04`) | Oil pressure, bits 16-23 | `raw * 0.04 bar`, converted to PSI |
| `0x107` (`Motor_04`) | Charge pressure, bits 39-47 | `raw * 0.01 bar`; subtracts a nominal 1 bar, then converts to PSI |
| `0x640` (`Motor_07`) | Oil temperature, bits 16-23 | `raw - 60 °C`; converted to °F internally and shown in °C |
| `0x640` (`Motor_07`) | Coolant temperature, bits 24-31 | `raw * 0.75 - 48 °C`; converted to °F for the UART payload |

The original [VW MLB signal database](main/canbus/protocols/vw_mlb.json) remains in the repository as a reference; it is not embedded or parsed at runtime. The firmware uses a small dedicated decoder in [main/canbus/canbus.c](main/canbus/canbus.c).

### AFR input

The current VW MLB database does not define an AFR/lambda signal. The `air_fuel_ratio` dashboard value is therefore read from a wideband controller's analog output on **GPIO 8 (ADC1 channel 7)**, not from CAN.

The current conversion is `AFR = 2.375 * (V_ADC * 101/33) + 7.3125 + 0.7`. It samples eight ADC readings every 20 ms, applies an exponential filter, and clamps the display value to **7.0-22.0 AFR**. Recalibrate these settings for the specific wideband controller and interface; ensure the signal is safely scaled for the ESP32-S3 ADC.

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
| Wideband AFR analog input | GPIO 8, ADC1 channel 7 |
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

The payload retains the existing field order and scaling: oil temperature (°F x 10), coolant temperature (°F x 10), oil pressure (PSI x 10), fuel pressure (PSI x 10), fuel level (percent x 10), AFR (x 10), boost (PSI x 10), lap time (ms), and lap delta (ms). Fuel and lap-time values are currently sent as zero because those sources are not implemented.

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
| `main/cluster_app.c` | AFR sampling, gauge warnings, odometer integration, and UART packets |
| `main/odometer/` | NVS-backed distance storage |
| `components/touch_bsp/` | FT3168 touch-controller support |

## Notes and limitations

- Charge pressure is treated as absolute pressure and converted to gauge PSI by subtracting a fixed **1 bar**. This is a nominal atmospheric reference, not a live barometric correction; verify the reading against the vehicle.
- AFR is available only when the wideband analog output is connected and correctly calibrated.
- Fuel pressure, fuel level, RPM, and lap timing are not shown on the current pages.
- Odometer distance is accumulated and persisted in NVS but is not displayed on these pages.
- The project has been build-verified, but CAN values, touch behavior, and sensor calibration should be checked on the actual vehicle and display hardware.
