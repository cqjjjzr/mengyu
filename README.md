# mengyu

A simple GNSS recording hardware. It records your tracks to CSV files on an SD card. Think of Fog of World.

## WIP

*Warning*: This project is in very early stage.

## Key features

- Always-on recording
- Low-ish power consumption: two 21700 batteries can hold up to 40+ hours
- EPD UI and button control
- microSD for storage
- Hot-swappable batteries
- Dual GNSS engines (on-board Quectel LC29H and any module through a UART interface)

## Software

Refer to `main/` for the source code, and refer to Espressif's tutorials for instructions to build the project.

### TODO

- Fix issues in EPD drivers and the LVGL UI (low-responseness)
- Add BLE remote control and file download
- Figure out the reason why sometimes the main GNSS module's UART interface freaks out when initializing
- **Documentation, Documentation, Documentation**

## Hardware

Key components:

- Power: 2x 21700 Lithium Battery with hot-swap. No charging circuit provided.
- MCU: Espressif ESP32-C3-WROOM-02-N4
- Main GNSS module: Quectel LC29HBAMD

Refer to `hardware/pcb` for PCB design (in JLC EDA project format), BOM (UTF-16LE TSV) and Gerber files. Pin assignments are in `ARCH.adoc`.

Components not in the PCB BOM:

- Secondary GNSS module (Optional): Micoair (微空) M10 Ultra Module (based on u-blox MAX-M10)
- Screen: Waveshare 2.9in monochrome EPD screen (v2)
- Antenna: an active GNSS antenna with IPEX connector or an IPEX-SMA cable and an antenna with SMA connector (e.g. Quectel YEGB001Q1A and YEGB000Q1A)
- SD card: Any microSD card

Known Issue: the connection between the MCU and SD card is flaky.

A simple chassis design is provided in `hardware/chassis`. However, field tests reveals severe design issues (considering this is my first attempt to do structure designing) and several points are easy to break. Revising the chassis is current low on the priority list... I have no time sry :(

## License

- Software: BSD 3-Clause License
- Hardware: CERN Open Hardware Licence Version 2 - Weakly Reciprocal
