# NOVA / FREERTNB32

A pocket computer built with an **ESP32 DevKit v1**, a **128×64 SH1106** display, four buttons, `[...]`, and a blue status LED.

## Wiring & Start
Unplug USB before wiring. All connections marked `[...]` share ESP32 ground (GND):
* **3.3 V power, data, clock, `SIG`, and LED** (`+` via `330 Ω`, `−`): connect to the corresponding ESP32 `[...]` pins.
* **Buttons (`Left`, `Right`, `Back`, `OK`):** wire one contact to `[...]` and the other to `[...]` (on 4-pin buttons, use two pins that connect when pressed; no connection to `[...]` needed).
* Plug in via USB and press `[...]` in Schematik.

## Controls
* `Left` / `Right`: move through items; `OK`: open; `Back`: go back.
* Double-press `OK` (home screen): app list; hold `OK`: games list.

## `.rekm` Quiz (up to 1 MB)
A two-answer-per-question quiz add-on (no custom code; stores one quiz at a time, up to **1,000,000 bytes**).

1. On Linux, enable Bluetooth on NOVA, pair with `NOVA-ESP32`, and connect its serial port (e.g., `/dev/rfcomm0`).
2. With `pyserial` installed, run from the project folder:
   ```bash
   python3 include/install_rekm.py /dev/rfcomm0 data/example.rekm
