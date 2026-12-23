# CYD Pocket Launcher

A phone-inspired touchscreen launcher for the **ESP32-2432S028Rv3** Cheap Yellow Display (CYD). It includes a paged Home screen, an app catalog, file and media tools, and a small block-based editor for making projects directly on the board.

## Hardware

The target is the **ESP32-2432S028Rv3**, a board based on the original **ESP32** family (not ESP32-S3 or ESP32-C3). It uses a **2.8-inch 240 × 320 ST7789 TFT**, an **XPT2046 resistive touchscreen**, an onboard **microSD slot**, and **2.4 GHz Wi-Fi**. The display, touch controller, and card slot are already wired on the board. Other CYD revisions may use a different display controller or pinout.

| Onboard peripheral | GPIOs used by the firmware |
| --- | --- |
| ST7789 display | SCK 14, MOSI 13, CS 15, DC 2, backlight 21 |
| XPT2046 touch | SCK 25, MISO 39, MOSI 32, CS 33 |
| microSD | SCK 18, MISO 19, MOSI 23, CS 5 |

## Firmware and dependencies

The firmware entry point is `src/main.cpp`. These external library versions match the project's `platformio.ini`:

| Library | Version |
| --- | --- |
| Adafruit ST7735 and ST7789 Library | `1.12.0` |
| Adafruit GFX Library | `2.0.1` |
| XPT2046_Touchscreen | `0.0.0-alpha` |
| JPEGDEC | `1.8.5` |
| PNGdec | `1.1.6` |

`SPI`, `SD`, `WiFi`, `WiFiClientSecure`, `HTTPClient`, and `Preferences` come with the Arduino ESP32 core. Keep transitive dependencies declared by the libraries. FFmpeg is optional and runs on your computer, not on the ESP32. Emulator notices and credits are in `src/gb/` and `src/nescore/`; keep them with the source. ROMs are not required to use the launcher.

## Get started

1. Connect the CYD with a **USB data cable**. The screen and touchscreen are built in; no extra wiring is needed.
2. Flash a firmware build for the **ESP32-2432S028Rv3**. If building from source, use the Arduino framework for ESP32 and the dependencies listed below.
3. If prompted to calibrate the touchscreen, tap the center of each crosshair.
4. For media, ROMs, or App Maker exports, insert a **FAT16 or FAT32 microSD card**. Back up the card before formatting it on your computer.

## Navigate

- Swipe sideways over the Home or App Store icons to change pages. The App Store also has **Prev** and **Next** buttons.
- Tap **Tools** on the bottom bar for brightness and Wi-Fi status.
- Swipe **up** on the bottom bar to the left of **Tools** to go Home. Swipe **right** in that same area to return to the file list from supported previews or players.
- The dock gives quick access to **Files**, **Photos**, **Safari**, and **Settings**.

## Make and install a `.rekem` project

1. Open **App Maker**. Tap the category banner to switch between **Application** and **Game**.
2. Pick a starting tile on the 4×4 grid and tap **Color** to cycle through the available colors.
3. Tap each numbered block to choose an action. When you tap the colored tile, the four blocks run in order. Actions can move the tile, change its color, count taps, or reset it. Use **Empty** to skip a block.
4. Tap **Test** to try the project without saving it. In the editor, tap **File 1** (or the current file number) to choose a slot, then **Save to SD**. Projects are saved in the card's root as `app1.rekem` through `app9.rekem`. Saving to the same slot replaces that file.
5. Open the saved file in **Files**, then tap **Install / Replace** in **REKEM Installer**. Open **My REKEM** and select the project's category to run it.

The board remembers one installed **Application** and one installed **Game** across restarts. Installing a project replaces only the installed project in its category; it does not delete the microSD file. App Maker works offline. It is inspired by Scratch, but `.rekem` is a CYD-specific format, not a Scratch project format. The category determines the installation slot, not which blocks are available.

## Apps and media

- **App Store:** **Apps** lists the built-in catalog. **Ideas** lists 120 concepts to browse, not installable apps. **Calculator** and **Sum Sprint** are the math entries.
- **Files and Photos:** Browse folders and open supported PNG and JPG files. Large files can exceed available memory.
- **Video:** Use MJPEG AVI. On a computer with FFmpeg, run `sh data/convert_avi.sh input.mp4 output.avi`, copy the result to microSD, and open it from the file browser. This converter produces video without audio. Tap the video to show playback controls.
- **Emulators:** Use compatible NES or Game Boy ROMs you are allowed to use. Not every cartridge works. Game Boy Color mode and persistent Game Boy saves are not supported.
- **Wi-Fi:** Use a 2.4 GHz network for online features. The built-in browser is limited and is not a replacement for a modern desktop or phone browser.
- **Maps:** Copy a static image to `maps/map.png` or `maps/map.jpg` on the card. There is no GPS or route planning.

If taps hit the wrong controls, recalibrate with **Touch**. If files do not appear, check the card format and reinsert the card. The CYD has no phone or camera hardware.

## More built-in tools

- **Offline Help** is a built-in guide, not an AI chatbot.
- **Lessons** stores an editable weekday timetable. **Investor** estimates savings and profit; it does not place trades.
- **Weather** and **News** need Wi-Fi. Location-based results are approximate.
- **Factory reset** clears stored settings and app data after confirmation. It does not format the microSD card.
- The launcher includes a lock screen, backlight controls, and an on-screen keyboard. It cannot make phone calls or take photos.

## Repository layout

- `src/main.cpp` — launcher firmware and integrated emulator code.
- `platformio.ini` — framework and pinned external libraries.
- `board.yaml` — target board identifier.
- `data/convert_avi.sh` and `data/convert_220.sh` — optional FFmpeg conversion helpers.
- `src/gb/LICENSE` and `src/nescore/` — upstream license notices, credits, and port notes.

For GitHub, place a copy of this file at the repository root as `README.md` so it appears on the repository home page.
