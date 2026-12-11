NOVA / FREERTNB32 — Wiring and Quick Start

NOVA is a pocket computer built with an ESP32 DevKit v1, a 128×64 SH1106
display, four buttons, a

, and a blue status LED.
What to connect where

Unplug the USB cable before wiring. All connections marked

share the ESP32’s ground.
Component pin	Connect to
ESP32
(3.3 V power)
ESP32
ESP32
(data)
ESP32
(clock)
Left button	One contact to
, the other to
Right button	One contact to
, the other to
Back button	One contact to
, the other to
OK button	One contact to
, the other to
SIG	ESP32
ESP32
Blue LED
(+)	ESP32
through a 330
Blue LED
(−)	ESP32
For a four-pin button, use two pins that connect to each other only when the button is pressed. The buttons do not need a connection to

.
First start

Check the wiring, plug the ESP32 in via USB, and press

in Schematik.

    Left / Right: Move through the items.
    OK: Open the selected item.
    Back: Return to the previous screen.
    Press OK twice quickly: Open the application list from the home screen.
    Hold OK: Open the games list from the home screen.

Installing a .rekm quiz

A .rekm add-on is a quiz with two answers per question. It does not run custom code or replace NOVA’s

. NOVA stores one quiz at a time, up to 1,000,000 bytes, if enough storage is available.

On Linux, turn on Bluetooth on NOVA, pair with NOVA-ESP32, and connect its Bluetooth serial port, for example as /dev/rfcomm0. Pairing alone does not create the serial port. With pyserial installed, run this command from the project folder:
bash

python3 include/install_rekm.py /dev/rfcomm0 data/example.rekm

After the transfer, open Files on NOVA, use Left / Right to select quiz.rekm, and press OK. There is no separate Fan Quiz entry in the application menu.
