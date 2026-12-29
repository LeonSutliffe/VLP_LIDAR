# VLP_LIDAR wiring: ESP32-P4-NANO (draft, check before soldering)

**Check every pin against the silkscreen on your board before wiring.** These
were taken from the Waveshare ESP32-P4-NANO schematic and the ESP-IDF
defaults for this board. The firmware reads all of them from
`firmware/vlp_head/main/Kconfig.projbuild`, so if a pin has to move, change it
in `idf.py menuconfig` (VLP_LIDAR menu), not in the code.

## Pins used by the board itself (do not use)

| GPIO | Used by |
|---|---|
| 28, 29, 30, 34, 35, 49, 50 | Ethernet RMII to the IP101 PHY |
| 31, 52 | Ethernet MDC, MDIO |
| 51 | Ethernet PHY reset |
| 39–44 | microSD (SDIO) |
| 45 | microSD power switch |
| 14–19 | ESP32-C6 WiFi link (SDIO) |
| 54 | ESP32-C6 reset |
| 7, 8 | I2C to the audio codec |
| 9–13 | Audio codec I2S |
| 53 | Speaker amplifier enable, through R71 (0 Ω) and a 10 kΩ pull-down. Leave it unconnected and R71 fitted |
| 0, 1 | 32 kHz crystal pads (XTAL_32K). The firmware doesn't use the crystal, so these work as slow GPIO (LED, button), not for UART |
| 34–38 | Boot strapping pins: avoid |
| 24, 25 | USB |

## Our connections

Everything is on the **P2 header**: the 26-pin header on the right-hand side
when the USB-C port is at the top, except the battery divider, which goes to
**GPIO21 on the left-hand header** (GPIO53 is the only ADC pin on the right
header, and it is tied to the speaker amplifier through R71).

| Function | GPIO | Goes to | Notes |
|---|---|---|---|
| RS485 TX | **2** | MAX3483 DI | UART1 |
| RS485 RX | **3** | MAX3483 RO | UART1 |
| RS485 direction | **6** | MAX3483 DE **and** /RE tied together | Driven by the UART in hardware (RS485 half-duplex mode) |
| Start button | **46** | Button switch to GND | Internal pull-up, no resistor needed. Short press = start scan, hold 1.5 s = release stall |
| Button LED red | **47** | Red cathode, direct | Low = on |
| Button LED green | **48** | Green cathode, direct | Low = on |
| Button LED blue | **1** | Blue cathode, direct | Low = on. Crystal pad, fine for an LED |
| Battery voltage | **21** (left header) | Middle of the divider | ADC1 channel 5. Check the silkscreen |
| 3.3 V, GND | | MAX3483 VCC/GND, LED common +, button | Several 3V3 and GND pins on the same header |
| Spare | 0 | | Crystal pad, slow GPIO only |

Still taken on this header: 45 (microSD power) and 54 (WiFi chip reset).

### P2 header, row by row (from Leon's photo, USB-C at the top)

| Row | Inner column (board side) | Outer column (edge side) |
|---|---|---|
| 1 | 5V | – |
| 2 | GND | GND |
| 3 | 3V3 → MAX3483 VCC, LED + | GPIO0 (spare) |
| 4 | GND | **GPIO1 → LED blue** |
| 5 | **GPIO3 → RS485 RX** | GND |
| 6 | **GPIO2 → RS485 TX** | **GPIO6 → RS485 DE//RE** |
| 7 | GPIO54 (WiFi reset, don't use) | GPIO53 (speaker amp, leave unconnected) |
| 8 | **GPIO47 → LED red** | **GPIO48 → LED green** |
| 9 | **GPIO46 → button** | GND → button, MAX3483 GND |
| 10 | GPIO45 (microSD power, don't use) | WiFi chip signal, don't use |
| 11 | USB D+ | WiFi chip signal, don't use |
| 12 | USB D− | WiFi chip signal, don't use |
| 13 | GND | GND |

The photo is of the WiFi-6 (C5) version; the C6 board's P2 header carries
the same GPIOs. Check the silkscreen before soldering.

### MAX3483 module

- VCC to the P4's **3.3 V** (the MAX3483 is a 3.3 V part; do not use 5 V).
- GND to GND.
- A and B to the MKS SERVO42D's A and B. If nothing answers at first, swap
  A and B; labels differ between makers.
- One 120 Ω termination across A–B at each end is normal for long runs; for
  a short cable inside the head it usually works without.

### Battery divider (Makita 18 V, 21.0 V full)

```
Battery + ── 100 kΩ ──┬── GPIO21 (left header)
                      ├── 10 kΩ ── GND
                      └── 100 nF ── GND
```

Leave R71 fitted and GPIO53 unconnected; the battery no longer uses that pin.

21.0 V gives about 1.9 V on the pin. 1 % resistors. Before connecting GPIO21,
check with a multimeter that the middle point reads about 1.9 V on a full
battery, and never more than 3.3 V. The firmware's scale factor is
`(100 + 10) / 10` = 11 (`VLP_BATT_DIVIDER_X1000` = 11000 in menuconfig) and
can be fine-tuned there after measuring the real battery with a multimeter.
If you fit 12 kΩ instead, set it to 9333.

### Start button with built-in RGB LED (common positive, resistors built in)

Leon's button (2026-12-06): RGB, common positive, resistors already inside,
so each colour wires **straight** to its GPIO, no extra parts.

```
P4 3.3 V ───── LED common + (anode)
GPIO47 ─────── LED red   −
GPIO48 ─────── LED green −
GPIO1 ──────── LED blue  −
GPIO46 ─────── switch ── GND
```

- Common + goes to the P4's **3.3 V**, never 5 V: the P4 pins are not 5 V
  tolerant, and with 5 V on the anode the LED could not be turned fully off.
- No series resistors: they're built into the button. (A button without
  them would need about 220 Ω for red and 47 Ω for green/blue.)
- A single-colour LED works too: wire its cathode to GPIO47 and set the
  unused colours to -1 in menuconfig. Every state has its own blink pattern,
  so it still reads without colour.
- Green is far brighter than red, so the firmware PWM-dims green whenever
  red is lit with it (amber: 20 %, white: 40 %). If amber still looks green
  or turns orange-red, change "Green brightness (%) when lit with red" in
  menuconfig (VLP_LIDAR → Pins) and rebuild.

| Light | Meaning |
|---|---|
| Green, steady | Ready |
| Amber, steady with a short blink-off | Ready, but calibration is due |
| Amber, fast blink | Not ready (no lidar data, no SD card, motor not answering) |
| Red, slow blink | Battery low |
| Red, double blink | Motor stalled: **hold the button 1.5 s** to release |
| White | Checking before a scan |
| Blue, slow blink | Scanning (purple for a calibration scan) |
| Green steady / amber triple blink / red flicker | Scan finished ok / with warnings / failed (10 s) |
| Red flicker | Fault |

### Power

```
Makita 18 V ── 12 V regulator ──┬── VLP-16 interface box
                                ├── MKS SERVO42D
                                └── 12→5 V buck ── ESP32-P4-NANO 5 V pin (or USB-C)
```

Connect all grounds together (battery −, MKS GND, P4 GND, RS485 module GND).

### Ethernet

VLP-16 interface box RJ45 straight to the P4-NANO's RJ45. The P4 uses the
static address **192.168.1.100**, the same as the Pi did, so the VLP needs no
changes.
