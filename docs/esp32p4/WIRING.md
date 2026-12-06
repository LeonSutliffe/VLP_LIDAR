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
| 9–13, 53 | Audio codec I2S and amplifier enable |
| 0, 35–38 | Boot strapping pins: avoid |
| 24, 25 | USB |

## Our connections

All on the P2 header unless noted.

| Function | GPIO | Goes to | Notes |
|---|---|---|---|
| RS485 TX | **5** | MAX3483 DI | UART1 |
| RS485 RX | **6** | MAX3483 RO | UART1 |
| RS485 direction | **32** | MAX3483 DE **and** /RE tied together | Driven by the UART in hardware (RS485 half-duplex mode) |
| Start button | **46** | Button switch to GND | Internal pull-up, no resistor needed. Short press = start scan, hold 1.5 s = release stall |
| Button LED red | **47** | Red cathode, through a resistor | Low = on |
| Button LED green | **48** | Green cathode, through a resistor | Low = on |
| Button LED blue | **20** | Blue cathode, through a resistor | Low = on |
| Battery voltage | **21** | Middle of the divider | ADC1, see below |
| Spare | 22 | | Also ADC1 |

### MAX3483 module

- VCC to the P4's **3.3 V** (the MAX3483 is a 3.3 V part; do not use 5 V).
- GND to GND.
- A and B to the MKS SERVO42D's A and B. If nothing answers at first, swap
  A and B; labels differ between makers.
- One 120 Ω termination across A–B at each end is normal for long runs; for
  a short cable inside the head it usually works without.

### Battery divider (Makita 18 V, 21.0 V full)

```
Battery + ── 100 kΩ ──┬── GPIO21
                      ├── 12 kΩ ── GND
                      └── 100 nF ── GND
```

21.0 V gives about 2.25 V on the pin. 1 % resistors. The firmware's scale
factor is `(100 + 12) / 12` and can be fine-tuned in menuconfig after
measuring the real battery with a multimeter.

### Start button with built-in LED (common positive)

```
P4 3.3 V ───────────── LED common + (anode)
GPIO47 ── R_red ────── LED red  − (cathode)
GPIO48 ── R_green ──── LED green − (cathode)     (only the colours your
GPIO20 ── R_blue ───── LED blue − (cathode)       button actually has)
GPIO46 ─────────────── switch ── GND
```

- Common + goes to the P4's **3.3 V**, never 5 V: the P4 pins are not 5 V
  tolerant, and with 5 V on the anode the LED could not be turned fully off.
- Series resistor per colour, for about 5 mA from 3.3 V:
  red ≈ **220 Ω** (Vf ≈ 2.0 V); green/blue/white ≈ **47 Ω** (Vf ≈ 3.0 V).
  If the button's datasheet says the LED already has a resistor built in
  (often marked "3 V" for that reason), wire it straight to the GPIO.
- A single-colour LED works too: wire its cathode to GPIO47 and set the
  unused colours to -1 in menuconfig. Every state has its own blink pattern,
  so it still reads without colour.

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
