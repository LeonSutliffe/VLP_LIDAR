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
header, and it is tied to the speaker amplifier through R71), and the
**MT6835 head encoder**, which also goes on the left-hand header (the right
one has no spare pins left; see [MT6835 head encoder](#mt6835-head-encoder-left-header-p1)).

The motor can be either the **DDT brushless hub motor** (M0602C family) or the
old **MKS SERVO42D stepper**. Both use the same RS485 wires and MAX3483
module, and the firmware finds out at boot which one answers, so the same
build runs either.

| Function | GPIO | Goes to | Notes |
|---|---|---|---|
| RS485 TX | **2** | MAX3483 DI | UART1 (brushless motor or MKS) |
| RS485 RX | **3** | MAX3483 RO | UART1 |
| RS485 direction | **6** | MAX3483 DE **and** /RE tied together | Driven by the UART in hardware (RS485 half-duplex mode) |
| Start button | **46** | Button switch to GND | Internal pull-up, no resistor needed. Short press = start scan, hold 1.5 s = release stall |
| Button LED red | **47** | Red cathode, direct | Low = on |
| Button LED green | **48** | Green cathode, direct | Low = on |
| Button LED blue | **1** | Blue cathode, direct | Low = on. Crystal pad, fine for an LED |
| Battery voltage | **21** (left header) | Middle of the divider | ADC1 channel 5. Check the silkscreen |
| 3.3 V, GND | | MAX3483 VCC/GND, LED common +, button | Several 3V3 and GND pins on the same header |
| Spare | 0 | | Crystal pad, slow GPIO only |
| Encoder SCK | **4** (left header) | MT6835 SCK | SPI2 |
| Encoder MOSI | **5** (left header) | MT6835 MOSI/SDI | |
| Encoder MISO | **20** (left header) | MT6835 MISO/SDO | |
| Encoder CS | **22** (left header) | MT6835 CSN | |
| Encoder CAL_EN | **23** (left header) | MT6835 CAL_EN | 10 kΩ to GND as well |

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

### MAX3483 module (brushless motor or MKS stepper)

- VCC to the P4's **3.3 V** (the MAX3483 is a 3.3 V part; do not use 5 V).
- GND to GND.
- A and B to the motor's RS485 A and B (brushless motor's RS485 lead, or the
  MKS SERVO42D's A and B). If nothing answers at first, swap A and B; labels
  differ between makers.
- Brushless motor: 115200 baud, motor ID 1 (its factory default; change
  `VLP_DDT_ID` in menuconfig if yours was set to something else). Only one
  motor on the bus.
- One 120 Ω termination across A–B at each end is normal for long runs; for
  a short cable inside the head it usually works without.

### MT6835 head encoder (left header, P1)

The MT6835 measures the head's angle on the base: 21 bits per turn, about
±0.07° once it has calibrated itself (Settings → Encoder calibration on the
phone). It replaces the motor's own encoder for the scan angle. Until it is
fitted, scans use the brushless motor's own angle and are marked
"rough head angle" (stepper: the MKS encoder, as before).

Use a ready-made MT6835 board (with its 0.1 µF decoupling capacitor) and its
**diametrically magnetised** 10 × 2.5 mm disc magnet.

| MT6835 pin | P4 GPIO | P1 pin | Notes |
|---|---|---|---|
| VDD | 3V3 | 17 | **3.3 V only**, never 5 V (the P4's pins aren't 5 V tolerant) |
| GND | GND | 14 (or 20) | |
| SCK / SCLK | **4** | 12 | SPI clock, 4 MHz |
| MOSI / SDI | **5** | 11 | |
| MISO / SDO | **20** | 13 | |
| CSN / CS | **22** | 16 | |
| CAL_EN | **23** | 7 | **Plus a 10 kΩ resistor from CAL_EN to GND**, so it can't start calibrating while the P4 boots |
| PWM, A, B, Z | – | | Leave unconnected |

P1 pin numbers count down the left header with the USB-C port at the top
(pin 1 = 3V3 at the top, odd pins in one column, even in the other). Check
every one against the silkscreen before soldering.

```
P1 (left header), only the pins we use:
 pin 7  GPIO23 ── CAL_EN ──┬── 10 kΩ ── GND
 pin 11 GPIO5  ── MOSI
 pin 12 GPIO4  ── SCK
 pin 13 GPIO20 ── MISO
 pin 14 GND    ── GND
 pin 15 GPIO21 ── battery divider (already wired)
 pin 16 GPIO22 ── CSN
 pin 17 3V3    ── VDD
```

- Keep the six wires short (under about 15 cm) and together; twist GND with SCK
  if they run near the motor wires.
- Pins changed? Set them in menuconfig, VLP_LIDAR → Head encoder (MT6835).
  CS = -1 tells the firmware there's no MT6835.
- GPIO26/27 are avoided on purpose: they are the P4's second USB port.

**Mounting the magnet**

- Magnet on the turning axis, chip centre within **0.3 mm** of it.
- **1 to 3 mm** gap between magnet and chip.
- As far from the motor's own magnets as you can; they skew the reading.
- Everything rigid. If the magnet or board ever moves, run the encoder
  calibration again.
- If the phone says "Encoder magnet too weak", the gap is too big or the
  magnet is off-centre (or it isn't a diametric magnet).

**Direction**: the head angle has to count up the same way as the old stepper
encoder did. If the first scans come out mirrored or smeared, tick
"Reverse the encoder's direction" (VLP_LIDAR → Head encoder) and rebuild.

**Self-calibration** (phone: Settings → Encoder calibration...): the head spins
on its base at 37 RPM for about 2 minutes (more than 64 turns), the chip
calibrates while CAL_EN is high, and a good result is saved in the chip's
EEPROM. Switch the scanner off and on afterwards and check the phone's status
light no longer says "Head encoder not self-calibrated".

### Brushless motor (DDT "M6 112", RS485)

Leon's motor (label "M6 112, 3A, FOC 6S LiPo") has one 4-wire plug:
red, black, yellow, white. The seller lists it as RS485. The DDT M0602C-112
manual shows a different connector layout (separate power plug, signal plug
GND / A / B / reserved) and gives no colours, so the colours below are the
usual convention, not from a datasheet:

| Wire | Goes to |
|---|---|
| Red | + supply: the **12 V rail** (the drill battery's 18-21 V direct also suits a 6S-rated motor; 24 V is the manual's maximum) |
| Black | GND (supply −, and the P4 / MAX3483 GND) |
| Yellow | MAX3483 **A** (guess) |
| White | MAX3483 **B** (guess) |

- Swapping A and B does no harm: it just won't answer. If the phone says
  "Motor not answering", swap yellow and white.
- To check before connecting the data wires: power only red/black, then
  measure yellow → black and white → black with a multimeter. Most RS485
  parts idle with A a few hundred mV above B (both somewhere around 1-4 V).
  If either sits at 5 V or more, stop and ask before connecting it.
- The firmware works out by itself which of the two known protocols it
  speaks (DDSM210-style or DDSM115/M0602C-style) with one harmless read at
  power-up; nothing moves until that is known. The phone's bottom line shows
  "motor: brushless (DDSM210 protocol)" or "(DDSM115 protocol)".
- RPM steps: 0.1 with the DDSM210-style protocol, whole RPM with the other.
  The phone's RPM box follows.
- If it ever turns out to be a 3.3 V serial port instead of RS485, tick
  VLP_MOTOR_UART_TTL in menuconfig and wire TX/RX crossed straight to GPIO2/3.
- It has no settings page: the phone's "Advanced: motor driver" only keeps
  the spin direction. Faults (stall, overcurrent, too hot) stop a scan and
  clear themselves after about 5 s.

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
                                ├── brushless motor (or MKS SERVO42D)
                                └── 12→5 V buck ── ESP32-P4-NANO 5 V pin (or USB-C)
```

Connect all grounds together (battery −, motor GND, P4 GND, RS485 module GND, MT6835 GND).

### Ethernet

VLP-16 interface box RJ45 straight to the P4-NANO's RJ45. The P4 uses the
static address **192.168.1.100**, the same as the Pi did, so the VLP needs no
changes.
