# 866 MHz LoRa RF Direction Finder for Search and Rescue

A portable, automated RF direction finder for search-and-rescue, wildlife tracking and beacon localization. Instead of manually rotating a single antenna, it uses a **fixed four-antenna receiving array** and **real-time embedded signal processing** to estimate the bearing of a LoRa beacon.

<p align="center">
  <a href="https://drive.google.com/file/d/1jsdslnfvqD9RBr5KtYkQLovUbqjyTaZN/view?usp=sharing">
    <img src="RF_Images/Complete%20Setup.jpeg" alt="Click to watch the demo video" width="70%">
  </a>
  <br>
  ▶ <b>Click the image to watch the demo video</b>
</p>

> **Target performance:** about 10°–15° mean absolute bearing error over 50–500 m in open ground, at a 5 Hz refresh rate. Real-world accuracy is limited mainly by multipath reflections (e.g. near buildings) and by per-channel and magnetometer calibration. Measured field results will be added after testing.

**Demo video:** [Watch on Google Drive](https://drive.google.com/file/d/1jsdslnfvqD9RBr5KtYkQLovUbqjyTaZN/view?usp=sharing) · [Open the file in this repo](<RF_Demo video/RF Directional Finder for Search and Rescue.mp4>)

---

## Features

- Four directional 868 MHz Yagi antennas at 0°, 90°, 180° and 270°, with no moving antenna parts
- Four discrete RFM95W (SX1276) receivers on a shared SPI bus
- Packets grouped by sequence number, so every bearing comes from a single ping
- RSSI/SNR correction, EMA smoothing and power-weighted vector summation
- Compass fusion (QMC5883L) so the bearing is referenced to magnetic North whatever the array orientation
- Four simultaneous outputs: OLED, stepper-driven physical needle, Bluetooth JSON telemetry and USB CSV logging
- CSV logs for offline angle-of-arrival and machine-learning experiments, including comparison against classical MUSIC

**Output:** 2D horizontal azimuth (0°–360°) plus a directional confidence score. It does **not** provide elevation or distance.

---

## Repository Structure

```
RF_Search-and-Rescue/
├── firmware/
│   ├── Beacon_Final.ino        # Transmitter firmware
│   ├── Yagi_Final.ino          # Receiver firmware (main)
│   ├── Magneto_testing.ino     # QMC5883L compass + OLED test sketch
│   └── stepper_testing.ino     # Stepper + Hall homing test sketch
├── docs/
│   └── wiring_and_pinout.md    # Full wiring table
├── RF_Images/                  # Hardware photos
├── RF_Demo video/              # Demo video
└── README.md
```

---

## System Overview

```
 [Beacon]  ~~~ 866.0 MHz LoRa, 5 Hz ~~~>  [4 Yagis: 0° / 90° / 180° / 270°]
                                                    |  (equal-length coax)
                                          [4 x RFM95W, shared SPI1]
                                                    |
                                        [STM32 Black Pill (receiver)]
                                         |       |        |        |
                                       OLED   Stepper   Bluetooth   USB CSV
                                              needle    JSON
                              (QMC5883L compass + A3144 Hall homing sensor)
```

---

## Hardware

### Beacon (transmitter)

| Part | Details |
|---|---|
| MCU | STM32F401CC / F411CE "Black Pill" (`GENERIC_F411CEUX` under STM32duino) |
| Radio | RFM95W (SX1276), 868 MHz |
| Regulator | AMS1117-3.3V with 10 µF + 100 nF decoupling |
| Antenna | 868 MHz vertical whip |

**Radio settings:** 866.0 MHz, SF7, 125 kHz bandwidth, coding rate 4/5, sync word `0x12`, CRC enabled, 14 dBm.
**Packet (3 bytes):** `0xB1` (ID) + 16-bit sequence number, sent every 200 ms (5 Hz).
**Status LED (PC13):** one short blink every 3 s means normal operation; three blinks then a pause means the radio failed to initialise.

### Receiver

| Part | Details |
|---|---|
| MCU | STM32 Black Pill |
| Radios | 4 x RFM95W, one per antenna |
| Antennas | 4 x directional 868 MHz Yagi, orthogonal, on a non-conductive, non-magnetic PVC/wooden cross-frame |
| Cabling | Equal-length RG316 / RG174 SMA coax |
| Compass | QMC5883L triple-axis magnetometer (I2C `0x0D`) |
| Display | SSD1306 0.96" OLED (I2C `0x3C`) |
| Pointer | 28BYJ-48 stepper + ULN2003 driver |
| Homing | A3144 Hall-effect sensor |
| Bluetooth | HM-10 or HC-05 (9600 baud) |

### Pin map (receiver)

**Shared SPI1 and reset**

| Signal | Pin |
|---|---|
| SCK | PA5 |
| MISO | PA6 |
| MOSI | PA7 |
| RESET (shared) | PA8 |

**Per-antenna radio lines**

| Antenna | NSS | DIO0 |
|---|---|---|
| 0° | PA4 | PB12 |
| 90° | PB0 | PB13 |
| 180° | PB1 | PB14 |
| 270° | PB10 | PB15 |

**Other peripherals**

| Peripheral | Pins |
|---|---|
| I2C1 (QMC5883L + OLED) | PB6 (SCL), PB7 (SDA) |
| Stepper (ULN2003) | PB8, PB9, PA9, PA10 |
| Hall sensor (A3144) | PA1 |
| USART2 (Bluetooth) | PA2 (TX), PA3 (RX) |
| USB Serial (CSV) | 115200 baud |

See [`docs/wiring_and_pinout.md`](docs/wiring_and_pinout.md) for the full wiring notes (power rails, wire lengths, compass placement).

### Photos

| | | |
|:-:|:-:|:-:|
| <img src="RF_Images/Hardware%20Setup.jpeg" width="260"><br>Hardware setup | <img src="RF_Images/Yagi%20setup.jpeg" width="260"><br>Yagi array | <img src="RF_Images/Stepper%20pointer.jpeg" width="260"><br>Stepper pointer |
| <img src="RF_Images/Reciver%20setup%20front.jpeg" width="260"><br>Receiver (front) | <img src="RF_Images/Reciver%20setup%20back.jpeg" width="260"><br>Receiver (back) | <img src="RF_Images/Bluetooth%20Output.jpeg" width="260"><br>Bluetooth output |
| <img src="RF_Images/Beacon%20setup.jpeg" width="260"><br>Beacon | <img src="RF_Images/Transmitter%20setup%20front.jpeg" width="260"><br>Transmitter (front) | <img src="RF_Images/Transmitter%20setup%20back.jpeg" width="260"><br>Transmitter (back) |

---

## How It Works

1. **Receive:** the firmware polls all four radio channels and groups packets by sequence number, so each set of four readings comes from the same transmission.
2. **Correct:** RSSI is adjusted with SNR (`rssi + snr` when `snr < 0`).
3. **Smooth:** each channel is filtered with an exponential moving average (EMA, α = 0.35) to reduce multipath jitter.
4. **Weight:** filtered dBm values are converted to linear power, `w = 10^(RSSI/10)`.
5. **Estimate:** the four weights are combined as 2D vectors at 0°, 90°, 180° and 270°, and the relative bearing is computed with `atan2f`. A confidence score is derived alongside it, and estimates below a confidence threshold (0.20) are ignored.
6. **Smooth the bearing:** the resulting bearing is averaged over time (EMA, α = 0.18) using sine/cosine components so it wraps correctly at 0°/360°.
7. **Reference to North:** the QMC5883L heading is added to the relative bearing so the output does not depend on how the array is pointing.
8. **Output:** the bearing is sent to all four interfaces below. If no packet arrives for 1.5 s, the beacon is reported as lost.

### Outputs

- **OLED:** numerical bearing and signal information.
- **Physical needle:** the stepper homes to 0° at startup using the Hall sensor and then points to one of **16 fixed directions** (22.5° steps). It de-energizes its coils when idle to avoid magnetic interference with the compass.
- **Bluetooth telemetry (9600 baud):** human-readable JSON about 5 times per second:

  ```json
  {
    "valid": true,
    "bearing": 142,
    "direction": "SE",
    "confidence": 0.78,
    "stepper": "SSE",
    "beacon": true
  }
  ```

  `bearing` is `null` and `direction` is `"WAIT"` until a valid estimate exists.
- **USB Serial (115200 baud):** CSV log lines with this header:

  ```
  seq,ms,p1,p2,p3,p4,snr1,snr2,snr3,snr4,rel_deg,mag_deg,B_deg,direction,conf
  ```

---

## Build and Flash

**Requirements**

- Arduino IDE (or PlatformIO) with the **STM32duino** core, board `GENERIC_F411CEUX` (Black Pill)
- Libraries: `LoRa` (Arduino LoRa), `Adafruit GFX`, `Adafruit SSD1306`, `AccelStepper`

**Steps**

1. Flash `firmware/Beacon_Final.ino` to the transmitter Black Pill.
2. Flash `firmware/Yagi_Final.ino` to the receiver Black Pill.
3. Wire both units as described in [`docs/wiring_and_pinout.md`](docs/wiring_and_pinout.md).
4. Power both units. The receiver homes the stepper, then starts reporting bearings.
5. Flash over SWD with an ST-LINK, or use the board's supported bootloader.

The `Magneto_testing.ino` and `stepper_testing.ino` sketches can be used to test the compass and the stepper/Hall sensor on their own before running the full receiver firmware.

---

## Calibration

- **Bearing offset:** `Yagi_Final.ino` contains a fixed relative-bearing offset (`REL_OFFSET_DEG`). Re-measure it for your own build by placing the beacon at a known bearing, and update it before relying on 360° accuracy.
- **Per-channel gain:** the four RFM95W modules and cables differ in RSSI offset. Place the beacon at a fixed point and normalize the four readings.
- **Magnetometer:** calibrate away from the stepper and Bluetooth module, keep the compass 15–20 cm from the motor, and apply local magnetic declination if true North is required (`COMPASS_OFFSET_DEG`).
- **Site:** keep the array away from metal and buildings where possible, since multipath is the largest error source.
- **Close range:** RSSI can saturate at short distances, which flattens the bearing estimate.

---

## Data and Research

CSV logs can be used for offline angle-of-arrival and machine-learning experiments (for example regression or MLP models evaluated by mean absolute error), including comparison against the classical MUSIC algorithm. MUSIC cannot run directly on non-phase-coherent RSSI radios like these, which is why the RSSI vector method is used on-device.

---

## Limitations

- 2D azimuth only: no elevation or distance estimate
- Accuracy depends on multipath conditions and calibration
- Single beacon at a time
- The physical needle shows 16 discrete directions, so it is coarser than the OLED and Bluetooth bearing

---

## Team

- Lokeshkumar K
- Samuel Joshua J
- Suresh K

**Supervisor:** Mr. Radha Krishnan K
Velammal Engineering College, Chennai

---

## License

No license has been added yet. Add a `LICENSE` file (for example MIT) if you want others to reuse the code.
