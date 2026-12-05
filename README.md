# 866 MHz LoRa RF Direction Finder

A portable, automated RF direction finder for search-and-rescue, wildlife tracking and beacon localization. Instead of manually rotating a single antenna, it uses a **fixed four-antenna receiving array** and **real-time embedded signal processing** to estimate the bearing of a LoRa beacon.

> **Target performance:** about 10°–15° mean absolute bearing error over 50–500 m in open ground, at a 5 Hz refresh rate. Real-world accuracy is limited mainly by multipath reflections (e.g. near buildings) and by per-channel and magnetometer calibration.

---

## Features

- Four directional 868 MHz Yagi antennas at 0°, 90°, 180° and 270°, with no moving antenna parts
- Four discrete RFM95W (SX1276) receivers on a shared SPI bus
- Packets grouped by sequence number, so every bearing comes from a single ping
- RSSI/SNR correction, EMA smoothing and power-weighted vector summation
- Compass fusion (QMC5883L) so bearings are referenced to true North whatever the array orientation
- Four simultaneous outputs: OLED, stepper-driven physical needle, Bluetooth JSON telemetry and USB CSV logging
- CSV logs for offline angle-of-arrival and machine-learning experiments, including comparison against classical MUSIC

**Output:** 2D horizontal azimuth (0°–360°) plus a directional confidence score. It does **not** provide elevation or distance.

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

**Radio settings:** 866.0 MHz, SF7, 125 kHz bandwidth, coding rate 4/5, sync word `0x12`, CRC enabled.
**Packet (3 bytes):** `0xB1` (ID) + 16-bit sequence number, sent every 200 ms (5 Hz).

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
| Bluetooth | HM-10 or HC-05 |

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

---

## How It Works

1. **Receive:** the firmware polls all four radio channels and groups packets by sequence number, so each set of four readings comes from the same transmission.
2. **Correct:** RSSI is adjusted with SNR (`rssi + snr` when `snr < 0`).
3. **Smooth:** each channel is filtered with an exponential moving average (EMA, α = 0.35) to reduce multipath jitter.
4. **Weight:** filtered dBm values are converted to linear power, `w = 10^(RSSI/10)`.
5. **Estimate:** the four weights are combined as 2D vectors at 0°, 90°, 180° and 270°, and the relative bearing is computed with `atan2f`. A confidence score is derived alongside it.
6. **Reference to North:** the QMC5883L heading is fused in so the output is a true azimuth.
7. **Output:** the bearing is sent to all four interfaces below.

### Outputs

- **OLED:** numerical bearing and per-channel signal levels.
- **Physical needle:** the stepper homes to 0° at startup using the Hall sensor, and de-energizes its coils when idle to avoid magnetic interference with the compass.
- **Bluetooth telemetry:** 5 Hz JSON, e.g. `{"b":...,"c":...,"p":[...]}` where `b` is bearing, `c` is confidence and `p` holds the per-channel values.
- **USB Serial:** structured CSV logs at 115200 baud for field analysis.

---

## Build and Flash

1. Install the Arduino IDE (or PlatformIO) with the **STM32duino** core.
2. Select the board `GENERIC_F411CEUX` (Black Pill).
3. Flash the beacon firmware to the transmitter Black Pill.
4. Flash the receiver firmware to the receiver Black Pill.
5. Flash over SWD with an ST-LINK, or use the board's supported bootloader.

---

## Calibration Tips

- **Per-channel gain:** the four RFM95W modules and cables differ in RSSI offset. Place the beacon at a fixed point and normalize the four readings.
- **Magnetometer:** perform hard-iron and soft-iron calibration away from the stepper and Bluetooth module, and apply local magnetic declination if true North is required.
- **Site:** keep the array away from metal and buildings where possible, since multipath is the largest error source.
- **Close range:** RSSI can saturate at short distances, which flattens the bearing estimate.

---

## Data and Research

CSV logs can be used for offline angle-of-arrival and machine-learning experiments, including comparison against the classical MUSIC algorithm. MUSIC cannot run directly on non-phase-coherent RSSI radios like these, which is why the RSSI vector method is used on-device.

---

## Limitations

- 2D azimuth only: no elevation or distance estimate
- Accuracy depends on multipath conditions and calibration
- Single beacon at a time
