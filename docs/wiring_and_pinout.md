# Wiring and Pinout

Pin names such as `A4` and `B12` are the Black Pill silkscreen labels for `PA4` and `PB12`. `G` is ground.

| Unit & Subsystem | Black Pill Pin(s) | Target Module Pin(s) & Notes |
| :--- | :--- | :--- |
| Beacon RFM95W | `A4`, `A5`, `A6`, `A7`, `A8`, `B12` | NSS=`A4`, SCK=`A5`, MISO=`A6`, MOSI=`A7`, RST=`A8`, DIO0=`B12`; 868 MHz whip on SMA. |
| Receiver Shared SPI1 & Reset | `A5`, `A6`, `A7`, `A8` | All 4 RFM95W: SCK=`A5`, MISO=`A6`, MOSI=`A7`, RST=`A8` (keep wires < 10 cm). |
| Receiver RX1 (0°) & RX2 (90°) | RX1: `A4`, `B12` / RX2: `B0`, `B13` | RX1 NSS=`A4`, DIO0=`B12`; RX2 NSS=`B0`, DIO0=`B13`. |
| Receiver RX3 (180°) & RX4 (270°) | RX3: `B1`, `B14` / RX4: `B10`, `B15` | RX3 NSS=`B1`, DIO0=`B14`; RX4 NSS=`B10`, DIO0=`B15`. |
| Shared I2C1 (OLED + Compass) | `B6` (SCL), `B7` (SDA), `3V3`, `G` | SSD1306 (`0x3C`) and QMC5883L (`0x0D`) in parallel on B6/B7; mount the compass 15-20 cm from the motor. |
| A3144 Hall Homing Sensor | `A1` (PA1), `3V3`, `G` | Sensor DO to `A1` (INPUT_PULLUP), VCC to 3.3V, GND to `G` (leave A0 unconnected). |
| 28BYJ-48 + ULN2003 Stepper | `B8`, `B9`, `A9`, `A10`, `G` | IN1=`B8`, IN2=`B9`, IN3=`A9`, IN4=`A10`; power the driver + from the 5V rail (not 3.3V). |
| Bluetooth (HM-10 / HC-05) | `A2` (TX), `A3` (RX), `G` | Black Pill `A2` to BT RX, Black Pill `A3` to BT TX, GND to `G` (`Serial2` at 9600 baud). |
