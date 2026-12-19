
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SDA_PIN PB7
#define SCL_PIN PB6
#define QMC_ADDR 0x0D

Adafruit_SSD1306 display(128, 64, &Wire, -1);

// Read QMC register(s)
bool readQMC(byte reg, byte *data, byte len) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  byte count = Wire.requestFrom(QMC_ADDR, len);

  if (count != len) {
    return false;
  }

  for (byte i = 0; i < len; i++) {
    data[i] = Wire.read();
  }

  return true;
}

// Write QMC register
bool writeQMC(byte reg, byte value) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return (Wire.endTransmission() == 0);
}

void setup() {
  // Initialize I2C
  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.begin();
  Wire.setClock(100000);

  // Initialize OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (1);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("QMC STABILITY TEST");
  display.println("Initializing...");
  display.display();

  // Reset QMC5883L
  writeQMC(0x0A, 0x80);
  delay(100);

  // Configure:
  // OSR = 512
  // Range = 2G
  // ODR = 100Hz
  // Mode = Continuous
  writeQMC(0x09, 0x09);
  delay(100);
}

void loop() {
  byte status;
  byte data[6];

  bool statusOK = readQMC(0x06, &status, 1);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  display.println("QMC STABILITY TEST");
  display.println("--------------------");

  if (statusOK && (status & 0x01)) {

    if (readQMC(0x00, data, 6)) {

      // Convert raw bytes into signed 16-bit values
      int16_t x = (int16_t)((data[1] << 8) | data[0]);
      int16_t y = (int16_t)((data[3] << 8) | data[2]);
      int16_t z = (int16_t)((data[5] << 8) | data[4]);

      display.print("X: ");
      display.println(x);

      display.print("Y: ");
      display.println(y);

      display.print("Z: ");
      display.println(z);

      display.println("--------------------");
      display.println("DATA READY");
    } else {
      display.println("DATA READ ERROR");
    }

  } else {
    display.println("DATA NOT READY");
    display.print("STATUS: 0x");
    display.println(status, HEX);
  }

  display.display();

  delay(200);
}
