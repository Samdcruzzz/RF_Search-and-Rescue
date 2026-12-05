#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <QMC5883LCompass.h>
#include <AccelStepper.h>
#include <math.h>

// Shared SPI1: SCK=PA5 (A5), MISO=PA6 (A6), MOSI=PA7 (A7)
// Shared RESET: PA8 (A8) - pulsed once in setup(), pass -1 to setPins()
// Channels: 0 -> 0 deg (RX1), 1 -> 90 deg (RX2), 2 -> 180 deg (RX3), 3 -> 270 deg (RX4)
const int PIN_RESET = PA8;
const int PIN_NSS[4]  = {PA4, PB0, PB1, PB10};
const int PIN_DIO0[4] = {PB12, PB13, PB14, PB15};
const float ANT_DEG[4] = {0.0f, 90.0f, 180.0f, 270.0f};

// Homing sensor & stepper pointer pins
const int PIN_HOME_SENSOR = PA1;  // A3144 DO -> A1 (INPUT_PULLUP)
const int STEP_IN1 = PB8;
const int STEP_IN2 = PB9;
const int STEP_IN3 = PA9;
const int STEP_IN4 = PA10;

// 28BYJ-48 half-step sequence = 4096 steps per 360 deg revolution
const long STEPS_PER_REV = 4096L;
const float CONF_THRESHOLD = 0.20f;
const float HYSTERESIS_DEG = 3.0f;

const uint8_t OLED_ADDR = 0x3C;
const int SCREEN_W = 128;
const int SCREEN_H = 64;

const uint8_t BEACON_ID = 0xB1;
const uint32_t SLOT_WAIT_MS = 60;
const float EMA_ALPHA = 0.35f;

const float DEG2RAD_F = 0.017453292f;
const float RAD2DEG_F = 57.29578f;
const uint32_t NO_SIGNAL_MS = 1500;

LoRaClass rx[4];
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
QMC5883LCompass compass;

// ULN2003 half-step sequence pin order: IN1, IN3, IN2, IN4
AccelStepper stepper(AccelStepper::HALF4WIRE, STEP_IN1, STEP_IN3, STEP_IN2, STEP_IN4);

struct PacketSlot {
  uint16_t seq;
  float strength[4];
  float snr[4];
  uint8_t gotMask;
  uint32_t firstMs;
} slot = {0, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, 0, 0};

bool emaInit = false;
float emaStrength[4] = {0.0f, 0.0f, 0.0f, 0.0f};
float lastPointedDeg = -999.0f;
uint32_t dropCount = 0;

bool oledOk = false;
bool coilsEnergized = false;
int32_t lastDoneSeq = -1;
uint32_t lastGoodMs = 0;
uint32_t lastIdleDrawMs = 0;

void releaseStepperCoils() {
  digitalWrite(STEP_IN1, LOW);
  digitalWrite(STEP_IN2, LOW);
  digitalWrite(STEP_IN3, LOW);
  digitalWrite(STEP_IN4, LOW);
}

float angDiffDeg(float a, float b) {
  float d = fmodf(fabsf(a - b), 360.0f);
  return (d > 180.0f) ? (360.0f - d) : d;
}

void showMessage(const char *line1, const char *line2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(line1);
  display.setCursor(0, 16);
  display.println(line2);
  display.display();
}

void homeStepper() {
  stepper.setMaxSpeed(500.0f);
  stepper.setAcceleration(300.0f);
  stepper.setCurrentPosition(0);
  stepper.setSpeed(400.0f);

  // Leave the magnet zone first if the needle starts on top of it
  while (digitalRead(PIN_HOME_SENSOR) == LOW && stepper.currentPosition() < STEPS_PER_REV) {
    stepper.runSpeed();
  }

  // Then rotate until the A3144 detects the magnet (active LOW)
  long limit = stepper.currentPosition() + STEPS_PER_REV + 256;
  while (digitalRead(PIN_HOME_SENSOR) == HIGH && stepper.currentPosition() < limit) {
    stepper.runSpeed();
  }

  stepper.setCurrentPosition(0);
  stepper.moveTo(0);
  releaseStepperCoils();
  coilsEnergized = false;
}

void pointStepper(float trueDeg, float conf) {
  if (conf < CONF_THRESHOLD) return;
  if (lastPointedDeg >= 0.0f && angDiffDeg(trueDeg, lastPointedDeg) < HYSTERESIS_DEG) return;

  long target = lroundf(trueDeg / 360.0f * (float)STEPS_PER_REV) % STEPS_PER_REV;
  long cur = stepper.currentPosition();
  long curMod = ((cur % STEPS_PER_REV) + STEPS_PER_REV) % STEPS_PER_REV;
  long delta = target - curMod;
  if (delta > STEPS_PER_REV / 2) delta -= STEPS_PER_REV;
  else if (delta < -STEPS_PER_REV / 2) delta += STEPS_PER_REV;

  stepper.moveTo(cur + delta);
  coilsEnergized = true;
  lastPointedDeg = trueDeg;
}

void drawBearing(uint16_t seq, float trueDeg, float relDeg, float magDeg, float conf) {
  if (!oledOk) return;
  char buf[24];

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  snprintf(buf, sizeof(buf), "SEQ %u  C %d.%02d", (unsigned)seq, (int)conf,
           (int)(conf * 100.0f) % 100);
  display.print(buf);

  display.setTextSize(3);
  display.setCursor(0, 12);
  snprintf(buf, sizeof(buf), "%3d", ((int)(trueDeg + 0.5f)) % 360);
  display.print(buf);

  display.setTextSize(1);
  display.setCursor(0, 40);
  snprintf(buf, sizeof(buf), "REL %3d  MAG %3d", ((int)(relDeg + 0.5f)) % 360,
           ((int)(magDeg + 0.5f)) % 360);
  display.print(buf);

  display.setCursor(0, 54);
  snprintf(buf, sizeof(buf), "%4d%4d%4d%4d", (int)lroundf(emaStrength[0]),
           (int)lroundf(emaStrength[1]), (int)lroundf(emaStrength[2]),
           (int)lroundf(emaStrength[3]));
  display.print(buf);

  display.display();
}

void processSlot() {
  // 1) EMA smoothing of SNR-adjusted strength (dBm)
  for (int i = 0; i < 4; i++) {
    if (!emaInit) {
      emaStrength[i] = slot.strength[i];
    } else {
      emaStrength[i] = EMA_ALPHA * slot.strength[i] + (1.0f - EMA_ALPHA) * emaStrength[i];
    }
  }
  emaInit = true;

  // 2) Linear power weights (normalised to the strongest channel) and 2D vector sum
  float maxS = emaStrength[0];
  for (int i = 1; i < 4; i++) {
    if (emaStrength[i] > maxS) maxS = emaStrength[i];
  }

  float sumX = 0.0f, sumY = 0.0f, sumW = 0.0f;
  for (int i = 0; i < 4; i++) {
    float w = powf(10.0f, (emaStrength[i] - maxS) / 10.0f);
    float rad = ANT_DEG[i] * DEG2RAD_F;
    sumX += w * cosf(rad);
    sumY += w * sinf(rad);
    sumW += w;
  }

  float relDeg = atan2f(sumY, sumX) * RAD2DEG_F;
  if (relDeg < 0.0f) relDeg += 360.0f;
  float conf = sqrtf(sumX * sumX + sumY * sumY) / sumW;

  // 3) Compass fusion -> true north-referenced bearing
  compass.read();
  float magDeg = (float)compass.getAzimuth();
  float trueDeg = fmodf(relDeg + magDeg, 360.0f);

  lastGoodMs = millis();

  // 4) Outputs: USB CSV
  Serial.print(slot.seq);
  Serial.print(',');
  Serial.print(slot.firstMs);
  for (int i = 0; i < 4; i++) {
    Serial.print(',');
    Serial.print(slot.strength[i], 1);
  }
  for (int i = 0; i < 4; i++) {
    Serial.print(',');
    Serial.print(slot.snr[i], 1);
  }
  Serial.print(',');
  Serial.print(relDeg, 1);
  Serial.print(',');
  Serial.print(magDeg, 1);
  Serial.print(',');
  Serial.print(trueDeg, 1);
  Serial.print(',');
  Serial.println(conf, 2);

  // Bluetooth JSON (5 Hz)
  Serial2.print("{\"b\":");
  Serial2.print(trueDeg, 1);
  Serial2.print(",\"c\":");
  Serial2.print(conf, 2);
  Serial2.print(",\"p\":[");
  for (int i = 0; i < 4; i++) {
    if (i > 0) Serial2.print(',');
    Serial2.print(emaStrength[i], 1);
  }
  Serial2.println("]}");

  // Stepper pointer and OLED
  pointStepper(trueDeg, conf);
  drawBearing(slot.seq, trueDeg, relDeg, magDeg, conf);
}

void storeSample(int ch, uint16_t seq, float strength, float snr) {
  if (lastDoneSeq == (int32_t)seq) return;  // late copy of an already processed ping

  if (slot.gotMask != 0 && slot.seq != seq) {
    dropCount++;  // previous ping never completed
    slot.gotMask = 0;
  }
  if (slot.gotMask == 0) {
    slot.seq = seq;
    slot.firstMs = millis();
  }

  slot.strength[ch] = strength;
  slot.snr[ch] = snr;
  slot.gotMask |= (uint8_t)(1 << ch);

  if (slot.gotMask == 0x0F) {
    processSlot();
    lastDoneSeq = (int32_t)seq;
    slot.gotMask = 0;
  }
}

void handlePacket(int ch) {
  int len = rx[ch].parsePacket();
  if (len == 3) {
    uint8_t id = (uint8_t)rx[ch].read();
    uint8_t hi = (uint8_t)rx[ch].read();
    uint8_t lo = (uint8_t)rx[ch].read();
    float rssi = (float)rx[ch].packetRssi();
    float snr = rx[ch].packetSnr();

    if (id == BEACON_ID) {
      uint16_t seq = ((uint16_t)hi << 8) | lo;
      float strength = rssi;
      if (snr < 0.0f) strength = rssi + snr;
      storeSample(ch, seq, strength, snr);
    }
  }
  rx[ch].receive();  // parsePacket() leaves the radio in standby: re-arm continuous RX
}

bool initRadio(int i) {
  pinMode(PIN_DIO0[i], INPUT);
  rx[i].setPins(PIN_NSS[i], -1, PIN_DIO0[i]);
  if (!rx[i].begin(866E6)) return false;
  rx[i].setSpreadingFactor(7);
  rx[i].setSignalBandwidth(125E3);
  rx[i].setCodingRate4(5);
  rx[i].setSyncWord(0x12);
  rx[i].enableCrc();
  rx[i].receive();
  return true;
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 1500) {
  }

  Serial2.begin(9600);  // Bluetooth HM-10 / HC-05 on PA2 (TX) / PA3 (RX)

  // Keep every radio deselected before the shared reset and first SPI access
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_NSS[i], OUTPUT);
    digitalWrite(PIN_NSS[i], HIGH);
  }

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);

  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();
  Wire.setClock(400000);

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  showMessage("Yagi DF", "Starting...");

  compass.init();

  // Shared hardware reset for all four RFM95W modules
  pinMode(PIN_RESET, OUTPUT);
  digitalWrite(PIN_RESET, LOW);
  delay(10);
  digitalWrite(PIN_RESET, HIGH);
  delay(20);

  for (int i = 0; i < 4; i++) {
    if (!initRadio(i)) {
      char msg[24];
      snprintf(msg, sizeof(msg), "RX%d init FAILED", i + 1);
      showMessage("LoRa error", msg);
      Serial.println(msg);
      while (1) {
        delay(1000);
      }
    }
  }

  pinMode(PIN_HOME_SENSOR, INPUT_PULLUP);
  pinMode(STEP_IN1, OUTPUT);
  pinMode(STEP_IN2, OUTPUT);
  pinMode(STEP_IN3, OUTPUT);
  pinMode(STEP_IN4, OUTPUT);
  showMessage("Homing pointer", "Please wait...");
  homeStepper();

  showMessage("Listening", "866.0 MHz SF7");
  Serial.println("seq,ms,p1,p2,p3,p4,snr1,snr2,snr3,snr4,rel_deg,mag_deg,true_deg,conf");
  lastGoodMs = millis();
}

void loop() {
  stepper.run();

  for (int ch = 0; ch < 4; ch++) {
    if (digitalRead(PIN_DIO0[ch]) == HIGH) {
      handlePacket(ch);
    }
    stepper.run();
  }

  if (slot.gotMask != 0 && (millis() - slot.firstMs) > SLOT_WAIT_MS) {
    dropCount++;  // not all four antennas heard this ping in time
    slot.gotMask = 0;
  }

  // De-energise the stepper coils once the needle has arrived
  if (coilsEnergized && stepper.distanceToGo() == 0) {
    releaseStepperCoils();
    coilsEnergized = false;
  }

  // Idle indicator when no complete ping has arrived for a while
  if ((millis() - lastGoodMs) > NO_SIGNAL_MS && (millis() - lastIdleDrawMs) > 500) {
    lastIdleDrawMs = millis();
    showMessage("NO SIGNAL", "Waiting for beacon");
  }
}
