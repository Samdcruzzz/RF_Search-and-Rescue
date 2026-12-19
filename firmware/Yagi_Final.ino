#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <AccelStepper.h>
#include <math.h>

// =====================================================
// HARDWARE CONFIGURATION
// =====================================================

const int PIN_RESET = PA8;

const int PIN_NSS[4]  = {PA4, PB0, PB1, PB10};
const int PIN_DIO0[4] = {PB12, PB13, PB14, PB15};

const float ANT_DEG[4] = {
  0.0f, 90.0f, 180.0f, 270.0f
};

const int PIN_HOME_SENSOR = PA1;

const int STEP_IN1 = PB8;
const int STEP_IN2 = PB9;
const int STEP_IN3 = PA9;
const int STEP_IN4 = PA10;

const long STEPS_PER_REV = 4096L;

const float CONF_THRESHOLD = 0.20f;

const uint32_t HOME_TIMEOUT_MS = 30000;
const uint32_t BEACON_LOSS_TIMEOUT_MS = 1500;

const float HOME_SEARCH_SPEED = 150.0f;
const float HOME_RETURN_SPEED = 180.0f;

const float TRACK_MAX_SPEED = 250.0f;
const float TRACK_ACCELERATION = 120.0f;

const uint8_t BEARING_AVERAGE_COUNT = 5;
const uint8_t SECTOR_STABLE_COUNT = 3;

const uint8_t OLED_ADDR = 0x3C;
const int SCREEN_W = 128;
const int SCREEN_H = 64;

const uint8_t BEACON_ID = 0xB1;
const uint32_t SLOT_WAIT_MS = 60;

const float EMA_ALPHA = 0.35f;

// =====================================================
// CALIBRATION SETTINGS
// =====================================================

const float COMPASS_OFFSET_DEG = 0.0f;
const float REL_SIGN = 1.0f;

// PROVISIONAL one-position correction based on your East test only.
// Recalibrate using known beacon bearings before claiming 360-degree accuracy.
const float REL_OFFSET_DEG = -48.0f;

const float STEPPER_HOME_BEARING_DEG = 0.0f;
const float STEPPER_DIRECTION = 1.0f;
const float STEPPER_OFFSET_DEG = 0.0f;

const long LORA_SPI_HZ = 1000000L;

const uint32_t OLED_REFRESH_MS = 500;
const uint32_t MAG_SAMPLE_INTERVAL_MS = 200;
const uint32_t BT_INTERVAL_MS = 1000;

// =====================================================
// 16-DIRECTION SETTINGS
// =====================================================

const uint8_t STEPPER_SECTOR_COUNT = 16;
const float STEPPER_SECTOR_ANGLE = 22.5f;

// =====================================================
// OBJECTS
// =====================================================

LoRaClass rx[4];

Adafruit_SSD1306 display(
  SCREEN_W, SCREEN_H, &Wire, -1
);

AccelStepper stepper(
  AccelStepper::HALF4WIRE,
  STEP_IN1, STEP_IN3, STEP_IN2, STEP_IN4
);

// =====================================================
// PACKET STORAGE
// =====================================================

struct PacketSlot {
  uint16_t seq;
  float strength[4];
  float snr[4];
  uint8_t gotMask;
  uint32_t firstMs;
};

PacketSlot slot = {
  0,
  {0, 0, 0, 0},
  {0, 0, 0, 0},
  0,
  0
};

// =====================================================
// GLOBAL VARIABLES
// =====================================================

bool emaInit = false;
float emaStrength[4] = {0, 0, 0, 0};

uint32_t dropCount = 0;
bool oledReady = false;

bool radioReady[4] = {
  false, false, false, false
};

uint32_t rxPacketCount[4] = {0, 0, 0, 0};
uint32_t lastRxMs[4] = {0, 0, 0, 0};

bool rxSeen[4] = {
  false, false, false, false
};

uint32_t lastOledRefreshMs = 0;

// =====================================================
// MAGNETOMETER VARIABLES
// =====================================================

int magX = 0;
int magY = 0;
int magZ = 0;

float magHeadingDeg = 0.0f;

bool magReadingAvailable = false;
bool magSensorReady = false;

uint32_t lastMagReadMs = 0;

// =====================================================
// BEACON VARIABLES
// =====================================================

bool beaconSeen = false;
uint16_t latestBeaconSequence = 0;
uint32_t lastBeaconMs = 0;
bool beaconTrackingActive = false;

// =====================================================
// DIRECTION VARIABLES
// =====================================================

bool haveDirection = false;

float lastRelDeg = 0.0f;
float lastTrueDeg = 0.0f;
float lastMagDeg = 0.0f;
float lastConfidence = 0.0f;

uint16_t lastSequence = 0;

// =====================================================
// BLUETOOTH VARIABLES
// =====================================================

uint32_t lastBluetoothSendMs = 0;

// =====================================================
// STEPPER STATE
// =====================================================

enum HomingState {
  HOME_IDLE,
  HOME_SEARCH,
  HOME_DONE,
  HOME_FAILED
};

HomingState homingState = HOME_IDLE;

bool stepperHomed = false;
bool stepperFailed = false;
bool returningHome = false;

uint32_t homeStartMs = 0;

long homeSearchSteps = 0;
long returnSteps = 0;
long returnStepLimit = 0;

float returnDirection = 1.0f;

// Circular EMA for the combined bearing B (used by OLED, Bluetooth and stepper).
const float BEARING_EMA_ALPHA = 0.18f;
bool combinedBearingFilterInitialized = false;
float combinedBearingSin = 0.0f;
float combinedBearingCos = 1.0f;

// =====================================================
// STABLE SECTOR TRACKING VARIABLES
// =====================================================

// IMPORTANT: This filter receives B, not REL.

float bearingHistory[BEARING_AVERAGE_COUNT] = {0};

uint8_t bearingHistoryIndex = 0;
uint8_t bearingHistoryCount = 0;

int candidateSector = -1;
int stableSectorCount = 0;

int lastCommandedSector = -1;

// =====================================================
// ANGLE NORMALIZATION
// =====================================================

float normalize360(float angle) {

  while (angle < 0.0f) angle += 360.0f;
  while (angle >= 360.0f) angle -= 360.0f;

  return angle;
}

// =====================================================
// EIGHT-DIRECTION OLED CLASSIFICATION
// =====================================================

const char* getDirection8(float angleDeg) {

  static const char* directions[8] = {
    "N", "NE", "E", "SE",
    "S", "SW", "W", "NW"
  };

  float angle = normalize360(angleDeg);

  int sector = (int)floorf(
    (angle + 22.5f) / 45.0f
  );

  return directions[sector % 8];
}

// =====================================================
// SIXTEEN-DIRECTION STEPPER CLASSIFICATION
// =====================================================

const char* getDirection16(float angleDeg) {

  static const char* directions[16] = {
    "N", "NNE", "NE", "ENE",
    "E", "ESE", "SE", "SSE",
    "S", "SSW", "SW", "WSW",
    "W", "WNW", "NW", "NNW"
  };

  float angle = normalize360(angleDeg);

  int sector = (int)floorf(
    (angle + 11.25f) / 22.5f
  );

  return directions[sector % 16];
}

// =====================================================
// GET NEAREST 16-DIRECTION SECTOR
// =====================================================

int getNearest16Sector(float angleDeg) {

  float angle = normalize360(angleDeg);

  int sector = (int)floorf(
    (angle + 11.25f) / STEPPER_SECTOR_ANGLE
  );

  return sector % STEPPER_SECTOR_COUNT;
}

// =====================================================
// CIRCULAR BEARING AVERAGE
// =====================================================

void resetBearingFilter() {

  combinedBearingFilterInitialized = false;
  combinedBearingSin = 0.0f;
  combinedBearingCos = 1.0f;

  bearingHistoryIndex = 0;
  bearingHistoryCount = 0;

  for (int i = 0; i < BEARING_AVERAGE_COUNT; i++) {
    bearingHistory[i] = 0.0f;
  }

  candidateSector = -1;
  stableSectorCount = 0;
}

float filterCombinedBearing(float newBearing) {

  float angleRad =
    normalize360(newBearing) * (float)M_PI / 180.0f;

  float sampleSin = sinf(angleRad);
  float sampleCos = cosf(angleRad);

  if (!combinedBearingFilterInitialized) {

    combinedBearingSin = sampleSin;
    combinedBearingCos = sampleCos;

    combinedBearingFilterInitialized = true;

  } else {

    combinedBearingSin =
      BEARING_EMA_ALPHA * sampleSin +
      (1.0f - BEARING_EMA_ALPHA) * combinedBearingSin;

    combinedBearingCos =
      BEARING_EMA_ALPHA * sampleCos +
      (1.0f - BEARING_EMA_ALPHA) * combinedBearingCos;
  }

  float filtered =
    atan2f(combinedBearingSin, combinedBearingCos) *
    180.0f / (float)M_PI;

  return normalize360(filtered);
}

float getAverageBearing(float newBearing) {

  bearingHistory[bearingHistoryIndex] =
    normalize360(newBearing);

  bearingHistoryIndex =
    (bearingHistoryIndex + 1) % BEARING_AVERAGE_COUNT;

  if (bearingHistoryCount < BEARING_AVERAGE_COUNT) {
    bearingHistoryCount++;
  }

  float sumSin = 0.0f;
  float sumCos = 0.0f;

  for (int i = 0; i < bearingHistoryCount; i++) {

    float rad =
      bearingHistory[i] * (float)M_PI / 180.0f;

    sumSin += sinf(rad);
    sumCos += cosf(rad);
  }

  float average =
    atan2f(sumSin, sumCos) *
    180.0f / (float)M_PI;

  return normalize360(average);
}

// =====================================================
// STEPPER CONTROL
// =====================================================

void releaseStepperCoils() {

  digitalWrite(STEP_IN1, LOW);
  digitalWrite(STEP_IN2, LOW);
  digitalWrite(STEP_IN3, LOW);
  digitalWrite(STEP_IN4, LOW);
}

void showStepperMessage(const char *message) {

  if (!oledReady) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  display.println(message);
  display.display();
}

// =====================================================
// STARTUP HOMING
// =====================================================

void startHoming() {

  stepper.setMaxSpeed(300.0f);
  stepper.setAcceleration(250.0f);
  stepper.setCurrentPosition(0);

  homeStartMs = millis();
  homeSearchSteps = 0;

  stepperHomed = false;
  stepperFailed = false;
  returningHome = false;

  resetBearingFilter();
  lastCommandedSector = -1;

  if (digitalRead(PIN_HOME_SENSOR) == LOW) {

    stepper.setCurrentPosition(0);

    stepperHomed = true;
    homingState = HOME_DONE;

    releaseStepperCoils();

    showStepperMessage("HOME SUCCESS - 0 DEG");
    return;
  }

  stepper.setSpeed(HOME_SEARCH_SPEED);

  homingState = HOME_SEARCH;

  showStepperMessage("SEARCHING FOR HOME...");
}

void failHoming() {

  stepper.setCurrentPosition(
    stepper.currentPosition()
  );

  releaseStepperCoils();

  stepperHomed = false;
  stepperFailed = true;
  returningHome = false;

  homingState = HOME_FAILED;

  showStepperMessage("STEPPER HOME ERROR");
}

void finishHoming() {

  stepper.setCurrentPosition(0);

  stepperHomed = true;
  stepperFailed = false;
  returningHome = false;

  homingState = HOME_DONE;

  resetBearingFilter();
  lastCommandedSector = -1;

  releaseStepperCoils();

  showStepperMessage("HOME SUCCESS - 0 DEG");
}

void serviceHoming() {

  if (homingState != HOME_SEARCH) return;

  if (digitalRead(PIN_HOME_SENSOR) == LOW) {

    finishHoming();
    return;
  }

  if (
    millis() - homeStartMs > HOME_TIMEOUT_MS ||
    homeSearchSteps >= (STEPS_PER_REV + 256L)
  ) {

    failHoming();
    return;
  }

  if (stepper.runSpeed()) {
    homeSearchSteps++;
  }
}

// =====================================================
// AUTOMATIC RETURN TO HOME
// =====================================================

void startReturnHome() {

  if (!stepperHomed || stepperFailed || returningHome) {
    return;
  }

  if (digitalRead(PIN_HOME_SENSOR) == LOW) {

    stepper.setCurrentPosition(0);

    releaseStepperCoils();

    showStepperMessage("HOME - 0 DEG");
    return;
  }

  stepper.setCurrentPosition(
    stepper.currentPosition()
  );

  long positionInRev =
    stepper.currentPosition() % STEPS_PER_REV;

  if (positionInRev < 0) {
    positionInRev += STEPS_PER_REV;
  }

  long clockwiseSteps =
    (STEPS_PER_REV - positionInRev) % STEPS_PER_REV;

  long counterSteps = positionInRev;

  if (clockwiseSteps <= counterSteps) {

    returnDirection = 1.0f;
    returnStepLimit = clockwiseSteps + 256L;

  } else {

    returnDirection = -1.0f;
    returnStepLimit = counterSteps + 256L;
  }

  if (returnStepLimit > (STEPS_PER_REV / 2L + 256L)) {
    returnStepLimit = STEPS_PER_REV / 2L + 256L;
  }

  returnSteps = 0;
  homeStartMs = millis();

  returningHome = true;

  stepper.setMaxSpeed(250.0f);

  stepper.setSpeed(
    returnDirection * HOME_RETURN_SPEED
  );

  showStepperMessage("BEACON LOST - RETURN");
}

void serviceReturnHome() {

  if (!returningHome) return;

  if (digitalRead(PIN_HOME_SENSOR) == LOW) {

    stepper.setCurrentPosition(0);

    stepperHomed = true;
    returningHome = false;

    releaseStepperCoils();

    showStepperMessage("HOME - 0 DEG");
    return;
  }

  if (
    millis() - homeStartMs > HOME_TIMEOUT_MS ||
    returnSteps >= returnStepLimit
  ) {

    returningHome = false;

    stepperHomed = false;
    stepperFailed = true;

    releaseStepperCoils();

    showStepperMessage("RETURN HOME ERROR");
    return;
  }

  if (stepper.runSpeed()) {
    returnSteps++;
  }
}

// =====================================================
// RESUME TRACKING WHEN BEACON RETURNS
// =====================================================

void resumeTrackingIfReturning() {

  if (!returningHome) return;

  if (digitalRead(PIN_HOME_SENSOR) == LOW) {

    stepper.setCurrentPosition(0);

  } else {

    stepper.setCurrentPosition(
      stepper.currentPosition()
    );
  }

  returningHome = false;

  resetBearingFilter();
  lastCommandedSector = -1;

  showStepperMessage("BEACON FOUND - TRACK");
}

// =====================================================
// BEACON LOSS DETECTION
// =====================================================

void serviceBeaconTimeout() {

  if (!beaconTrackingActive) return;

  if (
    millis() - lastBeaconMs >=
    BEACON_LOSS_TIMEOUT_MS
  ) {

    beaconTrackingActive = false;

    resetBearingFilter();
    lastCommandedSector = -1;

    startReturnHome();
  }
}

// =====================================================
// FIXED 16-SECTOR STEPPER TRACKING
// INPUT = B (COMBINED BEARING)
// NOT REL
// =====================================================

void updateStepperPointer(
  float bearingBDeg,
  float confidence
) {

  if (!stepperHomed || stepperFailed) return;
  if (returningHome) return;
  if (confidence < CONF_THRESHOLD) return;

  // 1. AVERAGE COMBINED BEARING B

  float averageBearing =
    getAverageBearing(bearingBDeg);

  // 2. SELECT NEAREST 22.5-DEGREE SECTOR

  int newSector =
    getNearest16Sector(averageBearing);

  // 3. CHECK SECTOR STABILITY

  if (newSector == candidateSector) {

    if (stableSectorCount < SECTOR_STABLE_COUNT) {
      stableSectorCount++;
    }

  } else {

    candidateSector = newSector;
    stableSectorCount = 1;
  }

  if (stableSectorCount < SECTOR_STABLE_COUNT) {
    return;
  }

  // 4. IGNORE ALREADY-COMMANDED SECTOR

  if (newSector == lastCommandedSector) {
    return;
  }

  // 5. FINISH CURRENT MOVEMENT BEFORE NEW TARGET

  if (stepper.distanceToGo() != 0) {
    return;
  }

  // 6. FIXED 16-DIRECTION CENTRE

  float sectorBearing =
    newSector * STEPPER_SECTOR_ANGLE;

  // 7. MECHANICAL CORRECTION

  float targetDeg = normalize360(
    (STEPPER_DIRECTION *
     (sectorBearing - STEPPER_HOME_BEARING_DEG))
    + STEPPER_OFFSET_DEG
  );

  // 8. CURRENT MOTOR POSITION

  long currentSteps = stepper.currentPosition();

  long wrappedSteps = currentSteps % STEPS_PER_REV;

  if (wrappedSteps < 0) {
    wrappedSteps += STEPS_PER_REV;
  }

  float currentDeg =
    ((float)wrappedSteps * 360.0f) /
    (float)STEPS_PER_REV;

  // 9. SHORTEST ROTATION

  float deltaDeg = fmodf(
    targetDeg - currentDeg + 540.0f,
    360.0f
  ) - 180.0f;

  // 10. CONVERT TO STEPS

  long deltaSteps = lroundf(
    (deltaDeg / 360.0f) *
    (float)STEPS_PER_REV
  );

  long targetSteps = currentSteps + deltaSteps;

  // 11. SEND FIXED TARGET

  stepper.setMaxSpeed(TRACK_MAX_SPEED);
  stepper.setAcceleration(TRACK_ACCELERATION);

  stepper.moveTo(targetSteps);

  lastCommandedSector = newSector;

  // 12. SERIAL DEBUG

  Serial.print("B INPUT:");
  Serial.print(bearingBDeg, 1);

  Serial.print(" AVERAGE B:");
  Serial.print(averageBearing, 1);

  Serial.print(" STEPPER DIRECTION:");
  Serial.print(getDirection16(sectorBearing));

  Serial.print(" SECTOR CENTRE:");
  Serial.print(sectorBearing, 1);

  Serial.print(" MOTOR TARGET:");
  Serial.println(targetDeg, 1);
}

// =====================================================
// STEPPER SERVICE
// =====================================================

void serviceStepper() {

  if (homingState == HOME_SEARCH) {

    serviceHoming();
    return;
  }

  if (returningHome) {

    serviceReturnHome();
    return;
  }

  if (
    stepperHomed &&
    stepper.distanceToGo() != 0
  ) {

    stepper.run();

  } else if (stepperHomed) {

    releaseStepperCoils();
  }
}

// =====================================================
// RSSI CALCULATION
// =====================================================

float adjustedStrength(LoRaClass &radio) {

  // packetRssi() is already the received signal-strength estimate.
  // Do not add SNR to it; that would distort channel-to-channel comparison.
  return radio.packetRssi();
}

// =====================================================
// QMC5883L DIRECT REGISTER ACCESS
// =====================================================

bool readQMC(byte reg, byte *data, byte len) {

  Wire.beginTransmission(0x0D);

  Wire.write(reg);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  byte count = Wire.requestFrom(
    (uint8_t)0x0D,
    len
  );

  if (count != len) {
    return false;
  }

  for (byte i = 0; i < len; i++) {

    if (!Wire.available()) {
      return false;
    }

    data[i] = Wire.read();
  }

  return true;
}

bool writeQMC(byte reg, byte value) {

  Wire.beginTransmission(0x0D);

  Wire.write(reg);
  Wire.write(value);

  return (Wire.endTransmission() == 0);
}

bool initializeQMC() {

  if (!writeQMC(0x0A, 0x80)) {
    return false;
  }

  delay(100);

  if (!writeQMC(0x09, 0x09)) {
    return false;
  }

  delay(100);

  return true;
}

// =====================================================
// READ MAGNETOMETER
// =====================================================

void serviceCompass() {

  if (!magSensorReady) return;

  if (
    millis() - lastMagReadMs <
    MAG_SAMPLE_INTERVAL_MS
  ) {
    return;
  }

  lastMagReadMs = millis();

  byte status = 0;
  byte data[6];

  if (!readQMC(0x06, &status, 1)) return;

  if ((status & 0x01) == 0) return;

  if (!readQMC(0x00, data, 6)) return;

  magX = (int16_t)(
    ((uint16_t)data[1] << 8) | data[0]
  );

  magY = (int16_t)(
    ((uint16_t)data[3] << 8) | data[2]
  );

  magZ = (int16_t)(
    ((uint16_t)data[5] << 8) | data[4]
  );

  float heading =
    atan2f((float)magY, (float)magX)
    * 180.0f / (float)M_PI;

  heading += COMPASS_OFFSET_DEG;

  magHeadingDeg = normalize360(heading);

  magReadingAvailable = true;
}

float readCompassHeadingDeg() {
  return magHeadingDeg;
}

// =====================================================
// BLUETOOTH OUTPUT - COMPACT JSON
// =====================================================

void serviceBluetooth() {

  if (
    millis() - lastBluetoothSendMs <
    BT_INTERVAL_MS
  ) {
    return;
  }

  lastBluetoothSendMs = millis();

  bool beaconActive =
    beaconSeen &&
    (millis() - lastBeaconMs < BEACON_LOSS_TIMEOUT_MS);

  bool bearingValid =
    haveDirection &&
    beaconTrackingActive &&
    beaconActive;

  const char* stepperDirection;

  if (returningHome) {

    stepperDirection = "HOME";

  } else if (stepperFailed) {

    stepperDirection = "ERROR";

  } else if (lastCommandedSector >= 0) {

    stepperDirection =
      getDirection16(
        lastCommandedSector * STEPPER_SECTOR_ANGLE
      );

  } else if (stepperHomed) {

    stepperDirection = "HOME";

  } else {

    stepperDirection = "WAIT";
  }

  Serial2.println("{");

  Serial2.print("  \"valid\": ");
  Serial2.print(bearingValid ? "true" : "false");
  Serial2.println(",");

  Serial2.print("  \"bearing\": ");

  if (bearingValid) {

    int bearingRounded = (int)lroundf(
      normalize360(lastTrueDeg)
    ) % 360;

    Serial2.print(bearingRounded);

  } else {

    Serial2.print("null");
  }

  Serial2.println(",");

  Serial2.print("  \"direction\": \"");

  if (bearingValid) {
    Serial2.print(getDirection8(lastTrueDeg));
  } else {
    Serial2.print("WAIT");
  }

  Serial2.println("\",");

  Serial2.print("  \"confidence\": ");

  if (bearingValid) {
    Serial2.print(lastConfidence, 2);
  } else {
    Serial2.print("0.00");
  }

  Serial2.println(",");

  Serial2.print("  \"stepper\": \"");
  Serial2.print(stepperDirection);
  Serial2.println("\",");

  Serial2.print("  \"beacon\": ");
  Serial2.println(beaconActive ? "true" : "false");

  Serial2.println("}");
  Serial2.println();
}

// =====================================================
// OLED DISPLAY
// EIGHT-DIRECTION DISPLAY PRESERVED
// =====================================================

void renderDisplay() {

  if (!oledReady) return;

  bool beaconActive =
    beaconSeen &&
    (millis() - lastBeaconMs < BEACON_LOSS_TIMEOUT_MS);

  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);

  display.print("YAGI FINDER ");
  display.print(beaconActive ? "BCN:ON" : "BCN:WAIT");

  display.setCursor(0, 12);
  display.setTextSize(2);

  if (haveDirection) {

    int bearingRounded = (int)lroundf(
      normalize360(lastTrueDeg)
    ) % 360;

    display.print(getDirection8(lastTrueDeg));
    display.print(" ");

    if (bearingRounded < 100) display.print("0");
    if (bearingRounded < 10) display.print("0");

    display.print(bearingRounded);
    display.print((char)247);

  } else {

    display.print("WAITING");
  }

  display.setTextSize(1);
  display.setCursor(0, 30);

  display.print("REL:");

  if (haveDirection) display.print(lastRelDeg, 1);
  else display.print("---");

  display.print(" MAG:");

  if (magReadingAvailable) display.print(magHeadingDeg, 1);
  else display.print("---");

  display.setCursor(0, 40);

  display.print("X:");
  display.print(magX);

  display.print(" Y:");
  display.print(magY);

  display.setCursor(0, 48);

  display.print("Z:");
  display.print(magZ);

  display.print(" C:");

  if (haveDirection) display.print(lastConfidence, 2);
  else display.print("---");

  display.setCursor(0, 56);

  display.print("RX:");

  for (int i = 0; i < 4; i++) {

    bool active =
      rxSeen[i] &&
      (millis() - lastRxMs[i] < 1000);

    display.print(active ? '1' : '0');
  }

  display.print(" H:");

  if (stepperFailed) display.print("ERR");
  else if (returningHome) display.print("RET");
  else if (stepperHomed) display.print("OK");
  else display.print("...");

  display.display();
}

// =====================================================
// UPDATE OLED VALUES
// =====================================================

void updateDisplay(
  float relDeg,
  float trueDeg,
  float magDeg,
  float confidence,
  uint16_t seq
) {

  lastRelDeg = relDeg;
  lastTrueDeg = trueDeg;
  lastMagDeg = magDeg;
  lastConfidence = confidence;
  lastSequence = seq;

  haveDirection = true;

  renderDisplay();
}

// =====================================================
// DIRECTION CALCULATION
// =====================================================

void processCompleteSlot(const PacketSlot &s) {

  // RSSI EMA FILTERING

  for (int i = 0; i < 4; i++) {

    if (!emaInit) {

      emaStrength[i] = s.strength[i];

    } else {

      emaStrength[i] =
        EMA_ALPHA * s.strength[i] +
        (1.0f - EMA_ALPHA) * emaStrength[i];
    }
  }

  emaInit = true;

  beaconTrackingActive = true;

  resumeTrackingIfReturning();

  // VECTOR CALCULATION

  float sumX = 0.0f;
  float sumY = 0.0f;
  float sumW = 0.0f;

  for (int i = 0; i < 4; i++) {

    float weight = powf(
      10.0f,
      emaStrength[i] / 10.0f
    );

    sumW += weight;

    float rad =
      ANT_DEG[i] * (float)M_PI / 180.0f;

    sumX += weight * cosf(rad);
    sumY += weight * sinf(rad);
  }

  // CONFIDENCE

  float vecMag = sqrtf(
    sumX * sumX + sumY * sumY
  );

  float confidence =
    (sumW > 0.0f) ? (vecMag / sumW) : 0.0f;

  // RELATIVE BEARING

  float rawRelDeg =
    atan2f(sumY, sumX) *
    180.0f / (float)M_PI;

  rawRelDeg = normalize360(rawRelDeg);

  float relDeg = normalize360(
    (REL_SIGN * rawRelDeg) + REL_OFFSET_DEG
  );

  // MAGNETIC HEADING

  float magDeg = readCompassHeadingDeg();

  // COMBINED BEARING B

  float rawCombinedDeg = normalize360(magDeg + relDeg);

  // Smooth B circularly so 359/0-degree transitions remain correct.
  // The same filtered B is sent to OLED, Bluetooth and the stepper.
  float trueDeg = filterCombinedBearing(rawCombinedDeg);

  const char* direction8 = getDirection8(trueDeg);

  // SERIAL DIAGNOSTICS

  Serial.print(s.seq);
  Serial.print(",");
  Serial.print(s.firstMs);

  for (int i = 0; i < 4; i++) {
    Serial.print(",");
    Serial.print(s.strength[i], 1);
  }

  for (int i = 0; i < 4; i++) {
    Serial.print(",");
    Serial.print(s.snr[i], 1);
  }

  Serial.print(",");
  Serial.print(relDeg, 1);

  Serial.print(",");
  Serial.print(magDeg, 1);

  Serial.print(",");
  Serial.print(trueDeg, 1);

  Serial.print(",");
  Serial.print(direction8);

  Serial.print(",");
  Serial.println(confidence, 2);

  // UPDATE OLED

  updateDisplay(
    relDeg,
    trueDeg,
    magDeg,
    confidence,
    s.seq
  );

  // STEPPER FOLLOWS B (COMBINED BEARING), NOT REL.

  updateStepperPointer(
    trueDeg,
    confidence
  );
}

// =====================================================
// PACKET SLOT MANAGEMENT
// =====================================================

void flushSlot() {

  if (slot.gotMask == 0x0F) {

    processCompleteSlot(slot);

  } else if (slot.gotMask != 0) {

    dropCount++;
  }

  slot.gotMask = 0;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // BLUETOOTH

  Serial2.setRx(PA3);
  Serial2.setTx(PA2);
  Serial2.begin(9600);

  delay(500);

  // STEPPER AND HALL SENSOR

  pinMode(PIN_HOME_SENSOR, INPUT);

  pinMode(STEP_IN1, OUTPUT);
  pinMode(STEP_IN2, OUTPUT);
  pinMode(STEP_IN3, OUTPUT);
  pinMode(STEP_IN4, OUTPUT);

  releaseStepperCoils();

  // ONBOARD LED

  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, HIGH);

  // I2C CONFIGURATION

  Wire.setSDA(PB7);
  Wire.setSCL(PB6);

  Wire.begin();
  Wire.setClock(100000);

  // OLED INITIALIZATION

  oledReady = display.begin(
    SSD1306_SWITCHCAPVCC,
    OLED_ADDR
  );

  if (!oledReady) {
    oledReady = display.begin(
      SSD1306_SWITCHCAPVCC,
      0x3D
    );
  }

  if (oledReady) {

    display.setRotation(2);
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("BOOTING...");
    display.display();

  } else {

    Serial.println("OLED initialization failed");
  }

  // SPI CONFIGURATION

  SPI.setMISO(PA6);
  SPI.setMOSI(PA7);
  SPI.setSCLK(PA5);

  SPI.begin();

  // SHARED LORA RESET

  pinMode(PIN_RESET, OUTPUT);

  digitalWrite(PIN_RESET, LOW);
  delay(15);

  digitalWrite(PIN_RESET, HIGH);
  delay(15);

  // INITIALIZE FOUR LORA RECEIVERS

  for (int i = 0; i < 4; i++) {

    pinMode(PIN_NSS[i], OUTPUT);
    digitalWrite(PIN_NSS[i], HIGH);

    pinMode(PIN_DIO0[i], INPUT);

    rx[i].setPins(
      PIN_NSS[i],
      -1,
      PIN_DIO0[i]
    );

    rx[i].setSPIFrequency(LORA_SPI_HZ);

    if (!rx[i].begin(866E6)) {

      Serial.print("RX");
      Serial.print(i + 1);
      Serial.println(" init failed");

      radioReady[i] = false;
      continue;
    }

    radioReady[i] = true;

    rx[i].setSpreadingFactor(7);
    rx[i].setSignalBandwidth(125E3);
    rx[i].setCodingRate4(5);
    rx[i].setSyncWord(0x12);
    rx[i].enableCrc();
    rx[i].setGain(1);
  }

  // INITIALIZE QMC5883L

  magSensorReady = initializeQMC();

  if (!magSensorReady) {
    Serial.println("QMC5883L initialization failed");
  }

  // FIRST MAGNETOMETER READ

  lastMagReadMs =
    millis() - MAG_SAMPLE_INTERVAL_MS;

  serviceCompass();

  // START STEPPER HOMING

  startHoming();

  // SERIAL INFORMATION

  Serial.println(
    "Direction CSV: seq,ms,p1,p2,p3,p4,snr1,snr2,snr3,snr4,rel_deg,mag_deg,B_deg,direction,conf"
  );

  Serial.println("Stepper mode: 16 fixed directions");
  Serial.println("Stepper input: B = MAG + REL");
  Serial.println("Stepper sector interval: 22.5 degrees");

  Serial.print("Radio ready: ");

  for (int i = 0; i < 4; i++) {

    Serial.print(radioReady[i] ? '1' : '0');

    if (i < 3) Serial.print(' ');
  }

  Serial.println();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // READ MAGNETOMETER

  serviceCompass();

  // SERVICE STEPPER

  serviceStepper();

  // SCAN ALL FOUR LORA RECEIVERS

  for (int i = 0; i < 4; i++) {

    if (!radioReady[i]) continue;

    int pktSize = rx[i].parsePacket();

    if (pktSize <= 0) continue;

    // EXPECTED PACKET LENGTH: 3 BYTES

    if (pktSize != 3) {

      while (rx[i].available()) {
        rx[i].read();
      }

      continue;
    }

    // READ BEACON ID

    uint8_t id = (uint8_t)rx[i].read();

    // READ SEQUENCE NUMBER

    uint16_t s =
      ((uint16_t)rx[i].read() << 8) |
      (uint8_t)rx[i].read();

    // CHECK BEACON ID

    if (id != BEACON_ID) continue;

    // UPDATE RECEIVER STATUS

    rxPacketCount[i]++;
    rxSeen[i] = true;
    lastRxMs[i] = millis();

    // UPDATE BEACON STATUS

    beaconSeen = true;
    latestBeaconSequence = s;
    lastBeaconMs = millis();

    // HANDLE SEQUENCE CHANGE

    if (
      slot.gotMask != 0 &&
      s != slot.seq
    ) {
      flushSlot();
    }

    // START NEW PACKET SLOT

    if (slot.gotMask == 0) {

      slot.seq = s;
      slot.firstMs = millis();
    }

    // STORE RSSI AND SNR

    slot.strength[i] = adjustedStrength(rx[i]);
    slot.snr[i] = rx[i].packetSnr();

    // UPDATE RECEIVED MASK

    slot.gotMask |= (1U << i);

    // ALL FOUR RECEIVERS RECEIVED PACKET

    if (slot.gotMask == 0x0F) {
      flushSlot();
    }
  }

  // EXPIRE INCOMPLETE PACKET SLOTS

  if (
    slot.gotMask != 0 &&
    (millis() - slot.firstMs) > SLOT_WAIT_MS
  ) {
    flushSlot();
  }

  // BEACON LOSS: RETURN TO HOME

  serviceBeaconTimeout();

  // PERIODIC OLED REFRESH

  if (
    oledReady &&
    (millis() - lastOledRefreshMs >= OLED_REFRESH_MS)
  ) {

    lastOledRefreshMs = millis();

    renderDisplay();
  }

  // BLUETOOTH: SEND JSON EVERY SECOND

  serviceBluetooth();
}