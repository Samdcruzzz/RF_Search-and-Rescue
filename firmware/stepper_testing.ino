
#include <Arduino.h>
#include <Wire.h>
#include <AccelStepper.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- STEPPER MOTOR PINS ----------------
#define STEP_IN1 PB8
#define STEP_IN2 PB9
#define STEP_IN3 PA9
#define STEP_IN4 PA10

// ---------------- HALL SENSOR ----------------
#define HALL_PIN PA1

// ---------------- OLED ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  -1
);

// ---------------- STEPPER CONFIGURATION ----------------
AccelStepper stepper(
  AccelStepper::HALF4WIRE,
  STEP_IN1,
  STEP_IN3,
  STEP_IN2,
  STEP_IN4
);

const float HOME_SPEED = 100.0;
const long MAX_SEARCH_STEPS = 4608;
const unsigned long HOME_TIMEOUT = 60000;

// ---------------- SENSOR FUNCTION ----------------
bool hallDetected() {
  return digitalRead(HALL_PIN) == LOW;
}

// ---------------- OLED MESSAGE ----------------
void showMessage(const char *line1, const char *line2) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 15);
  display.println(line1);

  display.setCursor(0, 35);
  display.println(line2);

  display.display();
}

// ---------------- SETUP ----------------
void setup() {

  Serial.begin(9600);

  // Hall sensor
  pinMode(HALL_PIN, INPUT);

  // OLED I2C pins
  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();

  display.begin(
    SSD1306_SWITCHCAPVCC,
    OLED_ADDR
  );

  display.setRotation(2);

  // Stepper configuration
  stepper.setMaxSpeed(200);
  stepper.setSpeed(HOME_SPEED);

  showMessage("HOMING SYSTEM", "INITIALIZING...");

  delay(1000);

  // ---------------- CHECK HOME POSITION ----------------

  if (hallDetected()) {

    stepper.setCurrentPosition(0);

    showMessage("HOME SUCCESS", "POSITION: 0");

    Serial.println("HOME SUCCESS - POSITION 0");

    return;
  }

  // ---------------- SEARCH FOR HOME ----------------

  showMessage("SEARCHING...", "PLEASE WAIT");

  Serial.println("SEARCHING FOR HOME");

  unsigned long startTime = millis();

  long actualSteps = 0;

  while (
    !hallDetected() &&
    actualSteps < MAX_SEARCH_STEPS &&
    millis() - startTime < HOME_TIMEOUT
  ) {

    // Count only when the motor actually takes a step
    if (stepper.runSpeed()) {
      actualSteps++;
    }

  }

  // ---------------- HOMING RESULT ----------------

  if (hallDetected()) {

    stepper.setCurrentPosition(0);

    showMessage("HOME SUCCESS", "POSITION: 0");

    Serial.println("HOME SUCCESS - POSITION 0");

  }

  else {

    showMessage("HOME ERROR", "MAGNET NOT FOUND");

    Serial.println("HOME ERROR - MAGNET NOT FOUND");

    stepper.disableOutputs();
  }
}

// ---------------- LOOP ----------------
void loop() {

  // Motor remains at the homed position.
}
