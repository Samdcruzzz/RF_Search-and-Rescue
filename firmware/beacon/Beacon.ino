#include <SPI.h>
#include <LoRa.h>

// Beacon RFM95W -> STM32 Black Pill pin connections:
// NSS  -> A4  (PA4)
// SCK  -> A5  (PA5)
// MISO -> A6  (PA6)
// MOSI -> A7  (PA7)
// RST  -> A8  (PA8)
// DIO0 -> B12 (PB12)

const int PIN_NSS  = PA4;
const int PIN_RST  = PA8;
const int PIN_DIO0 = PB12;

const uint8_t  BEACON_ID    = 0xB1;
const uint32_t PING_PERIOD  = 200;  // 5 Hz (200 ms interval)
const int      TX_POWER_DBM = 14;   // Use 2 for close bench tests, 14 for range tests

uint16_t seq = 0;

void setup() {
  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, HIGH);

  LoRa.setPins(PIN_NSS, PIN_RST, PIN_DIO0);

  if (!LoRa.begin(866E6)) {
    while (1) {
      digitalWrite(PC13, !digitalRead(PC13));
      delay(150);
    }
  }

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(0x12);
  LoRa.enableCrc();
  LoRa.setTxPower(TX_POWER_DBM);
}

void loop() {
  uint32_t t0 = millis();

  digitalWrite(PC13, LOW);
  LoRa.beginPacket();
  LoRa.write(BEACON_ID);
  LoRa.write((uint8_t)(seq >> 8));
  LoRa.write((uint8_t)(seq & 0xFF));
  LoRa.endPacket();
  digitalWrite(PC13, HIGH);

  seq++;

  while ((millis() - t0) < PING_PERIOD) {
    // Wait until next 200 ms slot
  }
}
