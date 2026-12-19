
#include <SPI.h>
#include <LoRa.h>

#define PIN_NSS   PA4
#define PIN_RST   PA8
#define PIN_DIO0  PB12
#define PIN_LED   PC13

const uint8_t BEACON_ID = 0xB1;
const uint32_t PING_PERIOD_MS = 200;
const int TX_POWER_DBM = 14;

uint16_t seq = 0;

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);  // LED OFF

  SPI.setMISO(PA6);
  SPI.setMOSI(PA7);
  SPI.setSCLK(PA5);
  SPI.begin();

  LoRa.setPins(PIN_NSS, PIN_RST, PIN_DIO0);
  LoRa.setSPIFrequency(1000000);

  // FAILURE: 3 blinks, then 3-second pause
  if (!LoRa.begin(866E6)) {
    while (1) {
      for (int i = 0; i < 3; i++) {
        digitalWrite(PIN_LED, LOW);
        delay(150);
        digitalWrite(PIN_LED, HIGH);
        delay(150);
      }
      delay(3000);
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
  static uint32_t lastBlink = 0;
  static uint32_t ledOnTime = 0;
  static bool ledIsOn = false;

  uint32_t now = millis();

  // SUCCESS: 1 blink every 3 seconds
  if (!ledIsOn && now - lastBlink >= 3000) {
    digitalWrite(PIN_LED, LOW);
    ledIsOn = true;
    ledOnTime = now;
    lastBlink = now;
  }

  // Turn LED OFF after 100 ms
  if (ledIsOn && now - ledOnTime >= 100) {
    digitalWrite(PIN_LED, HIGH);
    ledIsOn = false;
  }

  // Transmit beacon packet every 200 ms
  static uint32_t lastTx = 0;

  if (now - lastTx >= PING_PERIOD_MS) {
    lastTx = now;

    if (LoRa.beginPacket()) {
      LoRa.write(BEACON_ID);
      LoRa.write((uint8_t)(seq >> 8));
      LoRa.write((uint8_t)(seq & 0xFF));

      LoRa.endPacket();
      seq++;
    }
  }
}
