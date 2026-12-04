/*
  ESP32-S3 SuperMini NRF24 RX TEST
  Serial Monitor only

  TEST PIN MAP:
    SCK  = GPIO12
    MOSI = GPIO11
    MISO = GPIO13
    CSN  = GPIO5
    CE   = GPIO6
*/

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

#define NRF_SCK   12
#define NRF_MOSI  11
#define NRF_MISO  13
#define NRF_CSN   5
#define NRF_CE    6

RF24 radio(NRF_CE, NRF_CSN);
const byte ADDRESS[6] = "DRN01";

struct __attribute__((packed)) TestPacket {
  uint32_t counter;
  uint32_t sentMs;
};

uint32_t rxCount = 0;
uint32_t lastRxMs = 0;

void setup() {
  Serial.begin(115200);
  delay(700);

  Serial.println();
  Serial.println("=== DRONE NRF24 RX TEST ===");
  Serial.println("CSN=GPIO5 CE=GPIO6");

  SPI.begin(NRF_SCK, NRF_MISO, NRF_MOSI, NRF_CSN);

  if (!radio.begin()) {
    Serial.println("ERROR: radio.begin() failed");
    while (1) delay(1000);
  }

  Serial.print("Chip connected: ");
  Serial.println(radio.isChipConnected() ? "YES" : "NO");

  radio.setChannel(108);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setAutoAck(true);
  radio.setCRCLength(RF24_CRC_16);
  radio.setRetries(3, 5);

  radio.openReadingPipe(1, ADDRESS);
  radio.startListening();

  Serial.println("RX ready...");
}

void loop() {
  if (radio.available()) {
    TestPacket p;
    radio.read(&p, sizeof(p));

    rxCount++;
    lastRxMs = millis();

    Serial.print("RX #");
    Serial.print(rxCount);
    Serial.print(" Counter=");
    Serial.print(p.counter);
    Serial.print(" Age=");
    Serial.print(millis() - p.sentMs);
    Serial.println(" ms");
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 1000) {
    lastStatus = millis();

    Serial.print("STATUS RX=");
    Serial.print(rxCount);
    Serial.print(" LastPacketAge=");

    if (lastRxMs == 0) {
      Serial.println("NONE");
    } else {
      Serial.print(millis() - lastRxMs);
      Serial.println(" ms");
    }
  }
}
