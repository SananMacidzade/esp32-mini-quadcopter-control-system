/*
  ESP32-S3 SuperMini + NRF24L01
  V5 kumanda kodu ile uyumlu minimal RF / ACK telemetry testi
  Arduino IDE uyumlu
*/

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

#define NRF_SCK   12
#define NRF_MOSI  11
#define NRF_MISO  13
#define NRF_CSN   14
#define NRF_CE    15

RF24 radio(NRF_CE, NRF_CSN);
const byte PIPE_ADDR[6] = "DRN01";

struct __attribute__((packed)) TxPacket {
  int16_t  throttle;
  int16_t  yaw;
  int16_t  pitch;
  int16_t  roll;
  uint8_t  flags;
  uint16_t pktCount;
  uint8_t  checksum;
};

struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;
  uint8_t  version;
  uint8_t  statusFlags;
  uint8_t  errorCode;
  int16_t  roll10;
  int16_t  pitch10;
  int16_t  yaw10;
  uint16_t batteryMv;
  uint16_t imuErrSat;
  uint16_t pktRxSat;
  uint8_t  checksum;
};

#define ERR_OK 0

TxPacket rx;
TelemetryPacket tel;

uint32_t validPacketCount = 0;
uint32_t badPacketCount   = 0;
uint32_t lastPacketMs     = 0;
bool radioStarted = false;

uint8_t xorChecksumTx(const TxPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t cs = 0;
  for (uint8_t i = 0; i < sizeof(TxPacket) - 1; i++) cs ^= b[i];
  return cs;
}

uint8_t xorChecksumTelemetry(const TelemetryPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t cs = 0;
  for (uint8_t i = 0; i < sizeof(TelemetryPacket) - 1; i++) cs ^= b[i];
  return cs;
}

void prepareTelemetry() {
  tel.magic = 0xA5;
  tel.version = 5;
  tel.statusFlags = 0;

  if (rx.flags & (1 << 0)) tel.statusFlags |= (1 << 0);

  tel.errorCode = ERR_OK;
  tel.roll10 = 0;
  tel.pitch10 = 0;
  tel.yaw10 = 0;
  tel.batteryMv = 0;
  tel.imuErrSat = 0;
  tel.pktRxSat = (validPacketCount > 65535UL) ? 65535 : (uint16_t)validPacketCount;
  tel.checksum = xorChecksumTelemetry(tel);
}

void queueAckTelemetry() {
  prepareTelemetry();
  radio.writeAckPayload(1, &tel, sizeof(tel));
}

bool setupRadio() {
  SPI.begin(NRF_SCK, NRF_MISO, NRF_MOSI, NRF_CSN);
  delay(50);

  if (!radio.begin()) {
    Serial.println("ERROR: NRF24 radio.begin() FAILED");
    return false;
  }

  if (!radio.isChipConnected()) {
    Serial.println("ERROR: NRF24 CHIP NOT CONNECTED");
    return false;
  }

  radio.setChannel(108);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setAutoAck(true);
  radio.enableAckPayload();
  radio.enableDynamicPayloads();
  radio.setCRCLength(RF24_CRC_16);
  radio.setRetries(3, 5);

  radio.openReadingPipe(1, PIPE_ADDR);
  radio.startListening();

  memset(&rx, 0, sizeof(rx));
  queueAckTelemetry();

  Serial.println("NRF24 READY");
  Serial.print("TxPacket size: ");
  Serial.println(sizeof(TxPacket));
  Serial.print("TelemetryPacket size: ");
  Serial.println(sizeof(TelemetryPacket));

  return true;
}

void receivePackets() {
  while (radio.available()) {
    TxPacket temp;
    radio.read(&temp, sizeof(temp));

    if (xorChecksumTx(temp) == temp.checksum) {
      rx = temp;
      validPacketCount++;
      lastPacketMs = millis();
      queueAckTelemetry();
    } else {
      badPacketCount++;
      queueAckTelemetry();
    }
  }
}

void printStatus() {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 250) return;
  lastPrint = millis();

  uint32_t age = (lastPacketMs == 0) ? 999999UL : millis() - lastPacketMs;

  Serial.print("RF=");
  Serial.print((lastPacketMs != 0 && age < 500) ? "OK" : "WAIT");
  Serial.print(" RX=");
  Serial.print(validPacketCount);
  Serial.print(" BAD=");
  Serial.print(badPacketCount);
  Serial.print(" AGE=");
  Serial.print(age);
  Serial.print("ms");
  Serial.print(" ARM=");
  Serial.print((rx.flags & (1 << 0)) ? 1 : 0);
  Serial.print(" T=");
  Serial.print(rx.throttle);
  Serial.print(" Y=");
  Serial.print(rx.yaw);
  Serial.print(" P=");
  Serial.print(rx.pitch);
  Serial.print(" R=");
  Serial.println(rx.roll);
}

void setup() {
  Serial.begin(115200);
  delay(700);

  Serial.println();
  Serial.println("ESP32-S3 + NRF24 V5 RF TEST");

  radioStarted = setupRadio();

  if (!radioStarted) {
    Serial.println("NRF START FAILED");
  }
}

void loop() {
  if (!radioStarted) {
    static uint32_t lastErr = 0;
    if (millis() - lastErr > 1000) {
      lastErr = millis();
      Serial.println("NRF ERROR - CHECK VCC/GND/SPI/CE/CSN");
    }
    return;
  }

  receivePackets();
  printStatus();
}
