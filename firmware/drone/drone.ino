/*
 * ============================================================
 * DRONE v5 TELEMETRY CLEAN - ESP32-S3 SuperMini
 * Kumanda v5 telemetry ile uyumlu
 * Arduino IDE uyumlu tek .ino dosyası
 * ============================================================
 *
 * NRF24 ACK Payload sistemi:
 * - Kumanda TxPacket gönderir.
 * - Drone paketi alınca TelemetryPacket'i ACK payload olarak hazırlar.
 * - Kumanda bir sonraki başarılı gönderimde telemetriyi okur.
 *
 * Güvenlik:
 * - İlk test mutlaka PERVANESİZ yapılmalıdır.
 * ============================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include "receiver_safety.h"

// ===================== PIN MAPPING =====================
#define PIN_M1       4
#define PIN_M2       5
#define PIN_M3       6
#define PIN_M4       7

#define PIN_MPU_SDA  8
#define PIN_MPU_SCL  9
#define PIN_BAT_ADC  10

#define PIN_NRF_MOSI 11
#define PIN_NRF_SCK  12
#define PIN_NRF_MISO 13
#define PIN_NRF_CSN  14
#define PIN_NRF_CE   15

#define PIN_BUZZER   2

// ===================== RADIO =====================
RF24 radio(PIN_NRF_CE, PIN_NRF_CSN);
const byte NRF_ADDR[6] = "DRN01";
// Update the companion controller branch at the same time. No legacy fallback.
constexpr uint8_t RF_CHANNEL = 76;  // 2400 + 76 = 2476 MHz
constexpr uint32_t RF_TIMEOUT_MS = 500;
ReceiverSafety receiverSafety;
bool radioReady = false;
bool motorsReady = false;
bool rfTimeoutLatched = false;

struct __attribute__((packed)) TxPacket {
  int16_t  throttle;   // -500..+500
  int16_t  yaw;        // -500..+500
  int16_t  pitch;      // -500..+500
  int16_t  roll;       // -500..+500
  uint8_t  flags;      // bit0=armed, bit1=autopilot, bit2=sport, bit3=stabilize, bit4=autoland
  uint16_t pktCount;
  uint8_t  checksum;
};

// 17 byte telemetry
struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;        // 0xA5
  uint8_t  version;      // 5
  uint8_t  statusFlags;  // bit0 armed, bit1 usb, bit2 batWarn, bit3 batCrit, bit4 imuOk, bit5 rfFailsafe, bit6 pidActive
  uint8_t  errorCode;    // 0 OK, 1 RF_LOST, 2 IMU_ERR, 3 LOW_BAT, 4 CRIT_BAT, 5 MPU_FAIL
  int16_t  roll10;       // degree * 10
  int16_t  pitch10;
  int16_t  yaw10;
  uint16_t batteryMv;
  uint16_t imuErrSat;
  uint16_t pktRxSat;
  uint8_t  checksum;
};

static_assert(sizeof(TxPacket) == 12, "Control protocol size changed");
static_assert(sizeof(TelemetryPacket) == 17, "Telemetry protocol size changed");
TxPacket rx;
TelemetryPacket tel;

bool packetValid = false;
uint32_t lastPacketMs = 0;
uint32_t rfOkCount = 0;
uint32_t rfBadCount = 0;

// ===================== FLAGS =====================
#define FLAG_ARMED     0
#define FLAG_AUTOPILOT 1
#define FLAG_SPORT     2
#define FLAG_STABILIZE 3
#define FLAG_AUTOLAND  4

bool flagIsSet(uint8_t flags, uint8_t bit) {
  return (flags & (1 << bit)) != 0;
}

// ===================== PWM / MOTOR =====================
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_BITS = 10;

const int PWM_OFF      = 0;
const int PWM_ARM_IDLE = 18;   // yüksekse 12-15 dene
const int PWM_MIN_FLY  = 25;
const int PWM_MAX      = 900;

const int THROTTLE_CENTER = 0;
const int PID_ACTIVE_THROTTLE = 80;

// ===================== BATTERY =====================
const float BAT_WARN_VOLTAGE = 3.55f;
const float BAT_CRIT_VOLTAGE = 3.30f;
// Historical divider values, not newly measured calibration. Verify physically.
constexpr float BAT_DIVIDER_RATIO = 2.0f;  // (Rtop + Rbottom) / Rbottom
constexpr float BAT_ADC_GAIN = 1.0f;
constexpr float BAT_ADC_OFFSET_V = 0.0f;   // Battery-side offset
float batteryVoltage = 0.0f;
float batteryInstantVoltage = 0.0f;
float batteryEma = 0.0f;
bool batteryValid = false;
bool batteryWarn = false;
bool batteryCrit = true;  // No valid reading at boot means outputs stay off.

// ===================== IMU =====================
const uint8_t MPU_ADDR = 0x68;
const uint32_t IMU_I2C_CLOCK = 400000;

bool imuOk = false;
bool imuFresh = false;
uint32_t imuErr = 0;
uint32_t lastImuErrSeen = 0;

float accX = 0, accY = 0, accZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float gyroXoff = 0, gyroYoff = 0, gyroZoff = 0;

float rollDeg = 0.0f;
float pitchDeg = 0.0f;
float yawDeg = 0.0f;

// ===================== PID =====================
typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float lastErr;
  float limit;
} DronePID;

DronePID pidRoll  = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidPitch = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidYaw   = {2.00f, 0.020f, 0.100f, 0, 0, 200};

float yawSetpoint = 0.0f;
bool pidActiveNow = false;

// ===================== ERROR CODES =====================
#define ERR_OK        0
#define ERR_RF_LOST   1
#define ERR_IMU_ERR   2
#define ERR_LOW_BAT   3
#define ERR_CRIT_BAT  4
#define ERR_MPU_FAIL  5
#define ERR_MOTOR_FAIL 6

// ===================== BUZZER =====================
#define BEEP_NONE      0
#define BEEP_BOOT      1
#define BEEP_ARM       2
#define BEEP_DISARM    3
#define BEEP_BAT_WARN  4
#define BEEP_BAT_CRIT  5
#define BEEP_RF_LOST   6
#define BEEP_IMU_ERR   7

uint8_t beepMode = BEEP_NONE;
uint8_t beepStep = 0;
uint32_t beepTimer = 0;

// ===================== PROTOTYPES =====================
uint8_t checksumBytes(const void *data, size_t lenWithoutChecksum);
uint8_t calcTxChecksum(const TxPacket &p);
uint8_t calcTelChecksum(const TelemetryPacket &p);
int clampInt(int v, int lo, int hi);
float clampFloat(float v, float lo, float hi);

void buzzerOn();
void buzzerOff();
void startBeep(uint8_t mode);
void updateBuzzer();

void setupMotors();
void motorsOff();
void motorsWriteRaw(int m1, int m2, int m3, int m4);
void mixAndWriteMotors(float rollOut, float pitchOut, float yawOut, int throttlePwm, bool pidActive);

float readBatteryVoltage();
void updateBattery();

void setupRadio();
bool receivePacket(bool sensorsSafe);

void updateTelemetry(uint8_t currentErr, bool armed, bool rfFailsafe);
void queueTelemetryAck();

bool mpuWrite(uint8_t reg, uint8_t val);
bool mpuRead(uint8_t reg, uint8_t count, uint8_t *dest);
bool setupMPU();
bool readMPUFast();
bool calibrateGyro();
bool updateAngles(float dt);

float updateDronePID(DronePID &p, float sp, float val, float dt, bool wrapYaw);
void resetPID();

void printDebug(int throttlePwm, bool armed, bool pidActive, uint8_t err);

// ===================== UTILS =====================
uint8_t checksumBytes(const void *data, size_t lenWithoutChecksum) {
  const uint8_t *b = (const uint8_t*)data;
  uint8_t cs = 0;
  for (size_t i = 0; i < lenWithoutChecksum; i++) cs ^= b[i];
  return cs;
}

uint8_t calcTxChecksum(const TxPacket &p) {
  return checksumBytes(&p, sizeof(TxPacket) - 1);
}

uint8_t calcTelChecksum(const TelemetryPacket &p) {
  return checksumBytes(&p, sizeof(TelemetryPacket) - 1);
}

int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// ===================== BUZZER =====================
void buzzerOn()  { digitalWrite(PIN_BUZZER, HIGH); }
void buzzerOff() { digitalWrite(PIN_BUZZER, LOW); }

void startBeep(uint8_t mode) {
  if (beepMode == mode && mode != BEEP_ARM && mode != BEEP_DISARM) return;
  beepMode = mode;
  beepStep = 0;
  beepTimer = millis();
  buzzerOff();
}

void updateBuzzer() {
  uint32_t now = millis();

  switch (beepMode) {
    case BEEP_NONE:
      buzzerOff();
      break;

    case BEEP_BOOT:
      if (beepStep == 0) { buzzerOn(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepTimer = now + 120; beepStep++; }
      else if (beepStep == 4 && now >= beepTimer) { buzzerOn(); beepTimer = now + 230; beepStep++; }
      else if (beepStep == 5 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_ARM:
      if (beepStep == 0) { buzzerOn(); beepTimer = now + 180; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 100; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn(); beepTimer = now + 180; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_DISARM:
      if (now >= beepTimer) {
        if (beepStep < 6) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 65;
          beepStep++;
        } else {
          buzzerOff();
          beepMode = BEEP_NONE;
        }
      }
      break;

    case BEEP_BAT_WARN:
      if (now >= beepTimer) {
        if (beepStep < 6) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 70;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 5000;
          beepStep = 0;
        }
      }
      break;

    case BEEP_BAT_CRIT:
      if (now >= beepTimer) {
        if (beepStep < 10) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 55;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 600;
          beepStep = 0;
        }
      }
      break;

    case BEEP_RF_LOST:
      if (now >= beepTimer) {
        if (beepStep < 8) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 70;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 700;
          beepStep = 0;
        }
      }
      break;

    case BEEP_IMU_ERR:
      if (now >= beepTimer) {
        if (beepStep < 6) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 140;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 1200;
          beepStep = 0;
        }
      }
      break;
  }
}

// ===================== MOTORS =====================
void setupMotors() {
  pinMode(PIN_M1, OUTPUT); digitalWrite(PIN_M1, LOW); delay(10);
  pinMode(PIN_M2, OUTPUT); digitalWrite(PIN_M2, LOW); delay(10);
  pinMode(PIN_M3, OUTPUT); digitalWrite(PIN_M3, LOW); delay(10);
  pinMode(PIN_M4, OUTPUT); digitalWrite(PIN_M4, LOW); delay(10);

  bool attached = ledcAttach(PIN_M1, PWM_FREQ, PWM_BITS); delay(10);
  attached = ledcAttach(PIN_M2, PWM_FREQ, PWM_BITS) && attached; delay(10);
  attached = ledcAttach(PIN_M3, PWM_FREQ, PWM_BITS) && attached; delay(10);
  attached = ledcAttach(PIN_M4, PWM_FREQ, PWM_BITS) && attached; delay(10);
  motorsReady = attached;
  if (!motorsReady) Serial.println("Motor PWM setup failed - motors locked");

  motorsOff();
}

void motorsOff() {
  ledcWrite(PIN_M1, PWM_OFF);
  ledcWrite(PIN_M2, PWM_OFF);
  ledcWrite(PIN_M3, PWM_OFF);
  ledcWrite(PIN_M4, PWM_OFF);
}

void motorsWriteRaw(int m1, int m2, int m3, int m4) {
  if (!motorsReady) { motorsOff(); return; }
  ledcWrite(PIN_M1, m1);
  ledcWrite(PIN_M2, m2);
  ledcWrite(PIN_M3, m3);
  ledcWrite(PIN_M4, m4);
}

void mixAndWriteMotors(float rollOut, float pitchOut, float yawOut, int throttlePwm, bool pidActive) {
  int maxAllowed = PWM_MAX;
  throttlePwm = clampInt(throttlePwm, 0, maxAllowed);

  int m1, m2, m3, m4;

  if (!pidActive) {
    m1 = throttlePwm;
    m2 = throttlePwm;
    m3 = throttlePwm;
    m4 = throttlePwm;
  } else {
    m1 = throttlePwm - pitchOut + rollOut - yawOut;
    m2 = throttlePwm - pitchOut - rollOut + yawOut;
    m3 = throttlePwm + pitchOut + rollOut + yawOut;
    m4 = throttlePwm + pitchOut - rollOut - yawOut;

    int mn = min(min(m1, m2), min(m3, m4));
    if (mn < PWM_MIN_FLY) {
      int add = PWM_MIN_FLY - mn;
      m1 += add; m2 += add; m3 += add; m4 += add;
    }

    int mx = max(max(m1, m2), max(m3, m4));
    if (mx > maxAllowed) {
      float scale = maxAllowed / (float)mx;
      m1 = (int)(m1 * scale);
      m2 = (int)(m2 * scale);
      m3 = (int)(m3 * scale);
      m4 = (int)(m4 * scale);
    }
  }

  m1 = clampInt(m1, 0, maxAllowed);
  m2 = clampInt(m2, 0, maxAllowed);
  m3 = clampInt(m3, 0, maxAllowed);
  m4 = clampInt(m4, 0, maxAllowed);

  motorsWriteRaw(m1, m2, m3, m4);
}

// ===================== BATTERY =====================
float readBatteryVoltage() {
  uint32_t sumMv = 0;
  const int N = 16;
  for (int i = 0; i < N; i++) sumMv += analogReadMilliVolts(PIN_BAT_ADC);
  const float pinV = sumMv / (1000.0f * N);
  batteryInstantVoltage = pinV * BAT_DIVIDER_RATIO * BAT_ADC_GAIN + BAT_ADC_OFFSET_V;
  // Reject disconnected/shorted or over-range sensing. A floating input still
  // requires a physical disconnect test; software cannot prove wiring integrity.
  batteryValid = isfinite(batteryInstantVoltage) && pinV > 0.05f && pinV < 3.0f
                 && batteryInstantVoltage > 0.0f && batteryInstantVoltage <= 4.5f;
  if (!batteryValid) return 0.0f;
  if (batteryEma <= 0.01f) batteryEma = batteryInstantVoltage;
  else batteryEma = batteryEma * 0.95f + batteryInstantVoltage * 0.05f;
  return batteryEma;
}

void updateBattery() {
  batteryVoltage = readBatteryVoltage();
  // Missing ADC wiring must never select a permissive USB mode. Use the raw
  // average for the cutoff as well as the EMA, so filtering cannot delay it.
  batteryCrit = !batteryValid || batteryInstantVoltage < BAT_CRIT_VOLTAGE
                || batteryVoltage < BAT_CRIT_VOLTAGE;
  batteryWarn = !batteryCrit && batteryVoltage < BAT_WARN_VOLTAGE;
}

// ===================== RADIO + TELEMETRY =====================
void setupRadio() {
  SPI.begin(PIN_NRF_SCK, PIN_NRF_MISO, PIN_NRF_MOSI, PIN_NRF_CSN);

  if (!radio.begin()) {
    Serial.println("NRF24 begin FAILED");
    return;
  }

  radio.setChannel(RF_CHANNEL);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setAutoAck(true);
  radio.enableAckPayload();
  radio.enableDynamicPayloads();
  radio.setCRCLength(RF24_CRC_16);

  radio.openReadingPipe(1, NRF_ADDR);
  radio.startListening();
  radioReady = true;

  updateTelemetry(ERR_OK, false, false);
  queueTelemetryAck();

  Serial.println("NRF24 RX + ACK telemetry OK");
}

bool receivePacket(bool sensorsSafe) {
  bool got = false;
  if (!radioReady) return false;
  while (radio.available()) {
    if (radio.getDynamicPayloadSize() != sizeof(TxPacket)) {
      radio.flush_rx();
      rfBadCount++;
      break;
    }
    TxPacket temp;
    radio.read(&temp, sizeof(temp));

    if (calcTxChecksum(temp) == temp.checksum && (temp.flags & ~0x1f) == 0
        && temp.throttle >= -500 && temp.throttle <= 500
        && temp.roll >= -500 && temp.roll <= 500
        && temp.pitch >= -500 && temp.pitch <= 500
        && temp.yaw >= -500 && temp.yaw <= 500) {
      // Preserve EVERY valid transition in FIFO order. Keeping only the last
      // packet could hide a rejected high-throttle ARM edge behind a low one.
      if (sensorsSafe) receiverSafety.accept(flagIsSet(temp.flags, FLAG_ARMED), temp.throttle <= THROTTLE_CENTER);
      else receiverSafety.lock();
      rx = temp;
      packetValid = true;
      lastPacketMs = millis();
      rfOkCount++;
      got = true;
    } else {
      rfBadCount++;
    }
  }

  return got;
}

void updateTelemetry(uint8_t currentErr, bool armed, bool rfFailsafe) {
  tel.magic = 0xA5;
  tel.version = 5;
  tel.statusFlags = 0;

  if (armed) tel.statusFlags |= (1 << 0);
  // Legacy USB flag bit 1 remains clear: no ADC-based motor-permission bypass.
  if (batteryWarn) tel.statusFlags |= (1 << 2);
  if (batteryCrit) tel.statusFlags |= (1 << 3);
  if (imuOk && imuFresh) tel.statusFlags |= (1 << 4);
  if (rfFailsafe) tel.statusFlags |= (1 << 5);
  if (pidActiveNow) tel.statusFlags |= (1 << 6);

  tel.errorCode = currentErr;
  tel.roll10 = (int16_t)(rollDeg * 10.0f);
  tel.pitch10 = (int16_t)(pitchDeg * 10.0f);
  tel.yaw10 = (int16_t)(yawDeg * 10.0f);

  float bv = batteryVoltage;
  if (bv < 0) bv = 0;
  if (bv > 9.99f) bv = 9.99f;
  tel.batteryMv = (uint16_t)(bv * 1000.0f);

  tel.imuErrSat = (imuErr > 65535UL) ? 65535 : (uint16_t)imuErr;
  tel.pktRxSat = (rfOkCount > 65535UL) ? 65535 : (uint16_t)rfOkCount;

  tel.checksum = calcTelChecksum(tel);
}

void queueTelemetryAck() {
  if (radioReady && radio.isChipConnected()) {
    radio.writeAckPayload(1, &tel, sizeof(tel));
  }
}

// ===================== MPU / IMU =====================
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t count, uint8_t *dest) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    imuErr++;
    return false;
  }

  uint8_t n = Wire.requestFrom((int)MPU_ADDR, (int)count);
  if (n != count) {
    imuErr++;
    return false;
  }

  for (uint8_t i = 0; i < count; i++) dest[i] = Wire.read();
  return true;
}

bool setupMPU() {
  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);
  Wire.setClock(IMU_I2C_CLOCK);
  Wire.setTimeOut(10);
  delay(100);

  uint8_t who = 0;
  if (!mpuRead(0x75, 1, &who)) {
    Serial.println("MPU WHO_AM_I read failed");
    return false;
  }

  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  if (who != 0x70) {  // Installed sensor specified as MPU6500.
    Serial.println("Unexpected MPU identity - motors locked");
    return false;
  }
  if (!mpuWrite(0x6B, 0x00)) return false;
  delay(50);
  if (!mpuWrite(0x1A, 0x03) || !mpuWrite(0x1B, 0x08)
      || !mpuWrite(0x1C, 0x08)) return false;
  delay(50);

  return true;
}

bool readMPUFast() {
  uint8_t d[14];
  if (!mpuRead(0x3B, 14, d)) return false;

  int16_t ax = (int16_t)((d[0] << 8) | d[1]);
  int16_t ay = (int16_t)((d[2] << 8) | d[3]);
  int16_t az = (int16_t)((d[4] << 8) | d[5]);
  int16_t gx = (int16_t)((d[8]  << 8) | d[9]);
  int16_t gy = (int16_t)((d[10] << 8) | d[11]);
  int16_t gz = (int16_t)((d[12] << 8) | d[13]);

  accX = ax / 8192.0f;
  accY = ay / 8192.0f;
  accZ = az / 8192.0f;

  gyroX = gx / 65.5f - gyroXoff;
  gyroY = gy / 65.5f - gyroYoff;
  gyroZ = gz / 65.5f - gyroZoff;

  return true;
}

bool calibrateGyro() {
  Serial.println("Gyro calibration: drone sabit dursun...");
  float sx = 0, sy = 0, sz = 0;
  int ok = 0;

  for (int i = 0; i < 500; i++) {
    uint8_t d[14];
    if (mpuRead(0x3B, 14, d)) {
      int16_t gx = (int16_t)((d[8]  << 8) | d[9]);
      int16_t gy = (int16_t)((d[10] << 8) | d[11]);
      int16_t gz = (int16_t)((d[12] << 8) | d[13]);
      sx += gx / 65.5f;
      sy += gy / 65.5f;
      sz += gz / 65.5f;
      ok++;
    }
    delay(3);
  }

  if (ok > 0) {
    gyroXoff = sx / ok;
    gyroYoff = sy / ok;
    gyroZoff = sz / ok;
  }

  Serial.print("Gyro offset: ");
  Serial.print(gyroXoff, 3); Serial.print(", ");
  Serial.print(gyroYoff, 3); Serial.print(", ");
  Serial.println(gyroZoff, 3);
  return ok == 500;  // Incomplete startup calibration cannot enable motors.
}

bool updateAngles(float dt) {
  if (!readMPUFast()) return false;

  float accRoll  = atan2f(accY, accZ) * 57.295779f;
  float accPitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ)) * 57.295779f;

  const float alpha = 0.98f;
  rollDeg  = alpha * (rollDeg  + gyroX * dt) + (1.0f - alpha) * accRoll;
  pitchDeg = alpha * (pitchDeg + gyroY * dt) + (1.0f - alpha) * accPitch;

  yawDeg += gyroZ * dt;
  if (yawDeg > 180.0f) yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;

  return true;
}

// ===================== PID =====================
float updateDronePID(DronePID &p, float sp, float val, float dt, bool wrapYaw) {
  float err = wrapYaw ? wrappedAngleError(sp - val) : sp - val;
  p.integral += err * dt;
  p.integral = clampFloat(p.integral, -200.0f, 200.0f);
  float delta = wrapYaw ? wrappedAngleError(err - p.lastErr) : err - p.lastErr;
  float der = delta / dt;
  p.lastErr = err;
  float out = p.kp * err + p.ki * p.integral + p.kd * der;
  return clampFloat(out, -p.limit, p.limit);
}

void resetPID() {
  pidRoll.integral = 0;  pidRoll.lastErr = 0;
  pidPitch.integral = 0; pidPitch.lastErr = 0;
  pidYaw.integral = 0;   pidYaw.lastErr = 0;
}

// ===================== DEBUG =====================
void printDebug(int throttlePwm, bool armed, bool pidActive, uint8_t err) {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 250) return;
  lastPrint = millis();

  Serial.print("ARM=");
  Serial.print(armed);
  Serial.print(" ThrIn=");
  Serial.print(rx.throttle);
  Serial.print(" PWM=");
  Serial.print(throttlePwm);
  Serial.print(" PID=");
  Serial.print(pidActive);
  Serial.print(" ERR=");
  Serial.print(err);
  Serial.print(" Vbat=");
  Serial.print(batteryVoltage, 2);
  Serial.print(batteryValid ? " BAT " : " ADC_INVALID ");
  Serial.print(" Ang=");
  Serial.print(rollDeg, 1); Serial.print(",");
  Serial.print(pitchDeg, 1); Serial.print(",");
  Serial.print(yawDeg, 1);
  Serial.print(" RFok=");
  Serial.print(rfOkCount);
  Serial.print(" RFbad=");
  Serial.print(rfBadCount);
  Serial.print(" IMUerr=");
  Serial.println(imuErr);
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(700);

  pinMode(PIN_BUZZER, OUTPUT);
  buzzerOff();
  startBeep(BEEP_BOOT);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);
  pinMode(PIN_BAT_ADC, INPUT);

  setupMotors();

  imuOk = setupMPU();
  if (imuOk) {
    imuOk = calibrateGyro();
    Serial.println(imuOk ? "IMU OK" : "Gyro calibration failed - motors locked");
  } else {
    Serial.println("IMU FAILED - motors locked");
    startBeep(BEEP_IMU_ERR);
  }

  updateBattery();
  setupRadio();

  lastPacketMs = millis();

  Serial.println("Drone v5 telemetry ready");
  Serial.print("Telemetry size=");
  Serial.println(sizeof(TelemetryPacket));
}

// ===================== LOOP =====================
void loop() {
  static uint32_t lastLoopUs = micros();
  static bool wasArmed = false;
  static uint32_t lastBatteryMs = 0;
  static uint32_t lastImuAlarmMs = 0;
  static uint32_t lastAckUpdateMs = 0;

  updateBuzzer();
  uint32_t nowMs = millis();
  // Latch timeout BEFORE reading queued packets: a new ARM cannot hide a gap.
  if (!packetValid || nowMs - lastPacketMs > RF_TIMEOUT_MS) {
    receiverSafety.lock();
    wasArmed = false;
    motorsOff();
    resetPID();
    pidActiveNow = false;
    if (!rfTimeoutLatched && radioReady) radio.flush_rx();
    rfTimeoutLatched = true;
  }
  if (nowMs - lastBatteryMs >= 100) {
    lastBatteryMs = nowMs;
    updateBattery();
  }

  uint32_t nowUs = micros();
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  lastLoopUs = nowUs;
  dt = clampFloat(dt, 0.001f, 0.02f);

  imuFresh = false;
  if (imuOk) {
    imuFresh = updateAngles(dt);
    if (!imuFresh) {
      if (nowMs - lastImuAlarmMs > 3000) {
        lastImuAlarmMs = nowMs;
        startBeep(BEEP_IMU_ERR);
      }
    }
  }

  nowMs = millis();
  // Sensor work may itself cross the timeout boundary. Check again before
  // any FIFO packet can refresh the timestamp or affect arming.
  if (!packetValid || nowMs - lastPacketMs > RF_TIMEOUT_MS) {
    receiverSafety.lock();
    wasArmed = false;
    motorsOff();
    resetPID();
    pidActiveNow = false;
    if (!rfTimeoutLatched && radioReady) radio.flush_rx();
    rfTimeoutLatched = true;
  }
  const bool sensorsSafe = imuOk && imuFresh && !batteryCrit && motorsReady;
  if (!sensorsSafe) {
    receiverSafety.lock();
    wasArmed = false;
    motorsOff();
    resetPID();
    pidActiveNow = false;
  }
  const bool freshPacket = receivePacket(sensorsSafe);
  if (freshPacket) rfTimeoutLatched = false;
  nowMs = millis();
  bool rfFailsafe = !packetValid || nowMs - lastPacketMs > RF_TIMEOUT_MS;
  bool rfBuzzerAlarm = (nowMs - lastPacketMs > 1500);
  if (rfFailsafe || !sensorsSafe) { receiverSafety.lock(); wasArmed = false; }
  bool armed = receiverSafety.armed;
  if (!armed) pidActiveNow = false;

  uint8_t currentErr = ERR_OK;
  if (rfFailsafe) currentErr = ERR_RF_LOST;
  else if (!motorsReady) currentErr = ERR_MOTOR_FAIL;
  else if (!imuOk) currentErr = ERR_MPU_FAIL;
  else if (!imuFresh) currentErr = ERR_IMU_ERR;
  else if (batteryCrit) currentErr = ERR_CRIT_BAT;
  else if (batteryWarn) currentErr = ERR_LOW_BAT;
  else if (imuErr != lastImuErrSeen) currentErr = ERR_IMU_ERR;

  if (nowMs - lastAckUpdateMs >= 20) {
    lastAckUpdateMs = nowMs;
    updateTelemetry(currentErr, armed, rfFailsafe);
    queueTelemetryAck();
    lastImuErrSeen = imuErr;
  }

  if (rfFailsafe) {
    motorsOff();
    resetPID();
    wasArmed = false;
    pidActiveNow = false;
    if (rfBuzzerAlarm) startBeep(BEEP_RF_LOST);
    printDebug(0, false, false, currentErr);
    return;
  }

  if (batteryCrit) {
    motorsOff();
    resetPID();
    pidActiveNow = false;
    startBeep(BEEP_BAT_CRIT);
    printDebug(0, false, false, currentErr);
    return;
  }

  if (batteryWarn && beepMode == BEEP_NONE) startBeep(BEEP_BAT_WARN);

  if (!motorsReady || !imuOk || !imuFresh) {
    motorsOff();
    resetPID();
    pidActiveNow = false;
    printDebug(0, false, false, currentErr);
    return;
  }

  if (!armed) {
    motorsOff();
    resetPID();
    pidActiveNow = false;

    if (wasArmed) {
      startBeep(BEEP_DISARM);
      wasArmed = false;
    }

    printDebug(0, false, false, currentErr);
    return;
  }

  if (!wasArmed) {
    wasArmed = true;
    yawSetpoint = yawDeg;
    resetPID();
    startBeep(BEEP_ARM);
  }

  bool sport = flagIsSet(rx.flags, FLAG_SPORT);
  bool autoland = flagIsSet(rx.flags, FLAG_AUTOLAND);

  float maxAngle = sport ? 45.0f : 25.0f;
  float maxYawRate = 120.0f;

  int throttlePwm = PWM_ARM_IDLE;

  if (rx.throttle <= THROTTLE_CENTER) {
    throttlePwm = PWM_ARM_IDLE;
  } else {
    throttlePwm = map(rx.throttle, THROTTLE_CENTER, 500, PWM_MIN_FLY, PWM_MAX);
    throttlePwm = clampInt(throttlePwm, PWM_MIN_FLY, PWM_MAX);
  }

  bool pidActive = (rx.throttle >= PID_ACTIVE_THROTTLE);
  pidActiveNow = pidActive;

  float rollOut = 0.0f;
  float pitchOut = 0.0f;
  float yawOut = 0.0f;

  if (pidActive) {
    float rollSp  = (rx.roll  / 500.0f) * maxAngle;
    float pitchSp = (rx.pitch / 500.0f) * maxAngle;

    yawSetpoint += (rx.yaw / 500.0f) * maxYawRate * dt;
    if (yawSetpoint > 180.0f) yawSetpoint -= 360.0f;
    if (yawSetpoint < -180.0f) yawSetpoint += 360.0f;

    rollOut  = updateDronePID(pidRoll,  rollSp,  rollDeg,  dt, false);
    pitchOut = updateDronePID(pidPitch, pitchSp, pitchDeg, dt, false);
    yawOut   = updateDronePID(pidYaw,   yawSetpoint, yawDeg, dt, true);
  } else {
    resetPID();
    yawSetpoint = yawDeg;
  }

  if (autoland) {
    static int autolandThrottle = PWM_MAX;
    autolandThrottle -= 1;
    if (autolandThrottle < PWM_ARM_IDLE) autolandThrottle = PWM_ARM_IDLE;
    throttlePwm = min(throttlePwm, autolandThrottle);
  }

  mixAndWriteMotors(rollOut, pitchOut, yawOut, throttlePwm, pidActive);
  printDebug(throttlePwm, armed, pidActive, currentErr);
}
