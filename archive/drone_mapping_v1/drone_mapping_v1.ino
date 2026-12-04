/*
  DRONE ESP32-S3 - from scratch
  MCU: ESP32-S3 Supermini
  Mapping: project document only
  Libraries:
    RF24 by TMRh20
    Wire/SPI built-in
  Notes:
    - Props OFF for first tests.
    - MPU is read by direct I2C registers.
    - Stabilization is simple complementary-angle PID starter code.
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>

static const uint8_t PIN_M1 = 4;   // left front  CW
static const uint8_t PIN_M2 = 5;   // left rear   CCW
static const uint8_t PIN_M3 = 6;   // right front CCW
static const uint8_t PIN_M4 = 7;   // right rear  CW

static const uint8_t PIN_SDA = 8;
static const uint8_t PIN_SCL = 9;

static const uint8_t PIN_BAT = 10;
static const uint8_t PIN_MOSI = 11;
static const uint8_t PIN_SCK  = 12;
static const uint8_t PIN_MISO = 13;
static const uint8_t PIN_CSN  = 14;
static const uint8_t PIN_CE   = 15;

static const uint8_t PIN_BUZZ = 2;

static const uint8_t MPU_ADDR = 0x68;

static const uint32_t PWM_FREQ = 20000;
static const uint8_t PWM_BITS = 10;
static const int PWM_OFF = 0;
static const int PWM_IDLE = 60;
static const int PWM_MAX = 900;

static const float MAX_ANGLE_NORMAL = 25.0f;
static const float MAX_ANGLE_SPORT  = 45.0f;
static const float MAX_YAW_RATE = 120.0f;

static const uint32_t FAILSAFE_MS = 500;

RF24 radio(PIN_CE, PIN_CSN);
const byte PIPE_ADDR[6] = "DRN01";

struct __attribute__((packed)) TxPacket {
  int16_t throttle;
  int16_t yaw;
  int16_t pitch;
  int16_t roll;
  uint8_t flags;
  uint16_t pktCount;
  uint8_t checksum;
};

volatile bool newPacket = false;
portMUX_TYPE pktMux = portMUX_INITIALIZER_UNLOCKED;
TxPacket rxPacket{};
uint32_t lastPacketMs = 0;

enum DroneState : uint8_t { ST_DISARMED = 0, ST_ARMED = 1, ST_FAILSAFE = 2, ST_AUTOLAND = 3 };
DroneState state = ST_DISARMED;

struct PID {
  float kp, ki, kd;
  float integ;
  float prevErr;
  float outLimit;
  float integLimit;
};

PID pidRoll  {1.20f, 0.040f, 0.180f, 0, 0, 300, 200};
PID pidPitch {1.20f, 0.040f, 0.180f, 0, 0, 300, 200};
PID pidYaw   {2.00f, 0.020f, 0.100f, 0, 0, 200, 200};

float gyroOffX = 0, gyroOffY = 0, gyroOffZ = 0;
float rollDeg = 0, pitchDeg = 0, yawDeg = 0;

float batFilt = 0.0f;
uint32_t lastBatWarnMs = 0;
float autolandThrottle = 0.0f;

uint8_t xorChecksum(const TxPacket &p) {
  const uint8_t *b = (const uint8_t *)&p;
  uint8_t cs = 0;
  for (uint8_t i = 0; i < sizeof(TxPacket) - 1; i++) cs ^= b[i];
  return cs;
}

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuReadBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom((int)MPU_ADDR, (int)len);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

int16_t be16(uint8_t hi, uint8_t lo) {
  return (int16_t)((hi << 8) | lo);
}

bool readImuRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  uint8_t b[14];
  if (!mpuReadBytes(0x3B, b, 14)) return false;
  ax = be16(b[0], b[1]);
  ay = be16(b[2], b[3]);
  az = be16(b[4], b[5]);
  gx = be16(b[8], b[9]);
  gy = be16(b[10], b[11]);
  gz = be16(b[12], b[13]);
  return true;
}

bool initMpu() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  delay(100);
  if (!mpuWrite(0x6B, 0x00)) return false;  // wake
  delay(50);
  mpuWrite(0x1A, 0x03); // DLPF 42Hz
  mpuWrite(0x1B, 0x08); // gyro +/-500 dps
  mpuWrite(0x1C, 0x08); // accel +/-4g
  return true;
}

void calibrateGyro() {
  const int N = 500;
  long sx = 0, sy = 0, sz = 0;
  int16_t ax, ay, az, gx, gy, gz;
  for (int i = 0; i < N; i++) {
    if (readImuRaw(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz;
    }
    delay(3);
  }
  gyroOffX = (float)sx / N;
  gyroOffY = (float)sy / N;
  gyroOffZ = (float)sz / N;
}

void updateAttitude(float dt) {
  int16_t axr, ayr, azr, gxr, gyr, gzr;
  if (!readImuRaw(axr, ayr, azr, gxr, gyr, gzr)) return;

  float ax = axr / 8192.0f;
  float ay = ayr / 8192.0f;
  float az = azr / 8192.0f;

  float gx = (gxr - gyroOffX) / 65.5f;
  float gy = (gyr - gyroOffY) / 65.5f;
  float gz = (gzr - gyroOffZ) / 65.5f;

  float accRoll  = atan2f(ay, az) * 57.29578f;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

  const float alpha = 0.98f;
  rollDeg  = alpha * (rollDeg  + gx * dt) + (1.0f - alpha) * accRoll;
  pitchDeg = alpha * (pitchDeg + gy * dt) + (1.0f - alpha) * accPitch;
  yawDeg  += gz * dt;
  if (yawDeg > 180) yawDeg -= 360;
  if (yawDeg < -180) yawDeg += 360;
}

float pidUpdate(PID &p, float target, float current, float dt) {
  float err = target - current;
  p.integ += err * dt;
  p.integ = constrain(p.integ, -p.integLimit, p.integLimit);
  float deriv = (err - p.prevErr) / dt;
  p.prevErr = err;
  float out = p.kp * err + p.ki * p.integ + p.kd * deriv;
  return constrain(out, -p.outLimit, p.outLimit);
}

void resetPids() {
  pidRoll.integ = pidRoll.prevErr = 0;
  pidPitch.integ = pidPitch.prevErr = 0;
  pidYaw.integ = pidYaw.prevErr = 0;
}

void motorsWrite(int m1, int m2, int m3, int m4) {
  ledcWrite(PIN_M1, constrain(m1, PWM_OFF, PWM_MAX));
  ledcWrite(PIN_M2, constrain(m2, PWM_OFF, PWM_MAX));
  ledcWrite(PIN_M3, constrain(m3, PWM_OFF, PWM_MAX));
  ledcWrite(PIN_M4, constrain(m4, PWM_OFF, PWM_MAX));
}

void motorsOff() {
  motorsWrite(0, 0, 0, 0);
}

void buzzerPulse(uint16_t ms) {
  digitalWrite(PIN_BUZZ, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZ, LOW);
}

float readBattery() {
  int raw = analogRead(PIN_BAT);
  float vMeas = (raw / 4095.0f) * 3.3f;
  float vBat = vMeas * 2.0f; // 100k/100k divider
  if (batFilt <= 0.1f) batFilt = vBat;
  batFilt = batFilt * 0.95f + vBat * 0.05f;
  return batFilt;
}

void scaleAndOffsetMotors(int &m1, int &m2, int &m3, int &m4, int throttle) {
  int mx = max(max(m1, m2), max(m3, m4));
  int mn = min(min(m1, m2), min(m3, m4));

  if (throttle > PWM_IDLE && mn < PWM_IDLE) {
    int off = PWM_IDLE - mn;
    m1 += off; m2 += off; m3 += off; m4 += off;
  }

  mx = max(max(m1, m2), max(m3, m4));
  if (mx > PWM_MAX) {
    float s = (float)PWM_MAX / (float)mx;
    m1 = (int)(m1 * s);
    m2 = (int)(m2 * s);
    m3 = (int)(m3 * s);
    m4 = (int)(m4 * s);
  }
}

void taskRx(void *pv) {
  TxPacket p;
  while (true) {
    while (radio.available()) {
      radio.read(&p, sizeof(p));
      if (xorChecksum(p) == p.checksum) {
        portENTER_CRITICAL(&pktMux);
        rxPacket = p;
        newPacket = true;
        lastPacketMs = millis();
        portEXIT_CRITICAL(&pktMux);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void setupPwm() {
  pinMode(PIN_M1, OUTPUT); digitalWrite(PIN_M1, LOW); delay(10);
  ledcAttach(PIN_M1, PWM_FREQ, PWM_BITS); delay(10);
  pinMode(PIN_M2, OUTPUT); digitalWrite(PIN_M2, LOW); delay(10);
  ledcAttach(PIN_M2, PWM_FREQ, PWM_BITS); delay(10);
  pinMode(PIN_M3, OUTPUT); digitalWrite(PIN_M3, LOW); delay(10);
  ledcAttach(PIN_M3, PWM_FREQ, PWM_BITS); delay(10);
  pinMode(PIN_M4, OUTPUT); digitalWrite(PIN_M4, LOW); delay(10);
  ledcAttach(PIN_M4, PWM_FREQ, PWM_BITS); delay(10);
  motorsOff();
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);
  analogReadResolution(12);

  setupPwm();

  bool imuOk = initMpu();
  if (imuOk) calibrateGyro();

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);
  bool rfOk = radio.begin();
  radio.setChannel(108);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setAutoAck(true);
  radio.setCRCLength(RF24_CRC_16);
  radio.openReadingPipe(1, PIPE_ADDR);
  radio.startListening();

  lastPacketMs = millis();

  if (imuOk && rfOk) { buzzerPulse(70); delay(80); buzzerPulse(70); }
  else { buzzerPulse(300); delay(150); buzzerPulse(300); delay(150); buzzerPulse(300); }

  xTaskCreatePinnedToCore(taskRx, "taskRx", 4096, nullptr, 2, nullptr, 0);
}

void loop() {
  static uint32_t lastUs = micros();
  uint32_t nowUs = micros();
  float dt = (nowUs - lastUs) / 1000000.0f;
  lastUs = nowUs;
  dt = constrain(dt, 0.001f, 0.050f);

  updateAttitude(dt);
  float bat = readBattery();

  TxPacket p;
  portENTER_CRITICAL(&pktMux);
  p = rxPacket;
  bool fresh = newPacket;
  newPacket = false;
  uint32_t age = millis() - lastPacketMs;
  portEXIT_CRITICAL(&pktMux);

  bool rfLost = age > FAILSAFE_MS;
  bool rxArmed = p.flags & (1 << 0);
  bool sport = p.flags & (1 << 2);
  bool autolandCmd = p.flags & (1 << 4);

  if (rfLost) {
    if (state != ST_FAILSAFE) {
      motorsOff();
      resetPids();
      state = ST_FAILSAFE;
      Serial.println("FAILSAFE");
    }
    return;
  }

  if (state == ST_FAILSAFE && !rfLost) {
    state = ST_DISARMED;
  }

  if (!rxArmed) {
    state = ST_DISARMED;
    motorsOff();
    resetPids();
    return;
  }

  if (state == ST_DISARMED && rxArmed) {
    state = ST_ARMED;
    autolandThrottle = 0;
  }

  if ((bat < 3.30f || autolandCmd) && state == ST_ARMED) {
    state = ST_AUTOLAND;
    autolandThrottle = map(constrain(p.throttle, -500, 500), -500, 500, PWM_IDLE, PWM_MAX);
  }

  if (bat < 3.55f && millis() - lastBatWarnMs > 5000) {
    lastBatWarnMs = millis();
    buzzerPulse(60); delay(70); buzzerPulse(60); delay(70); buzzerPulse(60);
  }

  float maxAngle = sport ? MAX_ANGLE_SPORT : MAX_ANGLE_NORMAL;
  float rollTarget = (p.roll / 500.0f) * maxAngle;
  float pitchTarget = (p.pitch / 500.0f) * maxAngle;

  static float yawTarget = 0;
  yawTarget += (p.yaw / 500.0f) * MAX_YAW_RATE * dt;
  if (yawTarget > 180) yawTarget -= 360;
  if (yawTarget < -180) yawTarget += 360;

  float rollOut = pidUpdate(pidRoll, rollTarget, rollDeg, dt);
  float pitchOut = pidUpdate(pidPitch, pitchTarget, pitchDeg, dt);
  float yawOut = pidUpdate(pidYaw, yawTarget, yawDeg, dt);

  int T = map(constrain(p.throttle, -500, 500), -500, 500, PWM_IDLE, PWM_MAX);

  if (state == ST_AUTOLAND) {
    autolandThrottle -= 0.0008f * PWM_MAX;
    if (autolandThrottle <= PWM_IDLE) {
      state = ST_DISARMED;
      motorsOff();
      resetPids();
      return;
    }
    T = (int)autolandThrottle;
  }

  if (state != ST_ARMED && state != ST_AUTOLAND) {
    motorsOff();
    return;
  }

  int M1 = T - pitchOut + rollOut - yawOut;
  int M2 = T - pitchOut - rollOut + yawOut;
  int M3 = T + pitchOut + rollOut + yawOut;
  int M4 = T + pitchOut - rollOut - yawOut;

  scaleAndOffsetMotors(M1, M2, M3, M4, T);
  motorsWrite(M1, M2, M3, M4);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    Serial.print("S:"); Serial.print(state);
    Serial.print(" Bat:"); Serial.print(bat, 2);
    Serial.print(" RPY:"); Serial.print(rollDeg, 1); Serial.print(",");
    Serial.print(pitchDeg, 1); Serial.print(","); Serial.print(yawDeg, 1);
    Serial.print(" M:"); Serial.print(M1); Serial.print(" ");
    Serial.print(M2); Serial.print(" "); Serial.print(M3); Serial.print(" ");
    Serial.println(M4);
  }
}
