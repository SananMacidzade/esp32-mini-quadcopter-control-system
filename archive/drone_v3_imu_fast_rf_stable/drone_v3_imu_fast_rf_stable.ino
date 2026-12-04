/*
 * ============================================================
 *  DRONE – ESP32-S3 Supermini / NRF24 / MPU9265 / 4x Coreless
 *  Kumanda kodu: kumanda_mapping_v2_oled_stable_mode_bip.ino ile uyumlu
 *  Mapping kaynağı: Proje dökümanı
 * ============================================================
 *
 *  ÖZEL BATARYA MANTIĞI
 *  - Vbat ≈ 0V ise: USB / bilgisayar test modu kabul edilir.
 *    Bu modda motorların yalnız düşük hızda dönmesine izin verilir.
 *
 *  - Vbat gerçek batarya gibi okunuyor ve çok düşükse:
 *    Motorlar döndürülmez, buzzer hata bildirimi verir.
 *
 *  Güvenlik:
 *  - Pervane takılıyken ilk test yapılmamalıdır.
 *  - İlk testte Serial Monitor açık olsun.
 * ============================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>

// ===================== PIN MAPPING =====================
#define PIN_M1      4   // Sol ön  CW
#define PIN_M2      5   // Sol arka CCW
#define PIN_M3      6   // Sağ ön CCW
#define PIN_M4      7   // Sağ arka CW

#define PIN_MPU_SDA 8
#define PIN_MPU_SCL 9

#define PIN_BAT_ADC 10  // 100k/100k divider, Vmeas = Vbat / 2

#define PIN_NRF_MOSI 11
#define PIN_NRF_SCK  12
#define PIN_NRF_MISO 13
#define PIN_NRF_CSN  14
#define PIN_NRF_CE   15

#define PIN_BUZZER   2  // Aktif buzzer, HIGH = ON

// ===================== NRF =====================
RF24 radio(PIN_NRF_CE, PIN_NRF_CSN);
const byte NRF_ADDR[6] = "DRN01";

// ===================== PACKET =====================
struct __attribute__((packed)) TxPacket {
  int16_t  throttle;   // -500..+500
  int16_t  yaw;        // -500..+500
  int16_t  pitch;      // -500..+500
  int16_t  roll;       // -500..+500
  uint8_t  flags;      // bit0=armed, bit1=autopilot, bit2=sport, bit3=stabilize, bit4=autoland
  uint16_t pktCount;
  uint8_t  checksum;
};

TxPacket rx;
volatile bool packetOk = false;
uint32_t lastPacketMs = 0;
uint32_t lastGoodPacketMs = 0;
uint16_t lastPktCount = 0;
uint32_t rxGoodCount = 0;
uint32_t rxBadCount = 0;

const uint16_t RF_FAILSAFE_MS = 500;      // motor güvenliği
const uint16_t RF_BUZZER_MS   = 1500;     // kısa kopmalarda buzzer hemen ötmesin

// ===================== FLAGS =====================
#define FLAG_ARMED     0
#define FLAG_AUTOPILOT 1
#define FLAG_SPORT     2
#define FLAG_STABILIZE 3
#define FLAG_AUTOLAND  4

static inline bool flagIsSet(uint8_t flags, uint8_t bit) {
  return (flags & (1 << bit)) != 0;
}

// ===================== PWM =====================
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_BITS = 10;
const int PWM_OFF  = 0;

// Motor hız kontrol mantığı
// Kumanda throttle değeri -500..+500 geliyor.
// -500..0  = ek gaz yok, ARM idle hızında döner.
// 0..500   = hız kademeli artar.
// Not: Kumanda kodu değişmeyecek; sadece drone tarafında yorumlanıyor.
const int PWM_ARM_IDLE = 18;       // ARM olunca düşük dönüş hızı
const int PWM_MIN_FLY  = 25;       // 0 üstü gazda ilk çalışma bölgesi
const int PWM_MAX      = 900;

// Joystick merkezi throttle = 0 kabul edilir.
// 0'dan küçük değerler motoru kapatmaz, sadece ARM idle hızında tutar.
const int THROTTLE_CENTER = 0;

// Çok düşük gazda PID motorları zıplatmasın
const int PID_ACTIVE_THROTTLE = 80;

// USB/test modunda motor çıkışını düşük tut
const int USB_TEST_PWM_MAX = 90;

// Çok düşük bataryada motor kilidi
const float USB_DETECT_VOLTAGE = 0.30f; // bundan düşükse batarya yok / USB test kabul edilir
const float BAT_WARN_VOLTAGE   = 3.55f;
const float BAT_CRIT_VOLTAGE   = 3.30f;

// ===================== BATTERY =====================
float batteryVoltage = 0.0f;
float batteryEma = 0.0f;
bool usbTestMode = false;
bool batteryCritical = false;
bool batteryWarning = false;

// ADC kalibrasyonu için gerekirse bu katsayıyı multimetreye göre değiştir
float ADC_CAL = 1.00f;

// ===================== MPU9265 RAW I2C =====================
const uint8_t MPU_ADDR = 0x68;

// I2C hız ayarı:
// 400000 daha güvenli, 800000 daha hızlıdır.
// Kablolar kısa ve temizse 800000 kullanılabilir.
const uint32_t IMU_I2C_CLOCK = 800000;
const uint16_t IMU_TARGET_HZ = 500;
const uint32_t IMU_LOOP_US = 1000000UL / IMU_TARGET_HZ;

bool imuOk = false;
uint16_t imuFailCount = 0;
uint32_t lastImuUs = 0;

float gyroXoff = 0, gyroYoff = 0, gyroZoff = 0;
float accX = 0, accY = 0, accZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;

// Basit complementary angle tahmini
float rollDeg = 0.0f;
float pitchDeg = 0.0f;
float yawDeg = 0.0f;

uint32_t lastLoopUs = 0;

// ===================== PID =====================
typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float lastErr;
  float outLimit;
} DronePID;

DronePID pidRoll  = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidPitch = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidYaw   = {2.00f, 0.020f, 0.100f, 0, 0, 200};

float yawSetpoint = 0.0f;

// ===================== EXPLICIT FUNCTION PROTOTYPES =====================
// Arduino IDE .ino auto-prototype bazen enum/struct tiplerini fonksiyonlardan önce görmüyor.
// Bu prototipler derleme hatasını engeller.
void buzzerOn();
void buzzerOff();
void startBeep(uint8_t mode);
void updateBuzzer();

uint8_t calcChecksum(const TxPacket &p);
int clampInt(int v, int lo, int hi);
float clampFloat(float v, float lo, float hi);

void motorsWriteRaw(int m1, int m2, int m3, int m4);
void motorsOff();
void setupMotors();

float readBatteryVoltage();
void updateBatteryState();

void mpuWrite(uint8_t reg, uint8_t val);
bool mpuReadBytes(uint8_t reg, uint8_t count, uint8_t *dest);
bool setupMPU();
bool readMPU();
void calibrateGyro();
bool updateAngles(float dt);

float updateDronePID(DronePID &p, float setpoint, float measured, float dt);
void resetPID();

void setupRadio();
bool receivePacket();
void clearRfBuzzerIfRecovered();
void mixAndWriteMotors(float rollOut, float pitchOut, float yawOut, int throttlePwm);

// ===================== BUZZER NON-BLOCKING =====================
#define BEEP_NONE      0
#define BEEP_BOOT      1
#define BEEP_ARM       2
#define BEEP_DISARM    3
#define BEEP_WARN_BAT  4
#define BEEP_CRIT_BAT  5
#define BEEP_RF_LOST   6

uint8_t beepMode = BEEP_NONE;
uint32_t beepTimer = 0;
uint8_t beepStep = 0;

void buzzerOn()  { digitalWrite(PIN_BUZZER, HIGH); }
void buzzerOff() { digitalWrite(PIN_BUZZER, LOW);  }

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
      // bip-bip-biiip
      if (beepStep == 0) { buzzerOn();  beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepTimer = now + 120; beepStep++; }
      else if (beepStep == 4 && now >= beepTimer) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 5 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_ARM:
      // iki uzun bip
      if (beepStep == 0) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 120; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_DISARM:
      // üç kısa bip
      if (beepStep % 2 == 0 && beepStep < 6 && now >= beepTimer) {
        buzzerOn(); beepTimer = now + 70; beepStep++;
      } else if (beepStep % 2 == 1 && beepStep < 6 && now >= beepTimer) {
        buzzerOff(); beepTimer = now + 70; beepStep++;
      } else if (beepStep >= 6) {
        buzzerOff(); beepMode = BEEP_NONE;
      }
      break;

    case BEEP_WARN_BAT:
      // düşük batarya: 5 saniyede bir üç kısa bip
      if (beepStep == 0 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 4 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 5 && now >= beepTimer) { buzzerOff(); beepTimer = now + 5000; beepStep = 0; }
      break;

    case BEEP_CRIT_BAT:
      // kritik batarya: hızlı beşli bip, tekrar
      if (now >= beepTimer) {
        if (beepStep < 10) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 55;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 700;
          beepStep = 0;
        }
      }
      break;

    case BEEP_RF_LOST:
      // hızlı dörtlü tekrar
      if (now >= beepTimer) {
        if (beepStep < 8) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 60;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 400;
          beepStep = 0;
        }
      }
      break;
  }
}

// ===================== UTILS =====================
uint8_t calcChecksum(const TxPacket &p) {
  const uint8_t *b = (const uint8_t*)&p;
  uint8_t cs = 0;
  for (size_t i = 0; i < sizeof(TxPacket) - 1; i++) cs ^= b[i];
  return cs;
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

// ===================== MOTOR =====================
void motorsWriteRaw(int m1, int m2, int m3, int m4) {
  ledcWrite(PIN_M1, clampInt(m1, 0, PWM_MAX));
  ledcWrite(PIN_M2, clampInt(m2, 0, PWM_MAX));
  ledcWrite(PIN_M3, clampInt(m3, 0, PWM_MAX));
  ledcWrite(PIN_M4, clampInt(m4, 0, PWM_MAX));
}

void motorsOff() {
  ledcWrite(PIN_M1, PWM_OFF);
  ledcWrite(PIN_M2, PWM_OFF);
  ledcWrite(PIN_M3, PWM_OFF);
  ledcWrite(PIN_M4, PWM_OFF);
}

void setupMotors() {
  pinMode(PIN_M1, OUTPUT); digitalWrite(PIN_M1, LOW); delay(10);
  pinMode(PIN_M2, OUTPUT); digitalWrite(PIN_M2, LOW); delay(10);
  pinMode(PIN_M3, OUTPUT); digitalWrite(PIN_M3, LOW); delay(10);
  pinMode(PIN_M4, OUTPUT); digitalWrite(PIN_M4, LOW); delay(10);

  ledcAttach(PIN_M1, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M2, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M3, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M4, PWM_FREQ, PWM_BITS); delay(10);

  motorsOff();
}

// ===================== BATTERY =====================
float readBatteryVoltage() {
  // 100k/100k divider: Vbat = ADC voltage * 2
  uint32_t sum = 0;
  const int N = 16;
  for (int i = 0; i < N; i++) {
    sum += analogRead(PIN_BAT_ADC);
    delayMicroseconds(150);
  }

  float raw = sum / (float)N;
  float vAdc = (raw / 4095.0f) * 3.3f;
  float vBat = vAdc * 2.0f * ADC_CAL;

  if (batteryEma <= 0.01f) batteryEma = vBat;
  else batteryEma = batteryEma * 0.95f + vBat * 0.05f;

  return batteryEma;
}

void updateBatteryState() {
  batteryVoltage = readBatteryVoltage();

  usbTestMode = (batteryVoltage < USB_DETECT_VOLTAGE);

  if (usbTestMode) {
    batteryCritical = false;
    batteryWarning = false;
    return;
  }

  batteryCritical = (batteryVoltage < BAT_CRIT_VOLTAGE);
  batteryWarning  = (!batteryCritical && batteryVoltage < BAT_WARN_VOLTAGE);
}

// ===================== MPU =====================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadBytes(uint8_t reg, uint8_t count, uint8_t *dest) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t n = Wire.requestFrom(MPU_ADDR, count);
  if (n != count) return false;
  for (uint8_t i = 0; i < count; i++) dest[i] = Wire.read();
  return true;
}

bool setupMPU() {
  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);
  Wire.setClock(IMU_I2C_CLOCK);
  Wire.setTimeOut(3);
  delay(100);

  uint8_t who = 0;
  if (!mpuReadBytes(0x75, 1, &who)) return false;

  // MPU9250/MPU9265 genelde 0x71 veya 0x73 döndürür.
  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  mpuWrite(0x6B, 0x80); // reset
  delay(100);
  mpuWrite(0x6B, 0x01); // clock source gyro X, sleep off
  delay(50);

  // Hızlı ve stabil okuma ayarları
  mpuWrite(0x1A, 0x03); // DLPF 42Hz, gyro output 1kHz
  mpuWrite(0x19, 0x01); // sample rate divider: 1kHz/(1+1)=500Hz
  mpuWrite(0x1B, 0x08); // Gyro ±500 dps, 65.5 LSB/(deg/s)
  mpuWrite(0x1C, 0x08); // Accel ±4g, 8192 LSB/g
  mpuWrite(0x1D, 0x03); // Accel DLPF ~44.8Hz
  delay(50);

  return true;
}

bool readMPU() {
  uint8_t d[14];
  if (!mpuReadBytes(0x3B, 14, d)) return false;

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

  // Çok anlamsız veri geldiyse IMU okumasını geçersiz say.
  float accMag = sqrtf(accX * accX + accY * accY + accZ * accZ);
  if (accMag < 0.35f || accMag > 1.80f) return false;

  return true;
}

void calibrateGyro() {
  Serial.println("Gyro calibration: drone sabit dursun...");
  float sx = 0, sy = 0, sz = 0;
  int ok = 0;

  for (int i = 0; i < 500; i++) {
    uint8_t d[14];
    if (mpuReadBytes(0x3B, 14, d)) {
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
  Serial.print(gyroXoff); Serial.print(", ");
  Serial.print(gyroYoff); Serial.print(", ");
  Serial.println(gyroZoff);
}

bool updateAngles(float dt) {
  if (!readMPU()) {
    imuFailCount++;
    return false;
  }

  imuFailCount = 0;

  float accRoll  = atan2f(accY, accZ) * 57.2958f;
  float accPitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ)) * 57.2958f;

  // Complementary filter:
  // Gyro hızlı tepki verir, accel uzun vadede açıyı düzeltir.
  const float alpha = 0.985f;

  rollDeg  = alpha * (rollDeg  + gyroX * dt) + (1.0f - alpha) * accRoll;
  pitchDeg = alpha * (pitchDeg + gyroY * dt) + (1.0f - alpha) * accPitch;

  yawDeg += gyroZ * dt;
  if (yawDeg > 180.0f) yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;

  return true;
}

// ===================== PID =====================
typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float lastErr;
  float outLimit;
} DronePID;

DronePID pidRoll  = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidPitch = {1.20f, 0.040f, 0.180f, 0, 0, 300};
DronePID pidYaw   = {2.00f, 0.020f, 0.100f, 0, 0, 200};

float yawSetpoint = 0.0f;

// ===================== EXPLICIT FUNCTION PROTOTYPES =====================
// Arduino IDE .ino auto-prototype bazen enum/struct tiplerini fonksiyonlardan önce görmüyor.
// Bu prototipler derleme hatasını engeller.
void buzzerOn();
void buzzerOff();
void startBeep(uint8_t mode);
void updateBuzzer();

uint8_t calcChecksum(const TxPacket &p);
int clampInt(int v, int lo, int hi);
float clampFloat(float v, float lo, float hi);

void motorsWriteRaw(int m1, int m2, int m3, int m4);
void motorsOff();
void setupMotors();

float readBatteryVoltage();
void updateBatteryState();

void mpuWrite(uint8_t reg, uint8_t val);
bool mpuReadBytes(uint8_t reg, uint8_t count, uint8_t *dest);
bool setupMPU();
bool readMPU();
void calibrateGyro();
bool updateAngles(float dt);

float updateDronePID(DronePID &p, float setpoint, float measured, float dt);
void resetPID();

void setupRadio();
bool receivePacket();
void clearRfBuzzerIfRecovered();
void mixAndWriteMotors(float rollOut, float pitchOut, float yawOut, int throttlePwm);

// ===================== BUZZER NON-BLOCKING =====================
#define BEEP_NONE      0
#define BEEP_BOOT      1
#define BEEP_ARM       2
#define BEEP_DISARM    3
#define BEEP_WARN_BAT  4
#define BEEP_CRIT_BAT  5
#define BEEP_RF_LOST   6

uint8_t beepMode = BEEP_NONE;
uint32_t beepTimer = 0;
uint8_t beepStep = 0;

void buzzerOn()  { digitalWrite(PIN_BUZZER, HIGH); }
void buzzerOff() { digitalWrite(PIN_BUZZER, LOW);  }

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
      // bip-bip-biiip
      if (beepStep == 0) { buzzerOn();  beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 80;  beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepTimer = now + 120; beepStep++; }
      else if (beepStep == 4 && now >= beepTimer) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 5 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_ARM:
      // iki uzun bip
      if (beepStep == 0) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 120; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 250; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepMode = BEEP_NONE; }
      break;

    case BEEP_DISARM:
      // üç kısa bip
      if (beepStep % 2 == 0 && beepStep < 6 && now >= beepTimer) {
        buzzerOn(); beepTimer = now + 70; beepStep++;
      } else if (beepStep % 2 == 1 && beepStep < 6 && now >= beepTimer) {
        buzzerOff(); beepTimer = now + 70; beepStep++;
      } else if (beepStep >= 6) {
        buzzerOff(); beepMode = BEEP_NONE;
      }
      break;

    case BEEP_WARN_BAT:
      // düşük batarya: 5 saniyede bir üç kısa bip
      if (beepStep == 0 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 1 && now >= beepTimer) { buzzerOff(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 2 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 3 && now >= beepTimer) { buzzerOff(); beepTimer = now + 70; beepStep++; }
      else if (beepStep == 4 && now >= beepTimer) { buzzerOn();  beepTimer = now + 70; beepStep++; }
      else if (beepStep == 5 && now >= beepTimer) { buzzerOff(); beepTimer = now + 5000; beepStep = 0; }
      break;

    case BEEP_CRIT_BAT:
      // kritik batarya: hızlı beşli bip, tekrar
      if (now >= beepTimer) {
        if (beepStep < 10) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 55;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 700;
          beepStep = 0;
        }
      }
      break;

    case BEEP_RF_LOST:
      // hızlı dörtlü tekrar
      if (now >= beepTimer) {
        if (beepStep < 8) {
          if (beepStep % 2 == 0) buzzerOn();
          else buzzerOff();
          beepTimer = now + 60;
          beepStep++;
        } else {
          buzzerOff();
          beepTimer = now + 400;
          beepStep = 0;
        }
      }
      break;
  }
}

// ===================== UTILS =====================
uint8_t calcChecksum(const TxPacket &p) {
  const uint8_t *b = (const uint8_t*)&p;
  uint8_t cs = 0;
  for (size_t i = 0; i < sizeof(TxPacket) - 1; i++) cs ^= b[i];
  return cs;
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

// ===================== MOTOR =====================
void motorsWriteRaw(int m1, int m2, int m3, int m4) {
  ledcWrite(PIN_M1, clampInt(m1, 0, PWM_MAX));
  ledcWrite(PIN_M2, clampInt(m2, 0, PWM_MAX));
  ledcWrite(PIN_M3, clampInt(m3, 0, PWM_MAX));
  ledcWrite(PIN_M4, clampInt(m4, 0, PWM_MAX));
}

void motorsOff() {
  ledcWrite(PIN_M1, PWM_OFF);
  ledcWrite(PIN_M2, PWM_OFF);
  ledcWrite(PIN_M3, PWM_OFF);
  ledcWrite(PIN_M4, PWM_OFF);
}

void setupMotors() {
  pinMode(PIN_M1, OUTPUT); digitalWrite(PIN_M1, LOW); delay(10);
  pinMode(PIN_M2, OUTPUT); digitalWrite(PIN_M2, LOW); delay(10);
  pinMode(PIN_M3, OUTPUT); digitalWrite(PIN_M3, LOW); delay(10);
  pinMode(PIN_M4, OUTPUT); digitalWrite(PIN_M4, LOW); delay(10);

  ledcAttach(PIN_M1, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M2, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M3, PWM_FREQ, PWM_BITS); delay(10);
  ledcAttach(PIN_M4, PWM_FREQ, PWM_BITS); delay(10);

  motorsOff();
}

// ===================== BATTERY =====================
float readBatteryVoltage() {
  // 100k/100k divider: Vbat = ADC voltage * 2
  uint32_t sum = 0;
  const int N = 16;
  for (int i = 0; i < N; i++) {
    sum += analogRead(PIN_BAT_ADC);
    delayMicroseconds(150);
  }

  float raw = sum / (float)N;
  float vAdc = (raw / 4095.0f) * 3.3f;
  float vBat = vAdc * 2.0f * ADC_CAL;

  if (batteryEma <= 0.01f) batteryEma = vBat;
  else batteryEma = batteryEma * 0.95f + vBat * 0.05f;

  return batteryEma;
}

void updateBatteryState() {
  batteryVoltage = readBatteryVoltage();

  usbTestMode = (batteryVoltage < USB_DETECT_VOLTAGE);

  if (usbTestMode) {
    batteryCritical = false;
    batteryWarning = false;
    return;
  }

  batteryCritical = (batteryVoltage < BAT_CRIT_VOLTAGE);
  batteryWarning  = (!batteryCritical && batteryVoltage < BAT_WARN_VOLTAGE);
}

// ===================== MPU =====================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadBytes(uint8_t reg, uint8_t count, uint8_t *dest) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t n = Wire.requestFrom(MPU_ADDR, count);
  if (n != count) return false;
  for (uint8_t i = 0; i < count; i++) dest[i] = Wire.read();
  return true;
}

bool setupMPU() {
  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);
  Wire.setClock(IMU_I2C_CLOCK);
  Wire.setTimeOut(3);
  delay(100);

  uint8_t who = 0;
  if (!mpuReadBytes(0x75, 1, &who)) return false;

  // MPU9250/MPU9265 genelde 0x71 veya 0x73 döndürür.
  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  mpuWrite(0x6B, 0x80); // reset
  delay(100);
  mpuWrite(0x6B, 0x01); // clock source gyro X, sleep off
  delay(50);

  // Hızlı ve stabil okuma ayarları
  mpuWrite(0x1A, 0x03); // DLPF 42Hz, gyro output 1kHz
  mpuWrite(0x19, 0x01); // sample rate divider: 1kHz/(1+1)=500Hz
  mpuWrite(0x1B, 0x08); // Gyro ±500 dps, 65.5 LSB/(deg/s)
  mpuWrite(0x1C, 0x08); // Accel ±4g, 8192 LSB/g
  mpuWrite(0x1D, 0x03); // Accel DLPF ~44.8Hz
  delay(50);

  return true;
}

bool readMPU() {
  uint8_t d[14];
  if (!mpuReadBytes(0x3B, 14, d)) return false;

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

  // Çok anlamsız veri geldiyse IMU okumasını geçersiz say.
  float accMag = sqrtf(accX * accX + accY * accY + accZ * accZ);
  if (accMag < 0.35f || accMag > 1.80f) return false;

  return true;
}

void calibrateGyro() {
  Serial.println("Gyro calibration: drone sabit dursun...");
  float sx = 0, sy = 0, sz = 0;
  int ok = 0;

  for (int i = 0; i < 500; i++) {
    uint8_t d[14];
    if (mpuReadBytes(0x3B, 14, d)) {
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
  Serial.print(gyroXoff); Serial.print(", ");
  Serial.print(gyroYoff); Serial.print(", ");
  Serial.println(gyroZoff);
}

void updateAngles(float dt) {
  if (!readMPU()) return;

  float accRoll  = atan2f(accY, accZ) * 57.2958f;
  float accPitch = atan2f(-accX, sqrtf(accY * accY + accZ * accZ)) * 57.2958f;

  const float alpha = 0.98f;
  rollDeg  = alpha * (rollDeg  + gyroX * dt) + (1.0f - alpha) * accRoll;
  pitchDeg = alpha * (pitchDeg + gyroY * dt) + (1.0f - alpha) * accPitch;

  yawDeg += gyroZ * dt;
  if (yawDeg > 180.0f) yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;
}

// ===================== PID =====================
float updateDronePID(DronePID &p, float setpoint, float measured, float dt) {
  float err = setpoint - measured;
  p.integral += err * dt;
  p.integral = clampFloat(p.integral, -200.0f, 200.0f);

  float derivative = (err - p.lastErr) / dt;
  p.lastErr = err;

  float out = p.kp * err + p.ki * p.integral + p.kd * derivative;
  return clampFloat(out, -p.outLimit, p.outLimit);
}

void resetPID() {
  pidRoll.integral = pidPitch.integral = pidYaw.integral = 0;
  pidRoll.lastErr = pidPitch.lastErr = pidYaw.lastErr = 0;
}

// ===================== NRF =====================
void setupRadio() {
  SPI.begin(PIN_NRF_SCK, PIN_NRF_MISO, PIN_NRF_MOSI, PIN_NRF_CSN);

  if (!radio.begin()) {
    Serial.println("NRF24 baslamadi!");
    startBeep(BEEP_RF_LOST);
    return;
  }

  radio.setChannel(108);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_MAX);
  radio.setAutoAck(true);
  radio.setCRCLength(RF24_CRC_16);
  radio.openReadingPipe(1, NRF_ADDR);
  radio.startListening();

  Serial.println("NRF24 RX hazir");
}

bool receivePacket() {
  bool gotGoodPacket = false;

  while (radio.available()) {
    TxPacket temp;
    radio.read(&temp, sizeof(temp));

    if (calcChecksum(temp) == temp.checksum) {
      rx = temp;
      packetOk = true;
      gotGoodPacket = true;
      lastPacketMs = millis();
      lastGoodPacketMs = lastPacketMs;
      lastPktCount = temp.pktCount;
      rxGoodCount++;
    } else {
      rxBadCount++;
    }
  }

  if (gotGoodPacket) {
    clearRfBuzzerIfRecovered();
  }

  return gotGoodPacket;
}

void clearRfBuzzerIfRecovered() {
  if (beepMode == BEEP_RF_LOST) {
    beepMode = BEEP_NONE;
    buzzerOff();
  }
}

// ===================== MIXER =====================
void mixAndWriteMotors(float rollOut, float pitchOut, float yawOut, int throttlePwm) {
  int t = throttlePwm;

  int m1 = t - pitchOut + rollOut - yawOut; // Sol ön CW
  int m2 = t - pitchOut - rollOut + yawOut; // Sol arka CCW
  int m3 = t + pitchOut + rollOut + yawOut; // Sağ ön CCW
  int m4 = t + pitchOut - rollOut - yawOut; // Sağ arka CW

  int maxAllowed = usbTestMode ? USB_TEST_PWM_MAX : PWM_MAX;

  // Throttle varken minimum idle koruması
  if (t > PWM_MIN_FLY) {
    int mn = min(min(m1, m2), min(m3, m4));
    if (mn < PWM_MIN_FLY) {
      int add = PWM_MIN_FLY - mn;
      m1 += add; m2 += add; m3 += add; m4 += add;
    }
  }

  // Taşma önleme: oranlı düşürme
  int mx = max(max(m1, m2), max(m3, m4));
  if (mx > maxAllowed) {
    float scale = maxAllowed / (float)mx;
    m1 = (int)(m1 * scale);
    m2 = (int)(m2 * scale);
    m3 = (int)(m3 * scale);
    m4 = (int)(m4 * scale);
  }

  m1 = clampInt(m1, 0, maxAllowed);
  m2 = clampInt(m2, 0, maxAllowed);
  m3 = clampInt(m3, 0, maxAllowed);
  m4 = clampInt(m4, 0, maxAllowed);

  motorsWriteRaw(m1, m2, m3, m4);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.print("Vbat=");
    Serial.print(batteryVoltage, 2);
    Serial.print(usbTestMode ? " USB_TEST " : " BAT ");
    Serial.print(" M:");
    Serial.print(m1); Serial.print(" ");
    Serial.print(m2); Serial.print(" ");
    Serial.print(m3); Serial.print(" ");
    Serial.print(m4);
    Serial.print(" Ang:");
    Serial.print(rollDeg, 1); Serial.print(" ");
    Serial.print(pitchDeg, 1); Serial.print(" ");
    Serial.print(yawDeg, 1);
    Serial.print(" RFok=");
    Serial.print(rxGoodCount);
    Serial.print(" RFbad=");
    Serial.print(rxBadCount);
    Serial.print(" IMUerr=");
    Serial.println(imuFailCount);
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(700);

  pinMode(PIN_BUZZER, OUTPUT);
  buzzerOff();
  startBeep(BEEP_BOOT);

  analogReadResolution(12);
  pinMode(PIN_BAT_ADC, INPUT);

  setupMotors();

  imuOk = setupMPU();
  if (imuOk) {
    calibrateGyro();
  } else {
    Serial.println("MPU bulunamadi! Motorlar guvenlik icin kapali kalacak.");
  }

  setupRadio();

  lastPacketMs = millis();
  lastGoodPacketMs = lastPacketMs;
  lastLoopUs = micros();
  lastImuUs = lastLoopUs;

  Serial.println("Drone kodu hazir.");
  Serial.print("Motor throttle logic: ARM_IDLE=");
  Serial.print(PWM_ARM_IDLE);
  Serial.print(" MIN_FLY=");
  Serial.print(PWM_MIN_FLY);
  Serial.print(" USB_MAX=");
  Serial.println(USB_TEST_PWM_MAX);
  Serial.print("IMU I2C clock=");
  Serial.println(IMU_I2C_CLOCK);
}

// ===================== LOOP =====================
void loop() {
  updateBuzzer();
  receivePacket();

  static uint32_t lastBatMs = 0;
  if (millis() - lastBatMs >= 100) {
    lastBatMs = millis();
    updateBatteryState();

    if (batteryCritical) {
      startBeep(BEEP_CRIT_BAT);
    } else if (batteryWarning && beepMode == BEEP_NONE) {
      startBeep(BEEP_WARN_BAT);
    }
  }

  uint32_t nowUs = micros();
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  lastLoopUs = nowUs;
  dt = clampFloat(dt, 0.001f, 0.02f);

  // IMU okuma hedefi: 500Hz
  // Döngü daha hızlı dönse bile IMU gereksiz yere okunmaz.
  if (imuOk && (nowUs - lastImuUs >= IMU_LOOP_US)) {
    lastImuUs = nowUs;
    updateAngles(dt);
  }

  bool rfLost = (millis() - lastPacketMs > RF_FAILSAFE_MS);
  bool rfBuzzerNeeded = (millis() - lastPacketMs > RF_BUZZER_MS);
  bool armed = packetOk && flagIsSet(rx.flags, FLAG_ARMED);

  // Failsafe: sinyal gerçekten yoksa motorlar kapalı.
  // Buzzer ise kısa paket gecikmelerinde ötmesin diye daha geç devreye girer.
  if (rfLost) {
    motorsOff();
    resetPID();
    if (rfBuzzerNeeded) startBeep(BEEP_RF_LOST);
    return;
  }

  // Kritik batarya: gerçek batarya düşükse motorlar kesin kapalı
  // Not: Vbat ≈ 0V ise usbTestMode=true olduğundan bu kilit devreye girmez.
  if (batteryCritical) {
    motorsOff();
    resetPID();
    return;
  }

  // MPU yoksa veya arka arkaya okuma hatası varsa uçuşa izin verme
  if (!imuOk || imuFailCount > 30) {
    motorsOff();
    resetPID();
    return;
  }

  if (!armed) {
    motorsOff();
    resetPID();
    static bool wasArmed = false;
    if (wasArmed) startBeep(BEEP_DISARM);
    wasArmed = false;
    return;
  }

  static bool wasArmed = false;
  if (!wasArmed) {
    startBeep(BEEP_ARM);
    yawSetpoint = yawDeg;
    resetPID();
  }
  wasArmed = true;

  bool sport = flagIsSet(rx.flags, FLAG_SPORT);
  bool autoland = flagIsSet(rx.flags, FLAG_AUTOLAND);

  float maxAngle = sport ? 45.0f : 25.0f;
  float maxYawRate = 120.0f;

  float rollSp  = (rx.roll  / 500.0f) * maxAngle;
  float pitchSp = (rx.pitch / 500.0f) * maxAngle;

  yawSetpoint += (rx.yaw / 500.0f) * maxYawRate * dt;
  if (yawSetpoint > 180.0f) yawSetpoint -= 360.0f;
  if (yawSetpoint < -180.0f) yawSetpoint += 360.0f;

  float rollOut  = updateDronePID(pidRoll,  rollSp,  rollDeg,  dt);
  float pitchOut = updateDronePID(pidPitch, pitchSp, pitchDeg, dt);
  float yawOut   = updateDronePID(pidYaw,   yawSetpoint, yawDeg, dt);

  // Kumanda throttle -500..+500
  // İstenen davranış:
  // - Joystick merkezdeyken rx.throttle ≈ 0 kabul edilir.
  // - ARM olunca motorlar düşük hızda döner.
  // - Joystick yukarı verildikçe hız artar.
  // - Joystick aşağı verilirse motor kapanmaz, yine ARM idle hızında kalır.
  int throttlePwm = PWM_ARM_IDLE;

  if (rx.throttle <= THROTTLE_CENTER) {
    throttlePwm = PWM_ARM_IDLE;
  } else {
    throttlePwm = map(rx.throttle, THROTTLE_CENTER, 500, PWM_MIN_FLY, PWM_MAX);
    throttlePwm = clampInt(throttlePwm, PWM_MIN_FLY, PWM_MAX);
  }

  // Joystick merkezde/aşağıdayken ARM idle bütün motorlara eşit gitsin.
  // Böylece yerdeyken IMU/PID iki motoru ayrı hızlandırmaz.
  if (rx.throttle <= THROTTLE_CENTER) {
    rollOut = 0;
    pitchOut = 0;
    yawOut = 0;
    resetPID();
  } else if (rx.throttle < PID_ACTIVE_THROTTLE) {
    // Çok düşük gazda PID karışımı motoru gereksiz yükseltmesin
    rollOut *= 0.20f;
    pitchOut *= 0.20f;
    yawOut *= 0.20f;
  }

  if (autoland) {
    // Basit kademeli iniş: throttle her döngüde çok az azalır
    static int autolandThrottle = throttlePwm;
    autolandThrottle -= 1;
    if (autolandThrottle < PWM_OFF) autolandThrottle = PWM_OFF;
    throttlePwm = min(throttlePwm, autolandThrottle);
  } else {
    static int autolandThrottle = PWM_MAX;
    autolandThrottle = throttlePwm;
  }

  // USB test modunda motorlar sadece düşük hızda dönebilsin
  if (usbTestMode) {
    throttlePwm = clampInt(throttlePwm, PWM_OFF, USB_TEST_PWM_MAX);
    rollOut *= 0.25f;
    pitchOut *= 0.25f;
    yawOut *= 0.25f;
  }

  mixAndWriteMotors(rollOut, pitchOut, yawOut, throttlePwm);
}
