/*
 * ============================================================================
 * 01_test_hardware_awal.ino — Tes Sensor MPU6050 & Arah Motor L298N
 * Jalankan kode ini DULU sebelum upload kode PID penuh!
 *
 * Pinout ESP32-S3 (sesuai wiring_pcb_bolong_saklar.html):
 *   MPU6050 : SDA = GPIO 21, SCL = GPIO 20
 *   L298N L : ENA = GPIO 4,  IN1 = GPIO 5,  IN2 = GPIO 6
 *   L298N R : IN3 = GPIO 7,  IN4 = GPIO 8,  ENB = GPIO 9
 *
 * Buka Serial Monitor (115200 baud):
 *   - Ketik '1' -> Motor Kiri MAJU 1 detik
 *   - Ketik '2' -> Motor Kanan MAJU 1 detik
 *   - Ketik '3' -> Kedua Motor MAJU 1 detik
 *   - Ketik '4' -> Kedua Motor MUNDUR 1 detik
 * ============================================================================
 */

#include <Wire.h>

// Pinout L298N (ESP32-S3: GPIO 4..9)
const int PIN_ENA = 4;
const int PIN_IN1 = 5;
const int PIN_IN2 = 6;
const int PIN_IN3 = 7;
const int PIN_IN4 = 8;
const int PIN_ENB = 9;

const uint8_t MPU_ADDR = 0x68;
const int PWM_FREQ = 1000;
const int PWM_RES  = 8; // 0..255

void setPwm(int pin, int val) {
  val = constrain(val, 0, 255);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, val);
#else
  int ch = (pin == PIN_ENA) ? 0 : 1;
  ledcWrite(ch, val);
#endif
}

void driveMotors(int leftPwm, int rightPwm) {
  // Motor Kiri
  if (leftPwm > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else if (leftPwm < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
  }
  setPwm(PIN_ENA, abs(leftPwm));

  // Motor Kanan
  if (rightPwm > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else if (rightPwm < 0) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
  }
  setPwm(PIN_ENB, abs(rightPwm));
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== TES HARDWARE AWAL SELF-BALANCING ROBOT ===");

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENB, 1);
#endif
  driveMotors(0, 0);

  // Inisialisasi I2C & MPU6050 (ESP32-S3: SDA = 21, SCL = 20)
  Wire.begin(21, 20);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up MPU6050
  uint8_t err = Wire.endTransmission();

  if (err == 0) {
    Serial.println("[OK] MPU6050 terdeteksi di alamat I2C 0x68!");
  } else {
    Serial.print("[ERROR] MPU6050 TIDAK terdeteksi! Cek SDA(21), SCL(20), 3V3, GND. Err=");
    Serial.println(err);
  }

  Serial.println("Perintah Serial Monitor: '1'=Kiri Maju, '2'=Kanan Maju, '3'=Keduanya Maju, '4'=Mundur");
}

void loop() {
  // Baca raw Accelerometer MPU6050 untuk cek sudut & sumbu
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true);

  if (Wire.available() == 6) {
    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();

    float pitchX = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0f / PI;
    float pitchY = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 180.0f / PI;

    Serial.printf("Sudut X: %6.2f deg | Sudut Y: %6.2f deg  (cek sumbu mana yg berubah saat robot miring depan/belakang!)\n", pitchX, pitchY);
  }

  // Cek perintah tes motor dari Serial Monitor
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') {
      Serial.println(">> TES MOTOR KIRI MAJU (PWM 160)...");
      driveMotors(160, 0); delay(1000); driveMotors(0, 0);
    } else if (c == '2') {
      Serial.println(">> TES MOTOR KANAN MAJU (PWM 160)...");
      driveMotors(0, 160); delay(1000); driveMotors(0, 0);
    } else if (c == '3') {
      Serial.println(">> TES KEDUA MOTOR MAJU (PWM 160)...");
      driveMotors(160, 160); delay(1000); driveMotors(0, 0);
    } else if (c == '4') {
      Serial.println(">> TES KEDUA MOTOR MUNDUR (PWM -160)...");
      driveMotors(-160, -160); delay(1000); driveMotors(0, 0);
    }
  }

  delay(200);
}
