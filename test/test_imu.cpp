#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#define MPU_ADDR 0x68

// Pin I2C (sesuaikan jika memakai ESP32-S3 dengan pin I2C berbeda)
const int PIN_SDA = 21;
const int PIN_SCL = 20;

// Faktor skala default MPU6050:
// Accelerometer ±2g  -> 16384 LSB/g
// Gyroscope ±250°/s  -> 131.0 LSB/(°/s)
const float ACCEL_SCALE = 16384.0f;
const float GYRO_SCALE = 131.0f;

// Parameter Complementary Filter & loop kontrol
const float ALPHA = 0.98f;          // Bobot gyro (0.98 = 98% gyro, 2% accel)
const unsigned long LOOP_US = 5000; // Target interval 5000 us = 5 ms (200 Hz)
const int CALIB_SAMPLES = 500;      // Jumlah sampel saat kalibrasi gyro diam

// Bias gyroscope hasil kalibrasi saat diam (satuan LSB)
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

// Sudut hasil estimasi (satuan derajat)
float filteredAngle = 0.0f;
bool angleInitialized = false;

unsigned long lastLoopMicros = 0;
unsigned long lastPrintMillis = 0;

// Membaca 14 byte sekaligus dari MPU6050 (Accel X,Y,Z, Temp, Gyro X,Y,Z)
bool readMpuRaw(int16_t &ax, int16_t &ay, int16_t &az,
                int16_t &gx, int16_t &gy, int16_t &gz)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B); // Mulai dari register ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    uint8_t bytesRead = Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);
    if (bytesRead != 14)
    {
        return false;
    }

    ax = (int16_t)((Wire.read() << 8) | Wire.read());
    ay = (int16_t)((Wire.read() << 8) | Wire.read());
    az = (int16_t)((Wire.read() << 8) | Wire.read());

    // Lewati 2 byte suhu
    Wire.read();
    Wire.read();

    gx = (int16_t)((Wire.read() << 8) | Wire.read());
    gy = (int16_t)((Wire.read() << 8) | Wire.read());
    gz = (int16_t)((Wire.read() << 8) | Wire.read());

    return true;
}

// Kalibrasi bias gyroscope: pastikan sensor DIAM selama proses berlangsung
void calibrateGyro()
{
    long sumX = 0, sumY = 0, sumZ = 0;
    int validCount = 0;

    Serial.println("\n[KALIBRASI GYRO] JANGAN SENTUH / GERAKKAN SENSOR!");
    Serial.print("Mengambil ");
    Serial.print(CALIB_SAMPLES);
    Serial.println(" sampel...");

    for (int i = 0; i < CALIB_SAMPLES; i++)
    {
        int16_t ax, ay, az, gx, gy, gz;
        if (readMpuRaw(ax, ay, az, gx, gy, gz))
        {
            sumX += gx;
            sumY += gy;
            sumZ += gz;
            validCount++;
        }
        delay(2); // ~1 detik total untuk 500 sampel
    }

    if (validCount > 0)
    {
        gyroBiasX = (float)sumX / validCount;
        gyroBiasY = (float)sumY / validCount;
        gyroBiasZ = (float)sumZ / validCount;
    }

    Serial.println("[KALIBRASI SELESAI] Bias Gyro tersimpan:");
    Serial.printf("  Bias X: %.2f | Bias Y: %.2f | Bias Z: %.2f (LSB)\n\n",
                  gyroBiasX, gyroBiasY, gyroBiasZ);
}

void setup()
{
    Serial.begin(115200);
    delay(400);

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000); // I2C Fast Mode (400 kHz) agar baca sensor lebih cepat

    // Bangunkan MPU6050 dari mode sleep
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00); // Aktifkan clock internal & keluar dari sleep
    uint8_t err = Wire.endTransmission();

    if (err != 0)
    {
        Serial.printf("[ERROR] MPU6050 tidak ditemukan (err=%d). Cek kabel VCC/GND/SDA/SCL!\n", err);
        while (true)
        {
            delay(500);
        }
    }

    Serial.println("[OK] MPU6050 terhubung!");
    calibrateGyro();

    lastLoopMicros = micros();
}

void loop()
{
    unsigned long nowMicros = micros();
    unsigned long elapsedMicros = nowMicros - lastLoopMicros;

    // Jalankan loop filter tepat setiap ~5 ms (200 Hz)
    if (elapsedMicros >= LOOP_US)
    {
        float dt = elapsedMicros / 1000000.0f; // Konversi mikrodetik ke detik
        lastLoopMicros = nowMicros;

        int16_t axRaw, ayRaw, azRaw;
        int16_t gxRaw, gyRaw, gzRaw;

        if (!readMpuRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw))
        {
            return;
        }

        // 1. Konversi Accelerometer ke satuan g
        float ax = axRaw / ACCEL_SCALE;
        float ay = ayRaw / ACCEL_SCALE;
        float az = azRaw / ACCEL_SCALE;

        // Hitung sudut kemiringan dari Accelerometer (derajat)
        // Catatan: sesuaikan pasangan sumbu jika orientasi pemasangan di sasis berbeda
        float accelAngleDeg = atan2(ax, sqrt(ay * ay + az * az)) * 180.0f / PI;

        // 2. Kurangi Gyroscope dengan bias kalibrasi lalu ubah ke derajat/detik (°/s)
        // Di sini diasumsikan sumbu rotasi pitch memakai GY; cek arahnya saat sensor dimiringkan
        float gyroRateDegPerSec = (gyRaw - gyroBiasY) / GYRO_SCALE;

        // 3. Complementary Filter
        if (!angleInitialized)
        {
            filteredAngle = accelAngleDeg;
            angleInitialized = true;
        }
        else
        {
            filteredAngle = ALPHA * (filteredAngle + gyroRateDegPerSec * dt) + (1.0f - ALPHA) * accelAngleDeg;
        }

        // 4. Tampilkan hasil yang mudah dibaca setiap 100 ms (10x per detik)
        unsigned long nowMillis = millis();
        if (nowMillis - lastPrintMillis >= 100)
        {
            lastPrintMillis = nowMillis;

            Serial.print("Accel(deg): ");
            Serial.print(accelAngleDeg, 1);
            Serial.print("°  |  Gyro(°/s): ");
            Serial.print(gyroRateDegPerSec, 1);
            Serial.print("  |  Sudut Filter: ");
            Serial.print(filteredAngle, 2);
            Serial.print("°  |  Arah: ");

            if (filteredAngle > 3.0f)
            {
                Serial.println("MIRING DEPAN (+)");
            }
            else if (filteredAngle < -3.0f)
            {
                Serial.println("MIRING BELAKANG (-)");
            }
            else
            {
                Serial.println("TEGAK / SEIMBANG");
            }
        }
    }
}