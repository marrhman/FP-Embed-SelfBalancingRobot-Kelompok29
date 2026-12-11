#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>

#include "dashboard.h"
#include "pid_learner.h"

// ============================================================
// ROBOTGROUP29 - SELF BALANCING ROBOT
// ESP32-S3-N16R8
// MPU6050 + L298N + WiFi Dashboard + PID
// ============================================================

// ============================================================
// 1. WIFI CONFIGURATION
// ============================================================

const char *WIFI_SSID = "MENTOS";
const char *WIFI_PASSWORD = "SODA45rom.";

const char *OTA_PASSWORD = "balance123";

WebServer server(80);

unsigned long lastWiFiAttempt = 0;
const unsigned long WIFI_RECONNECT_INTERVAL = 10000;

// ============================================================
// 2. MPU6050 CONFIGURATION
// ============================================================

#define MPU_ADDR 0x68
#define MPU_REG_WHO_AM_I 0x75
#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_CONFIG 0x1A
#define MPU_REG_GYRO_CONFIG 0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C

constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 20;

constexpr float ACCEL_SCALE = 16384.0f;
constexpr float GYRO_SCALE = 131.0f;

constexpr float FILTER_ALPHA = 0.98f;

constexpr unsigned long CONTROL_INTERVAL_US = 5000;
constexpr int CALIBRATION_SAMPLES = 500;

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

float filteredAngle = 0.0f;
float accelAngle = 0.0f;
float gyroRate = 0.0f;

volatile bool imuConnected = false;
volatile bool gyroCalibrated = false;
volatile bool angleInitialized = false;

volatile unsigned long lastSensorRetry = 0;

// ============================================================
// 3. L298N MOTOR CONFIGURATION
// ============================================================

constexpr uint8_t ENA_PIN = 4;
constexpr uint8_t IN1_PIN = 5;
constexpr uint8_t IN2_PIN = 6;

constexpr uint8_t IN3_PIN = 7;
constexpr uint8_t IN4_PIN = 8;
constexpr uint8_t ENB_PIN = 9;

constexpr uint32_t PWM_FREQUENCY = 1000;
constexpr uint8_t PWM_RESOLUTION = 8;

constexpr int PWM_MAX = 255;
constexpr int PWM_MIN_RUN = 55;

bool motorPinsInitialized = false;

int currentLeftPWM = 0;
int currentRightPWM = 0;

// ============================================================
// 4. PID CONFIGURATION
// ============================================================

// Nilai awal ilustratif. Belum merupakan hasil tuning final.

float Kp = 18.0f;
float Ki = 0.0f;
float Kd = 0.8f;

// Sudut tegak robot.
// Sesuaikan setelah robot dan IMU terpasang.

float balanceSetpoint = 0.0f;

constexpr float INTEGRAL_MIN = -30.0f;
constexpr float INTEGRAL_MAX = 30.0f;

constexpr float FALL_ANGLE_LIMIT = 35.0f;
constexpr float ARM_ANGLE_LIMIT = 10.0f;

// Deteksi jatuh cepat: IMU berubah drastis menjauhi posisi tegak.

constexpr float FAST_FALL_ANGLE = 20.0f;
constexpr float FAST_FALL_RATE = 200.0f;

float integralError = 0.0f;
float pidOutput = 0.0f;

// Penyetel PID otomatis (lihat pid_learner.h).

PidLearner learner;
Preferences prefs;

bool autoTune = true;

// ============================================================
// 5. ROBOT STATE
// ============================================================

volatile bool robotArmed = false;

// Selalu berisi teks tetap, jadi aman dibaca dari task lain.

const char *currentCommand = "STOP";

float steeringCommand = 0.0f;
float driveCommand = 0.0f;

unsigned long lastControlMicros = 0;
unsigned long lastPrintMillis = 0;

bool sensorWarningPrinted = false;

// Gerak berhenti sendiri jika dashboard tidak lagi mengirim
// perintah (tombol dilepas, WiFi putus, atau HP mati).

constexpr unsigned long COMMAND_TIMEOUT = 800;
unsigned long lastCommandMillis = 0;

// Uji arah motor (hanya saat DISARMED).

constexpr int MOTOR_TEST_PWM = 130;
constexpr unsigned long MOTOR_TEST_TIME = 700;

int testLeftPWM = 0;
int testRightPWM = 0;
volatile unsigned long motorTestStart = 0;
volatile bool motorTestActive = false;

// Pengaturan dari dashboard, disimpan di flash.

struct Settings
{
    uint32_t magic;

    float kp, ki, kd;
    float setpoint;   // sudut tegak (derajat)
    float driveAngle; // kemiringan saat maju/mundur (derajat)
    float turnPower;  // selisih PWM saat belok

    bool invertLeft;
    bool invertRight;
    bool invertImu;
    bool invertTurn;
};

constexpr uint32_t SETTINGS_MAGIC = 0x53455431; // "SET1"

Settings settings = {
    SETTINGS_MAGIC,
    18.0f, 0.0f, 0.8f,
    0.0f, 2.0f, 45.0f,
    false, false, false, false};

// Menulis flash bisa menghentikan CPU sesaat, jadi penulisan
// ditunda sampai robot DISARMED (lihat savePendingData).

volatile bool settingsDirty = false;
volatile bool learnerDirty = false;

// Kontrol berjalan di task sendiri. Kunci ini mencegah task
// kontrol dan web server mengubah data bersamaan.

SemaphoreHandle_t stateMutex;

struct Lock
{
    Lock() { xSemaphoreTake(stateMutex, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(stateMutex); }
};

// ============================================================
// 5B. MONITORING
// ============================================================

// Data grafik: 20 sampel per detik.

struct Sample
{
    uint32_t ms;
    float angle, target, gyro;
    int16_t left, right;
};

constexpr uint32_t SAMPLE_COUNT = 64;
constexpr uint32_t SAMPLE_SEND_MAX = 40;

Sample samples[SAMPLE_COUNT];
volatile uint32_t sampleSeq = 0;

// Catatan kejadian.

struct Event
{
    uint32_t seq;
    uint32_t ms;
    char text[64];
};

constexpr uint32_t EVENT_COUNT = 20;

Event events[EVENT_COUNT];
uint32_t eventSeq = 0;
portMUX_TYPE eventMux = portMUX_INITIALIZER_UNLOCKED;

// Statistik.

uint32_t armedSince = 0;
uint32_t lastRunMs = 0;
uint32_t bestRunMs = 0;
uint32_t fallCount = 0;

float errorMeanSquare = 0.0f;

volatile uint32_t loopRate = 0;     // putaran kontrol per detik
volatile uint32_t loopMaxUs = 0;    // jeda terlama dalam 1 detik

// Teks tidak boleh memuat tanda kutip (dikirim sebagai JSON).

void addEvent(const char *format, ...)
{
    char text[sizeof(Event::text)];

    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);

    portENTER_CRITICAL(&eventMux);

    Event &e = events[eventSeq % EVENT_COUNT];
    e.seq = ++eventSeq;
    e.ms = millis();
    memcpy(e.text, text, sizeof(text));

    portEXIT_CRITICAL(&eventMux);

    Serial.printf("[EVENT] %s\n", text);
}

void recordRunEnd()
{
    lastRunMs = millis() - armedSince;

    if (lastRunMs > bestRunMs)
        bestRunMs = lastRunMs;
}

// ============================================================
// 6. IMU FUNCTIONS
// ============================================================

bool readMpuRaw(
    int16_t &ax, int16_t &ay, int16_t &az,
    int16_t &gx, int16_t &gy, int16_t &gz)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);

    if (Wire.endTransmission(false) != 0)
        return false;

    if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14)
        return false;

    ax = (int16_t)((Wire.read() << 8) | Wire.read());
    ay = (int16_t)((Wire.read() << 8) | Wire.read());
    az = (int16_t)((Wire.read() << 8) | Wire.read());

    Wire.read();
    Wire.read();

    gx = (int16_t)((Wire.read() << 8) | Wire.read());
    gy = (int16_t)((Wire.read() << 8) | Wire.read());
    gz = (int16_t)((Wire.read() << 8) | Wire.read());

    return true;
}

bool initializeIMU()
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);

    if (Wire.endTransmission() != 0)
        return false;

    delay(100);

    // Low-pass filter 44 Hz untuk meredam getaran motor.

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(MPU_REG_CONFIG);
    Wire.write(0x03);

    if (Wire.endTransmission() != 0)
        return false;

    return true;
}

void calibrateGyro()
{
    long sumX = 0;
    long sumY = 0;
    long sumZ = 0;

    int validSamples = 0;

    Serial.println("\n[IMU] Gyroscope calibration");
    Serial.println("[IMU] Jangan gerakkan robot!");

    for (int i = 0; i < CALIBRATION_SAMPLES; i++)
    {
        int16_t ax, ay, az;
        int16_t gx, gy, gz;

        if (readMpuRaw(ax, ay, az, gx, gy, gz))
        {
            sumX += gx;
            sumY += gy;
            sumZ += gz;

            validSamples++;
        }

        delay(2);
    }

    if (validSamples < CALIBRATION_SAMPLES * 0.8f)
    {
        gyroCalibrated = false;
        Serial.println("[WARNING] Gyroscope calibration gagal.");
        return;
    }

    gyroBiasX = (float)sumX / validSamples;
    gyroBiasY = (float)sumY / validSamples;
    gyroBiasZ = (float)sumZ / validSamples;

    gyroCalibrated = true;
    angleInitialized = false;

    Serial.println("[OK] Gyroscope calibration selesai.");

    Serial.printf(
        "Bias X: %.2f | Y: %.2f | Z: %.2f\n",
        gyroBiasX, gyroBiasY, gyroBiasZ);
}

bool updateIMU(float dt)
{
    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;

    if (!readMpuRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw))
    {
        imuConnected = false;
        gyroCalibrated = false;
        robotArmed = false;

        return false;
    }

    float ax = axRaw / ACCEL_SCALE;
    float ay = ayRaw / ACCEL_SCALE;
    float az = azRaw / ACCEL_SCALE;

    accelAngle = atan2(
                     ax,
                     sqrt(ay * ay + az * az)) *
                 180.0f / PI;

    // Tanda minus: arah gyro Y berlawanan dengan accelAngle di atas.

    gyroRate = -(gyRaw - gyroBiasY) / GYRO_SCALE;

    if (settings.invertImu)
    {
        accelAngle = -accelAngle;
        gyroRate = -gyroRate;
    }

    if (!angleInitialized)
    {
        filteredAngle = accelAngle;
        angleInitialized = true;
    }
    else
    {
        filteredAngle =
            FILTER_ALPHA *
                (filteredAngle + gyroRate * dt) +
            (1.0f - FILTER_ALPHA) * accelAngle;
    }

    imuConnected = true;

    return true;
}

// ============================================================
// 7. MOTOR FUNCTIONS
// ============================================================

void setupMotors()
{
    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);

    bool leftPWMReady = ledcAttach(
        ENA_PIN, PWM_FREQUENCY, PWM_RESOLUTION);

    bool rightPWMReady = ledcAttach(
        ENB_PIN, PWM_FREQUENCY, PWM_RESOLUTION);

    motorPinsInitialized = leftPWMReady && rightPWMReady;

    if (!motorPinsInitialized)
    {
        Serial.println(
            "[WARNING] Motor PWM initialization failed.");
    }

    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);

    ledcWrite(ENA_PIN, 0);
    ledcWrite(ENB_PIN, 0);
}

void setLeftMotor(int pwm)
{
    if (!motorPinsInitialized)
        return;

    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

    if (settings.invertLeft)
        pwm = -pwm;

    if (pwm == 0)
    {
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, LOW);
        ledcWrite(ENA_PIN, 0);
        return;
    }

    if (pwm > 0)
    {
        digitalWrite(IN1_PIN, HIGH);
        digitalWrite(IN2_PIN, LOW);
    }
    else
    {
        digitalWrite(IN1_PIN, LOW);
        digitalWrite(IN2_PIN, HIGH);
    }

    ledcWrite(ENA_PIN, abs(pwm));
}

void setRightMotor(int pwm)
{
    if (!motorPinsInitialized)
        return;

    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

    if (settings.invertRight)
        pwm = -pwm;

    if (pwm == 0)
    {
        digitalWrite(IN3_PIN, LOW);
        digitalWrite(IN4_PIN, LOW);
        ledcWrite(ENB_PIN, 0);
        return;
    }

    if (pwm > 0)
    {
        digitalWrite(IN3_PIN, HIGH);
        digitalWrite(IN4_PIN, LOW);
    }
    else
    {
        digitalWrite(IN3_PIN, LOW);
        digitalWrite(IN4_PIN, HIGH);
    }

    ledcWrite(ENB_PIN, abs(pwm));
}

void stopMotors()
{
    setLeftMotor(0);
    setRightMotor(0);

    currentLeftPWM = 0;
    currentRightPWM = 0;

    integralError = 0.0f;
    pidOutput = 0.0f;
}

// ============================================================
// 8. PID CONTROLLER
// ============================================================

float updatePID(float currentAngle, float currentGyro, float dt)
{
    if (dt <= 0.0f)
        return 0.0f;

    float targetAngle =
        balanceSetpoint + driveCommand;

    float error = targetAngle - currentAngle;

    FuzzyScale fuzzy = {1.0f, 1.0f};

    if (autoTune)
        fuzzy = fuzzyGain(-error, currentGyro);

    float proportional = Kp * fuzzy.kp * error;
    float dGain = Kd * fuzzy.kd;

    float candidateIntegral =
        integralError + error * dt;

    candidateIntegral = constrain(
        candidateIntegral,
        INTEGRAL_MIN,
        INTEGRAL_MAX);

    // Derivative on measurement menggunakan gyro.

    float derivative = -currentGyro;

    float candidateOutput =
        proportional +
        Ki * candidateIntegral +
        dGain * derivative;

    bool saturatedHigh = candidateOutput > PWM_MAX;
    bool saturatedLow = candidateOutput < -PWM_MAX;

    if ((!saturatedHigh && !saturatedLow) ||
        (saturatedHigh && error < 0) ||
        (saturatedLow && error > 0))
    {
        integralError = candidateIntegral;
    }

    pidOutput =
        proportional +
        Ki * integralError +
        dGain * derivative;

    pidOutput = constrain(
        pidOutput,
        (float)-PWM_MAX,
        (float)PWM_MAX);

    return pidOutput;
}

// ============================================================
// 8B. PID AUTO-TUNING
// ============================================================

// Hanya dipanggil oleh savePendingData().

void saveLearner()
{
    prefs.begin("pidlearn", false);
    prefs.putBytes("mem", &learner.mem, sizeof(learner.mem));
    prefs.putBool("auto", autoTune);
    prefs.end();
}

void setupSettings()
{
    Settings saved;

    prefs.begin("robotcfg", false);

    if (prefs.isKey("cfg") &&
        prefs.getBytes("cfg", &saved, sizeof(saved)) == sizeof(saved) &&
        saved.magic == SETTINGS_MAGIC)
    {
        settings = saved;
    }

    prefs.end();

    Kp = settings.kp;
    Ki = settings.ki;
    Kd = settings.kd;
    balanceSetpoint = settings.setpoint;
}

// Dipanggil dari loop(). Hanya menulis saat motor berhenti.

void savePendingData()
{
    if (robotArmed)
        return;

    if (learnerDirty)
    {
        learnerDirty = false;
        saveLearner();
    }

    if (settingsDirty)
    {
        settingsDirty = false;

        prefs.begin("robotcfg", false);
        prefs.putBytes("cfg", &settings, sizeof(settings));
        prefs.end();
    }
}

void setupLearner()
{
    learner.setSeed(esp_random());

    prefs.begin("pidlearn", false);

    autoTune = prefs.getBool("auto", true);

    if (prefs.isKey("mem") &&
        (prefs.getBytes("mem", &learner.mem, sizeof(learner.mem)) !=
             sizeof(learner.mem) ||
         !learner.memoryValid()))
    {
        learner.clear();
    }

    prefs.end();

    Serial.printf(
        "[ML] %d PID tersimpan, %d ditandai buruk. Status: %s\n",
        (int)learner.mem.count, learner.badCount(), learner.status());
}

void startTrial()
{
    if (!autoTune)
        return;

    PidGains gains = learner.propose({Kp, Ki, Kd});

    Kp = gains.kp;
    Ki = gains.ki;
    Kd = gains.kd;

    learner.begin(gains);

    Serial.printf(
        "[ML] Mencoba Kp: %.2f | Ki: %.2f | Kd: %.2f\n", Kp, Ki, Kd);
}

void endTrial(bool fell)
{
    if (!learner.finish(fell))
        return;

    learnerDirty = true;

    Serial.printf(
        "[ML] PID %s. Status: %s\n",
        fell ? "ditandai: robot jatuh" : "berhasil", learner.status());
}

// ============================================================
// 9. BALANCE CONTROL
// ============================================================

void setCommand(const String &command);

void updateBalance(float dt)
{
    if (!robotArmed ||
        !imuConnected ||
        !gyroCalibrated ||
        !motorPinsInitialized)
    {
        stopMotors();
        return;
    }

    // Safety cutoff ketika robot jatuh.

    bool fastFall =
        fabsf(filteredAngle) > FAST_FALL_ANGLE &&
        fabsf(gyroRate) > FAST_FALL_RATE &&
        filteredAngle * gyroRate > 0.0f;

    if (fabsf(filteredAngle) > FALL_ANGLE_LIMIT || fastFall)
    {
        robotArmed = false;
        currentCommand = "STOP";

        driveCommand = 0.0f;
        steeringCommand = 0.0f;

        stopMotors();
        recordRunEnd();
        fallCount++;

        addEvent("Robot jatuh di sudut %.0f setelah %.1f detik",
                 filteredAngle, lastRunMs / 1000.0f);

        endTrial(true);

        return;
    }

    // Hentikan gerak jika perintah dari dashboard terputus.

    if ((driveCommand != 0.0f || steeringCommand != 0.0f) &&
        millis() - lastCommandMillis > COMMAND_TIMEOUT)
    {
        setCommand("STOP");
        addEvent("Sinyal tombol terputus, gerak dihentikan");
    }

    float angleError = filteredAngle - (balanceSetpoint + driveCommand);

    learner.sample(angleError, gyroRate, dt);

    errorMeanSquare += (angleError * angleError - errorMeanSquare) * 0.005f;

    float balanceOutput = updatePID(
        filteredAngle,
        gyroRate,
        dt);

    float steering = constrain(
        settings.invertTurn ? -steeringCommand : steeringCommand,
        -100.0f, 100.0f);

    int leftPWM = (int)(balanceOutput - steering);
    int rightPWM = (int)(balanceOutput + steering);

    leftPWM = constrain(leftPWM, -PWM_MAX, PWM_MAX);
    rightPWM = constrain(rightPWM, -PWM_MAX, PWM_MAX);

    // Kompensasi deadzone motor.

    if (leftPWM != 0 && abs(leftPWM) < PWM_MIN_RUN)
        leftPWM = leftPWM > 0 ? PWM_MIN_RUN : -PWM_MIN_RUN;

    if (rightPWM != 0 && abs(rightPWM) < PWM_MIN_RUN)
        rightPWM = rightPWM > 0 ? PWM_MIN_RUN : -PWM_MIN_RUN;

    currentLeftPWM = leftPWM;
    currentRightPWM = rightPWM;

    setLeftMotor(leftPWM);
    setRightMotor(rightPWM);
}

// ============================================================
// 10. MOVEMENT COMMANDS
// ============================================================

void setCommand(const String &command)
{
    if (command == "STOP")
    {
        currentCommand = "STOP";

        driveCommand = 0.0f;
        steeringCommand = 0.0f;
    }
    else if (command == "FORWARD")
    {
        currentCommand = "FORWARD";

        driveCommand = -settings.driveAngle;
        steeringCommand = 0.0f;
    }
    else if (command == "BACKWARD")
    {
        currentCommand = "BACKWARD";

        driveCommand = settings.driveAngle;
        steeringCommand = 0.0f;
    }
    else if (command == "LEFT")
    {
        currentCommand = "LEFT";

        driveCommand = 0.0f;
        steeringCommand = -settings.turnPower;
    }
    else if (command == "RIGHT")
    {
        currentCommand = "RIGHT";

        driveCommand = 0.0f;
        steeringCommand = settings.turnPower;
    }
    else
    {
        return;
    }
}

// ============================================================
// 11. WIFI CONFIGURATION
// ============================================================

void setupWebServer();

void setupWiFi()
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.printf(
        "\n[WIFI] Connecting to hotspot: %s\n",
        WIFI_SSID);

    uint32_t startAttempt = millis();

    while (WiFi.status() != WL_CONNECTED &&
           millis() - startAttempt < 20000)
    {
        delay(500);
        Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.println("\n[OK] WiFi connected!");

        Serial.print("Dashboard: http://");
        Serial.println(WiFi.localIP());
    }
    else
    {
        Serial.println(
            "\n[WARNING] WiFi not connected. Retry in loop.");
    }

    setupWebServer();

    ArduinoOTA.setHostname("RobotGroup29");
    ArduinoOTA.setPassword(OTA_PASSWORD);

    ArduinoOTA.onStart([]()
    {
        Lock lock;

        robotArmed = false;
        learner.abort();
        stopMotors();
    });

    ArduinoOTA.begin();

    Serial.println("[OK] OTA initialized.");
}

void reconnectWiFi()
{
    if (WiFi.status() == WL_CONNECTED)
        return;

    if (millis() - lastWiFiAttempt >= WIFI_RECONNECT_INTERVAL)
    {
        lastWiFiAttempt = millis();

        Serial.println("[WIFI] Reconnecting...");

        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

// ============================================================
// 12. WEB SERVER HANDLERS
// ============================================================

void handleRoot()
{
    server.send_P(200, "text/html; charset=utf-8", webpage);
}

void sendText(int code, const String &text)
{
    server.send(code, "text/plain; charset=utf-8", text);
}

void handleCommand()
{
    String command = server.arg("value");
    command.toUpperCase();

    if (command != "FORWARD" &&
        command != "BACKWARD" &&
        command != "LEFT" &&
        command != "RIGHT" &&
        command != "STOP")
    {
        sendText(400, "Perintah tidak dikenal");
        return;
    }

    bool accepted = false;

    {
        Lock lock;

        if (robotArmed || command == "STOP")
        {
            setCommand(command);
            lastCommandMillis = millis();
            accepted = true;
        }
    }

    if (accepted)
        sendText(200, command);
    else
        sendText(403, "Robot belum ARM");
}

// Mengembalikan alasan penolakan, atau nullptr jika berhasil.

const char *armRobot()
{
    Lock lock;

    if (robotArmed)
        return "Robot sudah ARM";

    if (!imuConnected || !gyroCalibrated || !angleInitialized)
        return "IMU belum siap";

    if (!motorPinsInitialized)
        return "PWM motor belum siap";

    if (fabsf(filteredAngle - balanceSetpoint) > ARM_ANGLE_LIMIT)
        return "Robot belum tegak";

    motorTestActive = false;

    integralError = 0.0f;
    pidOutput = 0.0f;
    errorMeanSquare = 0.0f;

    driveCommand = 0.0f;
    steeringCommand = 0.0f;

    currentCommand = "STOP";

    startTrial();

    armedSince = millis();
    robotArmed = true;

    return nullptr;
}

void handleArm()
{
    const char *reason = armRobot();

    if (reason)
    {
        sendText(403, reason);
        return;
    }

    addEvent("ARM dengan Kp %.2f Ki %.2f Kd %.2f", Kp, Ki, Kd);
    sendText(200, "Robot ARM, motor aktif");
}

void handleDisarm()
{
    bool emergency = server.hasArg("estop");
    bool wasArmed;

    {
        Lock lock;

        wasArmed = robotArmed;
        robotArmed = false;
        motorTestActive = false;

        currentCommand = "STOP";
        driveCommand = 0.0f;
        steeringCommand = 0.0f;

        stopMotors();

        if (wasArmed)
            recordRunEnd();

        // Berhenti darurat tidak dihitung sebagai PID berhasil.

        if (emergency)
            learner.abort();
        else
            endTrial(false);
    }

    if (emergency)
        addEvent("BERHENTI DARURAT ditekan");
    else if (wasArmed)
        addEvent("DISARM setelah %.1f detik", lastRunMs / 1000.0f);

    sendText(200, emergency ? "Berhenti darurat, motor mati"
                            : "Robot DISARM, motor mati");
}

void handlePID()
{
    if (!server.hasArg("kp") ||
        !server.hasArg("ki") ||
        !server.hasArg("kd"))
    {
        sendText(400, "Nilai PID belum lengkap");
        return;
    }

    float newKp = server.arg("kp").toFloat();
    float newKi = server.arg("ki").toFloat();
    float newKd = server.arg("kd").toFloat();

    if (!isfinite(newKp) ||
        !isfinite(newKi) ||
        !isfinite(newKd) ||
        newKp < 0 || newKp > 100 ||
        newKi < 0 || newKi > 300 ||
        newKd < 0 || newKd > 50)
    {
        sendText(400, "Nilai PID di luar batas");
        return;
    }

    {
        Lock lock;

        Kp = settings.kp = newKp;
        Ki = settings.ki = newKi;
        Kd = settings.kd = newKd;

        // PID manual mematikan mode otomatis.

        autoTune = false;
        learner.abort();

        integralError = 0.0f;

        settingsDirty = true;
        learnerDirty = true;
    }

    addEvent("PID manual Kp %.2f Ki %.2f Kd %.2f", newKp, newKi, newKd);
    sendText(200, "PID diterapkan, Auto-Tune mati");
}

void handleAutoTune()
{
    String action = server.arg("action");

    if (action != "on" && action != "off" && action != "reset")
    {
        sendText(400, "Aksi tidak dikenal");
        return;
    }

    {
        Lock lock;

        if (!robotArmed)
        {
            if (action == "reset")
                learner.clear();
            else
                autoTune = action == "on";

            learnerDirty = true;
        }
    }

    if (robotArmed)
    {
        sendText(403, "DISARM robot terlebih dahulu");
        return;
    }

    const char *text = action == "on"    ? "Auto-Tune aktif"
                       : action == "off" ? "Auto-Tune mati"
                                         : "Data belajar dihapus";

    addEvent("%s", text);
    sendText(200, text);
}

// Pengaturan. Hanya argumen yang dikirim yang diubah.

void handleConfig()
{
    for (const char *name : {"sp", "drv", "trn"})
    {
        if (server.hasArg(name) && !isfinite(server.arg(name).toFloat()))
        {
            sendText(400, "Nilai tidak valid");
            return;
        }
    }

    {
        Lock lock;

        // Boleh diubah kapan saja.

        if (server.hasArg("sp"))
            settings.setpoint = constrain(server.arg("sp").toFloat(), -10.0f, 10.0f);

        if (server.hasArg("drv"))
            settings.driveAngle = constrain(server.arg("drv").toFloat(), 0.5f, 6.0f);

        if (server.hasArg("trn"))
            settings.turnPower = constrain(server.arg("trn").toFloat(), 10.0f, 100.0f);

        // Arah motor dan sensor hanya boleh diubah saat DISARMED.

        if (!robotArmed)
        {
            if (server.hasArg("invL"))
                settings.invertLeft = server.arg("invL") == "1";

            if (server.hasArg("invR"))
                settings.invertRight = server.arg("invR") == "1";

            if (server.hasArg("invT"))
                settings.invertTurn = server.arg("invT") == "1";

            if (server.hasArg("invI"))
            {
                bool invert = server.arg("invI") == "1";

                if (invert != settings.invertImu)
                {
                    settings.invertImu = invert;
                    settings.setpoint = -settings.setpoint;
                    angleInitialized = false;
                }
            }
        }

        balanceSetpoint = settings.setpoint;
        settingsDirty = true;
    }

    if (robotArmed &&
        (server.hasArg("invL") || server.hasArg("invR") ||
         server.hasArg("invT") || server.hasArg("invI")))
    {
        sendText(403, "DISARM robot terlebih dahulu");
        return;
    }

    sendText(200, "Pengaturan disimpan");
}

void handleCalibrate()
{
    bool accepted = false;

    {
        Lock lock;

        if (!robotArmed)
        {
            // Task kontrol akan mengulang kalibrasi.

            motorTestActive = false;
            gyroCalibrated = false;
            lastSensorRetry = millis() - 2000;
            accepted = true;
        }
    }

    if (!accepted)
    {
        sendText(403, "DISARM robot terlebih dahulu");
        return;
    }

    sendText(200, "Kalibrasi dimulai, jangan sentuh robot");
}

void handleMotorTest()
{
    String motor = server.arg("m");
    int pwm = server.arg("dir") == "-1" ? -MOTOR_TEST_PWM : MOTOR_TEST_PWM;
    bool accepted = false;

    if (motor != "L" && motor != "R")
    {
        sendText(400, "Motor tidak dikenal");
        return;
    }

    {
        Lock lock;

        if (!robotArmed && motorPinsInitialized)
        {
            stopMotors();

            testLeftPWM = motor == "L" ? pwm : 0;
            testRightPWM = motor == "R" ? pwm : 0;

            motorTestStart = millis();
            motorTestActive = true;
            accepted = true;
        }
    }

    if (accepted)
        sendText(200, motor == "L" ? "Roda kiri berputar" : "Roda kanan berputar");
    else
        sendText(403, "DISARM robot terlebih dahulu");
}

// Data untuk dashboard. "since" dan "ev" berisi nomor data
// terakhir yang sudah diterima browser, jadi hanya data baru
// yang dikirim.

void handleStatus()
{
    uint32_t since = strtoul(server.arg("since").c_str(), nullptr, 10);
    uint32_t sinceEvent = strtoul(server.arg("ev").c_str(), nullptr, 10);

    uint32_t now = millis();
    uint32_t runMs = robotArmed ? now - armedSince : lastRunMs;

    char part[128];
    String json;
    json.reserve(4096);

    auto add = [&](const char *format, auto... args)
    {
        snprintf(part, sizeof(part), format, args...);
        json += part;
    };

    auto flag = [](bool value)
    { return value ? 1 : 0; };

    add("{\"armed\":%d,\"imu\":%d,\"cal\":%d,\"pwm\":%d,\"auto\":%d",
        flag(robotArmed), flag(imuConnected), flag(gyroCalibrated),
        flag(motorPinsInitialized), flag(autoTune));

    add(",\"angle\":%.2f,\"target\":%.2f,\"gyro\":%.1f,\"pid\":%.0f",
        filteredAngle, balanceSetpoint + driveCommand, gyroRate, pidOutput);

    add(",\"left\":%d,\"right\":%d,\"command\":\"%s\"",
        currentLeftPWM, currentRightPWM, currentCommand);

    add(",\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f", Kp, Ki, Kd);

    add(",\"sp\":%.2f,\"drv\":%.1f,\"trn\":%.0f",
        settings.setpoint, settings.driveAngle, settings.turnPower);

    add(",\"invL\":%d,\"invR\":%d,\"invI\":%d,\"invT\":%d",
        flag(settings.invertLeft), flag(settings.invertRight),
        flag(settings.invertImu), flag(settings.invertTurn));

    add(",\"ml\":\"%s\",\"tried\":%d,\"bad\":%d",
        learner.status(), (int)learner.mem.count, learner.badCount());

    add(",\"rms\":%.2f,\"run\":%lu,\"best\":%lu,\"falls\":%lu",
        sqrtf(errorMeanSquare), (unsigned long)runMs,
        (unsigned long)max(runMs, bestRunMs), (unsigned long)fallCount);

    add(",\"hz\":%lu,\"maxus\":%lu,\"up\":%lu,\"rssi\":%d,\"heap\":%lu",
        (unsigned long)loopRate, (unsigned long)loopMaxUs,
        (unsigned long)now, (int)WiFi.RSSI(),
        (unsigned long)ESP.getFreeHeap());

    // Grafik.

    uint32_t seq = sampleSeq;

    if (since > seq || seq - since > SAMPLE_SEND_MAX)
        since = seq > SAMPLE_SEND_MAX ? seq - SAMPLE_SEND_MAX : 0;

    add(",\"seq\":%lu,\"s\":[", (unsigned long)seq);

    for (uint32_t i = since; i < seq; i++)
    {
        const Sample s = samples[i % SAMPLE_COUNT];

        add("%s[%lu,%.2f,%.2f,%.1f,%d,%d]", i == since ? "" : ",",
            (unsigned long)s.ms, s.angle, s.target, s.gyro,
            (int)s.left, (int)s.right);
    }

    // Kejadian.

    json += "],\"e\":[";

    uint32_t lastEvent = eventSeq;

    if (sinceEvent > lastEvent || lastEvent - sinceEvent > EVENT_COUNT)
        sinceEvent = lastEvent > EVENT_COUNT ? lastEvent - EVENT_COUNT : 0;

    for (uint32_t i = sinceEvent; i < lastEvent; i++)
    {
        Event e;

        portENTER_CRITICAL(&eventMux);
        e = events[i % EVENT_COUNT];
        portEXIT_CRITICAL(&eventMux);

        add("%s[%lu,%lu,\"%s\"]", i == sinceEvent ? "" : ",",
            (unsigned long)e.seq, (unsigned long)e.ms, e.text);
    }

    json += "]}";

    server.send(200, "application/json", json);
}

void setupWebServer()
{
    server.on("/", handleRoot);

    server.on("/command", handleCommand);
    server.on("/arm", handleArm);
    server.on("/disarm", handleDisarm);

    server.on("/pid", handlePID);
    server.on("/autotune", handleAutoTune);
    server.on("/status", handleStatus);
    server.on("/config", handleConfig);
    server.on("/calibrate", handleCalibrate);
    server.on("/motortest", handleMotorTest);

    server.begin();

    Serial.println("[OK] Web server ready.");
}

// ============================================================
// 12B. CONTROL TASK
// ============================================================

// Satu langkah kontrol. Dipanggil 200 kali per detik.

void controlStep(float dt)
{
    bool imuOk = imuConnected && gyroCalibrated;

    if (imuOk && !updateIMU(dt))
    {
        imuOk = false;
        addEvent("IMU terputus, motor dimatikan");
    }

    if (!imuOk)
    {
        robotArmed = false;
        learner.abort();
    }

    if (motorTestActive && !robotArmed)
    {
        if (millis() - motorTestStart < MOTOR_TEST_TIME)
        {
            currentLeftPWM = testLeftPWM;
            currentRightPWM = testRightPWM;

            setLeftMotor(testLeftPWM);
            setRightMotor(testRightPWM);
            return;
        }

        motorTestActive = false;
    }

    // Menghentikan motor sendiri jika robot tidak ARM.

    updateBalance(dt);
}

// Menyambung ulang dan mengkalibrasi IMU (sekitar 1-2 detik).

void recoverIMU()
{
    motorTestActive = false;
    stopMotors();

    if (!initializeIMU())
    {
        imuConnected = false;

        if (!sensorWarningPrinted)
        {
            addEvent("IMU tidak ditemukan, periksa kabel");
            sensorWarningPrinted = true;
        }

        return;
    }

    imuConnected = true;
    sensorWarningPrinted = false;

    calibrateGyro();

    addEvent(gyroCalibrated ? "Kalibrasi gyro selesai"
                            : "Kalibrasi gyro gagal");
}

void controlTask(void *)
{
    TickType_t wakeTime = xTaskGetTickCount();

    uint32_t steps = 0;
    uint32_t maxUs = 0;
    uint32_t statsStart = millis();

    lastControlMicros = micros();

    for (;;)
    {
        vTaskDelayUntil(
            &wakeTime, pdMS_TO_TICKS(CONTROL_INTERVAL_US / 1000));

        if ((!imuConnected || !gyroCalibrated) &&
            !robotArmed &&
            millis() - lastSensorRetry >= 2000)
        {
            recoverIMU();

            lastSensorRetry = millis();
            lastControlMicros = micros();
            wakeTime = xTaskGetTickCount();
            continue;
        }

        unsigned long now = micros();
        uint32_t elapsedUs = now - lastControlMicros;
        lastControlMicros = now;

        {
            Lock lock;
            controlStep(elapsedUs / 1000000.0f);
        }

        // Statistik dan data grafik.

        steps++;
        maxUs = max(maxUs, elapsedUs);

        if (steps % 10 == 0)
        {
            uint32_t seq = sampleSeq;

            samples[seq % SAMPLE_COUNT] = {
                (uint32_t)millis(), filteredAngle,
                balanceSetpoint + driveCommand, gyroRate,
                (int16_t)currentLeftPWM, (int16_t)currentRightPWM};

            sampleSeq = seq + 1;
        }

        uint32_t statsMs = millis() - statsStart;

        if (statsMs >= 1000)
        {
            loopRate = steps * 1000 / statsMs;
            loopMaxUs = maxUs;

            steps = 0;
            maxUs = 0;
            statsStart = millis();
        }
    }
}

// ============================================================
// 13. SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);
    delay(500);

    stateMutex = xSemaphoreCreateMutex();

    Serial.println();
    Serial.println("=================================");
    Serial.println("       ROBOTGROUP29");
    Serial.println("   SELF BALANCING ROBOT");
    Serial.println("=================================");

    // Initialize I2C.

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);

    // Initialize motors.

    setupMotors();

    // Load settings and learned PID data.

    setupSettings();
    setupLearner();

    if (motorPinsInitialized)
        Serial.println("[OK] Motor PWM initialized.");

    // Initialize IMU.

    if (initializeIMU())
    {
        imuConnected = true;

        Serial.println("[OK] MPU6050 connected.");

        calibrateGyro();
    }
    else
    {
        imuConnected = false;

        Serial.println(
            "[WARNING] MPU6050 not detected. "
            "Robot balancing disabled.");
    }

    // Start balance control (high priority, 200 Hz).

    xTaskCreatePinnedToCore(
        controlTask, "control", 8192, nullptr, 5, nullptr, 1);

    // Initialize WiFi and dashboard.

    setupWiFi();

    // Initialize OTA.

    Serial.println("[OK] RobotGroup29 initialization complete.");
    Serial.println("[INFO] Robot starts DISARMED.");

    addEvent("Robot menyala");
}

// ============================================================
// 14. MAIN LOOP
// ============================================================

void loop()
{
    // Network services.

    server.handleClient();
    ArduinoOTA.handle();

    reconnectWiFi();
    savePendingData();

    // Serial monitoring.

    if (millis() - lastPrintMillis >= 200)
    {
        lastPrintMillis = millis();

        Serial.printf(
            "Angle: %.2f | Gyro: %.2f | PID: %.2f "
            "| Left: %d | Right: %d | Mode: %s\n",
            filteredAngle,
            gyroRate,
            pidOutput,
            currentLeftPWM,
            currentRightPWM,
            robotArmed ? "ARMED" : "DISARMED");
    }
}
