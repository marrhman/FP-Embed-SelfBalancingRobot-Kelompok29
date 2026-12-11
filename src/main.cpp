
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <math.h>

// =====================================================
// 1. MPU6050 CONFIGURATION
// =====================================================

#define MPU_ADDR 0x68

constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 20;

constexpr float ACCEL_SCALE = 16384.0f;
constexpr float GYRO_SCALE = 131.0f;

constexpr float ALPHA = 0.98f;
constexpr uint32_t LOOP_US = 5000; // 200 Hz
constexpr int CALIB_SAMPLES = 500;

// Gyroscope bias
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

// Sensor output
float filteredAngle = 0.0f;
float accelAngleDeg = 0.0f;
float gyroRateDegPerSec = 0.0f;

bool angleInitialized = false;

uint32_t lastLoopMicros = 0;
uint32_t lastPrintMillis = 0;

// =====================================================
// 2. L298N MOTOR CONFIGURATION
// =====================================================

constexpr uint8_t ENA_PIN = 4;
constexpr uint8_t IN1_PIN = 5;
constexpr uint8_t IN2_PIN = 6;

constexpr uint8_t IN3_PIN = 7;
constexpr uint8_t IN4_PIN = 8;
constexpr uint8_t ENB_PIN = 9;

constexpr uint32_t PWM_FREQUENCY = 1000;
constexpr uint8_t PWM_RESOLUTION = 8;

constexpr int PWM_MAX = 255;

// Ubah menjadi true jika arah motor secara fisik terbalik.
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// Ubah menjadi -1 jika koreksi PID membuat robot semakin jatuh.
constexpr float BALANCE_OUTPUT_SIGN = 1.0f;

// =====================================================
// 3. PID CONFIGURATION
// =====================================================

// Nilai awal untuk memulai tuning, bukan nilai final.
float Kp = 18.0f;
float Ki = 0.0f;
float Kd = 0.8f;

// Sudut tegak setelah IMU terpasang pada chassis.
float balanceSetpoint = 0.0f;

constexpr float INTEGRAL_MIN = -30.0f;
constexpr float INTEGRAL_MAX = 30.0f;

constexpr float FALL_ANGLE_LIMIT = 35.0f;
constexpr float ARM_ANGLE_LIMIT = 10.0f;

// Batas gerakan dari dashboard.
constexpr float DRIVE_ANGLE_MAX = 1.5f;
constexpr float TURN_PWM_MAX = 35.0f;

// Failsafe perintah gerakan.
constexpr uint32_t COMMAND_TIMEOUT_MS = 300;

// PID state
float integralError = 0.0f;
float pidOutput = 0.0f;

int currentLeftPWM = 0;
int currentRightPWM = 0;

// Robot tidak langsung mengaktifkan motor saat boot.
bool balanceEnabled = false;
bool fallDetected = false;

// =====================================================
// 4. WIFI CONFIGURATION
// =====================================================

// ESP32 membuat hotspot sendiri sesuai README.
const char *ssid = "BalanceBot";
const char *password = "12345678";

const char *otaPassword = "balance123";

WebServer server(80);

// Perintah terakhir dari smartphone.
String currentCommand = "STOP";
uint32_t lastCommandMillis = 0;

// =====================================================
// 5. WEB DASHBOARD
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Self Balancing Robot</title>

    <style>
        body {
            font-family: Arial, sans-serif;
            text-align: center;
            background: #ffffff;
            color: #111111;
            padding: 20px;
            margin: 0;
        }

        .stack {
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 8px;
        }

        button {
            width: 180px;
            height: 44px;
            font-size: 14px;
            border: 1px solid #111111;
            border-radius: 4px;
            background: #ffffff;
            color: #111111;
            cursor: pointer;
            touch-action: none;
        }

        button:active {
            background: #111111;
            color: #ffffff;
        }

        input {
            width: 164px;
            padding: 7px;
            border: 1px solid #111111;
            border-radius: 4px;
            text-align: center;
        }

        hr {
            border: none;
            border-top: 1px solid #cccccc;
            margin: 20px auto;
            max-width: 220px;
        }
    </style>
</head>

<body>
    <h2>Self Balancing Robot</h2>
    <p>BalanceBot Control Panel</p>

    <div class="stack">
        <button onclick="armRobot()">ARM / BALANCE</button>
        <button onclick="disarmRobot()">DISARM</button>
    </div>

    <hr>

    <h3>Movement Control</h3>

    <div class="stack">
        <button id="forward">MAJU</button>
        <button id="backward">MUNDUR</button>
        <button id="left">KIRI</button>
        <button id="right">KANAN</button>
        <button onclick="sendCommand('STOP')">STOP</button>
    </div>

    <hr>

    <h3>PID Tuning</h3>

    <div class="stack">
        <input id="kp" type="number" step="0.1" value="18">
        <input id="ki" type="number" step="0.01" value="0">
        <input id="kd" type="number" step="0.1" value="0.8">

        <button onclick="sendPID()">UPDATE PID</button>
    </div>

    <p id="status">Ready</p>

    <script>
        let holdTimer = null;

        async function sendCommand(command) {
            try {
                await fetch('/command?value=' + command);
                document.getElementById('status').innerText =
                    'Command: ' + command;
            } catch (error) {
                document.getElementById('status').innerText =
                    'Connection error';
            }
        }

        function startCommand(command) {
            if (holdTimer !== null) return;

            sendCommand(command);

            // Kirim ulang selama tombol ditekan.
            holdTimer = setInterval(() => {
                sendCommand(command);
            }, 100);
        }

        function releaseCommand() {
            if (holdTimer !== null) {
                clearInterval(holdTimer);
                holdTimer = null;
            }

            sendCommand('STOP');
        }

        function setupHoldButton(id, command) {
            const button = document.getElementById(id);

            button.addEventListener('pointerdown', (event) => {
                event.preventDefault();
                startCommand(command);
            });

            button.addEventListener('pointerup', releaseCommand);
            button.addEventListener('pointerleave', releaseCommand);
            button.addEventListener('pointercancel', releaseCommand);
        }

        setupHoldButton('forward', 'FORWARD');
        setupHoldButton('backward', 'BACKWARD');
        setupHoldButton('left', 'LEFT');
        setupHoldButton('right', 'RIGHT');

        async function armRobot() {
            try {
                const response = await fetch('/arm');
                const message = await response.text();

                document.getElementById('status').innerText = message;
            } catch (error) {
                document.getElementById('status').innerText =
                    'ARM failed';
            }
        }

        async function disarmRobot() {
            try {
                const response = await fetch('/disarm');
                const message = await response.text();

                document.getElementById('status').innerText = message;
            } catch (error) {
                document.getElementById('status').innerText =
                    'DISARM failed';
            }
        }

        async function sendPID() {
            const kp = document.getElementById('kp').value;
            const ki = document.getElementById('ki').value;
            const kd = document.getElementById('kd').value;

            try {
                const response = await fetch(
                    `/pid?kp=${kp}&ki=${ki}&kd=${kd}`
                );

                document.getElementById('status').innerText =
                    await response.text();
            } catch (error) {
                document.getElementById('status').innerText =
                    'PID update failed';
            }
        }
    </script>
</body>
</html>
)rawliteral";

// =====================================================
// 6. MPU6050 FUNCTIONS
// =====================================================

bool readMpuRaw(
    int16_t &ax,
    int16_t &ay,
    int16_t &az,
    int16_t &gx,
    int16_t &gy,
    int16_t &gz)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);

    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    uint8_t bytesRead =
        Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);

    if (bytesRead != 14)
    {
        return false;
    }

    ax = (int16_t)((Wire.read() << 8) | Wire.read());
    ay = (int16_t)((Wire.read() << 8) | Wire.read());
    az = (int16_t)((Wire.read() << 8) | Wire.read());

    // Lewati data temperatur.
    Wire.read();
    Wire.read();

    gx = (int16_t)((Wire.read() << 8) | Wire.read());
    gy = (int16_t)((Wire.read() << 8) | Wire.read());
    gz = (int16_t)((Wire.read() << 8) | Wire.read());

    return true;
}

bool calibrateGyro()
{
    long sumX = 0;
    long sumY = 0;
    long sumZ = 0;

    int validCount = 0;

    Serial.println();
    Serial.println("[GYRO CALIBRATION]");
    Serial.println("Jangan gerakkan robot!");

    for (int i = 0; i < CALIB_SAMPLES; i++)
    {
        int16_t ax, ay, az;
        int16_t gx, gy, gz;

        if (readMpuRaw(ax, ay, az, gx, gy, gz))
        {
            sumX += gx;
            sumY += gy;
            sumZ += gz;
            validCount++;
        }

        delay(2);
    }

    if (validCount == 0)
    {
        Serial.println("[ERROR] Gyroscope calibration failed!");
        return false;
    }

    gyroBiasX = (float)sumX / validCount;
    gyroBiasY = (float)sumY / validCount;
    gyroBiasZ = (float)sumZ / validCount;

    Serial.println("[OK] Gyroscope calibrated");

    Serial.printf(
        "Bias X: %.2f | Y: %.2f | Z: %.2f\n",
        gyroBiasX,
        gyroBiasY,
        gyroBiasZ);

    return true;
}

bool initializeMPU()
{
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);

    if (Wire.endTransmission() != 0)
    {
        Serial.println("[ERROR] MPU6050 not found!");
        return false;
    }

    Serial.println("[OK] MPU6050 connected");

    return calibrateGyro();
}

// =====================================================
// 7. MOTOR FUNCTIONS
// =====================================================

void setupMotors()
{
    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);

    bool leftPWMReady =
        ledcAttach(ENA_PIN, PWM_FREQUENCY, PWM_RESOLUTION);

    bool rightPWMReady =
        ledcAttach(ENB_PIN, PWM_FREQUENCY, PWM_RESOLUTION);

    if (!leftPWMReady || !rightPWMReady)
    {
        Serial.println("[ERROR] PWM initialization failed!");
    }

    ledcWrite(ENA_PIN, 0);
    ledcWrite(ENB_PIN, 0);

    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
}

void setLeftMotor(int pwm)
{
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

    if (INVERT_LEFT_MOTOR)
    {
        pwm = -pwm;
    }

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
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

    if (INVERT_RIGHT_MOTOR)
    {
        pwm = -pwm;
    }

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

// =====================================================
// 8. PID CONTROLLER
// =====================================================

float updatePID(
    float currentAngle,
    float gyroRate,
    float deltaTime,
    float targetAngle)
{
    if (deltaTime <= 0.0f)
    {
        return 0.0f;
    }

    // Error sudut.
    float error = targetAngle - currentAngle;

    // Proportional.
    float proportional = Kp * error;

    // Candidate integral.
    float candidateIntegral = integralError + error * deltaTime;

    candidateIntegral = constrain(
        candidateIntegral,
        INTEGRAL_MIN,
        INTEGRAL_MAX);

    // Derivative on measurement menggunakan gyroscope.
    float derivative = -gyroRate;

    float candidateOutput =
        proportional +
        Ki * candidateIntegral +
        Kd * derivative;

    // Anti-windup.
    bool saturatedHigh = candidateOutput > PWM_MAX;
    bool saturatedLow = candidateOutput < -PWM_MAX;

    if (
        (!saturatedHigh && !saturatedLow) ||
        (saturatedHigh && error < 0) ||
        (saturatedLow && error > 0))
    {
        integralError = candidateIntegral;
    }

    pidOutput =
        proportional +
        Ki * integralError +
        Kd * derivative;

    pidOutput = constrain(
        pidOutput,
        (float)-PWM_MAX,
        (float)PWM_MAX);

    return pidOutput * BALANCE_OUTPUT_SIGN;
}

// =====================================================
// 9. MOVEMENT COMMAND PROCESSING
// =====================================================

void updateCommandTimeout()
{
    if (
        currentCommand != "STOP" &&
        millis() - lastCommandMillis > COMMAND_TIMEOUT_MS)
    {
        currentCommand = "STOP";
    }
}

float getDriveOffset()
{
    if (currentCommand == "FORWARD")
    {
        return DRIVE_ANGLE_MAX;
    }

    if (currentCommand == "BACKWARD")
    {
        return -DRIVE_ANGLE_MAX;
    }

    return 0.0f;
}

float getSteeringOffset()
{
    if (currentCommand == "LEFT")
    {
        return -TURN_PWM_MAX;
    }

    if (currentCommand == "RIGHT")
    {
        return TURN_PWM_MAX;
    }

    return 0.0f;
}

// =====================================================
// 10. BALANCE CONTROLLER
// =====================================================

void updateBalance(
    float currentAngle,
    float gyroRate,
    float deltaTime)
{
    // Safety cutoff ketika robot terlalu miring.
    if (fabsf(currentAngle) > FALL_ANGLE_LIMIT)
    {
        balanceEnabled = false;
        fallDetected = true;

        currentCommand = "STOP";
        stopMotors();

        Serial.println("[SAFETY] Robot fall detected!");
        return;
    }

    if (!balanceEnabled)
    {
        stopMotors();
        return;
    }

    updateCommandTimeout();

    // Perintah maju/mundur menggeser target sudut.
    float targetAngle =
        balanceSetpoint + getDriveOffset();

    // Perhitungan PID keseimbangan.
    float balanceOutput = updatePID(
        currentAngle,
        gyroRate,
        deltaTime,
        targetAngle);

    // Perintah kiri/kanan memberi selisih PWM.
    float steeringOutput = getSteeringOffset();

    // Differential drive mixing.
    int leftPWM = (int)(balanceOutput - steeringOutput);

    int rightPWM = (int)(balanceOutput + steeringOutput);

    leftPWM = constrain(leftPWM, -PWM_MAX, PWM_MAX);
    rightPWM = constrain(rightPWM, -PWM_MAX, PWM_MAX);

    currentLeftPWM = leftPWM;
    currentRightPWM = rightPWM;

    setLeftMotor(leftPWM);
    setRightMotor(rightPWM);
}

// =====================================================
// 11. WEB SERVER HANDLERS
// =====================================================

void handleRoot()
{
    server.send(200, "text/html", webpage);
}

void handleCommand()
{
    if (!server.hasArg("value"))
    {
        server.send(400, "text/plain", "Missing command");
        return;
    }

    String command = server.arg("value");

    if (
        command != "FORWARD" &&
        command != "BACKWARD" &&
        command != "LEFT" &&
        command != "RIGHT" &&
        command != "STOP")
    {
        server.send(400, "text/plain", "Invalid command");
        return;
    }

    currentCommand = command;
    lastCommandMillis = millis();

    Serial.print("[COMMAND] ");
    Serial.println(currentCommand);

    server.send(200, "text/plain", "Command received");
}

void handlePID()
{
    if (
        !server.hasArg("kp") ||
        !server.hasArg("ki") ||
        !server.hasArg("kd"))
    {
        server.send(400, "text/plain", "Missing PID values");
        return;
    }

    float newKp = server.arg("kp").toFloat();
    float newKi = server.arg("ki").toFloat();
    float newKd = server.arg("kd").toFloat();

    if (
        !isfinite(newKp) ||
        !isfinite(newKi) ||
        !isfinite(newKd) ||
        newKp < 0 || newKp > 100 ||
        newKi < 0 || newKi > 10 ||
        newKd < 0 || newKd > 10)
    {
        server.send(400, "text/plain", "PID values out of range");
        return;
    }

    Kp = newKp;
    Ki = newKi;
    Kd = newKd;

    integralError = 0.0f;

    Serial.println("[PID UPDATED]");
    Serial.printf(
        "Kp: %.2f | Ki: %.2f | Kd: %.2f\n",
        Kp, Ki, Kd);

    server.send(200, "text/plain", "PID updated");
}

void handleArm()
{
    if (!angleInitialized)
    {
        server.send(503, "text/plain", "IMU not ready");
        return;
    }

    if (fabsf(filteredAngle) > ARM_ANGLE_LIMIT)
    {
        server.send(
            409,
            "text/plain",
            "Robot must be upright before ARM");
        return;
    }

    integralError = 0.0f;
    pidOutput = 0.0f;

    currentCommand = "STOP";
    lastCommandMillis = millis();

    fallDetected = false;
    balanceEnabled = true;

    Serial.println("[BALANCE] ARMED");

    server.send(200, "text/plain", "Balance enabled");
}

void handleDisarm()
{
    balanceEnabled = false;
    currentCommand = "STOP";

    stopMotors();

    Serial.println("[BALANCE] DISARMED");

    server.send(200, "text/plain", "Balance disabled");
}

void setupWebServer()
{
    server.on("/", handleRoot);
    server.on("/command", handleCommand);
    server.on("/pid", handlePID);
    server.on("/arm", handleArm);
    server.on("/disarm", handleDisarm);

    server.begin();

    Serial.println("[OK] Web server started");
}

// =====================================================
// 12. WIFI ACCESS POINT + OTA
// =====================================================

void setupWiFi()
{
    WiFi.mode(WIFI_AP);

    bool apStarted = WiFi.softAP(ssid, password);

    if (!apStarted)
    {
        Serial.println("[ERROR] WiFi AP failed!");
        return;
    }

    Serial.println("[OK] WiFi Access Point started");

    Serial.print("SSID: ");
    Serial.println(ssid);

    Serial.print("IP Address: ");
    Serial.println(WiFi.softAPIP());

    setupWebServer();

    ArduinoOTA.setHostname("SelfBalanceBot");
    ArduinoOTA.setPassword(otaPassword);

    ArduinoOTA
        .onStart([]()
                 {
            balanceEnabled = false;
            stopMotors();
            Serial.println("[OTA] Update started"); })
        .onEnd([]()
               { Serial.println("\n[OTA] Update finished"); })
        .onProgress([](unsigned int progress, unsigned int total)
                    { Serial.printf(
                          "[OTA] Progress: %u%%\r",
                          (progress * 100) / total); })
        .onError([](ota_error_t error)
                 { Serial.printf("[OTA] Error: %u\n", error); });

    ArduinoOTA.begin();

    Serial.println("[OK] OTA ready");
}

// =====================================================
// 13. SETUP
// =====================================================

void setup()
{
    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("================================");
    Serial.println("      SELF BALANCING ROBOT");
    Serial.println("================================");

    // Motor harus dalam kondisi mati saat boot.
    setupMotors();
    stopMotors();

    // Initialize IMU and calibrate gyroscope.
    if (!initializeMPU())
    {
        Serial.println("[FATAL] IMU initialization failed!");

        while (true)
        {
            stopMotors();
            delay(500);
        }
    }

    // Start WiFi and dashboard.
    setupWiFi();

    lastLoopMicros = micros();
    lastCommandMillis = millis();

    Serial.println();
    Serial.println("[SYSTEM READY]");
    Serial.println("1. Connect smartphone to BalanceBot");
    Serial.println("2. Open http://192.168.4.1");
    Serial.println("3. Hold robot upright");
    Serial.println("4. Press ARM / BALANCE");
}

// =====================================================
// 14. MAIN LOOP
// =====================================================

void loop()
{
    // Handle WiFi and OTA continuously.
    server.handleClient();
    ArduinoOTA.handle();

    uint32_t nowMicros = micros();
    uint32_t elapsedMicros = nowMicros - lastLoopMicros;

    // Main control loop: approximately 200 Hz.
    if (elapsedMicros < LOOP_US)
    {
        return;
    }

    float deltaTime = elapsedMicros / 1000000.0f;
    lastLoopMicros = nowMicros;

    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;

    if (!readMpuRaw(
            axRaw, ayRaw, azRaw,
            gxRaw, gyRaw, gzRaw))
    {
        balanceEnabled = false;
        stopMotors();

        Serial.println("[ERROR] MPU6050 read failed!");
        return;
    }

    // Convert accelerometer to g.
    float ax = axRaw / ACCEL_SCALE;
    float ay = ayRaw / ACCEL_SCALE;
    float az = azRaw / ACCEL_SCALE;

    // Accelerometer pitch angle.
    accelAngleDeg =
        atan2(
            ax,
            sqrt(ay * ay + az * az)) *
        180.0f / PI;

    // Gyroscope pitch rate.
    gyroRateDegPerSec =
        (gyRaw - gyroBiasY) / GYRO_SCALE;

    // Complementary Filter.
    if (!angleInitialized)
    {
        filteredAngle = accelAngleDeg;
        angleInitialized = true;
    }
    else
    {
        filteredAngle =
            ALPHA *
                (filteredAngle + gyroRateDegPerSec * deltaTime) +
            (1.0f - ALPHA) * accelAngleDeg;
    }

    // Balance controller.
    updateBalance(
        filteredAngle,
        gyroRateDegPerSec,
        deltaTime);

    // Serial monitoring.
    if (millis() - lastPrintMillis >= 100)
    {
        lastPrintMillis = millis();

        Serial.printf(
            "Angle: %.2f, Target: %.2f, "
            "PID: %.2f, LeftPWM: %d, RightPWM: %d\n",
            filteredAngle,
            balanceSetpoint + getDriveOffset(),
            pidOutput,
            currentLeftPWM,
            currentRightPWM);
    }
}
