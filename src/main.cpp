#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <math.h>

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

bool imuConnected = false;
bool gyroCalibrated = false;
bool angleInitialized = false;

unsigned long lastSensorRetry = 0;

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

constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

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

// Perubahan target sudut ketika maju/mundur.
// Tuning awal harus dilakukan dengan nilai kecil.

constexpr float DRIVE_ANGLE_OFFSET = 2.0f;

constexpr float INTEGRAL_MIN = -30.0f;
constexpr float INTEGRAL_MAX = 30.0f;

constexpr float FALL_ANGLE_LIMIT = 35.0f;
constexpr float ARM_ANGLE_LIMIT = 10.0f;

float integralError = 0.0f;
float pidOutput = 0.0f;

// ============================================================
// 5. ROBOT STATE
// ============================================================

bool robotArmed = false;

String currentCommand = "STOP";

float steeringCommand = 0.0f;
float driveCommand = 0.0f;

unsigned long lastControlMicros = 0;
unsigned long lastPrintMillis = 0;

bool sensorWarningPrinted = false;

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

    gyroRate = (gyRaw - gyroBiasY) / GYRO_SCALE;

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

    if (INVERT_LEFT_MOTOR)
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

    if (INVERT_RIGHT_MOTOR)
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

    float proportional = Kp * error;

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
        Kd * derivative;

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
        Kd * derivative;

    pidOutput = constrain(
        pidOutput,
        (float)-PWM_MAX,
        (float)PWM_MAX);

    return pidOutput;
}

// ============================================================
// 9. BALANCE CONTROL
// ============================================================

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

    if (fabsf(filteredAngle) > FALL_ANGLE_LIMIT)
    {
        robotArmed = false;
        currentCommand = "STOP";

        driveCommand = 0.0f;
        steeringCommand = 0.0f;

        stopMotors();

        Serial.println(
            "[SAFETY] Robot jatuh! Motor dinonaktifkan.");

        return;
    }

    float balanceOutput = updatePID(
        filteredAngle,
        gyroRate,
        dt);

    float steering = constrain(
        steeringCommand, -100.0f, 100.0f);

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

void setCommand(String command)
{
    if (command == "STOP")
    {
        currentCommand = "STOP";

        driveCommand = 0.0f;
        steeringCommand = 0.0f;
    }
    else if (command == "FORWARD")
    {
        currentCommand = command;

        driveCommand = -DRIVE_ANGLE_OFFSET;
        steeringCommand = 0.0f;
    }
    else if (command == "BACKWARD")
    {
        currentCommand = command;

        driveCommand = DRIVE_ANGLE_OFFSET;
        steeringCommand = 0.0f;
    }
    else if (command == "LEFT")
    {
        currentCommand = command;

        driveCommand = 0.0f;
        steeringCommand = -45.0f;
    }
    else if (command == "RIGHT")
    {
        currentCommand = command;

        driveCommand = 0.0f;
        steeringCommand = 45.0f;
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
// 12. DASHBOARD HTML
// ============================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RobotGroup29 Control Panel</title>

<style>
* {
    box-sizing: border-box;
}

body {
    font-family: Arial, sans-serif;
    background: #f4f4f4;
    color: #222;
    margin: 0;
    padding: 16px;
}

.container {
    max-width: 520px;
    margin: auto;
}

h2 {
    text-align: center;
    margin-bottom: 5px;
}

.subtitle {
    text-align: center;
    color: #666;
    margin-top: 0;
}

.card {
    background: white;
    border: 1px solid #ddd;
    border-radius: 8px;
    padding: 16px;
    margin-bottom: 14px;
}

.status {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
}

.status div {
    background: #f4f4f4;
    padding: 12px;
    border-radius: 5px;
    text-align: center;
}

.value {
    font-size: 20px;
    font-weight: bold;
    margin-top: 5px;
}

button {
    width: 100%;
    padding: 14px;
    border: 1px solid #222;
    background: white;
    border-radius: 5px;
    font-size: 15px;
    cursor: pointer;
}

button:active {
    background: #222;
    color: white;
}

.controls {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
}

.stop {
    grid-column: span 2;
}

.arm {
    background: #222;
    color: white;
    margin-bottom: 10px;
}

.disarm {
    margin-bottom: 10px;
}

input {
    width: 100%;
    padding: 10px;
    border: 1px solid #ccc;
    border-radius: 5px;
    margin: 5px 0 12px;
}

details {
    background: white;
    border: 1px solid #ddd;
    border-radius: 8px;
    margin-bottom: 12px;
}

summary {
    cursor: pointer;
    padding: 15px;
    font-weight: bold;
}

.details-content {
    padding: 0 15px 15px;
    line-height: 1.6;
}

small {
    color: #666;
}

.message {
    text-align: center;
    padding: 10px;
    color: #555;
}
</style>
</head>

<body>
<div class="container">

<h2>RobotGroup29</h2>
<p class="subtitle">Self Balancing Robot Control Panel</p>

<!-- STARTUP CHECKLIST -->

<details>
<summary>Startup Checklist</summary>

<div class="details-content">

<b>1. Hardware preparation</b>
<p>Check battery, ESP32, MPU6050 and L298N connections.</p>

<b>2. Gyroscope calibration</b>
<p>Place the robot on a stable, motionless surface during startup.
The ESP32 automatically calibrates the gyroscope using 500 samples.</p>

<b>3. Remote control test</b>
<p>Test each movement button only after the robot is safely supported.
Check the direction of both motors before attempting balancing.</p>

<b>4. Check sensor angle</b>
<p>Place the robot upright and check whether the angle is close to
the balance setpoint.</p>

<b>5. ARM the robot</b>
<p>Make sure the robot is upright and the area is clear.
Press ARM to activate balancing.</p>

<b>6. Initial tuning</b>
<p>Begin with conservative movements and adjust PID gradually.</p>

<hr>

<b>Manual checklist</b>

<label><input type="checkbox"> Hardware and battery checked</label><br>
<label><input type="checkbox"> Gyroscope calibration completed</label><br>
<label><input type="checkbox"> Motor direction checked</label><br>
<label><input type="checkbox"> Sensor angle checked</label><br>
<label><input type="checkbox"> Area around robot is clear</label>

</div>
</details>

<!-- PID GUIDE -->

<details>
<summary>PID Parameter Guide</summary>

<div class="details-content">

<b>Kp - Proportional Gain</b>
<p>Controls how strongly the motor reacts to the difference
between the current angle and target angle.</p>
<p>Higher Kp produces stronger correction, but excessive values
can cause oscillation.</p>

<b>Ki - Integral Gain</b>
<p>Corrects accumulated angle error over time.
Useful for persistent offsets, but excessive values may
cause instability.</p>

<b>Kd - Derivative Gain</b>
<p>Uses angular velocity to reduce excessive movement
and dampen oscillations.</p>

<b>Balance Setpoint</b>
<p>The target angle at which the robot should stand upright.
This depends on the actual IMU mounting position.</p>

<b>Drive Angle Offset</b>
<p>Small target-angle changes used for forward and backward movement.</p>

<hr>

<b>Current PID Parameters</b>

<label>Kp</label>
<input type="number" id="kp" step="0.1" value="18">

<label>Ki</label>
<input type="number" id="ki" step="0.01" value="0">

<label>Kd</label>
<input type="number" id="kd" step="0.1" value="0.8">

<button onclick="updatePID()">UPDATE PID</button>

</div>
</details>

<!-- ROBOT STATUS -->

<div class="card">
<h3>Robot Status</h3>

<div class="status">
<div>
<small>Robot Mode</small>
<div class="value" id="mode">DISARMED</div>
</div>

<div>
<small>IMU Angle</small>
<div class="value" id="angle">0.00°</div>
</div>

<div>
<small>Gyroscope Rate</small>
<div class="value" id="gyro">0.00°/s</div>
</div>

<div>
<small>Current Command</small>
<div class="value" id="command">STOP</div>
</div>

<div>
<small>Left Motor</small>
<div class="value" id="left">0</div>
</div>

<div>
<small>Right Motor</small>
<div class="value" id="right">0</div>
</div>
</div>

<p class="message" id="connection">Connecting...</p>
</div>

<!-- REMOTE CONTROL -->

<div class="card">
<h3>Remote Control</h3>

<button class="arm" onclick="armRobot()">ARM ROBOT</button>
<button class="disarm" onclick="disarmRobot()">DISARM ROBOT</button>

<div class="controls">
<button onclick="sendCommand('FORWARD')">MAJU ↑</button>
<button onclick="sendCommand('BACKWARD')">MUNDUR ↓</button>
<button onclick="sendCommand('LEFT')">KIRI ←</button>
<button onclick="sendCommand('RIGHT')">KANAN →</button>
<button class="stop" onclick="sendCommand('STOP')">STOP</button>
</div>
</div>

<p class="message" id="message">Ready</p>

</div>

<script>

async function request(url) {
    try {
        const response = await fetch(url);
        if (!response.ok) throw new Error("Request failed");
        return await response.text();
    } catch (error) {
        document.getElementById("message").innerText =
            "Connection error";
        throw error;
    }
}

async function sendCommand(command) {
    await request("/command?value=" + command);
    document.getElementById("message").innerText =
        "Command: " + command;
}

async function armRobot() {
    const result = await request("/arm");
    document.getElementById("message").innerText = result;
}

async function disarmRobot() {
    const result = await request("/disarm");
    document.getElementById("message").innerText = result;
}

async function updatePID() {
    const kp = document.getElementById("kp").value;
    const ki = document.getElementById("ki").value;
    const kd = document.getElementById("kd").value;

    if (![kp, ki, kd].every(v => v.trim() !== "" && Number.isFinite(Number(v)))) {
        document.getElementById("message").innerText =
            "Invalid PID values";
        return;
    }

    const result = await request(
        `/pid?kp=${encodeURIComponent(kp)}&ki=${encodeURIComponent(ki)}&kd=${encodeURIComponent(kd)}`
    );

    document.getElementById("message").innerText = result;
}

async function updateStatus() {
    try {
        const response = await fetch("/status");
        if (!response.ok) return;

        const data = await response.json();

        document.getElementById("mode").innerText =
            data.armed ? "ARMED" : "DISARMED";

        document.getElementById("angle").innerText =
            data.angle.toFixed(2) + "°";

        document.getElementById("gyro").innerText =
            data.gyro.toFixed(2) + "°/s";

        document.getElementById("command").innerText =
            data.command;

        document.getElementById("left").innerText =
            data.left;

        document.getElementById("right").innerText =
            data.right;

        document.getElementById("connection").innerText =
            data.imu ? "IMU CONNECTED" : "IMU WARNING";

    } catch (error) {
        document.getElementById("connection").innerText =
            "Dashboard connection lost";
    }
}

setInterval(updateStatus, 300);

</script>

</body>
</html>
)rawliteral";

// ============================================================
// 13. WEB SERVER HANDLERS
// ============================================================

void handleRoot()
{
    server.send_P(200, "text/html", webpage);
}

void handleCommand()
{
    if (!server.hasArg("value"))
    {
        server.send(400, "text/plain", "Missing command");
        return;
    }

    String command = server.arg("value");
    command.toUpperCase();

    if (!robotArmed)
    {
        server.send(403, "text/plain", "Robot is not armed");
        return;
    }

    if (command != "FORWARD" &&
        command != "BACKWARD" &&
        command != "LEFT" &&
        command != "RIGHT" &&
        command != "STOP")
    {
        server.send(400, "text/plain", "Invalid command");
        return;
    }

    setCommand(command);

    server.send(200, "text/plain", "Command: " + command);
}

void handleArm()
{
    if (!imuConnected || !gyroCalibrated || !angleInitialized)
    {
        server.send(
            503, "text/plain",
            "Cannot ARM: IMU not ready");
        return;
    }

    if (!motorPinsInitialized)
    {
        server.send(
            503, "text/plain",
            "Cannot ARM: Motor PWM not initialized");
        return;
    }

    if (fabsf(filteredAngle) > ARM_ANGLE_LIMIT)
    {
        server.send(
            403, "text/plain",
            "Cannot ARM: Robot is not upright");
        return;
    }

    integralError = 0.0f;
    pidOutput = 0.0f;

    driveCommand = 0.0f;
    steeringCommand = 0.0f;

    currentCommand = "STOP";

    robotArmed = true;

    server.send(200, "text/plain", "Robot ARMED");
}

void handleDisarm()
{
    robotArmed = false;

    currentCommand = "STOP";
    driveCommand = 0.0f;
    steeringCommand = 0.0f;

    stopMotors();

    server.send(200, "text/plain", "Robot DISARMED");
}

void handlePID()
{
    if (!server.hasArg("kp") ||
        !server.hasArg("ki") ||
        !server.hasArg("kd"))
    {
        server.send(400, "text/plain", "Missing PID values");
        return;
    }

    float newKp = server.arg("kp").toFloat();
    float newKi = server.arg("ki").toFloat();
    float newKd = server.arg("kd").toFloat();

    if (!isfinite(newKp) ||
        !isfinite(newKi) ||
        !isfinite(newKd) ||
        newKp < 0 || newKp > 100 ||
        newKi < 0 || newKi > 50 ||
        newKd < 0 || newKd > 50)
    {
        server.send(400, "text/plain", "Invalid PID range");
        return;
    }

    Kp = newKp;
    Ki = newKi;
    Kd = newKd;

    integralError = 0.0f;

    Serial.printf(
        "[PID] Kp: %.2f | Ki: %.2f | Kd: %.2f\n",
        Kp, Ki, Kd);

    server.send(200, "text/plain", "PID updated");
}

void handleStatus()
{
    String json = "{";

    json += "\"armed\":";
    json += robotArmed ? "true" : "false";

    json += ",\"imu\":";
    json += imuConnected ? "true" : "false";

    json += ",\"angle\":";
    json += String(filteredAngle, 2);

    json += ",\"gyro\":";
    json += String(gyroRate, 2);

    json += ",\"left\":";
    json += String(currentLeftPWM);

    json += ",\"right\":";
    json += String(currentRightPWM);

    json += ",\"command\":\"";
    json += currentCommand;
    json += "\"";

    json += "}";

    server.send(200, "application/json", json);
}

void setupWebServer()
{
    server.on("/", handleRoot);

    server.on("/command", handleCommand);
    server.on("/arm", handleArm);
    server.on("/disarm", handleDisarm);

    server.on("/pid", handlePID);
    server.on("/status", handleStatus);

    server.begin();

    Serial.println("[OK] Web server ready.");
}

// ============================================================
// 14. SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);
    delay(500);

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

    // Initialize WiFi and dashboard.

    setupWiFi();

    // Initialize OTA.

    Serial.println("[OK] RobotGroup29 initialization complete.");
    Serial.println("[INFO] Robot starts DISARMED.");

    lastControlMicros = micros();
}

// ============================================================
// 15. MAIN LOOP
// ============================================================

void loop()
{
    // Network services.

    server.handleClient();
    ArduinoOTA.handle();

    reconnectWiFi();

    // Retry IMU initialization if disconnected.

    if (!imuConnected &&
        millis() - lastSensorRetry >= 2000)
    {
        lastSensorRetry = millis();

        Serial.println("[IMU] Retrying connection...");

        if (initializeIMU())
        {
            Serial.println("[OK] MPU6050 reconnected.");

            imuConnected = true;

            calibrateGyro();
        }
        else
        {
            if (!sensorWarningPrinted)
            {
                Serial.println(
                    "[WARNING] MPU6050 still unavailable.");
                sensorWarningPrinted = true;
            }
        }
    }

    // Main control loop: 200 Hz.

    unsigned long now = micros();

    if (now - lastControlMicros >= CONTROL_INTERVAL_US)
    {
        float dt =
            (now - lastControlMicros) / 1000000.0f;

        lastControlMicros = now;

        if (imuConnected && gyroCalibrated)
        {
            if (updateIMU(dt))
            {
                updateBalance(dt);
            }
            else
            {
                Serial.println(
                    "[WARNING] IMU reading failed.");

                stopMotors();
            }
        }
        else
        {
            robotArmed = false;
            stopMotors();
        }
    }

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
