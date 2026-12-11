#ifndef MOTOR_PID_H
#define MOTOR_PID_H

#include <Arduino.h>
#include <math.h>

// =====================================================
// MOTOR DRIVER: L298N
// =====================================================

constexpr uint8_t ENA_PIN = 4;
constexpr uint8_t IN1_PIN = 5;
constexpr uint8_t IN2_PIN = 6;

constexpr uint8_t IN3_PIN = 7;
constexpr uint8_t IN4_PIN = 8;
constexpr uint8_t ENB_PIN = 9;

// PWM configuration
constexpr uint32_t PWM_FREQUENCY = 1000;
constexpr uint8_t PWM_RESOLUTION = 8;

constexpr int PWM_MIN = 0;
constexpr int PWM_MAX = 255;

// Sesuaikan setelah mengukur deadzone motor
constexpr int PWM_MIN_RUN = 55;

// Jika arah motor terbalik, ubah menjadi true
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// =====================================================
// PID CONFIGURATION
// =====================================================

// Nilai awal ilustratif, BUKAN nilai final
float Kp = 18.0f;
float Ki = 0.0f;
float Kd = 0.8f;

// Sudut tegak robot.
// Harus dikalibrasi setelah IMU dipasang pada chassis.
float balanceSetpoint = 0.0f;

// Integral clamping
constexpr float INTEGRAL_MIN = -30.0f;
constexpr float INTEGRAL_MAX = 30.0f;

// Safety cutoff
constexpr float FALL_ANGLE_LIMIT = 35.0f;

// Steering command dari dashboard Wi-Fi
// Rentang -100 sampai 100
float steeringCommand = 0.0f;

// =====================================================
// PID VARIABLES
// =====================================================

float integralError = 0.0f;
float previousError = 0.0f;

float pidOutput = 0.0f;

int currentLeftPWM = 0;
int currentRightPWM = 0;

// =====================================================
// MOTOR INITIALIZATION
// =====================================================

void setupMotors()
{
    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);

    ledcAttach(ENA_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttach(ENB_PIN, PWM_FREQUENCY, PWM_RESOLUTION);

    ledcWrite(ENA_PIN, 0);
    ledcWrite(ENB_PIN, 0);

    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
}

// =====================================================
// MOTOR CONTROL
// =====================================================

void setLeftMotor(int pwm)
{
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

// =====================================================
// STOP MOTOR
// =====================================================

void stopMotors()
{
    setLeftMotor(0);
    setRightMotor(0);

    integralError = 0.0f;
    previousError = 0.0f;

    pidOutput = 0.0f;
}

// =====================================================
// PID CONTROLLER
// =====================================================

float updatePID(
    float currentAngle,
    float gyroRate,
    float deltaTime)
{
    if (deltaTime <= 0.0f)
        return 0.0f;

    // Error sudut
    float error = balanceSetpoint - currentAngle;

    // Proportional
    float proportional = Kp * error;

    // Integral
    float candidateIntegral =
        integralError + error * deltaTime;

    candidateIntegral = constrain(
        candidateIntegral,
        INTEGRAL_MIN,
        INTEGRAL_MAX);

    // Derivative on measurement:
    // menggunakan gyro rate untuk menghindari derivative kick
    float derivative = -gyroRate;

    float candidateOutput =
        proportional +
        Ki * candidateIntegral +
        Kd * derivative;

    // Anti-windup sederhana:
    // jangan terus mengakumulasi integral ketika output
    // sudah saturasi dan integral mendorong lebih jauh.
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

    previousError = error;

    return pidOutput;
}

// =====================================================
// UPDATE BALANCING MOTORS
// =====================================================

void updateBalance(
    float currentAngle,
    float gyroRate,
    float deltaTime)
{
    // Safety cutoff jika robot jatuh
    if (fabsf(currentAngle) > FALL_ANGLE_LIMIT)
    {
        stopMotors();
        return;
    }

    // PID balance
    float balanceOutput = updatePID(
        currentAngle,
        gyroRate,
        deltaTime);

    // Steering dari dashboard
    float steeringOutput = constrain(
        steeringCommand,
        -100.0f,
        100.0f);

    // Motor mixing
    int leftPWM = (int)(balanceOutput - steeringOutput);

    int rightPWM = (int)(balanceOutput + steeringOutput);

    leftPWM = constrain(leftPWM, -PWM_MAX, PWM_MAX);
    rightPWM = constrain(rightPWM, -PWM_MAX, PWM_MAX);

    // Kompensasi deadzone.
    // Hanya diterapkan jika output bukan nol.
    if (leftPWM != 0 && abs(leftPWM) < PWM_MIN_RUN)
        leftPWM = (leftPWM > 0) ? PWM_MIN_RUN : -PWM_MIN_RUN;

    if (rightPWM != 0 && abs(rightPWM) < PWM_MIN_RUN)
        rightPWM = (rightPWM > 0) ? PWM_MIN_RUN : -PWM_MIN_RUN;

    currentLeftPWM = leftPWM;
    currentRightPWM = rightPWM;

    setLeftMotor(leftPWM);
    setRightMotor(rightPWM);
}

#endif