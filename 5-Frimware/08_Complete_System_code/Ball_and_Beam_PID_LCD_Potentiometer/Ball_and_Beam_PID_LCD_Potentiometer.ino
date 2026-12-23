#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ============================================================
// BALL & BEAM - CUSTOM DISCRETE PID + BREAKAWAY + SETTLED HOLD
//
// Simulink PID settings supplied by the user:
//   Kp = 125 deg/m       -> 1.25 deg/cm
//   Ki = 3.8 deg/(m*s)   -> 0.038 deg/(cm*s)
//   Kd = 170 deg/(m/s)  -> 1.70 deg/(cm/s)
//   N = 20 rad/s, Ts = 0.062 s
//
// The displayed Simulink discrete PID formula uses Forward Euler
// for the integrator and derivative filter. The code follows that
// discrete form. Derivative is applied to measurement (not setpoint)
// to avoid derivative kick. Conditional integration prevents windup.
//
// Servo center updated to 95 deg based on the user's hardware test.
// Previously measured absolute breakaway points: 84 deg and 107 deg.
// Relative to 95 deg:
//   Positive breakaway = +12 deg
//   Negative breakaway = -11 deg
//
// Settled hold:
//   - Keep a rolling window of 7 FILTERED distance readings.
//   - Lock only if average error is within TOLERANCE,
//     window peak-to-peak is small, and window drift is small.
//   - Once locked, stop calculating PD and stop issuing new
//     Servo.write() commands. Servo remains attached, preserving
//     its holding torque.
//   - Automatically resume if the ball moves well outside the
//     tolerance for several consecutive samples, or by RESUME.
//
// Serial commands (115200 baud):
//   SP=25       setpoint in cm
//   KP=125      Kp in deg/m
//   KI=3.8      Ki in deg/(m*s)
//   KD=170      Kd in deg/(m/s)
//   KM=1.0      kick safety margin in degrees
//   TOL=1.0     settle tolerance in cm
//   KICK=1      enable breakaway compensation
//   KICK=0      disable breakaway compensation
//   RESUME      release settled hold and resume control
//   STATUS      print current settings
// ============================================================

// ---------------- PIN CONFIGURATION -------------------------
#define TRIG_PIN 8
#define ECHO_PIN 9
#define SERVO_PIN 10
#define SETPOINT_POT_PIN A0

// ---------------- NON-BLOCKING GOAL POTENTIOMETER -------------
// The potentiometer is sampled at 20 Hz. A change of at least
// 100 ADC counts must remain consistent for 3 samples before
// a new setpoint is accepted.
const uint32_t POT_READ_INTERVAL_MS = 50UL;
const uint16_t POT_DEADBAND_COUNTS = 100;
const uint16_t POT_STABILITY_COUNTS = 20;
const uint8_t POT_CONFIRM_SAMPLES = 3;
const float POT_MIN_SETPOINT_CM = 5.0f;
const float POT_MAX_SETPOINT_CM = 35.0f;

uint32_t lastPotReadMs = 0;
uint16_t acceptedPotAdc = 0;
uint16_t potCandidateSum = 0;
uint8_t potCandidateCount = 0;
bool potInitialized = false;

// ---------------- 16x2 I2C LCD -------------------------------
// Common I2C addresses are 0x27 and 0x3F. Change this if needed.
const uint8_t LCD_ADDRESS = 0x27;
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

const uint32_t LCD_UPDATE_INTERVAL_MS = 250UL;
uint32_t lastLCDUpdateMs = 0;
bool lcdRefreshRequested = true;
char lastLCDLines[2][17] = {{0}};

// ---------------- SENSOR FILTER -----------------------------
const float ALPHA_SLOW = 0.35f;
const float ALPHA_FAST = 0.75f;
const float FAST_THRESHOLD_CM = 0.60f;
const float SENSOR_DEADBAND_CM = 0.08f;

float readings[3] = {0.0f, 0.0f, 0.0f};
uint8_t sampleIndex = 0;
bool sensorInitialized = false;

float rawDistanceCm = 0.0f;
float medianDistanceCm = 0.0f;
float filteredDistanceCm = 0.0f;

// ---------------- SERVO LIMITS ------------------------------
Servo beamServo;

const float SERVO_CENTER_DEG = 95.0f;

// Mechanical range measured approximately 40 to 160 degrees.
// Keep a 5-degree margin from the upper mechanical stop.
const float SERVO_MIN_DEG = 70.0f;
const float SERVO_MAX_DEG = 155.0f;

float servoCommandDeg = SERVO_CENTER_DEG;

const float CONTROL_SIGN = +1.0f;

// ---------------- SETPOINT / PD CONTROLLER ------------------
float setpointCm = 30.0f;

const float CONTROL_TS_SEC = 0.062f;
const uint32_t CONTROL_PERIOD_US = 62000UL;

float KP_M = 125.0f;      // deg/m
float KI_M = 10.0f;        // deg/(m*s) old is 10
float KD_M = 170.0f;      // deg/(m/s)
const float FILTER_N = 20.0f;

float kpCm = 1.25f;       // deg/cm
float kiCm = 0.1f;      // deg/(cm*s)
float kdCm = 1.70f;       // deg/(cm/s)
float derivativeBeta = 0.2345679f;
float derivativeAlpha = 20.9876543f;

float derivativeStateDeg = 0.0f;
float integralStateDeg = 0.0f;
float previousIntegralErrorCm = 0.0f;
const float INTEGRAL_LIMIT_DEG = 20.0f;
const float INTEGRAL_DEADBAND_CM = 0.15f;
float previousMeasurementCm = 0.0f;
float velocityCmPerSec = 0.0f;

float proportionalTermDeg = 0.0f;
float integralTermDeg = 0.0f;
float derivativeTermDeg = 0.0f;
float rawPidDeviationDeg = 0.0f;
float kickOffsetDeg = 0.0f;
float commandedDeviationDeg = 0.0f;

// ---------------- BREAKAWAY COMPENSATION --------------------
// Original measured servo thresholds: 107 deg and 84 deg.
// With center = 95 deg, relative thresholds are +12 and -11 deg.
const float BREAKAWAY_POS_DEG = 12.0f;
const float BREAKAWAY_NEG_DEG = 11.0f;

float kickMarginDeg = 1.0f;
bool kickEnabled = true;

const float KICK_START_ERROR_CM = 0.80f;
const float TARGET_CAPTURE_ERROR_CM = 0.50f;
const float MOTION_START_SPEED_CM_S = 0.45f;
const float STOP_SPEED_CM_S = 0.25f;

const uint8_t REST_CONFIRM_SAMPLES = 4;
const uint8_t MOTION_CONFIRM_SAMPLES = 2;
const uint8_t MAX_KICK_ATTEMPTS = 3;

const uint32_t KICK_MAX_DURATION_MS = 450UL;
const uint32_t KICK_FADE_DURATION_MS = 250UL;
const uint32_t KICK_COOLDOWN_MS = 500UL;

enum MotionState : uint8_t {
    STATE_NORMAL = 0,
    STATE_KICKING,
    STATE_FADING
};

MotionState motionState = STATE_NORMAL;

uint32_t kickStartMs = 0;
uint32_t fadeStartMs = 0;
uint32_t cooldownUntilMs = 0;

uint8_t restSamples = 0;
uint8_t motionConfirmSamples = 0;
uint8_t kickAttempts = 0;
int8_t previousErrorDirection = 0;
bool kickLockout = false;

float motionTowardSpeedCmPerSec = 0.0f;

// ---------------- SETTLED HOLD / TARGET DEAD POINT ---------
// Seven filtered readings span six sample intervals (~372 ms).
const uint8_t SETTLE_WINDOW_SIZE = 7;
float settleWindow[SETTLE_WINDOW_SIZE] = {0.0f};
uint8_t settleWindowCount = 0;

float settleToleranceCm = 1.0f;           // Average error allowance
const float SETTLE_MAX_SPAN_CM = 1.8f;    // Max-min within window
const float SETTLE_MAX_DRIFT_CM_S = 1.5f; // First-to-last drift rate

const float SETTLE_RELEASE_ERROR_CM = 1.8f;
const uint8_t RELEASE_CONFIRM_SAMPLES = 3;

bool settledLock = false;
uint8_t releaseConfirmSamples = 0;

float settleAverageCm = 0.0f;
float settleAverageErrorCm = 0.0f;
float settleSpanCm = 0.0f;
float settleDriftCmPerSec = 0.0f;

// ---------------- TIMING / SENSOR FAILSAFE ------------------
uint32_t lastControlTimeUs = 0;
uint8_t consecutiveInvalidReadings = 0;
const uint8_t INVALID_READING_LIMIT = 3;

// ---------------- SERIAL COMMAND BUFFER ---------------------
char serialBuffer[48];
uint8_t serialBufferIndex = 0;

// ============================================================
// ULTRASONIC SENSOR
// ============================================================
float readUltrasonicCm()
{
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    unsigned long durationUs = pulseIn(ECHO_PIN, HIGH, 25000UL);

    if (durationUs == 0UL) {
        return -1.0f;
    }

    return (float)durationUs * 0.0343f * 0.5f;
}

// ============================================================
// MEDIAN FILTER - 3 SAMPLES
// ============================================================
float median3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

// ============================================================
// ADAPTIVE EMA
// ============================================================
float adaptiveEMA(float inputCm)
{
    float error = inputCm - filteredDistanceCm;

    if (fabsf(error) < SENSOR_DEADBAND_CM) {
        return filteredDistanceCm;
    }

    float alpha = (fabsf(error) >= FAST_THRESHOLD_CM)
                    ? ALPHA_FAST
                    : ALPHA_SLOW;

    filteredDistanceCm += alpha * error;
    return filteredDistanceCm;
}

// ============================================================
// UPDATE SENSOR FILTER
// ============================================================
bool updateDistanceMeasurement()
{
    rawDistanceCm = readUltrasonicCm();

    if (rawDistanceCm < 0.0f) {
        return false;
    }

    if (!sensorInitialized) {
        readings[0] = rawDistanceCm;
        readings[1] = rawDistanceCm;
        readings[2] = rawDistanceCm;

        filteredDistanceCm = rawDistanceCm;
        medianDistanceCm = rawDistanceCm;
        previousMeasurementCm = filteredDistanceCm;
        velocityCmPerSec = 0.0f;

        sensorInitialized = true;
        return true;
    }

    readings[sampleIndex] = rawDistanceCm;
    sampleIndex++;

    if (sampleIndex >= 3) {
        sampleIndex = 0;
    }

    medianDistanceCm = median3(readings[0], readings[1], readings[2]);
    filteredDistanceCm = adaptiveEMA(medianDistanceCm);

    return true;
}

// ============================================================
// UPDATE DISCRETE PID FILTER COEFFICIENTS
// ============================================================
void updateControllerCoefficients()
{
    // Convert gains from meter-based MATLAB units to centimeter-based
    // Arduino sensor units.
    kpCm = KP_M / 100.0f;
    kiCm = KI_M / 100.0f;
    kdCm = KD_M / 100.0f;

    // Forward-Euler derivative filter matching the displayed Simulink form:
    // D(z) = Kd*N*(z-1)/(z-1+N*Ts)
    derivativeBeta = 1.0f - FILTER_N * CONTROL_TS_SEC;
    derivativeAlpha = kdCm * FILTER_N;
}

// ============================================================
// SETTLE WINDOW
// ============================================================
void clearSettleWindow()
{
    settleWindowCount = 0;
    settleAverageCm = filteredDistanceCm;
    settleAverageErrorCm = filteredDistanceCm - setpointCm;
    settleSpanCm = 0.0f;
    settleDriftCmPerSec = 0.0f;
}

void addSettleSample(float sampleCm)
{
    if (settleWindowCount < SETTLE_WINDOW_SIZE) {
        settleWindow[settleWindowCount] = sampleCm;
        settleWindowCount++;
    } else {
        for (uint8_t i = 1; i < SETTLE_WINDOW_SIZE; i++) {
            settleWindow[i - 1] = settleWindow[i];
        }
        settleWindow[SETTLE_WINDOW_SIZE - 1] = sampleCm;
    }
}

bool isSettledWindowValid()
{
    if (settleWindowCount < SETTLE_WINDOW_SIZE) {
        return false;
    }

    float sum = 0.0f;
    float minimum = settleWindow[0];
    float maximum = settleWindow[0];

    for (uint8_t i = 0; i < SETTLE_WINDOW_SIZE; i++) {
        sum += settleWindow[i];

        if (settleWindow[i] < minimum) minimum = settleWindow[i];
        if (settleWindow[i] > maximum) maximum = settleWindow[i];
    }

    settleAverageCm = sum / (float)SETTLE_WINDOW_SIZE;
    settleAverageErrorCm = settleAverageCm - setpointCm;
    settleSpanCm = maximum - minimum;

    const float windowDurationSec =
        (float)(SETTLE_WINDOW_SIZE - 1) * CONTROL_TS_SEC;

    settleDriftCmPerSec =
        (settleWindow[SETTLE_WINDOW_SIZE - 1] - settleWindow[0])
        / windowDurationSec;

    const bool averageNearTarget =
        fabsf(settleAverageErrorCm) <= settleToleranceCm;

    const bool readingsConsistent =
        settleSpanCm <= SETTLE_MAX_SPAN_CM;

    const bool driftSmall =
        fabsf(settleDriftCmPerSec) <= SETTLE_MAX_DRIFT_CM_S;

    return averageNearTarget && readingsConsistent && driftSmall;
}

void enterSettledLock()
{
    settledLock = true;
    lcdRefreshRequested = true;
    releaseConfirmSamples = 0;

    // Stop kick state activity and clear derivative memory.
    motionState = STATE_NORMAL;
    kickOffsetDeg = 0.0f;
    derivativeStateDeg = 0.0f;
    integralStateDeg = 0.0f;
    integralTermDeg = 0.0f;
    previousIntegralErrorCm = 0.0f;
    restSamples = 0;
    motionConfirmSamples = 0;
    kickAttempts = 0;
    kickLockout = false;

    // IMPORTANT:
    // Do NOT call beamServo.detach().
    // Keep the servo attached so it maintains holding torque.
    // No new Servo.write() commands are issued while locked.

    Serial.println(F("SETTLED LOCK: target captured; holding last servo command."));
}

void releaseSettledLock()
{
    const bool wasLocked = settledLock;
    settledLock = false;
    lcdRefreshRequested = true;
    releaseConfirmSamples = 0;

    // Prevent derivative kick on resumption.
    previousMeasurementCm = filteredDistanceCm;
    derivativeStateDeg = 0.0f;
    derivativeTermDeg = 0.0f;
    integralStateDeg = 0.0f;
    integralTermDeg = 0.0f;
    previousIntegralErrorCm = 0.0f;
    velocityCmPerSec = 0.0f;

    motionState = STATE_NORMAL;
    kickOffsetDeg = 0.0f;
    restSamples = 0;
    motionConfirmSamples = 0;
    kickAttempts = 0;
    kickLockout = false;
    previousErrorDirection = 0;

    clearSettleWindow();

    if (wasLocked) {
        Serial.println(F("SETTLED LOCK RELEASED: controller resumed."));
    }
}

// ============================================================
// SERIAL SETTINGS
// ============================================================
void printSettings()
{
    Serial.println(F("\n--- BALL & BEAM SETTINGS ---"));

    Serial.print(F("Setpoint cm: "));
    Serial.println(setpointCm, 2);

    Serial.print(F("Goal potentiometer ADC: "));
    Serial.println(acceptedPotAdc);
    Serial.println(F("Pot range: 0-1023 ADC -> 5-35 cm; deadband = 100 counts"));

    Serial.print(F("Servo center deg: "));
    Serial.println(SERVO_CENTER_DEG, 1);

    Serial.print(F("Kp deg/m: "));
    Serial.println(KP_M, 3);

    Serial.print(F("Ki deg/(m*s): "));
    Serial.println(KI_M, 3);

    Serial.print(F("Kd deg/(m/s): "));
    Serial.println(KD_M, 3);

    Serial.print(F("Kick margin deg: "));
    Serial.println(kickMarginDeg, 2);

    Serial.print(F("Kick enabled: "));
    Serial.println(kickEnabled ? F("YES") : F("NO"));

    Serial.print(F("Settle tolerance cm: "));
    Serial.println(settleToleranceCm, 2);

    Serial.print(F("Settle window samples: "));
    Serial.println(SETTLE_WINDOW_SIZE);

    Serial.print(F("Settled lock: "));
    Serial.println(settledLock ? F("ACTIVE") : F("INACTIVE"));

    Serial.print(F("Servo limits: "));
    Serial.print(SERVO_MIN_DEG, 1);
    Serial.print(F(" to "));
    Serial.println(SERVO_MAX_DEG, 1);

    Serial.println(F("Commands: SP=25, KP=125, KI=3.8, KD=170, KM=1.0, TOL=1.0, KICK=1, KICK=0, RESUME, STATUS"));
}

void processSerialCommand(char *cmd)
{
    if (strncmp(cmd, "SP=", 3) == 0) {
        float value = atof(cmd + 3);

        if (value > 3.0f && value < 60.0f) {
            setpointCm = value;
            lcdRefreshRequested = true;
            releaseSettledLock();
            integralStateDeg = 0.0f;
            integralTermDeg = 0.0f;
            previousIntegralErrorCm = 0.0f;

            Serial.print(F("Setpoint updated: "));
            Serial.println(setpointCm, 2);
        } else {
            Serial.println(F("Rejected SP: use 3 to 60 cm."));
        }
    }
    else if (strncmp(cmd, "KP=", 3) == 0) {
        float value = atof(cmd + 3);

        if (value >= 0.0f && value <= 300.0f) {
            KP_M = value;
            updateControllerCoefficients();

            Serial.print(F("Kp updated (deg/m): "));
            Serial.println(KP_M, 3);
        } else {
            Serial.println(F("Rejected KP: use 0 to 300."));
        }
    }
    else if (strncmp(cmd, "KI=", 3) == 0) {
        float value = atof(cmd + 3);

        if (value >= 0.0f && value <= 50.0f) {
            KI_M = value;
            updateControllerCoefficients();
            integralStateDeg = 0.0f;
            integralTermDeg = 0.0f;
            previousIntegralErrorCm = filteredDistanceCm - setpointCm;

            Serial.print(F("Ki updated (deg/(m*s)): "));
            Serial.println(KI_M, 3);
        } else {
            Serial.println(F("Rejected KI: use 0 to 50."));
        }
    }
    else if (strncmp(cmd, "KD=", 3) == 0) {
        float value = atof(cmd + 3);

        if (value >= 0.0f && value <= 500.0f) {
            KD_M = value;
            updateControllerCoefficients();
            derivativeStateDeg = 0.0f;

            Serial.print(F("Kd updated (deg/(m/s)): "));
            Serial.println(KD_M, 3);
        } else {
            Serial.println(F("Rejected KD: use 0 to 500."));
        }
    }
    else if (strncmp(cmd, "KM=", 3) == 0) {
        float value = atof(cmd + 3);

        if (value >= 0.0f && value <= 4.0f) {
            kickMarginDeg = value;

            Serial.print(F("Kick margin updated: "));
            Serial.println(kickMarginDeg, 2);
        } else {
            Serial.println(F("Rejected KM: use 0 to 4 degrees."));
        }
    }
    else if (strncmp(cmd, "TOL=", 4) == 0) {
        float value = atof(cmd + 4);

        if (value >= 0.3f && value <= 2.5f) {
            settleToleranceCm = value;
            clearSettleWindow();

            Serial.print(F("Settle tolerance updated: "));
            Serial.println(settleToleranceCm, 2);
        } else {
            Serial.println(F("Rejected TOL: use 0.3 to 2.5 cm."));
        }
    }
    else if (strcmp(cmd, "KICK=1") == 0) {
        kickEnabled = true;
        kickAttempts = 0;
        kickLockout = false;
        Serial.println(F("Breakaway kick ENABLED."));
    }
    else if (strcmp(cmd, "KICK=0") == 0) {
        kickEnabled = false;
        motionState = STATE_NORMAL;
        kickOffsetDeg = 0.0f;
        Serial.println(F("Breakaway kick DISABLED."));
    }
    else if (strcmp(cmd, "RESUME") == 0) {
        if (settledLock) {
            releaseSettledLock();
        } else {
            Serial.println(F("Controller is already active."));
        }
    }
    else if (strcmp(cmd, "STATUS") == 0) {
        printSettings();
    }
    else if (cmd[0] != '\0') {
        Serial.println(F("Unknown command. Type STATUS for commands."));
    }
}

void handleSerialInput()
{
    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\n' || c == '\r') {
            if (serialBufferIndex > 0) {
                serialBuffer[serialBufferIndex] = '\0';
                processSerialCommand(serialBuffer);
                serialBufferIndex = 0;
            }
        }
        else if (serialBufferIndex < sizeof(serialBuffer) - 1) {
            serialBuffer[serialBufferIndex++] = c;
        }
        else {
            serialBufferIndex = 0;
            Serial.println(F("Serial command too long."));
        }
    }
}

// ============================================================
// BREAKAWAY KICK STATE MACHINE
// ============================================================
void updateBreakawayState(float errorCm, uint32_t nowMs)
{
    int8_t errorDirection = 0;

    if (errorCm > 0.0f) errorDirection = +1;
    if (errorCm < 0.0f) errorDirection = -1;

    if (errorDirection != 0 &&
        previousErrorDirection != 0 &&
        errorDirection != previousErrorDirection) {

        kickAttempts = 0;
        kickLockout = false;
        motionState = STATE_NORMAL;
        motionConfirmSamples = 0;
        restSamples = 0;
        // Keep the integral state across an error-direction reversal.
        // Resetting it here would discard useful accumulated correction
        // whenever noisy measurements cross the setpoint.
    }

    if (errorDirection != 0) {
        previousErrorDirection = errorDirection;
    }

    motionTowardSpeedCmPerSec = 0.0f;

    if (errorDirection != 0) {
        motionTowardSpeedCmPerSec =
            -((float)errorDirection) * velocityCmPerSec;
    }

    if (fabsf(errorCm) <= TARGET_CAPTURE_ERROR_CM) {
        motionState = STATE_NORMAL;
        kickAttempts = 0;
        kickLockout = false;
        motionConfirmSamples = 0;
        restSamples = 0;
        return;
    }

    if (!kickEnabled ||
        fabsf(errorCm) < KICK_START_ERROR_CM ||
        kickLockout) {

        motionState = STATE_NORMAL;
        motionConfirmSamples = 0;
        return;
    }

    if (fabsf(velocityCmPerSec) <= STOP_SPEED_CM_S) {
        if (restSamples < 255) {
            restSamples++;
        }
    } else {
        restSamples = 0;
    }

    switch (motionState) {

        case STATE_NORMAL:
            if (restSamples >= REST_CONFIRM_SAMPLES &&
                (int32_t)(nowMs - cooldownUntilMs) >= 0) {

                motionState = STATE_KICKING;
                kickStartMs = nowMs;
                motionConfirmSamples = 0;
            }
            break;

        case STATE_KICKING:
            if (motionTowardSpeedCmPerSec >= MOTION_START_SPEED_CM_S) {
                if (motionConfirmSamples < 255) {
                    motionConfirmSamples++;
                }
            } else {
                motionConfirmSamples = 0;
            }

            if (motionConfirmSamples >= MOTION_CONFIRM_SAMPLES) {
                motionState = STATE_FADING;
                fadeStartMs = nowMs;
                motionConfirmSamples = 0;
            }
            else if ((uint32_t)(nowMs - kickStartMs) >= KICK_MAX_DURATION_MS) {
                motionState = STATE_NORMAL;
                cooldownUntilMs = nowMs + KICK_COOLDOWN_MS;
                kickAttempts++;

                Serial.print(F("WARNING: Kick attempt timed out. Attempt "));
                Serial.print(kickAttempts);
                Serial.println(F("."));

                if (kickAttempts >= MAX_KICK_ATTEMPTS) {
                    kickLockout = true;
                    Serial.println(F("BREAKAWAY LOCKOUT: no motion detected; check mechanics/direction."));
                }
            }
            break;

        case STATE_FADING:
            if ((uint32_t)(nowMs - fadeStartMs) >= KICK_FADE_DURATION_MS) {
                motionState = STATE_NORMAL;
            }
            break;
    }
}

// ============================================================
// CUSTOM DISCRETE PID + BREAKAWAY KICK + ANTI-WINDUP
// ============================================================
void updateController(uint32_t nowMs, float measurementChangeCm)
{
    const float errorCm = filteredDistanceCm - setpointCm;

    velocityCmPerSec = measurementChangeCm / CONTROL_TS_SEC;

    // Proportional term
    proportionalTermDeg = kpCm * errorCm;

    // Derivative on measurement (not setpoint) to avoid derivative kick.
    // Forward-Euler derivative filter matching the displayed Simulink form.
    derivativeStateDeg = derivativeBeta * derivativeStateDeg
                       + derivativeAlpha * measurementChangeCm;
    derivativeTermDeg = derivativeStateDeg;
    previousMeasurementCm = filteredDistanceCm;

    // Update breakaway state before deciding whether integration is allowed.
    updateBreakawayState(errorCm, nowMs);

    // Breakaway compensation is active only during KICKING/FADING.
    int8_t direction = 0;
    if (errorCm > 0.0f) direction = +1;
    if (errorCm < 0.0f) direction = -1;

    float compensationFraction = 0.0f;
    if (motionState == STATE_KICKING) {
        compensationFraction = 1.0f;
    }
    else if (motionState == STATE_FADING) {
        const float elapsed = (float)(nowMs - fadeStartMs);
        compensationFraction =
            1.0f - elapsed / (float)KICK_FADE_DURATION_MS;
        if (compensationFraction < 0.0f) compensationFraction = 0.0f;
        if (compensationFraction > 1.0f) compensationFraction = 1.0f;
    }

    if (direction > 0) {
        kickOffsetDeg =
            (BREAKAWAY_POS_DEG + kickMarginDeg) * compensationFraction;
    }
    else if (direction < 0) {
        kickOffsetDeg =
            -(BREAKAWAY_NEG_DEG + kickMarginDeg) * compensationFraction;
    }
    else {
        kickOffsetDeg = 0.0f;
    }

    // Forward-Euler integral update matching Simulink's displayed form:
    // I[k] = I[k-1] + Ki*Ts*error[k-1].
    // Freeze integration during kick/fade, near the target, or when
    // the ball is confirmed stationary awaiting breakaway.
    const bool kickInProgress =
        (motionState == STATE_KICKING || motionState == STATE_FADING);

    const bool ballAwaitingBreakaway =
        kickEnabled && !kickLockout &&
        (restSamples >= REST_CONFIRM_SAMPLES);

    const bool integralAllowed =
        !kickInProgress &&
        !kickLockout &&
        !ballAwaitingBreakaway &&
        (fabsf(errorCm) > INTEGRAL_DEADBAND_CM) &&
        (KI_M > 0.0f);

    float candidateIntegralDeg = integralStateDeg;
    if (integralAllowed) {
        candidateIntegralDeg +=
            kiCm * CONTROL_TS_SEC * previousIntegralErrorCm;
    }

    // Clamp the integral contribution to a bounded range.
    if (candidateIntegralDeg > INTEGRAL_LIMIT_DEG) {
        candidateIntegralDeg = INTEGRAL_LIMIT_DEG;
    }
    else if (candidateIntegralDeg < -INTEGRAL_LIMIT_DEG) {
        candidateIntegralDeg = -INTEGRAL_LIMIT_DEG;
    }

    // Conditional anti-windup:
    // Do not accept an integral increment if it pushes farther into
    // the active servo saturation. Allow integration if it unwinds.
    const float candidateDeviation = CONTROL_SIGN *
        (proportionalTermDeg + candidateIntegralDeg + derivativeTermDeg)
        + kickOffsetDeg;

    const float candidateServoDeg = SERVO_CENTER_DEG + candidateDeviation;
    const float integralIncrement = candidateIntegralDeg - integralStateDeg;

    const bool pushesFurtherHigh =
        (candidateServoDeg > SERVO_MAX_DEG) &&
        (CONTROL_SIGN * integralIncrement > 0.0f);

    const bool pushesFurtherLow =
        (candidateServoDeg < SERVO_MIN_DEG) &&
        (CONTROL_SIGN * integralIncrement < 0.0f);

    if (integralAllowed && !pushesFurtherHigh && !pushesFurtherLow) {
        integralStateDeg = candidateIntegralDeg;
    }

    // Always update previous error, including when integration is frozen,
    // so re-enabling integration does not create a stale error increment.
    previousIntegralErrorCm = errorCm;
    integralTermDeg = integralStateDeg;

    // Total PID output before saturation.
    rawPidDeviationDeg = CONTROL_SIGN *
        (proportionalTermDeg + integralTermDeg + derivativeTermDeg);

    commandedDeviationDeg = rawPidDeviationDeg + kickOffsetDeg;

    const float requestedServoDeg =
        SERVO_CENTER_DEG + commandedDeviationDeg;

    // Absolute servo software constraints.
    if (requestedServoDeg > SERVO_MAX_DEG) {
        servoCommandDeg = SERVO_MAX_DEG;
    }
    else if (requestedServoDeg < SERVO_MIN_DEG) {
        servoCommandDeg = SERVO_MIN_DEG;
    }
    else {
        servoCommandDeg = requestedServoDeg;
    }

    beamServo.write((int)(servoCommandDeg + 0.5f));
}

// ============================================================
// SERIAL REPORT
// ============================================================
void printStatus()
{
    Serial.print(F("SP:")); Serial.print(setpointCm, 2);
    Serial.print(F(" Raw:")); Serial.print(rawDistanceCm, 2);
    Serial.print(F(" Med:")); Serial.print(medianDistanceCm, 2);
    Serial.print(F(" Filt:")); Serial.print(filteredDistanceCm, 2);
    Serial.print(F(" Err:")); Serial.print(filteredDistanceCm - setpointCm, 2);
    Serial.print(F(" Vel:")); Serial.print(velocityCmPerSec, 2);
    Serial.print(F(" P:")); Serial.print(proportionalTermDeg, 2);
    Serial.print(F(" I:")); Serial.print(integralTermDeg, 2);
    Serial.print(F(" D:")); Serial.print(derivativeTermDeg, 2);
    Serial.print(F(" Kick:")); Serial.print(kickOffsetDeg, 2);
    Serial.print(F(" State:"));

    if (settledLock) {
        Serial.print(F("SETTLED_LOCK"));
    }
    else if (motionState == STATE_NORMAL) {
        Serial.print(F("NORMAL"));
    }
    else if (motionState == STATE_KICKING) {
        Serial.print(F("KICKING"));
    }
    else {
        Serial.print(F("FADING"));
    }

    Serial.print(F(" Servo:")); Serial.print(servoCommandDeg, 1);
    Serial.print(F(" Avg:")); Serial.print(settleAverageCm, 2);
    Serial.print(F(" Span:")); Serial.print(settleSpanCm, 2);
    Serial.print(F(" Drift:")); Serial.print(settleDriftCmPerSec, 2);
    Serial.print(F(" Locked:")); Serial.print(settledLock ? 1 : 0);
    Serial.print(F(" Attempts:")); Serial.println(kickAttempts);
}

// ============================================================
// GOAL POTENTIOMETER - NON-BLOCKING MILLIS SCHEDULER
// ============================================================
float potAdcToSetpointCm(uint16_t adcValue)
{
    // Floating-point mapping preserves 0.1 cm display resolution.
    return POT_MIN_SETPOINT_CM +
           ((float)adcValue / 1023.0f) *
           (POT_MAX_SETPOINT_CM - POT_MIN_SETPOINT_CM);
}

void applyPotSetpoint(uint16_t confirmedAdc)
{
    const float newSetpointCm = potAdcToSetpointCm(confirmedAdc);

    acceptedPotAdc = confirmedAdc;
    setpointCm = newSetpointCm;
    lcdRefreshRequested = true;

    // Reset old settling/control memory and release a lock if active.
    // The controller will use the new target on its next 62 ms cycle.
    releaseSettledLock();

    Serial.print(F("Potentiometer goal updated: "));
    Serial.print(setpointCm, 2);
    Serial.println(F(" cm"));
}

void initializeGoalPot()
{
    pinMode(SETPOINT_POT_PIN, INPUT);

    // Average a few startup samples; this runs once during setup.
    uint32_t adcSum = 0;
    const uint8_t STARTUP_SAMPLES = 8;

    for (uint8_t i = 0; i < STARTUP_SAMPLES; i++) {
        adcSum += (uint16_t)analogRead(SETPOINT_POT_PIN);
    }

    acceptedPotAdc = (uint16_t)(adcSum / STARTUP_SAMPLES);
    setpointCm = potAdcToSetpointCm(acceptedPotAdc);

    potCandidateSum = 0;
    potCandidateCount = 0;
    potInitialized = true;
    lastPotReadMs = millis();
    lcdRefreshRequested = true;
}

void updateGoalPot(uint32_t nowMs)
{
    if (!potInitialized ||
        (uint32_t)(nowMs - lastPotReadMs) < POT_READ_INTERVAL_MS) {
        return;
    }

    lastPotReadMs = nowMs;
    const uint16_t rawAdc = (uint16_t)analogRead(SETPOINT_POT_PIN);

    // Deadband is measured from the last accepted potentiometer position.
    // Small ADC fluctuations do not change the target. Small movements can
    // accumulate until they cross the 100-count threshold.
    const uint16_t deltaFromAccepted =
        (rawAdc >= acceptedPotAdc)
            ? (rawAdc - acceptedPotAdc)
            : (acceptedPotAdc - rawAdc);

    if (deltaFromAccepted < POT_DEADBAND_COUNTS) {
        potCandidateSum = 0;
        potCandidateCount = 0;
        return;
    }

    // Require three mutually consistent samples so a single noise spike
    // cannot move the target. This adds no delay; it is spread over millis().
    if (potCandidateCount == 0) {
        potCandidateSum = rawAdc;
        potCandidateCount = 1;
        return;
    }

    const uint16_t candidateAverage =
        (uint16_t)(potCandidateSum / potCandidateCount);
    const uint16_t candidateDifference =
        (rawAdc >= candidateAverage)
            ? (rawAdc - candidateAverage)
            : (candidateAverage - rawAdc);

    if (candidateDifference > POT_STABILITY_COUNTS) {
        // The knob is still moving or the reading is unstable; restart
        // confirmation around the latest reading.
        potCandidateSum = rawAdc;
        potCandidateCount = 1;
        return;
    }

    potCandidateSum += rawAdc;
    potCandidateCount++;

    if (potCandidateCount >= POT_CONFIRM_SAMPLES) {
        const uint16_t confirmedAdc =
            (uint16_t)(potCandidateSum / potCandidateCount);

        potCandidateSum = 0;
        potCandidateCount = 0;
        applyPotSetpoint(confirmedAdc);
    }
}

// ============================================================
// NON-BLOCKING LCD UPDATE
// ============================================================
// Avoid %f in snprintf: the default Arduino Nano AVR build usually
// disables floating-point printf support. Format to 1 decimal manually.
void formatDistanceCm(float distanceCm, char *buffer, size_t bufferSize)
{
    const bool negative = (distanceCm < 0.0f);
    const float absoluteDistance = fabsf(distanceCm);

    uint16_t wholePart = (uint16_t)absoluteDistance;
    uint8_t decimalPart =
        (uint8_t)((absoluteDistance - (float)wholePart) * 10.0f + 0.5f);

    if (decimalPart >= 10) {
        wholePart++;
        decimalPart = 0;
    }

    snprintf(buffer, bufferSize, "%s%u.%u cm",
             negative ? "-" : "",
             (unsigned int)wholePart,
             (unsigned int)decimalPart);
}

void writeLCDRow(uint8_t row, const char *message)
{
    char paddedLine[17];
    uint8_t length = 0;

    while (length < 16 && message[length] != '\0') {
        paddedLine[length] = message[length];
        length++;
    }

    while (length < 16) {
        paddedLine[length] = ' ';
        length++;
    }
    paddedLine[16] = '\0';

    // Only write a row when its contents actually change.
    if (memcmp(paddedLine, lastLCDLines[row], 16) != 0) {
        lcd.setCursor(0, row);
        lcd.print(paddedLine);
        memcpy(lastLCDLines[row], paddedLine, 17);
    }
}

void updateLCD(uint32_t nowMs)
{
    if (!lcdRefreshRequested &&
        (uint32_t)(nowMs - lastLCDUpdateMs) < LCD_UPDATE_INTERVAL_MS) {
        return;
    }

    lcdRefreshRequested = false;
    lastLCDUpdateMs = nowMs;

    char distanceText[12];
    char line1[17];
    char line2[17];

    formatDistanceCm(setpointCm, distanceText, sizeof(distanceText));
    snprintf(line1, sizeof(line1), "Target: %s", distanceText);

    if (settledLock) {
        snprintf(line2, sizeof(line2), "SYSTEM STABLE");
    }
    else if (sensorInitialized) {
        // Show the same filtered measurement used by the controller.
        formatDistanceCm(filteredDistanceCm, distanceText, sizeof(distanceText));
        snprintf(line2, sizeof(line2), "Current: %s", distanceText);
    }
    else {
        snprintf(line2, sizeof(line2), "Current: --.- cm");
    }

    writeLCDRow(0, line1);
    writeLCDRow(1, line2);
}

// ============================================================
// SETUP
// ============================================================
void setup()
{
    Serial.begin(115200);

    // Initialize the 16x2 I2C LCD. No delay() is used for LCD updates.
    lcd.init();
    lcd.backlight();
    lcd.clear();

    initializeGoalPot();

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    digitalWrite(TRIG_PIN, LOW);

    updateControllerCoefficients();

    beamServo.attach(SERVO_PIN);
    beamServo.write((int)SERVO_CENTER_DEG);
    servoCommandDeg = SERVO_CENTER_DEG;

    // Start the control scheduler immediately; the LCD refresh is
    // independently rate-limited with millis().
    lastControlTimeUs = micros();
    updateLCD(millis());

    Serial.println(F("Ball & Beam - Custom PID + Breakaway + Settled Hold"));
    Serial.println(F("PID: Kp=125 deg/m, Ki=3.8 deg/(m*s), Kd=170 deg/(m/s)"));
    Serial.println(F("Integral: Forward Euler, bounded +/-20 deg, conditional anti-windup"));
    Serial.println(F("Derivative: Forward Euler filtered derivative on measurement"));
    Serial.println(F("Servo center = 95 deg"));
    Serial.println(F("Measured absolute breakaway = 84 deg / 107 deg"));
    Serial.println(F("Relative breakaway = -11 deg / +12 deg"));
    Serial.println(F("Settle lock: 7 filtered samples, default tolerance = 1.0 cm"));
    Serial.println(F("Servo limits = 70 to 155 deg"));
    Serial.println(F("Control period = 62 ms; Serial = 115200 baud"));
    Serial.println(F("Goal pot: A0, 0-1023 ADC mapped to 5-35 cm"));
    Serial.println(F("Pot deadband = 100 ADC counts; 3 stable samples"));
    printSettings();
}

// ============================================================
// MAIN LOOP - FIXED 62 ms CONTROL PERIOD
// ============================================================
void loop()
{
    handleSerialInput();

    // Poll the goal potentiometer independently using millis().
    // No delay is introduced into the 62 ms control scheduler.
    uint32_t nowMs = millis();
    updateGoalPot(nowMs);

    // Non-blocking display service; this runs while the control loop waits.
    updateLCD(nowMs);

    uint32_t nowUs = micros();

    if ((uint32_t)(nowUs - lastControlTimeUs) < CONTROL_PERIOD_US) {
        return;
    }

    lastControlTimeUs += CONTROL_PERIOD_US;

    if ((uint32_t)(nowUs - lastControlTimeUs) > CONTROL_PERIOD_US) {
        lastControlTimeUs = nowUs;
    }

    if (!updateDistanceMeasurement()) {
        if (consecutiveInvalidReadings < 255) {
            consecutiveInvalidReadings++;
        }

        Serial.println(F("WARNING: Ultrasonic timeout; holding previous servo command."));

        // Do not move the servo on sensor failure.
        // If already settled, keep the last commanded position.
        if (consecutiveInvalidReadings >= INVALID_READING_LIMIT &&
            !settledLock) {

            derivativeStateDeg = 0.0f;
            motionState = STATE_NORMAL;
            kickOffsetDeg = 0.0f;
        }

        return;
    }

    consecutiveInvalidReadings = 0;

    // First valid sample initializes state and fills the first window sample.
    static bool firstControlSample = true;

    if (firstControlSample) {
        lcdRefreshRequested = true;

        previousMeasurementCm = filteredDistanceCm;
        velocityCmPerSec = 0.0f;
        addSettleSample(filteredDistanceCm);
        firstControlSample = false;
        printStatus();
        return;
    }

    const float measurementChangeCm =
        filteredDistanceCm - previousMeasurementCm;

    velocityCmPerSec = measurementChangeCm / CONTROL_TS_SEC;

    const float errorCm = filteredDistanceCm - setpointCm;

    // Always update the settling window, including while locked.
    addSettleSample(filteredDistanceCm);

    // --------------------------------------------------------
    // ALREADY LOCKED: do not calculate PD and do not issue
    // any new Servo.write() command. Keep Servo attached.
    // --------------------------------------------------------
    if (settledLock) {
        previousMeasurementCm = filteredDistanceCm;

        if (fabsf(errorCm) >= SETTLE_RELEASE_ERROR_CM) {
            if (releaseConfirmSamples < 255) {
                releaseConfirmSamples++;
            }
        } else {
            releaseConfirmSamples = 0;
        }

        if (releaseConfirmSamples >= RELEASE_CONFIRM_SAMPLES) {
            releaseSettledLock();

            // Resume with zero derivative increment for this sample.
            updateController(nowUs / 1000UL, 0.0f);
        }

        printStatus();
        return;
    }

    // --------------------------------------------------------
    // NOT LOCKED: check whether the ball has settled near target.
    // --------------------------------------------------------
    if (isSettledWindowValid()) {
        enterSettledLock();
        previousMeasurementCm = filteredDistanceCm;
        velocityCmPerSec = 0.0f;
        printStatus();
        return;
    }

    // Normal PD + breakaway logic.
    updateController(nowUs / 1000UL, measurementChangeCm);

    printStatus();
}
