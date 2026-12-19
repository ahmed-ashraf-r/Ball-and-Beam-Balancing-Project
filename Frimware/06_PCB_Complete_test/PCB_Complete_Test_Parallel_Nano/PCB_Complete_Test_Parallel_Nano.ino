#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// ============================================================
// Arduino Nano (ATmega328P) - Parallel PCB Hardware Test
// No Serial Monitor, no software filters, no pulseIn() blocking.
// ============================================================

// -------------------- Pin Configuration --------------------
#define LCD_ADDRESS 0x27
#define SERVO_PIN   6
#define TRIG_PIN    12
#define ECHO_PIN    10   // D10 = PB2 = PCINT2 on Arduino Nano
#define POT_PIN     A1

// -------------------- Objects --------------------
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
Servo myServo;

// -------------------- Servo Test --------------------
const int SERVO_MIN_ANGLE = 15;
const int SERVO_MAX_ANGLE = 65;
const unsigned long SERVO_INTERVAL_MS = 15;

int servoAngle = SERVO_MIN_ANGLE;
int servoDirection = 1;
unsigned long previousServoMillis = 0;

// -------------------- Sensor Readings --------------------
int potValue = 0;
float distanceCm = -1.0f;
bool distanceValid = false;

// -------------------- Independent Update Intervals --------------------
const unsigned long POT_INTERVAL_MS       = 20;
const unsigned long ULTRASONIC_INTERVAL_MS = 60;
const unsigned long LCD_INTERVAL_MS       = 100;

unsigned long previousPotMillis = 0;
unsigned long previousUltrasonicMillis = 0;
unsigned long previousLCDMillis = 0;

// -------------------- Non-blocking Ultrasonic State --------------------
const unsigned long ULTRASONIC_TIMEOUT_US = 28000UL;

volatile bool echoWasHigh = false;
volatile bool echoResultReady = false;
volatile unsigned long echoRiseTimeUs = 0;
volatile unsigned long echoPulseDurationUs = 0;

bool ultrasonicMeasurementActive = false;
unsigned long ultrasonicStartTimeUs = 0;

// D10 is PB2 / PCINT2. Capture both edges using the Port B pin-change ISR.
ISR(PCINT0_vect)
{
    bool echoIsHigh = (PINB & _BV(PB2));
    unsigned long nowUs = micros();

    if (echoIsHigh)
    {
        if (!echoWasHigh)
        {
            echoRiseTimeUs = nowUs;
            echoWasHigh = true;
        }
    }
    else
    {
        if (echoWasHigh)
        {
            echoPulseDurationUs = nowUs - echoRiseTimeUs;
            echoResultReady = true;
            echoWasHigh = false;
        }
    }
}

// -------------------- Servo Update --------------------
void updateServo(unsigned long currentMillis)
{
    if (currentMillis - previousServoMillis >= SERVO_INTERVAL_MS)
    {
        previousServoMillis = currentMillis;

        servoAngle += servoDirection;

        if (servoAngle >= SERVO_MAX_ANGLE)
        {
            servoAngle = SERVO_MAX_ANGLE;
            servoDirection = -1;
        }
        else if (servoAngle <= SERVO_MIN_ANGLE)
        {
            servoAngle = SERVO_MIN_ANGLE;
            servoDirection = 1;
        }

        myServo.write(servoAngle);
    }
}

// -------------------- Start an Ultrasonic Measurement --------------------
void startUltrasonicMeasurement()
{
    // Clear the previous echo state safely before starting a new ping.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        echoWasHigh = false;
        echoResultReady = false;
    }

    ultrasonicStartTimeUs = micros();
    ultrasonicMeasurementActive = true;

    // HC-SR04 trigger pulse. This is only about 12 microseconds;
    // the echo measurement itself is handled asynchronously by the ISR.
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
}

// -------------------- Process Ultrasonic Result Without pulseIn() --------------------
void updateUltrasonic()
{
    bool resultReady = false;
    unsigned long measuredDurationUs = 0;

    // Copy the ISR data atomically because unsigned long is 32-bit on Nano.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (echoResultReady)
        {
            measuredDurationUs = echoPulseDurationUs;
            echoResultReady = false;
            resultReady = true;
        }
    }

    if (resultReady)
    {
        ultrasonicMeasurementActive = false;

        if (measuredDurationUs > 0 && measuredDurationUs <= ULTRASONIC_TIMEOUT_US)
        {
            distanceCm = (measuredDurationUs * 0.0343f) / 2.0f;
            distanceValid = true;
        }
        else
        {
            distanceCm = -1.0f;
            distanceValid = false;
        }
    }

    // If no echo arrives, finish this measurement after the timeout.
    if (ultrasonicMeasurementActive &&
        (micros() - ultrasonicStartTimeUs >= ULTRASONIC_TIMEOUT_US))
    {
        ultrasonicMeasurementActive = false;
        distanceCm = -1.0f;
        distanceValid = false;

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            echoWasHigh = false;
            echoResultReady = false;
        }
    }
}

// -------------------- LCD Update --------------------
void updateLCD()
{
    // First row: live ultrasonic distance.
    lcd.setCursor(0, 0);
    lcd.print("Dist:");

    uint8_t lineLength = 5; // "Dist:"
    if (distanceValid)
    {
        lcd.print(distanceCm, 1);
        int wholePart = (int)distanceCm;
        uint8_t integerDigits = (wholePart >= 100) ? 3 :
                                (wholePart >= 10)  ? 2 : 1;
        lineLength += integerDigits + 2; // decimal point + one decimal digit
        lcd.print(" cm");
        lineLength += 3;
    }
    else
    {
        lcd.print("No Echo");
        lineLength += 7;
    }
    while (lineLength < 16)
    {
        lcd.print(' ');
        lineLength++;
    }

    // Second row: raw potentiometer value and current servo command angle.
    lcd.setCursor(0, 1);
    lcd.print("P:");
    lcd.print(potValue);

    uint8_t secondLineLength = 2;
    secondLineLength += (potValue >= 1000) ? 4 :
                        (potValue >= 100)  ? 3 :
                        (potValue >= 10)   ? 2 : 1;

    lcd.print(" S:");
    secondLineLength += 3;
    lcd.print(servoAngle);
    secondLineLength += (servoAngle >= 100) ? 3 :
                        (servoAngle >= 10)  ? 2 : 1;

    while (secondLineLength < 16)
    {
        lcd.print(' ');
        secondLineLength++;
    }
}

// -------------------- Setup --------------------
void setup()
{
    pinMode(POT_PIN, INPUT);
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    digitalWrite(TRIG_PIN, LOW);

    lcd.init();
    lcd.backlight();
    lcd.noCursor();
    lcd.noBlink();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("PCB TEST START");
    lcd.setCursor(0, 1);
    lcd.print("Nano Parallel");

    myServo.attach(SERVO_PIN);
    myServo.write(SERVO_MIN_ANGLE);

    // Enable pin-change interrupt for D10 (PB2 / PCINT2).
    // This allows echo timing without blocking the main loop.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        PCIFR |= _BV(PCIF0);      // Clear any pending Port B pin-change flag.
        PCMSK0 |= _BV(PCINT2);    // Monitor PB2 = Arduino D10.
        PCICR  |= _BV(PCIE0);      // Enable Port B pin-change interrupts.
    }

    unsigned long now = millis();
    previousServoMillis = now;
    previousPotMillis = now - POT_INTERVAL_MS; // Take first sample immediately.
    previousUltrasonicMillis = now;
    previousLCDMillis = now;
}

// -------------------- Main Loop --------------------
void loop()
{
    unsigned long currentMillis = millis();

    // 1) Servo keeps stepping independently.
    updateServo(currentMillis);

    // 2) Potentiometer is sampled independently (raw ADC value).
    if (currentMillis - previousPotMillis >= POT_INTERVAL_MS)
    {
        previousPotMillis = currentMillis;
        potValue = analogRead(POT_PIN);
    }

    // 3) Handle an ultrasonic echo whenever the ISR reports it.
    updateUltrasonic();

    // Start a new ultrasonic ping only when the previous ping is complete.
    if (!ultrasonicMeasurementActive &&
        currentMillis - previousUltrasonicMillis >= ULTRASONIC_INTERVAL_MS)
    {
        previousUltrasonicMillis = currentMillis;
        startUltrasonicMeasurement();
    }

    // 4) Refresh the LCD independently.
    if (currentMillis - previousLCDMillis >= LCD_INTERVAL_MS)
    {
        previousLCDMillis = currentMillis;
        updateLCD();
    }
}
