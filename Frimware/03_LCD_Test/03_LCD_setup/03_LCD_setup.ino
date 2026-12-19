
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// LCD Configuration
#define LCD_ADDRESS 0x27
#define LCD_COLUMNS 16
#define LCD_ROWS 2

LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);

// Distance Variables
int targetDistance = 10;
int currentDistance = 4;

// Counter
unsigned int stableCount = 0;

// Display States
bool backlightState = true;
bool displayState = true;
bool targetReached = false;

// Timing
unsigned long previousMillis = 0;
unsigned long stableMillis = 0;

const unsigned long updateInterval = 1000;
const unsigned long stableDuration = 2000;

// Function Declarations
void updateLCD();
void showStableMessage();
void printLine(byte row, const char* message);

void setup()
{
    Serial.begin(9600);

    lcd.init();
    lcd.backlight();

    lcd.noCursor();
    lcd.noBlink();

    lcd.clear();

    printLine(0, "Ball & Beam");
    printLine(1, "LCD Test Ready");

    delay(2000);

    updateLCD();

    Serial.println("LCD Test Started");
    Serial.println("B = Backlight");
    Serial.println("C = Clear");
    Serial.println("R = Restore");
}

// Main Loop
void loop()
{
    // Serial Commands
    if (Serial.available())
    {
        char command = Serial.read();

        if (command == 'B' || command == 'b')
        {
            backlightState = !backlightState;

            if (backlightState)
                lcd.backlight();
            else
                lcd.noBacklight();
        }

        else if (command == 'C' || command == 'c')
        {
            lcd.clear();
            displayState = false;
        }

        else if (command == 'R' || command == 'r')
        {
            displayState = true;

            if (targetReached)
                showStableMessage();
            else
                updateLCD();
        }
    }

    unsigned long currentMillis = millis();

    // Target Reached State
    if (targetReached)
    {
        if (currentMillis - stableMillis >= stableDuration)
        {
            targetReached = false;

            currentDistance = 4;
            previousMillis = currentMillis;

            if (displayState)
                updateLCD();
        }

        return;
    }

    // Simulate Distance
    if (currentMillis - previousMillis >= updateInterval)
    {
        previousMillis = currentMillis;

        currentDistance++;

        if (currentDistance >= targetDistance)
        {
            currentDistance = targetDistance;

            targetReached = true;
            stableMillis = currentMillis;

            stableCount++;

            if (displayState)
                showStableMessage();

            Serial.print("Target Reached! Count: ");
            Serial.println(stableCount);
        }
        else
        {
            if (displayState)
                updateLCD();
        }
    }
}

// Print a clean 16-character row
void printLine(byte row, const char* message)
{
    lcd.setCursor(0, row);
    lcd.print("                ");

    lcd.setCursor(0, row);
    lcd.print(message);

    lcd.noCursor();
    lcd.noBlink();
}

// Normal Display
void updateLCD()
{
    char line1[17];
    char line2[17];

    snprintf(line1, sizeof(line1),
             "Target: %d cm", targetDistance);

    snprintf(line2, sizeof(line2),
             "Current: %d cm", currentDistance);

    printLine(0, line1);
    printLine(1, line2);
}

// Target Reached Display
void showStableMessage()
{
    char countMessage[17];

    snprintf(countMessage, sizeof(countMessage),
             "Count: %u", stableCount);

    printLine(0, "TARGET REACHED!");
    printLine(1, countMessage);
}
