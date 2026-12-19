
#define TRIG_PIN 8
#define ECHO_PIN 9

// Filter parameters
const float ALPHA_SLOW = 0.35;
const float ALPHA_FAST = 0.75;

const float FAST_THRESHOLD = 0.6;  // cm
const float DEADBAND = 0.08;       // cm

// Median filter
float readings[3];
int sampleIndex = 0;
bool initialized = false;

// Distance variables
long duration;
float rawDistance;
float medianDistance;
float filteredDistance = 0;

// Read ultrasonic sensor
float readUltrasonic()
{
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    duration = pulseIn(ECHO_PIN, HIGH, 25000);

    if (duration == 0)
        return -1;

    return duration * 0.0343 / 2.0;
}

// Median of three values
float median3(float a, float b, float c)
{
    if (a > b) {
        float temp = a;
        a = b;
        b = temp;
    }

    if (b > c) {
        float temp = b;
        b = c;
        c = temp;
    }

    if (a > b) {
        float temp = a;
        a = b;
        b = temp;
    }

    return b;
}

// Adaptive EMA filter
float adaptiveEMA(float input)
{
    float error = input - filteredDistance;

    // Ignore very small fluctuations
    if (abs(error) < DEADBAND)
        return filteredDistance;

    // Select smoothing factor
    float alpha;

    if (abs(error) >= FAST_THRESHOLD)
        alpha = ALPHA_FAST;
    else
        alpha = ALPHA_SLOW;

    filteredDistance += alpha * error;

    return filteredDistance;
}

void setup()
{
    Serial.begin(9600);

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
}

void loop()
{
    rawDistance = readUltrasonic();

    // Ignore invalid readings
    if (rawDistance < 0) {
        delay(60);
        return;
    }

    // Initialize median buffer
    if (!initialized) {
        readings[0] = rawDistance;
        readings[1] = rawDistance;
        readings[2] = rawDistance;

        filteredDistance = rawDistance;

        initialized = true;
    }

    // Update median buffer
    readings[sampleIndex] = rawDistance;

    sampleIndex++;

    if (sampleIndex >= 3)
        sampleIndex = 0;

    // Median filter
    medianDistance = median3(
        readings[0],
        readings[1],
        readings[2]
    );

    // Adaptive EMA
    float output = adaptiveEMA(medianDistance);

    // Serial Plotter
    Serial.print("Raw:");
    Serial.print(rawDistance);

    Serial.print("\tMedian:");
    Serial.print(medianDistance);

    Serial.print("\tFiltered:");
    Serial.println(output);

    delay(60);
}
