
#define pot_pin A5

const int NUM_SAMPLES = 32;
const float DEADBAND = 1.5;

int samples[NUM_SAMPLES];

long sum = 0;
int index = 0;

int raw_value = 0;

float average_value = 0;
float filtered_value = 0;

// Moving Average + Deadband
float readPotentiometer(int raw)
{
    // Update moving average buffer
    sum -= samples[index];

    samples[index] = raw;
    sum += raw;

    index = (index + 1) % NUM_SAMPLES;

    // Calculate moving average
    average_value = (float)sum / NUM_SAMPLES;

    // Deadband: ignore insignificant changes
    float difference = average_value - filtered_value;

    if (difference >= DEADBAND || difference <= -DEADBAND)
    {
        filtered_value = average_value;
    }

    return filtered_value;
}

void setup()
{
    Serial.begin(9600);

    pinMode(pot_pin, INPUT);

    // Initialize buffer
    int initial_value = analogRead(pot_pin);

    for (int i = 0; i < NUM_SAMPLES; i++)
    {
        samples[i] = initial_value;
        sum += initial_value;
    }

    average_value = initial_value;
    filtered_value = initial_value;
}

void loop()
{
    raw_value = analogRead(pot_pin);

    float output = readPotentiometer(raw_value);

    Serial.print("Raw:");
    Serial.print(raw_value);

    Serial.print("\t");

    Serial.print("MovingAverage:");
    Serial.print(average_value);

    Serial.print("\t");

    Serial.print("FinalOutput:");
    Serial.println(output);

    delay(20);
}
