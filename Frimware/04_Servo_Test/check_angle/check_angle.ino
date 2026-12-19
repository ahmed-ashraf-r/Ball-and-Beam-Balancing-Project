#include <Servo.h>

Servo myServo;

#define SERVO_PIN 10

void setup() {
  myServo.attach(SERVO_PIN);
}

void loop() {

 myServo.write(90);
}