// Motor open-loop test (aligns with Motor module section in docs)
//
// Wiring example (L298):
//   ENA = D5 (PWM), IN1 = D7, IN2 = D8
//
// This sketch demonstrates simple forward/reverse spinning with signed PWM.
//
// Note: Include path points to the ros_lib Motor library in this repository.
// If you have Motor as an Arduino library, you can instead: #include <Motor.h>

#include <Arduino.h>
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/Motor.h"

// L298 driver: Motor(pwm_pin, motor_pinA, motor_pinB)
Motor m1(5, 7, 8);

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println("Motor open-loop test starting...");
}

void loop() {
  Serial.println("Forward at ~70% duty");
  m1.spin(180);  // forward
  delay(1500);

  Serial.println("Stop");
  m1.spin(0);
  delay(500);

  Serial.println("Reverse at ~47% duty");
  m1.spin(-120); // reverse
  delay(1500);

  Serial.println("Stop");
  m1.spin(0);
  delay(1500);
}