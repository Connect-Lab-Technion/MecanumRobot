// Motor closed-loop RPM control test (aligns with Motor + PID sections in hardware.md)
//
// This sketch demonstrates basic closed-loop wheel speed control using:
// - Motor::updateSpeed() for measured RPM from encoder ticks
// - PID::compute() to compute PWM to achieve a target RPM
//
// Wiring example (L298):
//   ENA (PWM) = D5, IN1 = D7, IN2 = D8
// Encoder example (quadrature):
//   Channel A = D2 (interrupt), Channel B = D3
//
// Notes:
// - Adjust counts_per_rev_ to your encoder CPR at the WHEEL (include gear ratio if encoder on motor shaft).
// - Tune PID gains to your platform.
// - VSCode may show include squiggles for Arduino headers; compile with Arduino IDE/CLI or PlatformIO.

#include <Arduino.h>
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/Motor.h"
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/pid/PID.h"

// L298 driver: Motor(pwm_pin, motor_pinA, motor_pinB)
Motor m1(5, 7, 8);

// Set this to your encoder counts per revolution at the wheel
int Motor::counts_per_rev_ = 600;

// Quadrature encoder pins (example)
constexpr uint8_t ENCODER_A_PIN = 2;  // must support interrupt
constexpr uint8_t ENCODER_B_PIN = 3;  // can be any digital pin

volatile long encoder_ticks = 0;

void IRAM_ATTR onEncoderA()
{
  // Basic quadrature: read B to determine direction
  int b = digitalRead(ENCODER_B_PIN);
  if (b == HIGH) {
    encoder_ticks--;
  } else {
    encoder_ticks++;
  }
}

PID wheel_pid(-255, 255, 0.5, 0.1, 0.01); // example gains; tune per platform

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println("Motor closed-loop RPM control test starting...");

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), onEncoderA, RISING);
}

void loop() {
  // Update speed estimate from encoder
  m1.updateSpeed(encoder_ticks);

  // Choose a target RPM profile (step between speeds)
  static uint32_t t0 = millis();
  uint32_t t = millis() - t0;
  int target_rpm;
  if (t < 5000)       target_rpm = 60;
  else if (t < 10000) target_rpm = 120;
  else if (t < 15000) target_rpm = 0;
  else { t0 = millis(); target_rpm = 60; }

  // Compute control effort and drive motor
  double u = wheel_pid.compute(target_rpm, m1.rpm);
  m1.spin((int)u);

  // Print telemetry
  Serial.print("target_rpm: "); Serial.print(target_rpm);
  Serial.print(" measured_rpm: "); Serial.print(m1.rpm);
  Serial.print(" pwm: "); Serial.println((int)u);

  delay(50);
}