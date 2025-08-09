// PID minimal test (aligns with PID module section in hardware.md)
//
// Demonstrates computing a bounded control effort for a ramping measurement.
//
// Note: Includes reference the bundled ros_lib PID library in this repository.
// If PID is installed as an Arduino library, you may simply: #include <PID.h>

#include <Arduino.h>
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/pid/PID.h"

PID controller(-255, 255, 0.05, 0.9, 0.1); // kp, ki, kd example gains

float setpoint = 30.0f;
float measured_value = 0.0f;

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println("PID minimal test starting...");
  Serial.println("Format: setpoint, measured, output");
}

void loop() {
  double u = controller.compute(setpoint, measured_value);
  Serial.print(setpoint, 3);
  Serial.print(", ");
  Serial.print(measured_value, 3);
  Serial.print(", ");
  Serial.println(u, 3);

  // Simulate plant response: measured_value ramps up
  measured_value += 0.5f;

  delay(200);
}