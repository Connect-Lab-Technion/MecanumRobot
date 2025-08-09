// IMU readout test (aligns with IMU module section in hardware.md)
//
// Demonstrates initializing the selected IMU (per imu_configuration.h) and
// printing raw acceleration, angular velocity, and magnetic field vectors
// to the Serial monitor.
//
// Notes:
// - The IMU headers in inHouse/lib are ROS-agnostic and expose ImuVector3f.
// - Include Wire for I2C and then include the IMU configuration header.
// - Ensure the board selection macros in imu_configuration.h match your hardware.

#include <Arduino.h>
#include <Wire.h>
#include "../../lib/imu/imu_configuration.h"

static void printVec(const char* label, const ImuVector3f& v) {
  Serial.print(label);
  Serial.print(": ");
  Serial.print(v.x, 4);
  Serial.print(", ");
  Serial.print(v.y, 4);
  Serial.print(", ");
  Serial.println(v.z, 4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println("IMU readout test starting...");

  Wire.begin();

  bool ok_acc = checkAccelerometer();
  bool ok_gyro = checkGyroscope();   // wrappers exist: check_gyroscope()
  bool ok_mag = checkMagnetometer();

  Serial.print("Accelerometer init: "); Serial.println(ok_acc ? "OK" : "FAIL");
  Serial.print("Gyroscope init: ");     Serial.println(ok_gyro ? "OK" : "FAIL");
  Serial.print("Magnetometer init: ");  Serial.println(ok_mag ? "OK" : "FAIL");
}

void loop() {
  // Trigger measurements
  measureAcceleration();
  measureGyroscope();     // wrapper exists: measure_gyroscope()
  measureMagnetometer();

  // Print values
  printVec("ACC (m/s^2 approx)", raw_acceleration);
  printVec("GYR (rad/s)",        raw_rotation);
  printVec("MAG (mG)",           raw_magnetic_field);

  Serial.println();
  delay(200);
}