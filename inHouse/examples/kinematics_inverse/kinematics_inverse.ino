// Kinematics inverse test (aligns with Kinematics module section in hardware.md)
//
// Given measured wheel RPMs (signed), compute chassis velocities (vx, vy, wz)
// and print them over Serial.
//
// Notes:
// - Uses the Kinematics library from Moebius/Code.../ros_lib.
// - For real robots, feed measured RPMs from encoders (via Motor::updateSpeed()).
// - This sketch cycles through a few example wheel RPM sets.
//
// Compile/Upload with Arduino IDE or PlatformIO.

#include <Arduino.h>
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/Kinematics.h"

// Robot parameters: must match your platform (wheel diameter in meters, base width in meters)
Kinematics kin(
  90,   // motor_max_rpm at the wheel (used by rpmToPWM but not required for inverse)
  0.20, // wheel_diameter (m)
  0.50, // base_width (m)
  8     // pwm_bits (Arduino default)
);

static void printVel(const Kinematics::velocities& v) {
  Serial.print("vx(m/s): "); Serial.print(v.linear_x, 4);
  Serial.print("  vy(m/s): "); Serial.print(v.linear_y, 4);
  Serial.print("  wz(rad/s): "); Serial.println(v.angular_z, 4);
}

static void printWheels(const Kinematics::output& w) {
  Serial.print("m1: "); Serial.print(w.motor1);
  Serial.print("  m2: "); Serial.print(w.motor2);
  Serial.print("  m3: "); Serial.print(w.motor3);
  Serial.print("  m4: "); Serial.println(w.motor4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println("Kinematics inverse test starting...");
  Serial.println("Format: wheel RPMs -> (vx, vy, wz)");
}

void loop() {
  // Example measured wheel RPMs (signed: + forward, - reverse)
  static const Kinematics::output samples[] = {
    {  60,  60,  60,  60 },  // straight forward
    { -60, -60, -60, -60 },  // straight reverse
    { -60,  60,  60, -60 },  // strafe left (mecanum)
    {  60, -60, -60,  60 },  // strafe right (mecanum)
    { -60,  60, -60,  60 },  // rotate CCW
    {  60, -60,  60, -60 },  // rotate CW
    {   0,   0,   0,   0 }   // stop
  };
  static size_t idx = 0;

  Kinematics::output wheels = samples[idx];

  Serial.print("Wheels (RPM) -> ");
  printWheels(wheels);

  Kinematics::velocities v = kin.getVelocities(wheels.motor1, wheels.motor2, wheels.motor3, wheels.motor4);
  printVel(v);
  Serial.println();

  idx = (idx + 1) % (sizeof(samples)/sizeof(samples[0]));
  delay(1500);
}