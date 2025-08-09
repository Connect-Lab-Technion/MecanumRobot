// Kinematics forward test (aligns with Kinematics module section in hardware.md)
//
// Converts chassis velocity commands (vx, vy, wz) to per-wheel RPM and PWM,
// and prints results over Serial.
//
// Notes:
// - Uses the Kinematics library from Moebius/Code.../ros_lib.
// - For a real robot, feed the PWM outputs to Motor::spin(). This sketch just prints.
//
// Compile/Upload with Arduino IDE or PlatformIO (provides Arduino.h).
// VSCode C/C++ may show include squiggles until configured for Arduino.

#include <Arduino.h>
#include "../../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/Kinematics.h"

Kinematics kin(
  90,   // motor_max_rpm at the wheel
  0.20, // wheel_diameter (m)
  0.50, // base_width (m)
  8     // pwm_bits (Arduino default)
);

void printOutput(const char* label, const Kinematics::output& v) {
  Serial.print(label);
  Serial.print(" | m1: "); Serial.print(v.motor1);
  Serial.print(" m2: ");    Serial.print(v.motor2);
  Serial.print(" m3: ");    Serial.print(v.motor3);
  Serial.print(" m4: ");    Serial.println(v.motor4);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {;}
  Serial.println("Kinematics forward test starting...");
  Serial.println("Format: RPM and PWM for (vx, vy, wz)");
}

void loop() {
  // Example trajectory: cycle through a few commands
  struct Cmd { float vx; float vy; float wz; };
  static const Cmd cmds[] = {
    { 0.5f, 0.0f, 0.0f },  // forward
    { 0.0f, 0.5f, 0.0f },  // strafe left
    { 0.0f, 0.0f, 0.5f },  // rotate CCW
    { 0.3f, 0.2f, 0.2f },  // mixed motion
    { 0.0f, 0.0f, 0.0f }   // stop
  };
  static size_t idx = 0;

  float vx = cmds[idx].vx;
  float vy = cmds[idx].vy;
  float wz = cmds[idx].wz;

  Kinematics::output rpm = kin.getRPM(vx, vy, wz);  // Converts to wheel RPM
  Kinematics::output pwm = kin.getPWM(vx, vy, wz);  // Convenience conversion to 8-bit PWM

  Serial.print("vx: "); Serial.print(vx, 3);
  Serial.print(" vy: "); Serial.print(vy, 3);
  Serial.print(" wz: "); Serial.println(wz, 3);

  printOutput("RPM", rpm);
  printOutput("PWM", pwm);
  Serial.println();

  idx = (idx + 1) % (sizeof(cmds) / sizeof(cmds[0]));
  delay(1500);
}