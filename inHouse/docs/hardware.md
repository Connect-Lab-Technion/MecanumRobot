# Arduino Mega Hardware Integration: Motor, PID, Kinematics, IMU (ros_lib + inHouse/lib/imu)

This document explains how to interface Arduino sketches with the motor control, PID, kinematics (from Moebius/Code to upload into Arduino Mega/ros_lib) and IMU (from inHouse/lib/imu). It focuses on how to instantiate classes, call functions, wire drivers, and sequence calls in loop() for a differential or mecanum drive robot based on Arduino Mega.

Contents
- Motor driver abstraction and usage
- PID controller usage for speed control
- Kinematics for mecanum/differential chassis
- IMU configuration and readout
- End-to-end integration examples

Directory map
- Motor: [motor/Motor.h](../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/Motor.h), [motor/Motor.cpp](../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/Motor.cpp), example: [motor/motor.ino](../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/motor.ino)
- PID: [pid/PID.h](../../Moebius/Code to upload into Arduino Mega/ros_lib/pid/PID.h), [pid/PID.cpp](../../Moebius/Code to upload into Arduino Mega/ros_lib/pid/PID.cpp), example: [pid/pid.ino](../../Moebius/Code to upload into Arduino Mega/ros_lib/pid/pid.ino)
- Kinematics: [kinematics/Kinematics.h](../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/Kinematics.h), [kinematics/Kinematics.cpp](../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/Kinematics.cpp), example: [kinematics/kinematics.ino](../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/kinematics.ino), docs: [kinematics/README.md](../../Moebius/Code to upload into Arduino Mega/ros_lib/kinematics/README.md)
- IMU (ROS-agnostic): [imu/](../lib/imu/), entrypoint config: [imu/imu_configuration.h](../lib/imu/imu_configuration.h)

Prerequisites
- Arduino IDE or PlatformIO targeting Arduino Mega 2560
- For IMU, I2C wired sensors (e.g., GY-85) and the Wire library enabled
- IMU data types are ROS-agnostic (ImuVector3f). Optional ROS conversion snippet is provided below.


Motor module
Purpose
Provides an abstraction to control DC motors with either L298 (1 PWM + 2 direction pins) or BTS7960 (2 PWM pins) drivers and compute wheel RPM from encoder ticks.

API surface (key symbols)
- Constructor for L298: [C++.Motor::Motor()](../lib/motor/Motor.cpp:4)
- Constructor for BTS7960: [C++.Motor::Motor()](../lib/motor/Motor.cpp:17)
- Update computed speed from encoder ticks: [C++.Motor::updateSpeed()](../lib/motor/Motor.cpp:28)
- Command the motor with signed PWM: [C++.Motor::spin()](../lib/motor/Motor.cpp:45)
- Latest computed RPM field: [C++.Motor::rpm](../lib/motor/Motor.h:9)
- Encoder ticks per revolution (static): [C++.Motor::counts_per_rev_](../lib/motor/Motor.h:10)

Pinning and driver notes
- L298: Use [C++.Motor::Motor()](../lib/motor/Motor.cpp:4) with parameters (pwm_pin, motor_pinA, motor_pinB). pwm_pin goes to ENA/ENB; motor_pinA/B go to IN1/IN2 or IN3/IN4. Direction is handled via digital writes, and speed via analogWrite on pwm_pin.
- BTS7960: Use [C++.Motor::Motor()](../lib/motor/Motor.cpp:17) with parameters (motor_pinA, motor_pinB), both must be PWM-capable. The library drives one side HIGH-PWM while the other is 0 depending on sign.
- PWM range: The code uses 8-bit range 0..255 in [C++.Motor::spin()](../lib/motor/Motor.cpp:45) and in kinematics conversion.

Encoders and RPM
- Set ticks per wheel revolution once at global scope, e.g., define [C++.Motor::counts_per_rev_](../lib/motor/Motor.h:10) to your encoder’s counts per full shaft revolution (accounting for gear ratio if the encoder is on the motor shaft).
- Call [C++.Motor::updateSpeed()](../lib/motor/Motor.cpp:28) periodically with a cumulative encoder tick count. It computes RPM from delta ticks and delta time using millis().
- First-call note: The first call initializes internal time/tick baselines; ignore its result or prime it once before control calculations.

Example: L298 one-motor open-loop

```cpp
#include "Motor.h"  // see [motor/Motor.h](../lib/motor/Motor.h)

// L298: ENA=5 (PWM), IN1=7, IN2=8
Motor m1(5, 7, 8); // uses [C++.Motor::Motor()](../lib/motor/Motor.cpp:4)

void setup() {}

void loop() {
  m1.spin(180);   // forward ~70% duty; see [C++.Motor::spin()](../lib/motor/Motor.cpp:45)
  delay(1000);
  m1.spin(-120);  // reverse ~47% duty
  delay(1000);
}
```

Example: Close the loop on wheel RPM using PID

```cpp
#include "Motor.h"
#include "PID.h"

// Encoder ISR should accumulate ticks into encoder_ticks
volatile long encoder_ticks = 0;

// Hardware: L298 or BTS7960 (choose constructor accordingly)
Motor m1(5, 7, 8);
int Motor::counts_per_rev_ = 600; // set to your encoder CPR

// PID output directly drives PWM; tune gains to your platform
PID wheel_pid(-255, 255, 0.5, 0.1, 0.01); // see [C++.PID::PID()](../lib/pid/PID.cpp:4)

void setup() {
  // attachInterrupt(...) to update encoder_ticks
}

void loop() {
  m1.updateSpeed(encoder_ticks); // [C++.Motor::updateSpeed()](../lib/motor/Motor.cpp:28)
  int target_rpm = 120;
  double pwm = wheel_pid.compute(target_rpm, m1.rpm); // [C++.PID::compute()](../lib/pid/PID.cpp:13)
  m1.spin((int)pwm);
  delay(10);
}
```


PID module
Purpose
Lightweight PID controller returning a bounded control effort for a given setpoint and measurement.

API surface
- Constructor: [C++.PID::PID()](../lib/pid/PID.cpp:4) with min/max output and Kp, Ki, Kd
- Compute control effort: [C++.PID::compute()](../lib/pid/PID.cpp:13)
- Update gains at runtime: [C++.PID::updateConstants()](../lib/pid/PID.cpp:34)

Behavior notes
- Integrator auto-resets when setpoint and error are both zero to avoid windup.
- Output is constrained to [min_val, max_val] provided at construction.

Example: position-to-PWM or speed-to-PWM control
See the snippet in the Motor section, or the minimal example in [pid/pid.ino](../lib/pid/pid.ino).


Kinematics module
Purpose
Convert chassis-level velocity commands (linear x/y and angular z) into per-wheel RPM or PWM for mecanum or 4WD differential drive, and perform the inverse using measured wheel RPMs.

Data structures
- Output container: [C++.Kinematics::output](../lib/kinematics/Kinematics.h:36)
- Velocity container: [C++.Kinematics::velocities](../lib/kinematics/Kinematics.h:43)

API surface
- Constructor: [C++.Kinematics::Kinematics()](../lib/kinematics/Kinematics.cpp:31)
- Forward kinematics to wheel RPM: [C++.Kinematics::getRPM()](../lib/kinematics/Kinematics.cpp:40)
- Convenience conversion to PWM: [C++.Kinematics::getPWM()](../lib/kinematics/Kinematics.cpp:72)
- Inverse kinematics from 4 wheel RPMs: [C++.Kinematics::getVelocities()](../lib/kinematics/Kinematics.cpp:93)
- Map RPM to 8-bit PWM: [C++.Kinematics::rpmToPWM()](../lib/kinematics/Kinematics.cpp:115)

Parameter conventions
- motor_max_rpm: maximum attainable wheel RPM (not motor free-run RPM if gear reduction is present).
- wheel_diameter: in meters.
- base_width: distance between left and right wheel centers, in meters. Keep this value consistent when using both forward and inverse kinematics.
- pwm_bits: code currently maps RPM to 0..255; treat as 8-bit PWM on Arduino Mega.

Example: chassis velocity to per-motor PWM and drive

```cpp
#include "Kinematics.h"
#include "Motor.h"

// Four motors, front-left m1, front-right m2, rear-left m3, rear-right m4
Motor m1(5, 7, 8);
Motor m2(6, 9, 10);
Motor m3(11, 22, 23);
Motor m4(12, 24, 25);

// Robot parameters: max 90 RPM at the wheel, 0.2 m wheel diameter, 0.5 m base width
Kinematics kin(90, 0.2, 0.5, 8); // [C++.Kinematics::Kinematics()](../lib/kinematics/Kinematics.cpp:31)

void loop() {
  float vx = 0.5;   // m/s forward
  float vy = 0.0;   // m/s strafe
  float wz = 0.3;   // rad/s CCW

  auto pwm = kin.getPWM(vx, vy, wz); // [C++.Kinematics::getPWM()](../lib/kinematics/Kinematics.cpp:72)

  m1.spin(pwm.motor1); // mapping motors: m1=front-left, m2=front-right, m3=rear-left, m4=rear-right
  m2.spin(pwm.motor2);
  m3.spin(pwm.motor3);
  m4.spin(pwm.motor4);

  delay(10);
}
```

Example: inverse kinematics from measured wheel RPMs

```cpp
Kinematics::output wheel_rpm;
// wheel_rpm.motor1..motor4 filled from encoders (signed RPM)
auto vel = kin.getVelocities(wheel_rpm.motor1, wheel_rpm.motor2, wheel_rpm.motor3, wheel_rpm.motor4); // [C++.Kinematics::getVelocities()](../lib/kinematics/Kinematics.cpp:93)
// vel.linear_x (m/s), vel.linear_y (m/s), vel.angular_z (rad/s)
```

Notes and pitfalls
- The PWM mapping currently assumes 8-bit analogWrite. If you change the MCU timer resolution, adapt values accordingly or modify [C++.Kinematics::rpmToPWM()](../lib/kinematics/Kinematics.cpp:115).
- Coordinate frame uses right-hand rule: +x forward, +y left (mecanum strafe), +z CCW.


IMU module
Purpose
Provide simple I2C IMU sensor support via selectable sensor sets (e.g., GY-85), exposing raw acceleration, rotation rate, and magnetic field readings.

Configuration
- Select your IMU board by editing [imu/imu_configuration.h](../lib/imu/imu_configuration.h:14). For example, GY-85 is enabled at [line 17](../lib/imu/imu_configuration.h:17).
- For Teensy, you may optionally enable i2c_t3; for Arduino Mega leave it commented to use Wire.
- Depending on board selection, the following sensor drivers are enabled through macros (ADXL345, ITG3205 or L3G4200D, HMC5883L).

Public functions and data
- Accelerometer: checkAccelerometer(), measureAcceleration(), raw_acceleration: ImuVector3f. See [accelerometer.h](../lib/imu/accelerometer.h).
- Gyroscope: checkGyroscope(), measureGyroscope() (backward-compatible wrappers: check_gyroscope(), measure_gyroscope()), raw_rotation: ImuVector3f. See [gyroscope.h](../lib/imu/gyroscope.h).
- Magnetometer: checkMagnetometer(), measureMagnetometer(), raw_magnetic_field: ImuVector3f. See [magnetometer.h](../lib/imu/magnetometer.h).

Usage pattern
```cpp
#include <Wire.h>
#include "imu/imu_configuration.h" // pulls in specific sensor headers based on macros

void setup() {
  Wire.begin();
  // Optionally verify presence
  if (!checkAccelerometer()) { /* handle error */ }
  if (!check_gyroscope())     { /* handle error */ }
  if (!checkMagnetometer())   { /* handle error */ }
}

void loop() {
  measureAcceleration();
  measure_gyroscope();
  measureMagnetometer();

  // raw_acceleration, raw_rotation, raw_magnetic_field now updated (ImuVector3f)
}
```

ROS integration note (optional)
- The IMU headers in inHouse/lib are ROS-agnostic and use ImuVector3f. If you need to publish over ROS, convert on the fly:
```cpp
// Example conversion to geometry_msgs::Vector3 (ROS 1/rosserial)
geometry_msgs::Vector3 toRos(const ImuVector3f& v) {
  geometry_msgs::Vector3 m;
  m.x = v.x; m.y = v.y; m.z = v.z;
  return m;
}
```


End-to-end integration sketch (4WD mecanum, closed-loop, no ROS)

High-level flow
- Read encoders and update each wheel’s RPM via [C++.Motor::updateSpeed()](../lib/motor/Motor.cpp:28)
- Compute desired per-wheel RPM from a chassis command using [C++.Kinematics::getRPM()](../lib/kinematics/Kinematics.cpp:40)
- For each wheel, PID on (target_rpm, measured_rpm) using [C++.PID::compute()](../lib/pid/PID.cpp:13) to produce PWM
- Drive wheels via [C++.Motor::spin()](../lib/motor/Motor.cpp:45)

Tips and gotchas
- Ensure all Motor pins used for PWM are capable of analogWrite on Arduino Mega (e.g., 2–13, 44–46).
- counts_per_rev_ must be set correctly; wrong value directly skews RPM and hence PID behavior.
- Kinematics assumes consistent base_width between forward and inverse calls; measure wheel center-to-center distance.
- The example [motor/motor.ino](../lib/motor/motor.ino) prints current_rpm but the class exposes [C++.Motor::rpm](../lib/motor/Motor.h:9); use rpm.
- If using ROS 1 (rosserial) or ROS 2 (micro-ROS), integrate the IMU and odometry publishing according to your middleware, using values from kinematics and IMU sections above.

Reference examples
- Motor open-loop: [motor_open_loop/motor_open_loop.ino](../examples/motor_open_loop/motor_open_loop.ino)
- Motor closed-loop (PID): [motor_closed_loop/motor_closed_loop.ino](../examples/motor_closed_loop/motor_closed_loop.ino)
- PID minimal: [pid_minimal/pid_minimal.ino](../examples/pid_minimal/pid_minimal.ino)
- Kinematics forward: [kinematics_forward/kinematics_forward.ino](../examples/kinematics_forward/kinematics_forward.ino)
- Kinematics inverse: [kinematics_inverse/kinematics_inverse.ino](../examples/kinematics_inverse/kinematics_inverse.ino)
- IMU readout: [imu_readout/imu_readout.ino](../examples/imu_readout/imu_readout.ino)