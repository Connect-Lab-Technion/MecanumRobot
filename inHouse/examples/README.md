# Arduino Example Sketches (aligned with docs/hardware.md)

This directory contains minimal Arduino sketches that exercise the major functions of the libraries described in [hardware.md](../docs/hardware.md). Each sketch prints to Serial so you can verify behavior quickly.

Examples
- Motor
  - Open-loop PWM drive: [motor_open_loop/motor_open_loop.ino](motor_open_loop/motor_open_loop.ino)
  - Closed-loop RPM with PID: [motor_closed_loop/motor_closed_loop.ino](motor_closed_loop/motor_closed_loop.ino)
- PID
  - Minimal compute demo: [pid_minimal/pid_minimal.ino](pid_minimal/pid_minimal.ino)
- Kinematics
  - Forward (vx, vy, wz -> wheel RPM/PWM): [kinematics_forward/kinematics_forward.ino](kinematics_forward/kinematics_forward.ino)
  - Inverse (wheel RPMs -> vx, vy, wz): [kinematics_inverse/kinematics_inverse.ino](kinematics_inverse/kinematics_inverse.ino)
- IMU
  - Raw readout (accel/gyro/mag): [imu_readout/imu_readout.ino](imu_readout/imu_readout.ino)

Build notes
- Use Arduino IDE or PlatformIO to compile/upload. The VSCode C/C++ extension may show include squiggles for Arduino headers; that does not affect Arduino builds.
- Board: Arduino Mega 2560 (or your target).
- Serial monitor: 115200 baud (unless the sketch says otherwise).

Library include paths
- Motor, PID, Kinematics are located under:
  Moebius/Code to upload into Arduino Mega/ros_lib/...
- Sketches include these headers using relative paths (e.g., "../../../Moebius/Code to upload into Arduino Mega/ros_lib/motor/Motor.h"). This works in Arduino IDE/PlatformIO when opened from the repository root. If you prefer global libraries:
  1) Copy the "ros_lib" subfolders into your Arduino libraries folder (e.g., ~/Arduino/libraries/ros_lib/*), and
  2) Change includes to angle-bracket form, for example: #include <Motor.h>

Hardware wiring hints
- Motor/L298:
  - ENA/ENB = Arduino PWM pin (e.g., D5), IN1/IN2 (or IN3/IN4) = direction pins (e.g., D7, D8).
  - For BTS7960, both input pins must be PWM-capable.
- Encoders:
  - Use interrupt-capable pins (e.g., D2 on Mega) for Channel A. Channel B can be any digital pin.
  - Set Motor::counts_per_rev_ to your wheel CPR (with gear ratio).
- IMU:
  - Include Wire.h and call Wire.begin() in setup().
  - Select board in [imu_configuration.h](../lib/imu/imu_configuration.h) (e.g., GY85).
  - The IMU headers in inHouse/lib are ROS-agnostic and expose ImuVector3f for raw values.

Troubleshooting
- If you see "cannot open source file Arduino.h" in VSCode:
  - Ignore squiggles; use Arduino IDE or configure VSCode C/C++ includePath for Arduino cores.
- If includes fail due to spaces in the ros_lib path:
  - Use the provided relative includes as-is in Arduino IDE, or install ros_lib into the Arduino libraries folder and switch to <...> includes.