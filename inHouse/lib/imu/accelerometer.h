#ifndef _ACCELEROMETER_H_
#define _ACCELEROMETER_H_
#include <stdint.h>
#ifndef byte
using byte = unsigned char;
#endif
#include "imu_types.h"

uint8_t acc_reads = 0;
byte acc_buffer[6];

bool checkAccelerometer();

void measureAcceleration();
ImuVector3f raw_acceleration;

#if defined(ADXL345)
  #include "accelerometer_ADXL345.h"
#endif

#endif  // _ACCELEROMETER_H_
