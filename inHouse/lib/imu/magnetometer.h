#ifndef _MAGNETOMETER_H_
#define _MAGNETOMETER_H_
#include <stdint.h>
#ifndef byte
using byte = unsigned char;
#endif
#include "imu_types.h"

uint8_t mag_reads = 0;
byte mag_buffer[6];

bool checkMagnetometer();
void measureMagnetometer();
ImuVector3f raw_magnetic_field;

#if defined(HMC5883L)
  #include "magnetometer_HMC5883L.h"
#endif

#endif  // _MAGNETOMETER_H_
