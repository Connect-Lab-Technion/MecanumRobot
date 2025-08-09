#ifndef _GYROSCOPE_H_
#define _GYROSCOPE_H_
#include <stdint.h>
#ifndef byte
using byte = unsigned char;
#endif
#include "imu_types.h"

uint8_t gyro_reads = 0;
byte gyro_buffer[6];

bool check_gyroscope();

ImuVector3f raw_rotation;
bool checkGyroscope();
void measureGyroscope();
// Backward-compatible inline wrappers
inline bool check_gyroscope() { return checkGyroscope(); }
inline void measure_gyroscope() { measureGyroscope(); }

#if defined(ITG3205)
  #include "gyroscope_ITG3205.h"
#elif defined(L3G4200D)
  #include "gyroscope_L3G4200D.h"
#endif

#endif  // _GYROSCOPE_H_

