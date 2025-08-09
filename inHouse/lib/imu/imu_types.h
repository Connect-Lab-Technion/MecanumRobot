#ifndef _IMU_TYPES_H_
#define _IMU_TYPES_H_

#include <stdint.h>

// Provide Arduino-like byte type when not compiling under Arduino
#if !defined(ARDUINO) && !defined(byte)
using byte = unsigned char;
#endif

struct ImuVector3f
{
  float x;
  float y;
  float z;
};

#endif  // _IMU_TYPES_H_