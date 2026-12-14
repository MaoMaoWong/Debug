#ifndef MOTION_BUS_H
#define MOTION_BUS_H
#include <stdint.h>
uint8_t MotionBusInit(void);
uint8_t MotionBusPoll(void);
uint8_t MotionReadDistance(float *meters);
#endif
