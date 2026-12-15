#ifndef MOTION_BUS_H
#define MOTION_BUS_H
#include <stdint.h>
uint8_t MotionBusInit(void);
uint8_t MotionBusPoll(void);
uint8_t MotionBusJ60Ready(void);
uint8_t MotionBusJ60Synced(void);
uint8_t MotionBusJ60Empty(void);
void MotionBusTrackJ60(void);
void MotionBusCancelJ60(void);
void MotionBusCaptureJ60Fault(void);
uint8_t MotionBusZeroCurrents(void);
uint8_t MotionReadDistanceMm(float *distance_mm);
#endif
