#ifndef MOTION_H
#define MOTION_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTION_IDLE,
    MOTION_S1_APPROACH,
    MOTION_S2_VERTICAL,
    MOTION_S2_LIFT,
    MOTION_S3_FRONT_TUCK,
    MOTION_S4_CLIMB,
    MOTION_S5_REAR_TUCK,
    MOTION_S6_SETTLE,
    MOTION_FINISH_CHECK,
    MOTION_DONE,
    MOTION_FAULT
} MotionState_t;

typedef enum {
    MOTION_FAULT_NONE, MOTION_FAULT_DT35, MOTION_FAULT_CHASSIS,
    MOTION_FAULT_LEG, MOTION_FAULT_TIMEOUT, MOTION_FAULT_GATE,
    MOTION_FAULT_CONFIG, MOTION_FAULT_CAN, MOTION_FAULT_START_POSE,
    MOTION_FAULT_TIMING
} MotionFault_t;

/* 在 1 kHz 任务中初始化一次并周期更新。启动和中止请求在下一周期处理。 */
void MotionInit(void);
void MotionUpdate(float dt_s);
void MotionStart(void);  // 仅在 IDLE 且四腿已收回时允许启动
void MotionAbort(void);  // 停车并锁存当前姿态，返回 IDLE
MotionState_t MotionGetState(void);
const char *MotionGetStateName(MotionState_t state);
uint8_t MotionIsDone(void);
uint8_t MotionGetFaultCode(void);
uint8_t MotionGetLegWarnMask(void); // bit0~3 对应未稳定收回的腿
#ifdef __cplusplus
}
#endif
#endif
