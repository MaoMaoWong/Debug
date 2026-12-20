/* 四腿上电全收回，M3508 首帧建立零点。 */
#ifndef __LEG_H__
#define __LEG_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

#define LEG_LIFT_NUM        4U
#define LEG_FRONT_JOINT_NUM 2U
#define LEG_TRAVEL_NUM      2U

#include "motion_config.h"

#define LEG_LEFT_FRONT      0U
#define LEG_RIGHT_FRONT     1U
#define LEG_LEFT_REAR       2U
#define LEG_RIGHT_REAR      3U

void LegInit(void);
uint8_t LegSampleLiftZero(void);
uint8_t LegEnableJoints(void);
uint8_t LegJ60EnableState(void);
uint8_t LegJ60Still(void);
uint8_t LegSampleBootZero(void);
uint8_t LegPollJ60Calibration(float dt_s, uint8_t hold, uint8_t capture, uint8_t tracking);
void LegDisableJoints(void);
void LegCaptureJ60Fault(void);
void LegCaptureLiftFault(void);

// 周期 1 ms
void LegUpdate(float dt_s);
void LegSupportUpdate(float dt_s);

/* CAN1 仅传入后轮反馈，CAN2 升降，CAN2 关节 */
void LegParseTravelFeedback(uint32_t id, const uint8_t *data);
void LegParseLiftFeedback(uint32_t id, const uint8_t *data, uint8_t len);
void LegParseJ60Feedback(uint32_t id, const uint8_t *data, uint8_t len);

// 升降目标与反馈均为齿条位移（mm）
void LegSetLiftMm(uint8_t leg, float lift_mm);
void LegSetLiftMmWithFF(uint8_t leg, float lift_mm, float speed_ff_gain);
float LegGetLiftMm(uint8_t leg);
void LegHold(void);

// 相对机械零位的角度 rad，前馈力矩 N·m
void LegRequestJointUpdate(void);
void LegSetJointTrajectory(uint8_t leg, float position_rad, float velocity_rad_s);
void LegSetAvoidTrajectory(uint8_t leg, float position_rad, float velocity_rad_s);
void LegSetJointVelocityFF(uint8_t leg, float position_rad, float velocity_ff_rad_s);
void LegSetFrontJoint(uint8_t leg, float position_rad, float torque_ff);

float LegGetFrontJointAngle(uint8_t leg);

uint8_t LegIsFrontJointOnline(uint8_t leg);

// 后轮输出轴 rpm，正向前，0 制动
void LegSetTravelSpeed(float output_rpm);
float LegTravelSpeedMmS(uint8_t wheel); // 左0右1，向前为正

void LegStopTravel(void);
void LegCoastTravel(void); // 零电流随动

uint8_t LegIsTravelOnline(void);
uint8_t LegTravelStopped(void);

// 首个离线设备，0~3 升降，4~5 J60，6~7 后轮，0xFF 全在线
uint8_t LegGetOfflineCode(void);

#ifdef __cplusplus
}
#endif

#endif
