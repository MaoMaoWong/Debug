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
void LegEnableJoints(void);

// 周期 1 ms
void LegUpdate(float dt_s);

/* CAN1 仅传入后轮反馈，CAN2 仅传入升降与关节反馈 */
void LegParseTravelFeedback(uint32_t id, const uint8_t *data);
void LegParseFeedback(uint32_t id, const uint8_t *data, uint8_t len);

// 升降目标与反馈均为输出轴弧度（rad）
void LegSetLiftTarget(uint8_t leg, float output_rad);
float LegGetLiftAngle(uint8_t leg);
void LegHold(void);

// 位置 ±40 rad，前馈力矩 N·m
void LegSetFrontJoint(uint8_t leg, float position_rad, float torque_ff);

float LegGetFrontJointAngle(uint8_t leg);

uint8_t LegIsFrontJointOnline(uint8_t leg);

// 后轮输出轴 rpm，正向前，0 制动
void LegSetTravelSpeed(float output_rpm);

void LegStopTravel(void);
void LegCoastTravel(void); // 零电流随动

uint8_t LegIsTravelOnline(void);

// 首个离线设备，0~3 升降，4~5 J60，6~7 后轮，0xFF 全在线
uint8_t LegGetOfflineCode(void);

#ifdef __cplusplus
}
#endif

#endif
