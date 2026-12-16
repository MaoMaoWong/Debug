/* 维护:王鸿旭,更新:2026.12.12 */
#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include "motion_config.h"

#define CHASSIS_MOTOR_NUM       2U
// 电机轴 rpm，正向前
void ChassisSetSpeed(float speed_rpm);

// 轮轴 rpm，内部换算减速比
void ChassisSetOutputSpeed(float output_rpm);
uint8_t ChassisCoast(void);

// 反装侧设为 -1
void ChassisSetMotorDir(uint8_t index, int8_t dir);

void ChassisInit(void);

// 周期 1 ms
void ChassisUpdate(float dt_s);

void ChassisParseFeedback(uint32_t std_id, const uint8_t *rx_data);

float ChassisGetSpeed(void);

uint8_t ChassisIsOnline(void);
uint8_t ChassisStopped(void);
uint8_t ChassisWithinSpeed(float limit_mm_s);

// 全部在线返回 CHASSIS_MOTOR_NUM
uint8_t ChassisGetOfflineIndex(void);

#ifdef __cplusplus
}
#endif

#endif
