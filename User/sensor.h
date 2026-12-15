/* sensor_gate 和接口索引按 PGT1 至 PGT4 编号，车身顺序见 SENSOR_GATE_FRONT_TO_REAR。 */
#ifndef __SENSOR_H__
#define __SENSOR_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include "main.h"

#define SENSOR_GATE_NUM           4U      // 光电门数量
#include "motion_config.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t use_exti; // 1 启用中断，0 轮询
} PhotoGate_Pin_TypeDef;

typedef struct
{
    uint8_t blocked;                // 消抖后遮挡
    uint8_t raw_blocked;            // 原始遮挡
    uint8_t enter_flag;             // 待处理遮挡事件
    volatile uint32_t isr_edge_cnt; // 原始边沿数
    uint32_t enter_cnt;             // 遮挡次数
    uint32_t exit_cnt;              // 恢复通光次数
    float blocked_time_s;           // 连续遮挡时间（s）
    float idle_time_s;              // 状态持续时间（s）
    uint8_t raw_level_last;         // 上次原始电平
    float raw_stable_s;             // 电平稳定时间（s）
} PhotoGate_TypeDef;

extern PhotoGate_TypeDef sensor_gate[SENSOR_GATE_NUM];

// GPIO 初始化后调用
void SensorInit(void);

// 1 kHz 采样消抖
void SensorUpdate(float dt_s);

// 中断仅统计边沿
void PhotoGateIsr(uint16_t gpio_pin);

uint8_t PhotoGateIsBlocked(uint8_t index);

// 读取并清除遮挡事件
uint8_t PhotoGateTakeEnter(uint8_t index);

float PhotoGateGetBlockedTime(uint8_t index);

void PhotoGateClearCount(uint8_t index);

#ifdef __cplusplus
}
#endif

#endif
