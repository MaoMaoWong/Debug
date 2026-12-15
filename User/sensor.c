/* 维护:王鸿旭,更新:2026.12.12 */
#include "sensor.h"
#include <string.h>

/* EL3H7 输出有硬件下拉，GPIO 无需上下拉。遮挡极性由 SENSOR_GATE_ACTIVE_LEVEL 设置。 */
static const PhotoGate_Pin_TypeDef s_gate_pin[SENSOR_GATE_NUM] =
{
    { PE4_PGT1_GPIO_Port,  PE4_PGT1_Pin,  1U },
    { PC13_PGT2_GPIO_Port, PC13_PGT2_Pin, 1U },
    { PF1_PGT3_GPIO_Port,  PF1_PGT3_Pin,  1U },
    { PA2_PGT4_GPIO_Port,  PA2_PGT4_Pin,  1U }
};

PhotoGate_TypeDef sensor_gate[SENSOR_GATE_NUM];

static uint8_t PhotoGateReadLevel(uint8_t index)
{
    return (HAL_GPIO_ReadPin(s_gate_pin[index].port, s_gate_pin[index].pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static uint8_t PhotoGateLevelToBlocked(uint8_t level)
{
    return (level == SENSOR_GATE_ACTIVE_LEVEL) ? 1U : 0U;
}

void SensorInit(void)
{
    uint8_t i;

    memset(sensor_gate, 0, sizeof(sensor_gate));

    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        // 首次采样不产生遮挡事件
        sensor_gate[i].raw_level_last = PhotoGateReadLevel(i);
        sensor_gate[i].raw_blocked = PhotoGateLevelToBlocked(sensor_gate[i].raw_level_last);
        sensor_gate[i].blocked = sensor_gate[i].raw_blocked;

        if (s_gate_pin[i].use_exti != 0U){
            __HAL_GPIO_EXTI_CLEAR_IT(s_gate_pin[i].pin);
        }
    }
}

void PhotoGateIsr(uint16_t gpio_pin)
{
    uint8_t i;

    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        if (s_gate_pin[i].use_exti == 0U){
            continue;
        }

        if (s_gate_pin[i].pin != gpio_pin){
            continue;
        }

        sensor_gate[i].isr_edge_cnt++;
        break;
    }
}

void SensorUpdate(float dt_s)
{
    uint8_t i;
    uint8_t level;
    uint8_t raw_blocked;

    if (dt_s <= 0.0f){
        return;
    }

    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        sensor_gate[i].idle_time_s += dt_s;
        if (sensor_gate[i].blocked != 0U){
            sensor_gate[i].blocked_time_s += dt_s;
        }

        level = PhotoGateReadLevel(i);
        raw_blocked = PhotoGateLevelToBlocked(level);

        if (level != sensor_gate[i].raw_level_last){
            sensor_gate[i].raw_level_last = level;
            sensor_gate[i].raw_stable_s = 0.0f;
        }else{
            sensor_gate[i].raw_stable_s += dt_s;
        }

        sensor_gate[i].raw_blocked = raw_blocked;

        if ((raw_blocked == sensor_gate[i].blocked) || (sensor_gate[i].raw_stable_s < SENSOR_GATE_DEBOUNCE_S)){
            continue;
        }

        sensor_gate[i].blocked = raw_blocked;
        sensor_gate[i].idle_time_s = 0.0f;
        sensor_gate[i].blocked_time_s = 0.0f;

        if (raw_blocked != 0U){
            sensor_gate[i].enter_cnt++;
            sensor_gate[i].enter_flag = 1U;
        }else{
            sensor_gate[i].exit_cnt++;
        }
    }
}

uint8_t PhotoGateIsBlocked(uint8_t index)
{
    if (index >= SENSOR_GATE_NUM){
        return 0U;
    }

    return sensor_gate[index].blocked;
}

uint8_t PhotoGateTakeEnter(uint8_t index)
{
    if (index >= SENSOR_GATE_NUM){
        return 0U;
    }

    if (sensor_gate[index].enter_flag == 0U){
        return 0U;
    }

    sensor_gate[index].enter_flag = 0U;
    return 1U;
}

float PhotoGateGetBlockedTime(uint8_t index)
{
    if (index >= SENSOR_GATE_NUM){
        return 0.0f;
    }

    return sensor_gate[index].blocked_time_s;
}

void PhotoGateClearCount(uint8_t index)
{
    if (index >= SENSOR_GATE_NUM){
        return;
    }

    sensor_gate[index].enter_flag = 0U;
    sensor_gate[index].enter_cnt = 0U;
    sensor_gate[index].exit_cnt = 0U;
    sensor_gate[index].isr_edge_cnt = 0U;
    sensor_gate[index].blocked_time_s = 0.0f;
    sensor_gate[index].idle_time_s = 0.0f;
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    PhotoGateIsr(pin);
}
