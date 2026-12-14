/* 两路 CAN 在同一任务中先读后写，避免中断打断 PID 反馈读取。 */
#include "motion_bus.h"
#include "motion_config.h"
#include "fdcan.h"
#include "chassis.h"
#include "leg.h"
#include "dt35_receive.h"

static uint8_t StartBus(FDCAN_HandleTypeDef *bus)
{
    if (HAL_FDCAN_ConfigGlobalFilter(bus, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) !=
        HAL_OK){
        return 0U;
    }
    return HAL_FDCAN_Start(bus) == HAL_OK;
}

uint8_t MotionBusInit(void)
{
    // 单传感器使用静态零初始化，跳过库中等待四台同时上线的阻塞复位。
    dt35_group.Handle = &hfdcan1;
    dt35_group.dt35_group[STEP_DT35_INDEX].offset_m = STEP_DT35_OFFSET_M;
    return StartBus(&hfdcan1) && StartBus(&hfdcan2);
}

static uint8_t PollBus(FDCAN_HandleTypeDef *bus)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    uint32_t id;
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(bus, FDCAN_RX_FIFO0);
    uint8_t ok = 1U;
    if (__HAL_FDCAN_GET_FLAG(bus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)){
        __HAL_FDCAN_CLEAR_FLAG(bus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        ok = 0U;
    }
    while (count--){
        if (HAL_FDCAN_GetRxMessage(bus, FDCAN_RX_FIFO0, &header, data) != HAL_OK){
            return 0U;
        }
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME){
            continue;
        }

        id = header.Identifier;
        if (bus == &hfdcan2){
            LegParseFeedback(id, data, (uint8_t)header.DataLength);
        }else if (id == 0x611U + STEP_DT35_INDEX && header.DataLength >= FDCAN_DLC_BYTES_2){
            DT35_ProcessData(&header, data, 0.0f);
        }else if (header.DataLength == FDCAN_DLC_BYTES_8){
            if (id == 0x201U || id == 0x202U){
                ChassisParseFeedback(id, data);
            }else{
                LegParseTravelFeedback(id, data);
            }
        }
    }
    return ok;
}

uint8_t MotionBusPoll(void)
{
    uint8_t first = PollBus(&hfdcan1);
    uint8_t second = PollBus(&hfdcan2);
    return first && second && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) >= 2U && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) >= 3U;
}

uint8_t MotionReadDistance(float *meters)
{
    dt35_t *sensor = &dt35_group.dt35_group[STEP_DT35_INDEX];
    if (HAL_GetTick() - sensor->time > STEP_DT35_TIMEOUT_MS){
        sensor->online = 0U;
    }
    *meters = sensor->distance;
    return sensor->online && sensor->data_raw != 0U && sensor->data_raw != 0xFFFFU && *meters >= STEP_DT35_MIN_M &&
           *meters <= STEP_DT35_MAX_M;
}
