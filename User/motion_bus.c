/* 三路 CAN 在同一任务中先读后写，避免中断打断 PID 反馈读取。 */
#include "motion_bus.h"
#include "motion_config.h"
#include "fdcan.h"
#include "chassis.h"
#include "leg.h"
#include "dt35_receive.h"

// Watch 中 [0] 为 CAN1，[1] 为 CAN2，[2] 为 CAN3。按实际收到的帧统计，不依赖电机解析。
typedef struct {
    uint32_t started, polls, rx, last_id, lost, read_fail;
    uint32_t rx_201_204, rx_205_206, j60_enable, j60_position;
    uint32_t tx_free, bus_off, tec, rec, last_error, hal_error;
    uint32_t activity, pending;
} CanDiag;

volatile CanDiag can_diag[3];
// 最近一次 J60 退出时的 CAN3 快照。reason 位：1 未启动，2 总线关闭，
// 4 发送空位不足，8 接收丢帧，16 读取失败。lost/read_fail 是累计值。
volatile struct {
    uint32_t reason;
    CanDiag diag;
} can3_fault;
static uint32_t can3_reason;
static uint8_t can3_ready;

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
    dt35_group.dt35_group[STEP_DT35_INDEX].offset_m = STEP_DT35_OFFSET_MM * 0.001f;
    can_diag[0].started = StartBus(&hfdcan1);
    can_diag[1].started = StartBus(&hfdcan2);
    can_diag[2].started = StartBus(&hfdcan3);
    return can_diag[0].started && can_diag[1].started && can_diag[2].started;
}

static uint8_t PollBus(FDCAN_HandleTypeDef *bus)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    uint32_t id;
    volatile CanDiag *diag = &can_diag[bus == &hfdcan1 ? 0 : (bus == &hfdcan2 ? 1 : 2)];
    diag->polls++;
    diag->hal_error = bus->ErrorCode;
    if (!diag->started){
        return 0U;
    }
    uint32_t psr = bus->Instance->PSR;
    diag->activity = (psr & FDCAN_PSR_ACT) >> FDCAN_PSR_ACT_Pos;
    diag->pending = bus->Instance->TXBRP;
    uint32_t ecr = bus->Instance->ECR;
    uint32_t lec = psr & FDCAN_PSR_LEC;
    if (lec && lec != 7U){
        diag->last_error = lec;
    }
    diag->bus_off = (psr & FDCAN_PSR_BO) != 0U;
    diag->tec = ecr & FDCAN_ECR_TEC;
    diag->rec = (ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos;
    diag->tx_free = HAL_FDCAN_GetTxFifoFreeLevel(bus);
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(bus, FDCAN_RX_FIFO0);
    uint8_t ok = 1U;
    if (__HAL_FDCAN_GET_FLAG(bus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)){
        __HAL_FDCAN_CLEAR_FLAG(bus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        diag->lost++;
        ok = 0U;
    }
    while (count--){
        if (HAL_FDCAN_GetRxMessage(bus, FDCAN_RX_FIFO0, &header, data) != HAL_OK){
            diag->read_fail++;
            return 0U;
        }
        diag->rx++;
        diag->last_id = header.Identifier;
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME){
            continue;
        }

        id = header.Identifier;
        if (id >= 0x201U && id <= 0x204U) diag->rx_201_204++;
        if (id == 0x205U || id == 0x206U) diag->rx_205_206++;
        if (bus == &hfdcan3){
            uint32_t addr = id & 0x1FU;
            if (addr >= 0x10U + LEG_J60_ID_BASE && addr < 0x10U + LEG_J60_ID_BASE + LEG_FRONT_JOINT_NUM){
                if ((id >> 5) == 2U) diag->j60_enable++;
                if ((id >> 5) == 4U) diag->j60_position++;
                LegParseJ60Feedback(id, data, (uint8_t)header.DataLength);
            }
        }else if (bus == &hfdcan2){
            LegParseLiftFeedback(id, data, (uint8_t)header.DataLength);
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
    return ok && !diag->bus_off;
}

uint8_t MotionBusPoll(void)
{
    uint8_t first = PollBus(&hfdcan1);
    uint8_t second = PollBus(&hfdcan2);
    volatile CanDiag *d = &can_diag[2];
    uint32_t lost = d->lost, failed = d->read_fail;
    can3_ready = PollBus(&hfdcan3) && d->tx_free >= 2U;
    can3_reason = !d->started ? 1U :
        ((d->bus_off ? 2U : 0U) | (d->tx_free < 2U ? 4U : 0U) |
         (d->lost != lost ? 8U : 0U) | (d->read_fail != failed ? 16U : 0U));
    return first && second && can_diag[0].tx_free >= 2U && can_diag[1].tx_free >= 1U && can3_ready;
}

uint8_t MotionBusJ60Ready(void)
{
    return can3_ready;
}

uint8_t MotionBusJ60Synced(void)
{
    return can_diag[2].started && !can_diag[2].bus_off && can_diag[2].activity != 0U;
}

uint8_t MotionBusJ60Empty(void)
{
    return !can_diag[2].pending && can_diag[2].tx_free == hfdcan3.Init.TxFifoQueueElmtsNbr;
}

void MotionBusCancelJ60(void)
{
    // CAN3 仅挂 J60。先撤销旧请求，再由调用方发送失能。
    uint32_t pending = hfdcan3.Instance->TXBRP;
    if (pending) HAL_FDCAN_AbortTxRequest(&hfdcan3, pending);
}

void MotionBusCaptureJ60Fault(void)
{
    can3_fault.diag = can_diag[2];
    can3_fault.reason = can3_reason;
}

// 退出手动调试时覆盖最后一帧电流。只表示已入队，不代表电调已收到。
uint8_t MotionBusZeroCurrents(void)
{
    FDCAN_TxHeaderTypeDef h = {0};
    uint8_t zero[8] = {0};
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.Identifier = 0x200U;
    uint8_t ok = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, zero) == HAL_OK;
    ok &= HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &h, zero) == HAL_OK;
    h.Identifier = 0x1FFU;
    ok &= HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, zero) == HAL_OK;
    return ok;
}

uint8_t MotionReadDistanceMm(float *distance_mm)
{
    dt35_t *sensor = &dt35_group.dt35_group[STEP_DT35_INDEX];
    if (HAL_GetTick() - sensor->time > STEP_DT35_TIMEOUT_MS){
        sensor->online = 0U;
    }
    *distance_mm = sensor->distance * 1000.0f;
    return sensor->online && sensor->data_raw != 0U && sensor->data_raw != 0xFFFFU && *distance_mm >= STEP_DT35_MIN_MM &&
           *distance_mm <= STEP_DT35_MAX_MM;
}
