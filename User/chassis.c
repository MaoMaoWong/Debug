/* 维护:王鸿旭,更新:2026.12.12 */
#include "chassis.h"
#include <math.h>

#include "main.h"
#include "motion_units.h"
#include "fdcan.h"
#include "fdcan_common.h"
#include "m3508_driver.h"

/* CAN1 底盘反馈 0x201、0x202。 */

#define CHASSIS_CAN_INDEX       0U          // 使用 M3508Group[0]
#define CHASSIS_MOTOR_ID1       1U          // 左侧 M3508 的 CAN ID
#define CHASSIS_MOTOR_ID2       2U          // 右侧 M3508 的 CAN ID
#define CHASSIS_CTRL_ID         CtrlID1TO4  // 控制帧 0x200

static float s_speed_rpm = 0.0f;

static int8_t s_motor_dir[CHASSIS_MOTOR_NUM] = CHASSIS_DIRS;

// 初始化时必须选择速度模式
static M3508CtrlTypeTypedef s_type[4] =
{
    M3508CtrlSpeed, M3508CtrlSpeed, M3508CtrlSpeed, M3508CtrlSpeed
};

// [0] 位置环，[1] 速度环
static PID_Loop_Parameter_Typedef s_cascade[4][2] =
{
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    }
};

static uint8_t s_fuzzy_enable[4][2] = { { 0U, 0U }, { 0U, 0U }, { 0U, 0U }, { 0U, 0U } };
static Fuzzy_ParameterTypedef s_fuzzy_param[4][2];
static PID_Loop_Parameter_Typedef s_parallel[4][2];
static MIT_Parameter_Typedef s_mit[4];

static float s_filter_alpha[4]  = { 0.2f, 0.2f, 0.2f, 0.2f };
static float s_pll_bandwidth[4] = { 100.0f, 100.0f, 100.0f, 100.0f };
static float s_pll_damping[4]   = { 0.707f, 0.707f, 0.707f, 0.707f };

void ChassisInit(void)
{
    M3508GroupInit(&M3508Group[CHASSIS_CAN_INDEX], &hfdcan1, CHASSIS_CTRL_ID,s_type, s_cascade, s_fuzzy_enable, s_fuzzy_param,s_filter_alpha, s_pll_bandwidth, s_pll_damping,s_parallel, s_mit);

    s_speed_rpm = 0.0f;
    ChassisSetSpeed(0.0f);
}

void ChassisSetSpeed(float speed_rpm)
{
    uint8_t i;

    const float max_rpm = (WheelRpm(CHASSIS_MAX_SPEED_MM_S, CHASSIS_WHEEL_RADIUS_MM) * CHASSIS_GEARRATIO);
    if (speed_rpm > max_rpm){
        speed_rpm = max_rpm;
    }else if (speed_rpm < -max_rpm){
        speed_rpm = -max_rpm;
    }

    s_speed_rpm = speed_rpm;

    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++){
        M3508GroupTypedef *group = &M3508Group[CHASSIS_CAN_INDEX];
        float rpm = s_speed_rpm * (float)s_motor_dir[i];
        M3508GroupSetSpeedTarget(group, (uint8_t)(CHASSIS_MOTOR_ID1 + i), rpm);
        // Inner PID adds this term before its existing current clamp.
        float ff = rpm * CHASSIS_FF_RAW_PER_RPM;
        group->Motor[i].Control.Pid.Inner.PID_Loop_Parameter.FeedForward =
            fmaxf(-CHASSIS_FF_MAX_RAW, fminf(CHASSIS_FF_MAX_RAW, ff));
    }
}

void ChassisSetOutputSpeed(float output_rpm)
{
    ChassisSetSpeed(output_rpm * CHASSIS_GEARRATIO);
}

// 2006 接管时只发 CAN1 底盘组零电流。当前周期不再调用 ChassisUpdate。
uint8_t ChassisCoast(void)
{
    ChassisSetSpeed(0.0f);
    for (uint8_t i = 0; i < CHASSIS_MOTOR_NUM; ++i){
        M3508Typedef *m = &M3508Group[CHASSIS_CAN_INDEX].Motor[i];
        PID_LoopTypedef *pid = &m->Control.Pid.Inner;
        pid->Integral = pid->Error0 = pid->Error1 = 0.0f;
        m->Control.CurrentOutput = 0;
    }
    FDCAN_TxHeaderTypeDef h = {0};
    uint8_t zero[8] = {0};
    h.Identifier = CHASSIS_CTRL_ID;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, zero) == HAL_OK;
}

void ChassisSetMotorDir(uint8_t index, int8_t dir)
{
    if (index >= CHASSIS_MOTOR_NUM){
        return;
    }

    if (dir >= 0){
        s_motor_dir[index] = 1;
    }else{
        s_motor_dir[index] = -1;
    }
}

void ChassisUpdate(float dt_s)
{
    (void)dt_s;

    M3508GroupUpdate(&M3508Group[CHASSIS_CAN_INDEX]);
}

void ChassisParseFeedback(uint32_t std_id, const uint8_t *rx_data)
{
    if (rx_data == NULL){
        return;
    }

    M3508GroupParseFeedback(&M3508Group[CHASSIS_CAN_INDEX], std_id, (uint8_t *)rx_data);
}

float ChassisGetSpeed(void)
{
    if (M3508Group[CHASSIS_CAN_INDEX].Motor[0].Feedback.Ack == 0U){
        return 0.0f;
    }

    return s_speed_rpm;
}

uint8_t ChassisIsOnline(void)
{
    return (uint8_t)(ChassisGetOfflineIndex() == CHASSIS_MOTOR_NUM);
}

uint8_t ChassisStopped(void)
{
    return ChassisWithinSpeed(TEST_STOP_MM_S);
}

uint8_t ChassisWithinSpeed(float limit_mm_s)
{
    if (!ChassisIsOnline()) return 0U;
    float limit = WheelRpm(limit_mm_s, CHASSIS_WHEEL_RADIUS_MM) * CHASSIS_GEARRATIO;
    for (uint8_t i = 0; i < CHASSIS_MOTOR_NUM; ++i){
        float speed = M3508Group[CHASSIS_CAN_INDEX].Motor[i].Feedback.SpeedRaw;
        if (speed > limit || speed < -limit) return 0U;
    }
    return 1U;
}

uint8_t ChassisGetOfflineIndex(void)
{
    uint8_t i;

    for (i = 0U; i < CHASSIS_MOTOR_NUM; i++){
        const M3508FeedbackTypedef *fb = &M3508Group[CHASSIS_CAN_INDEX].Motor[i].Feedback;
        if (!fb->Ack || HAL_GetTick() - fb->LastUpdateMs > STEP_MOTOR_TIMEOUT_MS ||
            fb->Temperature >= STEP_M3508_TEMP_LIMIT_C){
            return i;
        }
    }

    return CHASSIS_MOTOR_NUM;
}
