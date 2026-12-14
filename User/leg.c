/* CAN1 后轮 M2006 ID5/6，CAN2 升降 M3508 ID1~4、J60 ID1/2。 */
#include "leg.h"

#include "main.h"
#include "fdcan.h"
#include "fdcan_common.h"
#include "m3508_driver.h"
#include "m2006_driver.h"
#include "j60_driver.h"

#define LEG_LIFT_CAN_INDEX      1U          // 使用 M3508Group[1]
#define LEG_LIFT_CTRL_ID        CtrlID1TO4  // 升降 3508 控制帧 0x200
#define LEG_LIFT_ID_BASE        1U          // 升降电机 CAN ID 从 1 开始

#define LEG_TRAVEL_CAN_HANDLE   hfdcan1     // M2006 挂 CAN1
#define LEG_TRAVEL_ID_BASE      5U          // M2006 CAN ID 从 5 开始

#define LEG_J60_CAN_HANDLE      hfdcan2     // J60 挂 CAN2
#define LEG_J60_ID_BASE         1U          // J60 CAN ID 从 1 开始

#define LEG_RAD2DEG             57.295779513f
#define LEG_DEG2RAD             0.017453293f

static const int8_t s_lift_dir[LEG_LIFT_NUM] = LEG_LIFT_DIRS;
static const int8_t s_travel_dir[LEG_TRAVEL_NUM] = LEG_TRAVEL_DIRS;
static float s_joint_dt;
static uint32_t s_joint_ms[LEG_FRONT_JOINT_NUM];

static M3508CtrlTypeTypedef s_lift_type[4] =
{
    M3508CtrlPosition, M3508CtrlPosition, M3508CtrlPosition, M3508CtrlPosition
};

// [0] 位置环，[1] 速度环
static PID_Loop_Parameter_Typedef s_lift_cascade[4][2] =
{
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f,
          .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f,
          .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f,
          .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f,
          .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f,
          .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f,
          .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 1200.0f, .Ki = 1.0f, .Kd = 1200.0f, .MaxOut = 7000.0f,
          .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 15.0f, .Ki = 0.15f, .Kd = 45.0f, .MaxOut = 16384.0f,
          .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    }
};

static uint8_t s_lift_fuzzy_enable[4][2] = { { 0U, 0U }, { 0U, 0U }, { 0U, 0U }, { 0U, 0U } };
static Fuzzy_ParameterTypedef s_lift_fuzzy_param[4][2];
static PID_Loop_Parameter_Typedef s_lift_parallel[4][2];
static MIT_Parameter_Typedef s_lift_mit[4];

static float s_lift_filter_alpha[4]  = { 0.2f, 0.2f, 0.2f, 0.2f };
static float s_lift_pll_bandwidth[4] = { 100.0f, 100.0f, 100.0f, 100.0f };
static float s_lift_pll_damping[4]   = { 0.707f, 0.707f, 0.707f, 0.707f };

static PID_Loop_Parameter_Typedef s_travel_pid[2] =
{
    { .Kp = 10.0f, .Ki = 0.0f, .Kd = 40.0f, .MaxOut = 200.0f,
      .MaxIOut = 20.0f, .IntegralThreshold = 20.0f },
    { .Kp = 100.0f, .Ki = 0.15f, .Kd = 0.0f, .MaxOut = 9000.0f,
      .MaxIOut = 4000.0f, .IntegralThreshold = 10.0f }
};

static J60Motor_TypeDef s_j60[LEG_FRONT_JOINT_NUM];

static void LegJ60CanSend(void *user, uint16_t standard_id,
                          const uint8_t *data, uint8_t length)
{
    FDCAN_SendMessageTypedef Message = { 0 };

    if (user == NULL)
    {
        return;
    }

    Message.FDCAN_Handle  = (FDCAN_HandleTypeDef *)user;
    Message.MessageIDType = FDCAN_STANDARD_ID;
    Message.MessageID     = standard_id;
    Message.Data          = (uint8_t *)data;
    Message.DataLength    = length;

    FDCANSendMessage(Message);
}

// 输出轴角度(度) -> 电机轴角度(rad)
static float LegLiftTargetToMotorRad(uint8_t leg, float output_deg)
{
    float motor_rad;

    motor_rad = output_deg * LEG_DEG2RAD * LEG_GEARRATIO;

    return (float)s_lift_dir[leg] * motor_rad;
}

// 电机轴角度(rad) -> 输出轴角度(度)
static float LegLiftMotorRadToTarget(uint8_t leg, float motor_rad)
{
    return (float)s_lift_dir[leg] * motor_rad * LEG_RAD2DEG / LEG_GEARRATIO;
}

void LegInit(void)
{
    uint8_t i;

    M3508GroupInit(&M3508Group[LEG_LIFT_CAN_INDEX], &hfdcan2, LEG_LIFT_CTRL_ID,
                   s_lift_type, s_lift_cascade, s_lift_fuzzy_enable, s_lift_fuzzy_param,
                   s_lift_filter_alpha, s_lift_pll_bandwidth, s_lift_pll_damping,
                   s_lift_parallel, s_lift_mit);

    for (i = 0U; i < LEG_TRAVEL_NUM; i++)
    {
        M2006Init(&LEG_TRAVEL_CAN_HANDLE, (uint8_t)(LEG_TRAVEL_ID_BASE + i),
                  M2006CtrlSpeed, s_travel_pid);
    }

    LegStopTravel();

    for (i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
        s_j60[i].id = LEG_J60_ID_BASE + i;
}

void LegEnableJoints(void)
{
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
        J60MotorInit(&s_j60[i], (uint8_t)(LEG_J60_ID_BASE + i),
                     LegJ60CanSend, &LEG_J60_CAN_HANDLE);
}

void LegUpdate(float dt_s)
{
    M3508GroupUpdate(&M3508Group[LEG_LIFT_CAN_INDEX]);
    M2006Update();

    // 降低关节发帧频率，减轻 CAN2 负载
    s_joint_dt += dt_s;
    if (s_joint_dt >= STEP_JOINT_PERIOD_MS * 0.001f)
    {
        for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
            J60MotorUpdate(&s_j60[i], s_joint_dt);
        s_joint_dt = 0.0f;
    }
}

void LegParseTravelFeedback(uint32_t id, const uint8_t *data)
{
    if (id >= 0x200U + LEG_TRAVEL_ID_BASE &&
        id < 0x200U + LEG_TRAVEL_ID_BASE + LEG_TRAVEL_NUM)
        M2006ParseFeedback(id, data);
}

void LegParseFeedback(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (data == NULL) return;
    if (id >= 0x201U && id <= 0x204U && len == 8U)
    {
        M3508GroupParseFeedback(&M3508Group[LEG_LIFT_CAN_INDEX], id, (uint8_t *)data);
        return;
    }
    // J60 命令 2 为使能响应，4 为位置反馈
    if (!((id >> 5 == 2U && len >= 1U) || (id >> 5 == 4U && len == 8U))) return;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
        if (J60MotorParseFeedback(&s_j60[i], id, data) && (id >> 5) == 4U)
            s_joint_ms[i] = HAL_GetTick();
}

void LegSetLiftTarget(uint8_t leg, float output_deg)
{
    if (leg >= LEG_LIFT_NUM)
    {
        return;
    }

    if (output_deg > LEG_LIFT_MAX_DEG)
    {
        output_deg = LEG_LIFT_MAX_DEG;
    }
    else if (output_deg < LEG_LIFT_MIN_DEG)
    {
        output_deg = LEG_LIFT_MIN_DEG;
    }

    M3508GroupSetPositionTarget(&M3508Group[LEG_LIFT_CAN_INDEX],
                                (uint8_t)(LEG_LIFT_ID_BASE + leg),
                                LegLiftTargetToMotorRad(leg, output_deg));
}

float LegGetLiftAngle(uint8_t leg)
{
    if (leg >= LEG_LIFT_NUM)
    {
        return 0.0f;
    }

    return LegLiftMotorRadToTarget(leg, M3508Group[LEG_LIFT_CAN_INDEX].Motor[leg].Feedback.Angle);
}

// 锁存一次，防止保持目标漂移
void LegHold(void)
{
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i)
    {
        M3508Typedef *m = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i];
        m->Control.PositionTarget = m->Feedback.Angle;
    }
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
        if (s_j60[i].feedback.update_cnt)
            LegSetFrontJoint(i, LegGetFrontJointAngle(i), 0.0f);
}

void LegSetFrontJoint(uint8_t leg, float position_rad, float torque_ff)
{
    if (leg >= LEG_FRONT_JOINT_NUM)
    {
        return;
    }

    J60MotorSetForcePosition(&s_j60[leg], position_rad, torque_ff);
}

float LegGetFrontJointAngle(uint8_t leg)
{
    if (leg >= LEG_FRONT_JOINT_NUM)
    {
        return 0.0f;
    }

    return s_j60[leg].feedback.position;
}

uint8_t LegIsFrontJointOnline(uint8_t leg)
{
    if (leg >= LEG_FRONT_JOINT_NUM)
    {
        return 0U;
    }

    return s_j60[leg].feedback.ack && s_j60[leg].feedback.enable_result != 2U &&
           HAL_GetTick() - s_joint_ms[leg] <= STEP_MOTOR_TIMEOUT_MS;
}

void LegSetTravelSpeed(float output_rpm)
{
    uint8_t i;

    if (output_rpm > LEG_TRAVEL_MAX_RPM)
    {
        output_rpm = LEG_TRAVEL_MAX_RPM;
    }
    else if (output_rpm < -LEG_TRAVEL_MAX_RPM)
    {
        output_rpm = -LEG_TRAVEL_MAX_RPM;
    }

    for (i = 0U; i < LEG_TRAVEL_NUM; ++i)
    {
        uint8_t id = LEG_TRAVEL_ID_BASE + i;
        if (M2006Motor[id].Control.Type != M2006CtrlSpeed)
        {
            // 退出随动时清除积分
            PID_LoopTypedef *pid = &M2006Motor[id].Control.Pid.Inner;
            pid->Integral = pid->Error0 = pid->Error1 = 0.0f;
            M2006Motor[id].Control.Type = M2006CtrlSpeed;
        }
        M2006SetSpeedTarget(id, output_rpm * (float)s_travel_dir[i]);
    }
}

void LegCoastTravel(void)
{
    for (uint8_t i = 0; i < LEG_TRAVEL_NUM; ++i)
    {
        uint8_t id = LEG_TRAVEL_ID_BASE + i;
        M2006Motor[id].Control.Type = M2006CtrlCurrent;
        M2006SetCurrentTarget(id, 0.0f);
    }
}

void LegStopTravel(void)
{
    LegSetTravelSpeed(0.0f);
}

uint8_t LegIsTravelOnline(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_TRAVEL_NUM; i++)
    {
        if (!M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.Ack ||
            HAL_GetTick() - M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.LastUpdateMs > STEP_MOTOR_TIMEOUT_MS)
        {
            return 0U;
        }
    }

    return 1U;
}

uint8_t LegGetOfflineCode(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_LIFT_NUM; i++)
    {
        const M3508FeedbackTypedef *fb = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i].Feedback;
        if (!fb->Ack || HAL_GetTick() - fb->LastUpdateMs > STEP_MOTOR_TIMEOUT_MS ||
            fb->Temperature >= STEP_M3508_TEMP_LIMIT_C)
        {
            return i;
        }
    }

    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++)
    {
        if (!LegIsFrontJointOnline(i))
        {
            return (uint8_t)(LEG_LIFT_NUM + i);
        }
    }

    for (i = 0U; i < LEG_TRAVEL_NUM; i++)
    {
        if (!M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.Ack ||
            HAL_GetTick() - M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.LastUpdateMs > STEP_MOTOR_TIMEOUT_MS)
        {
            return (uint8_t)(LEG_LIFT_NUM + LEG_FRONT_JOINT_NUM + i);
        }
    }

    return 0xFFU;
}
