/* CAN1 后轮 M2006 ID5/6，CAN2 升降 M3508 ID1~4，CAN2 J60 ID3/4。 */
#include "leg.h"

#include "main.h"
#include "motion_units.h"
#include "motion_bus.h"
#include "fdcan.h"
#include "m3508_driver.h"
#include "m2006_driver.h"
#include "j60_driver.h"
#include <math.h>

#define LEG_LIFT_CAN_INDEX      1U          // 使用 M3508Group[1]
#define LEG_LIFT_CTRL_ID        CtrlID1TO4  // 升降 3508 控制帧 0x200
#define LEG_LIFT_ID_BASE        1U          // 升降电机 CAN ID 从 1 开始

#define LEG_TRAVEL_CAN_HANDLE   hfdcan1     // M2006 挂 CAN1
#define LEG_TRAVEL_ID_BASE      5U          // M2006 CAN ID 从 5 开始

#define LEG_J60_CAN_HANDLE      hfdcan2     // J60 挂 CAN2

static const int8_t s_lift_dir[LEG_LIFT_NUM] = LEG_LIFT_DIRS;
static const int8_t s_travel_dir[LEG_TRAVEL_NUM] = LEG_TRAVEL_DIRS;
static float s_joint_dt;
static uint32_t s_joint_period_ms = STEP_JOINT_PERIOD_MS;
static float s_prev_lift_rad[LEG_LIFT_NUM];
static float s_lift_ff_gain[LEG_LIFT_NUM];
static float s_lift_zero_rad[LEG_LIFT_NUM];
static uint32_t s_lift_zero_frame[LEG_LIFT_NUM];
volatile uint32_t lift_zero_samples;
volatile float lift_zero_mm[LEG_LIFT_NUM];
static uint32_t s_joint_ms[LEG_FRONT_JOINT_NUM];

static M3508CtrlTypeTypedef s_lift_type[4] =
{
    M3508CtrlPosition, M3508CtrlPosition, M3508CtrlPosition, M3508CtrlPosition
};

// [0] 位置环，[1] 速度环
static PID_Loop_Parameter_Typedef s_lift_cascade[4][2] =
{
    {
        { .Kp = 800.0f, .Ki = 0.1f, .Kd = 500.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 8.0f, .Ki = 0.15f, .Kd = 10.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 800.0f, .Ki = 0.1f, .Kd = 500.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 8.0f, .Ki = 0.15f, .Kd = 10.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 800.0f, .Ki = 0.1f, .Kd = 500.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 8.0f, .Ki = 0.15f, .Kd = 10.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
    },
    {
        { .Kp = 800.0f, .Ki = 0.1f, .Kd = 500.0f, .MaxOut = 7000.0f, .MaxIOut = 500.0f, .IntegralThreshold = 0.6f },
        { .Kp = 8.0f, .Ki = 0.15f, .Kd = 10.0f, .MaxOut = 16384.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 800.0f }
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
    { .Kp = 10.0f, .Ki = 0.0f, .Kd = 40.0f, .MaxOut = 200.0f, .MaxIOut = 20.0f, .IntegralThreshold = 20.0f },
    { .Kp = 100.0f, .Ki = 0.15f, .Kd = 0.0f, .MaxOut = 9000.0f, .MaxIOut = 4000.0f, .IntegralThreshold = 10.0f }
};

// 保留全局符号，便于 Keil Watch 在任意任务中查看两侧关节反馈。
J60Motor_TypeDef s_j60[LEG_FRONT_JOINT_NUM];
static const float s_factory_zero[LEG_FRONT_JOINT_NUM] = J60_ZERO_RAD;
static float s_joint_zero[LEG_FRONT_JOINT_NUM] = J60_ZERO_RAD;
static uint32_t s_zero_frame[LEG_FRONT_JOINT_NUM];
volatile uint32_t j60_zero_samples;
volatile uint32_t j60_tx_queued, j60_tx_failed;
// Watch：首次升降故障时的上一周期指令和最新反馈，按左前、右前、左后、右后排列。
volatile struct {
    float target_rpm, ff_rpm;
    int16_t speed_rpm, raw_rpm, current_cmd, current_fb;
    uint32_t age_ms;
} lift_fault[LEG_LIFT_NUM];

void LegCaptureLiftFault(void)
{
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
        const M3508Typedef *m = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i];
        lift_fault[i].target_rpm = m->Control.SpeedTarget;
        lift_fault[i].ff_rpm = m->Control.Pid.Outer.PID_Loop_Parameter.FeedForward;
        lift_fault[i].speed_rpm = m->Feedback.Speed;
        lift_fault[i].raw_rpm = m->Feedback.SpeedRaw;
        lift_fault[i].current_cmd = m->Control.CurrentOutput;
        lift_fault[i].current_fb = m->Feedback.Current;
        lift_fault[i].age_ms = now - m->Feedback.LastUpdateMs;
    }
}

// 失能或手动故障保持前锁存，索引 0 左、1 右。age_ms 为距最近一次解析位置帧的时间。
volatile struct {
    uint32_t age_ms[LEG_FRONT_JOINT_NUM], tx_failed;
    uint8_t ack[LEG_FRONT_JOINT_NUM], enabled[LEG_FRONT_JOINT_NUM];
    float velocity_rad_s[LEG_FRONT_JOINT_NUM], torque_nm[LEG_FRONT_JOINT_NUM];
} j60_fault;

void LegCaptureJ60Fault(void)
{
    uint32_t now = HAL_GetTick();
    j60_fault.tx_failed = j60_tx_failed;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        const J60Feedback_TypeDef *fb = &s_j60[i].feedback;
        j60_fault.age_ms[i] = fb->update_cnt ? now - s_joint_ms[i] : UINT32_MAX;
        j60_fault.ack[i] = fb->ack;
        j60_fault.enabled[i] = fb->enable_result;
        j60_fault.velocity_rad_s[i] = fb->velocity;
        j60_fault.torque_nm[i] = fb->torque;
    }
}
volatile uint8_t j60_disable_ack; // bit0 左、bit1 右，3 表示双方已确认失能

static void LegJ60CanSend(void *user, uint16_t standard_id, const uint8_t *data, uint8_t length)
{
    FDCAN_TxHeaderTypeDef header = {0};

    if (user == NULL){
        return;
    }

    header.IdType = FDCAN_STANDARD_ID;
    header.Identifier = standard_id;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.DataLength = length == 0U ? FDCAN_DLC_BYTES_0 : FDCAN_DLC_BYTES_8;
    if ((length == 0U || length == 8U) &&
        HAL_FDCAN_AddMessageToTxFifoQ(user, &header, (uint8_t *)data) == HAL_OK){
        MotionBusTrackJ60();
        j60_tx_queued++;
    }else{
        j60_tx_failed++;
    }
}

void LegInit(void)
{
    uint8_t i;

    M3508GroupInit(&M3508Group[LEG_LIFT_CAN_INDEX], &hfdcan2, LEG_LIFT_CTRL_ID, s_lift_type, s_lift_cascade, s_lift_fuzzy_enable,
                   s_lift_fuzzy_param, s_lift_filter_alpha, s_lift_pll_bandwidth, s_lift_pll_damping, s_lift_parallel, s_lift_mit);

    for (i = 0U; i < LEG_TRAVEL_NUM; i++){
        M2006Init(&LEG_TRAVEL_CAN_HANDLE, (uint8_t)(LEG_TRAVEL_ID_BASE + i), M2006CtrlSpeed, s_travel_pid);
    }

    lift_zero_samples = 0U;
    for (i = 0U; i < LEG_LIFT_NUM; ++i){
        s_lift_zero_rad[i] = lift_zero_mm[i] = 0.0f;
        s_lift_zero_frame[i] = 0U;
        s_prev_lift_rad[i] = M3508Group[LEG_LIFT_CAN_INDEX].Motor[i].Control.PositionTarget;
        s_lift_ff_gain[i] = LIFT_SPEED_FF_GAIN;
    }
    LegStopTravel();
    j60_zero_samples = 0U;

    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        s_joint_zero[i] = s_factory_zero[i];
        s_zero_frame[i] = s_j60[i].feedback.update_cnt;
        s_j60[i].id = LEG_J60_ID_BASE + i;
    }
}

uint8_t LegEnableJoints(void)
{
    uint8_t i;
    uint32_t failed = j60_tx_failed;
    j60_disable_ack = 0U;

    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (LegIsFrontJointOnline(i)){
            continue;
        }
        J60MotorInit(&s_j60[i], (uint8_t)(LEG_J60_ID_BASE + i), LegJ60CanSend, &LEG_J60_CAN_HANDLE);
    }
    return failed == j60_tx_failed;
}

// 0 等待，1 双侧使能成功，2 任一侧拒绝。
uint8_t LegJ60EnableState(void)
{
    uint8_t ready = 1U;
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        uint8_t result = s_j60[i].feedback.enable_result;
        if (result == 2U) return 2U;
        if (result != 1U) ready = 0U;
    }
    return ready;
}

uint8_t LegJ60Still(void)
{
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (!LegIsFrontJointOnline(i) || fabsf(s_j60[i].feedback.velocity) > J60_LOCK_STILL_RAD_S){
            return 0U;
        }
    }
    return 1U;
}

// Only called during zero-torque boot. Commit both offsets together.
uint8_t LegSampleBootZero(void)
{
    static float sum[LEG_FRONT_JOINT_NUM], low[LEG_FRONT_JOINT_NUM], high[LEG_FRONT_JOINT_NUM];
    uint32_t n = j60_zero_samples;
    if (n >= J60_ZERO_SAMPLES) return 1U;
    uint8_t fresh = 1U;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i){
        const J60Feedback_TypeDef *fb = &s_j60[i].feedback;
        if (!LegIsFrontJointOnline(i) || !fb->update_cnt ||
            !(fabsf(fb->velocity) <= J60_LOCK_STILL_RAD_S) ||
            !(fabsf(fb->position - s_factory_zero[i]) <= J60_TEST_START_TOL_RAD)){
            j60_zero_samples = 0U;
            return 0U;
        }
        if (fb->update_cnt == s_zero_frame[i]) fresh = 0U;
    }
    if (!fresh) return 0U;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i){
        float x = s_j60[i].feedback.position;
        s_zero_frame[i] = s_j60[i].feedback.update_cnt;
        if (!n){
            low[i] = high[i] = x;
            sum[i] = 0.0f;
        }
        if (x < low[i]) low[i] = x;
        if (x > high[i]) high[i] = x;
        if (high[i] - low[i] > J60_ZERO_SPAN_RAD){
            j60_zero_samples = 0U;
            return 0U;
        }
        sum[i] += x;
    }
    j60_zero_samples = ++n;
    if (n < J60_ZERO_SAMPLES) return 0U;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i)
        s_joint_zero[i] = sum[i] / (float)n;
    return 1U;
}

// hold 首次从 0 切到 1 时，直接锁存两侧原始编码器角，不使用机械零位或支撑角。
// 库只用 dt 累加反馈年龄。已有位置帧时从接收时间重算，避免重复计入收帧前的时间。
static void UpdateJoint(uint8_t i, float dt_s)
{
    J60Motor_TypeDef *m = &s_j60[i];
    if (!m->feedback.update_cnt){
        J60MotorUpdate(m, dt_s);
        return;
    }
    uint32_t age_ms = HAL_GetTick() - s_joint_ms[i];
    m->feedback.age_s = 0.0f;
    // 同一毫秒内库也必须收到正 dt 才会发帧，发完恢复真实年龄。
    J60MotorUpdate(m, age_ms ? (float)age_ms / 1000.0f : 0.001f);
    if (!age_ms) m->feedback.age_s = 0.0f;
}

uint8_t LegPollJ60Calibration(float dt_s, uint8_t hold, uint8_t capture, uint8_t tracking)
{
    uint32_t failed = j60_tx_failed;
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        J60Motor_TypeDef *m = &s_j60[i];
        if (!hold){
            J60MotorSetTorqueTarget(m, 0.0f);
        }else if (!LegIsFrontJointOnline(i)){
            return 0U;
        }else if (capture){
            J60MotorSetForcePosition(m, m->feedback.position, 0.0f);
        }else if (fabsf(m->control.target - m->feedback.position) > (tracking ? J60_TRACK_ERROR_RAD : J60_LOCK_ERROR_RAD)){
            return 0U;
        }
    }
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        UpdateJoint(i, dt_s);
        if (j60_tx_failed != failed || (hold && !s_j60[i].feedback.ack)){
            return 0U;
        }
    }
    return 1U;
}

void LegDisableJoints(void)
{
    j60_disable_ack = 0U;
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        // J60 手册 5.1，失能命令 1，DLC 0。
        LegJ60CanSend(&LEG_J60_CAN_HANDLE, (1U << 5) | s_j60[i].id, NULL, 0U);
        s_j60[i].feedback.enable_result = 0U;
        s_j60[i].feedback.ack = 0U;
    }
}

void LegUpdate(float dt_s)
{
    LegSupportUpdate(dt_s);
    M2006Update();
}

static uint8_t s_joint_update_requested;

void LegRequestJointUpdate(void)
{
    s_joint_update_requested = 1U;
}

void LegSupportUpdate(float dt_s)
{
    uint8_t i;
    // PositionTarget is already signed motor radians, including the gear ratio.
    for (i = 0U; i < LEG_LIFT_NUM; ++i){
        M3508Typedef *m = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i];
        PID_Loop_Parameter_Typedef *outer = &m->Control.Pid.Outer.PID_Loop_Parameter;
        float target = m->Control.PositionTarget;
        float delta = target - s_prev_lift_rad[i];
        s_prev_lift_rad[i] = target;
        float rpm = dt_s > 0.0f && dt_s <= STEP_MAX_PERIOD_S ?
                    delta * (60.0f / 6.283185307f) / dt_s : 0.0f;
        outer->FeedForward = s_lift_ff_gain[i] * fmaxf(-outer->MaxOut, fminf(outer->MaxOut, rpm));
    }
    M3508GroupUpdate(&M3508Group[LEG_LIFT_CAN_INDEX]);

    // 前摆轨迹每个控制周期请求快速发帧，退出后自动恢复常规周期。
    s_joint_dt += dt_s;
    if (s_joint_update_requested || s_joint_dt >= s_joint_period_ms * 0.001f){
        s_joint_update_requested = 0U;
        for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
            UpdateJoint(i, s_joint_dt);
        }
        s_joint_dt = 0.0f;
    }
    s_joint_period_ms = STEP_JOINT_PERIOD_MS;
}

void LegParseTravelFeedback(uint32_t id, const uint8_t *data)
{
    if (data != NULL && id >= 0x200U + LEG_TRAVEL_ID_BASE && id < 0x200U + LEG_TRAVEL_ID_BASE + LEG_TRAVEL_NUM){
        M2006ParseFeedback(id, data);
    }
}

void LegParseLiftFeedback(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (data && id >= 0x201U && id <= 0x204U && len == 8U){
        M3508GroupParseFeedback(&M3508Group[LEG_LIFT_CAN_INDEX], id, (uint8_t *)data);
    }
}

void LegParseJ60Feedback(uint32_t id, const uint8_t *data, uint8_t len)
{
    uint8_t i;
    uint32_t command = id >> 5;
    if (!data) return;
    if (command == 1U && len == 1U && data[0] == 0U){
        for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
            if ((id & 0x1FU) == 0x10U + s_j60[i].id){
                j60_disable_ack |= (uint8_t)(1U << i);
            }
        }
        return;
    }
    // J60 命令 2 为使能响应，4 为位置反馈
    if (!((command == 2U && len >= 1U) || (command == 4U && len == 8U))){
        return;
    }
    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (J60MotorParseFeedback(&s_j60[i], id, data) && command == 4U){
            s_joint_ms[i] = HAL_GetTick();
        }
    }
}

// Keep the driver angle continuous for the PLL. Offset only the lift coordinate.
uint8_t LegSampleLiftZero(void)
{
    static float sum[LEG_LIFT_NUM], low[LEG_LIFT_NUM], high[LEG_LIFT_NUM];
    M3508GroupTypedef *group = &M3508Group[LEG_LIFT_CAN_INDEX];
    uint32_t n = lift_zero_samples;
    if (n >= LIFT_ZERO_SAMPLES) return 1U;
    uint32_t now = HAL_GetTick();
    uint8_t fresh = 1U;
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
        const M3508FeedbackTypedef *fb = &group->Motor[i].Feedback;
        if (!fb->Ack || !fb->UpdateCount || now - fb->LastUpdateMs > STEP_MOTOR_TIMEOUT_MS ||
            fb->Temperature >= STEP_M3508_TEMP_LIMIT_C || fabsf((float)fb->SpeedRaw) > LIFT_ZERO_STILL_RPM){
            lift_zero_samples = 0U;
            return 0U;
        }
        if (fb->UpdateCount == s_lift_zero_frame[i]) fresh = 0U;
    }
    if (!fresh) return 0U;
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
        const M3508FeedbackTypedef *fb = &group->Motor[i].Feedback;
        s_lift_zero_frame[i] = fb->UpdateCount;
        float x = fb->Angle;
        if (!n){
            low[i] = high[i] = x;
            sum[i] = 0.0f;
        }
        low[i] = fminf(low[i], x);
        high[i] = fmaxf(high[i], x);
        if ((high[i] - low[i]) * LEG_LIFT_PITCH_RADIUS_MM / LEG_GEARRATIO > LIFT_ZERO_SPAN_MM){
            lift_zero_samples = 0U;
            return 0U;
        }
        sum[i] += x;
    }
    if (++n == LIFT_ZERO_SAMPLES){
        for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
            M3508Typedef *m = &group->Motor[i];
            float zero = sum[i] / (float)n;
            s_lift_zero_rad[i] = zero;
            lift_zero_mm[i] = s_lift_dir[i] * zero * LEG_LIFT_PITCH_RADIUS_MM / LEG_GEARRATIO;
            m->Control.PositionTarget = s_prev_lift_rad[i] = zero;
            m->Control.Pid.Outer.PID_Loop_Parameter.FeedForward = 0.0f;
        }
    }
    lift_zero_samples = n;
    return n == LIFT_ZERO_SAMPLES;
}

void LegSetLiftMm(uint8_t leg, float lift_mm)
{
    LegSetLiftMmWithFF(leg, lift_mm, LIFT_SPEED_FF_GAIN);
}

void LegSetLiftMmWithFF(uint8_t leg, float lift_mm, float speed_ff_gain)
{
    if (leg >= LEG_LIFT_NUM){
        return;
    }
    if (lift_mm > LEG_LIFT_MAX_MM){
        lift_mm = LEG_LIFT_MAX_MM;
    }else if (lift_mm < LEG_LIFT_MIN_MM){
        lift_mm = LEG_LIFT_MIN_MM;
    }

    s_lift_ff_gain[leg] = speed_ff_gain;
    M3508GroupSetPositionTarget(&M3508Group[LEG_LIFT_CAN_INDEX], (uint8_t)(LEG_LIFT_ID_BASE + leg),
                                s_lift_zero_rad[leg] + s_lift_dir[leg] * lift_mm * LEG_GEARRATIO / LEG_LIFT_PITCH_RADIUS_MM);
}

float LegGetLiftMm(uint8_t leg)
{
    float motor_rad;

    if (leg >= LEG_LIFT_NUM){
        return 0.0f;
    }

    motor_rad = M3508Group[LEG_LIFT_CAN_INDEX].Motor[leg].Feedback.Angle;
    return s_lift_dir[leg] * (motor_rad - s_lift_zero_rad[leg]) / LEG_GEARRATIO * LEG_LIFT_PITCH_RADIUS_MM;
}

// 锁存一次，防止保持目标漂移
void LegHold(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_LIFT_NUM; i++){
        M3508Typedef *m = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i];
        m->Control.PositionTarget = m->Feedback.Angle;
        s_prev_lift_rad[i] = m->Control.PositionTarget;
        s_lift_ff_gain[i] = LIFT_SPEED_FF_GAIN;
        m->Control.Pid.Outer.PID_Loop_Parameter.FeedForward = 0.0f;
    }
    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (s_j60[i].feedback.update_cnt){
            LegSetFrontJoint(i, LegGetFrontJointAngle(i), 0.0f);
        }
    }
}

void LegSetFrontJoint(uint8_t leg, float position_rad, float torque_ff)
{
    if (leg >= LEG_FRONT_JOINT_NUM){
        return;
    }

    J60MotorSetForcePosition(&s_j60[leg], position_rad + s_joint_zero[leg], torque_ff);
}

void LegSetJointTrajectory(uint8_t leg, float position_rad, float velocity_rad_s)
{
    LegSetJointVelocityFF(leg, position_rad, J60_VELOCITY_FF_GAIN * velocity_rad_s);
}

void LegSetAvoidTrajectory(uint8_t leg, float position_rad, float velocity_rad_s)
{
    if (leg >= LEG_FRONT_JOINT_NUM) return;
    LegSetJointVelocityFF(leg, position_rad, J60_AVOID_VELOCITY_FF_GAIN * velocity_rad_s);
    s_j60[leg].control.position_kp = J60_AVOID_KP;
    s_joint_period_ms = J60_AVOID_PERIOD_MS;
}

void LegSetJointVelocityFF(uint8_t leg, float position_rad, float velocity_ff_rad_s)
{
    if (leg >= LEG_FRONT_JOINT_NUM) return;
    LegSetFrontJoint(leg, position_rad, 0.0f);
    s_j60[leg].control.velocity_feedforward = velocity_ff_rad_s;
}

float LegGetFrontJointAngle(uint8_t leg)
{
    if (leg >= LEG_FRONT_JOINT_NUM){
        return 0.0f;
    }

    return s_j60[leg].feedback.position - s_joint_zero[leg];
}

uint8_t LegIsFrontJointOnline(uint8_t leg)
{
    if (leg >= LEG_FRONT_JOINT_NUM){
        return 0U;
    }

    // 使能应答 0 未知，1 成功，2 失败
    return s_j60[leg].feedback.ack && s_j60[leg].feedback.enable_result == 1U &&
           HAL_GetTick() - s_joint_ms[leg] <= STEP_MOTOR_TIMEOUT_MS;
}

void LegSetTravelSpeed(float output_rpm)
{
    uint8_t i;

    const float max_rpm = WheelRpm(LEG_TRAVEL_MAX_MM_S, LEG_TRAVEL_WHEEL_RADIUS_MM);
    if (output_rpm > max_rpm){
        output_rpm = max_rpm;
    }else if (output_rpm < -max_rpm){
        output_rpm = -max_rpm;
    }

    for (i = 0U; i < LEG_TRAVEL_NUM; i++){
        uint8_t id = LEG_TRAVEL_ID_BASE + i;
        if (M2006Motor[id].Control.Type != M2006CtrlSpeed){
            // 退出随动时清除积分
            PID_LoopTypedef *pid = &M2006Motor[id].Control.Pid.Inner;
            pid->Integral = pid->Error0 = pid->Error1 = 0.0f;
            M2006Motor[id].Control.Type = M2006CtrlSpeed;
        }
        M2006SetSpeedTarget(id, output_rpm * (float)s_travel_dir[i]);
    }
}

float LegTravelSpeedMmS(uint8_t wheel)
{
    if (wheel >= LEG_TRAVEL_NUM) return 0.0f;
    float rpm = M2006Motor[LEG_TRAVEL_ID_BASE + wheel].Feedback.Speed;
    return rpm * s_travel_dir[wheel] / WheelRpm(1.0f, LEG_TRAVEL_WHEEL_RADIUS_MM);
}

void LegCoastTravel(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_TRAVEL_NUM; i++){
        uint8_t id = LEG_TRAVEL_ID_BASE + i;
        M2006Motor[id].Control.Type = M2006CtrlCurrent;
        M2006SetCurrentTarget(id, 0.0f);
    }
}

void LegStopTravel(void)
{
    LegSetTravelSpeed(0.0f);
}

static uint8_t LegTravelOfflineIndex(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_TRAVEL_NUM; i++){
        if (!M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.Ack ||
            HAL_GetTick() - M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.LastUpdateMs > STEP_MOTOR_TIMEOUT_MS){
            return i;
        }
    }

    return LEG_TRAVEL_NUM;
}

uint8_t LegTravelStopped(void)
{
    if (!LegIsTravelOnline()) return 0U;
    float limit_rpm = WheelRpm(TEST_STOP_MM_S, LEG_TRAVEL_WHEEL_RADIUS_MM);
    for (uint8_t i = 0; i < LEG_TRAVEL_NUM; ++i){
        if (fabsf(M2006Motor[LEG_TRAVEL_ID_BASE + i].Feedback.Speed) > limit_rpm) return 0U;
    }
    return 1U;
}

uint8_t LegIsTravelOnline(void)
{
    return (uint8_t)(LegTravelOfflineIndex() == LEG_TRAVEL_NUM);
}

uint8_t LegGetOfflineCode(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_LIFT_NUM; i++){
        const M3508FeedbackTypedef *fb = &M3508Group[LEG_LIFT_CAN_INDEX].Motor[i].Feedback;
        if (!fb->Ack || HAL_GetTick() - fb->LastUpdateMs > STEP_MOTOR_TIMEOUT_MS || fb->Temperature >= STEP_M3508_TEMP_LIMIT_C){
            return i;
        }
    }

    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (!LegIsFrontJointOnline(i)){
            return (uint8_t)(LEG_LIFT_NUM + i);
        }
    }

    i = LegTravelOfflineIndex();
    if (i < LEG_TRAVEL_NUM){
        return (uint8_t)(LEG_LIFT_NUM + LEG_FRONT_JOINT_NUM + i);
    }

    return 0xFFU;
}
