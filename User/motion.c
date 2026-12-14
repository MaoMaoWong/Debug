/* 单台阶流程。每周期采样 -> 判断状态 -> 规划位置、速度 -> CAN 输出。 */
#include "motion.h"
#include "motion_config.h"
#include "motion_bus.h"
#include "main.h"
#include "sensor.h"
#include "chassis.h"
#include "leg.h"
#include <math.h>

static volatile MotionState_t s_state;
static volatile MotionFault_t s_fault;
static volatile uint8_t s_start_request, s_abort_request;
static uint8_t s_outputs_enabled, s_waiting_ready, s_joints_requested;
static uint32_t s_requested_ms;
static uint8_t s_bus_ready, s_second_gate, s_warn_mask;
static uint32_t s_entered_ms;
static const float s_vertical[LEG_FRONT_JOINT_NUM] = STEP_VERTICAL_RAD;
static const float s_flat[LEG_FRONT_JOINT_NUM] = STEP_FLAT_RAD;
static float s_lift_cmd[LEG_LIFT_NUM], s_joint_cmd[LEG_FRONT_JOINT_NUM];

typedef struct
{
    uint32_t since;
    uint8_t tracking;
} StableTimer;

static StableTimer s_pose_timer, s_tuck_timer[LEG_LIFT_NUM];

static uint8_t Stable(StableTimer *timer, uint8_t inside, uint32_t now)
{
    if (!inside){
        timer->tracking = 0U;
        return 0U;
    }
    if (!timer->tracking){
        timer->tracking = 1U;
        timer->since = now;
    }
    return now - timer->since >= STEP_STABLE_MS;
}

static float Ramp(float current, float target, float delta)
{
    if (target > current + delta){
        return current + delta;
    }
    if (target < current - delta){
        return current - delta;
    }
    return target;
}

static void Enter(MotionState_t next)
{
    s_state = next;
    s_entered_ms = HAL_GetTick();
    s_pose_timer.tracking = 0U;
}

static void StopDrive(void)
{
    ChassisSetSpeed(0.0f);
    LegStopTravel();
}

static void Fail(MotionFault_t reason)
{
    if (s_state == MOTION_FAULT){
        return;
    }
    StopDrive();
    LegHold();
    s_fault = reason;
    Enter(MOTION_FAULT);
}

static uint8_t JointsAt(const float target[LEG_FRONT_JOINT_NUM])
{
    uint8_t i;

    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        if (fabsf(LegGetFrontJointAngle(i) - target[i]) > STEP_JOINT_TOL_RAD){
            return 0U;
        }
    }
    return 1U;
}

static uint8_t FrontClear(void)
{
    return JointsAt(s_flat) && fabsf(LegGetLiftAngle(0) - STEP_TUCK_RAD) <= STEP_FRONT_CLEAR_RAD &&
           fabsf(LegGetLiftAngle(1) - STEP_TUCK_RAD) <= STEP_FRONT_CLEAR_RAD;
}

static void CheckTuck(uint32_t now)
{
    uint8_t i;

    s_warn_mask = 0U;
    for (i = 0U; i < LEG_LIFT_NUM; i++){
        uint8_t inside = fabsf(LegGetLiftAngle(i) - STEP_TUCK_RAD) <= STEP_LIFT_TOL_RAD;
        if (!Stable(&s_tuck_timer[i], inside, now)){
            s_warn_mask |= (uint8_t)(1U << i);
        }
    }
}

static uint8_t ConfigValid(void)
{
    return LEG_GEARRATIO > 0.0f && STEP_LIFT_TOL_RAD >= 0.0f && STEP_FRONT_CLEAR_RAD >= 0.0f && STEP_LIFT_RAD <= LEG_LIFT_MAX_RAD &&
           STEP_LIFT_RAD > STEP_TUCK_RAD && STEP_TUCK_RAD >= LEG_LIFT_MIN_RAD && STEP_LIFT_RATE_RAD_S > 0 &&
           STEP_JOINT_RATE_RAD_S > 0 && STEP_DISTANCE_M - STEP_DISTANCE_TOL_M >= STEP_DT35_MIN_M &&
           STEP_DISTANCE_M + STEP_DISTANCE_TOL_M <= STEP_DT35_MAX_M;
}

void MotionInit(void)
{
    s_outputs_enabled = s_waiting_ready = s_joints_requested = s_abort_request = 0U;
    s_start_request = MOTION_AUTO_START;
    SensorInit();
    s_bus_ready = MotionBusInit();
    ChassisInit();
    if (s_bus_ready){
        LegInit();
    }
    s_fault = s_bus_ready ? MOTION_FAULT_NONE : MOTION_FAULT_CAN;
    Enter(s_bus_ready ? MOTION_IDLE : MOTION_FAULT);
}

void MotionStart(void)
{
    if (s_state == MOTION_IDLE){
        s_start_request = 1U;
    }
}

void MotionAbort(void)
{
    s_abort_request = 1U;
}

static void Begin(void)
{
    uint8_t i;

    for (i = 0U; i < LEG_LIFT_NUM; i++){
        s_lift_cmd[i] = LegGetLiftAngle(i);
        s_tuck_timer[i].tracking = 0U;
    }
    for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        s_joint_cmd[i] = LegGetFrontJointAngle(i);
    }
    s_second_gate = 0U;
    s_warn_mask = 0U;
    Enter(MOTION_S1_APPROACH);
}

/* 每周期消费一次去抖事件，只允许当前门触发。重复经过已完成的门不推进。 */
static uint8_t GateEvents(void)
{
    uint8_t i;
    uint8_t mask = 0U;
    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        if (PhotoGateTakeEnter(i)){
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static void Advance(uint32_t now, uint8_t gates, float distance)
{
    uint8_t i;
    uint32_t elapsed = now - s_entered_ms;
    uint32_t timeout = 0U;
    switch (s_state){
    case MOTION_S1_APPROACH:
        if (gates){
            Fail(MOTION_FAULT_GATE);
            return;
        }
        if (distance < STEP_DISTANCE_M - STEP_DISTANCE_TOL_M){
            Fail(MOTION_FAULT_DT35);
            return;
        }
        if (Stable(&s_pose_timer, distance <= STEP_DISTANCE_M + STEP_DISTANCE_TOL_M, now)){
            Enter(MOTION_S2_VERTICAL);
            return;
        }
        timeout = STEP_APPROACH_TIMEOUT_MS;
        break;
    case MOTION_S2_VERTICAL:
        if (gates){
            Fail(MOTION_FAULT_GATE);
            return;
        }
        if (Stable(&s_pose_timer, JointsAt(s_vertical), now)){
            Enter(MOTION_S2_LIFT);
            return;
        }
        timeout = STEP_VERTICAL_TIMEOUT_MS;
        break;
    case MOTION_S2_LIFT:
        if (gates & 0x0EU){
            Fail(MOTION_FAULT_GATE);
            return;
        }
        if (gates & 1U){
            // 第一门确定抬升结束，后腿保持此时的支撑高度。
            for (i = 0U; i < LEG_LIFT_NUM; i++){
                s_lift_cmd[i] = LegGetLiftAngle(i);
            }
            Enter(MOTION_S3_FRONT_TUCK);
            return;
        }
        timeout = STEP_LIFT_TIMEOUT_MS;
        break;
    case MOTION_S3_FRONT_TUCK:
        if (gates & 0x0CU){
            Fail(MOTION_FAULT_GATE);
            return;
        }
        if (gates & 2U){
            s_second_gate = 1U;
        }
        // 第二门先到时停车等避障完成，保留短脉冲；先避障完成则继续推进。
        if (Stable(&s_pose_timer, FrontClear(), now) && s_second_gate){
            Enter(MOTION_S4_CLIMB);
            return;
        }
        timeout = STEP_FRONT_TIMEOUT_MS;
        break;
    case MOTION_S4_CLIMB:
        if (gates & 8U){
            Fail(MOTION_FAULT_GATE);
            return;
        }
        if (gates & 4U){
            Enter(MOTION_S5_REAR_TUCK);
            return;
        }
        timeout = STEP_CLIMB_TIMEOUT_MS;
        break;
    case MOTION_S5_REAR_TUCK:
        if (gates & 8U){
            Enter(MOTION_S6_SETTLE);
            return;
        }
        timeout = STEP_REAR_TIMEOUT_MS;
        break;
    case MOTION_S6_SETTLE:
        if (elapsed >= STEP_STOP_DELAY_MS){
            Enter(MOTION_FINISH_CHECK);
        }
        return;
    case MOTION_FINISH_CHECK:
        if (!s_warn_mask && JointsAt(s_flat)){
            // 即使反馈已进入容差带，最终保持目标也应为标定值。
            for (i = 0U; i < LEG_LIFT_NUM; i++){
                s_lift_cmd[i] = STEP_TUCK_RAD;
            }
            for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
                s_joint_cmd[i] = s_flat[i];
            }
            Enter(MOTION_DONE);
            return;
        }
        timeout = STEP_FINISH_TIMEOUT_MS;
        break;
    default:
        return;
    }
    if (elapsed >= timeout){
        Fail(MOTION_FAULT_TIMEOUT);
    }
}

static void ApplyTargets(float dt, float distance)
{
    uint8_t i;
    float chassis = 0.0f;
    if (s_state == MOTION_S1_APPROACH && distance > STEP_DISTANCE_M + STEP_DISTANCE_TOL_M){
        chassis = distance > STEP_DISTANCE_M + STEP_SLOW_ZONE_M ? STEP_APPROACH_RPM : STEP_CREEP_RPM;
    }
    if (s_state >= MOTION_S4_CLIMB && s_state <= MOTION_S6_SETTLE){
        chassis = STEP_CLIMB_RPM;
    }
    ChassisSetSpeed(chassis);

    if (s_state == MOTION_S2_LIFT || (s_state == MOTION_S3_FRONT_TUCK && !s_second_gate)){
        LegSetTravelSpeed(STEP_TRAVEL_RPM);
    }else if (s_state == MOTION_S4_CLIMB){
        LegCoastTravel();
    }else{
        LegStopTravel();
    }

    if (s_state >= MOTION_S2_VERTICAL){
        const float *goal = s_state < MOTION_S3_FRONT_TUCK ? s_vertical : s_flat;
        for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
            s_joint_cmd[i] = Ramp(s_joint_cmd[i], goal[i], STEP_JOINT_RATE_RAD_S * dt);
            LegSetFrontJoint(i, s_joint_cmd[i], 0.0f);
        }
    }
    for (i = 0U; i < LEG_LIFT_NUM; i++){
        if (s_state == MOTION_S2_LIFT){
            s_lift_cmd[i] = Ramp(s_lift_cmd[i], STEP_LIFT_RAD, STEP_LIFT_RATE_RAD_S * dt);
        }else if (s_state >= MOTION_S5_REAR_TUCK || (i < LEG_FRONT_JOINT_NUM && s_state >= MOTION_S3_FRONT_TUCK)){
            s_lift_cmd[i] = Ramp(s_lift_cmd[i], STEP_TUCK_RAD, STEP_LIFT_RATE_RAD_S * dt);
        }
        LegSetLiftTarget(i, s_lift_cmd[i]);
    }
}

/* 先检查被动反馈，再使能关节并等待 J60 握手。 */
static MotionFault_t StartReadiness(uint8_t bus_ok, uint8_t range_ok)
{
    uint8_t i;
    uint8_t offline;

    if (!ConfigValid()){
        return MOTION_FAULT_CONFIG;
    }
    if (!bus_ok){
        return MOTION_FAULT_CAN;
    }
    if (!range_ok){
        return MOTION_FAULT_DT35;
    }
    if (!ChassisIsOnline()){
        return MOTION_FAULT_CHASSIS;
    }

    offline = LegGetOfflineCode();
    if (offline < LEG_LIFT_NUM || !LegIsTravelOnline()){
        return MOTION_FAULT_LEG;
    }
    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        if (PhotoGateIsBlocked(i) || sensor_gate[i].raw_blocked){
            return MOTION_FAULT_GATE;
        }
    }
    for (i = 0U; i < LEG_LIFT_NUM; i++){
        if (fabsf(LegGetLiftAngle(i) - STEP_TUCK_RAD) > STEP_LIFT_TOL_RAD){
            return MOTION_FAULT_START_POSE;
        }
    }
    if (!s_joints_requested){
        LegHold();
        LegEnableJoints();
        s_joints_requested = 1U;
        s_outputs_enabled = 1U;
    }
    return offline == 0xFFU ? MOTION_FAULT_NONE : MOTION_FAULT_LEG;
}

void MotionUpdate(float dt_s)
{
    uint8_t bus_ok, range_ok, gates;
    float distance;
    MotionFault_t reason;

    if (!s_bus_ready){
        return;
    }

    bus_ok = MotionBusPoll();
    SensorUpdate(dt_s);
    gates = GateEvents();
    range_ok = MotionReadDistance(&distance);

    if (s_abort_request){
        s_start_request = 0U;
        s_abort_request = 0U;
        s_waiting_ready = 0U;
        StopDrive();
        LegHold();
        s_fault = MOTION_FAULT_NONE;
        Enter(MOTION_IDLE);
    }else if (s_state == MOTION_IDLE){
        if (s_start_request && !s_waiting_ready){
            s_joints_requested = 0U;
            s_requested_ms = HAL_GetTick();
            s_waiting_ready = 1U;
        }
        if (s_waiting_ready){
            s_start_request = 0U;
            reason = StartReadiness(bus_ok, range_ok);
            if (reason == MOTION_FAULT_NONE){
                s_waiting_ready = 0U;
                Begin();
            }else if (reason == MOTION_FAULT_CONFIG || HAL_GetTick() - s_requested_ms >= MOTION_START_TIMEOUT_MS){
                s_waiting_ready = 0U;
                Fail(reason);
            }
        }
    }

    if (s_state > MOTION_IDLE && s_state < MOTION_DONE){
        if (!bus_ok){
            Fail(MOTION_FAULT_CAN);
        }else if (dt_s <= 0.0f || dt_s > STEP_MAX_PERIOD_S){
            Fail(MOTION_FAULT_TIMING);
        }else if (!ChassisIsOnline()){
            Fail(MOTION_FAULT_CHASSIS);
        }else if (LegGetOfflineCode() != 0xFFU){
            Fail(MOTION_FAULT_LEG);
        }else if (s_state == MOTION_S1_APPROACH && !range_ok){
            Fail(MOTION_FAULT_DT35);
        }else{
            uint32_t now = HAL_GetTick();
            CheckTuck(now);
            Advance(now, gates, distance);
            if (s_state != MOTION_FAULT){
                ApplyTargets(dt_s, distance);
            }
        }
    }
    if (s_outputs_enabled){
        ChassisUpdate(dt_s);
        LegUpdate(dt_s);
    }
}

MotionState_t MotionGetState(void)
{
    return s_state;
}

uint8_t MotionIsDone(void)
{
    return s_state == MOTION_DONE;
}

uint8_t MotionGetFaultCode(void)
{
    return (uint8_t)s_fault;
}

uint8_t MotionGetLegWarnMask(void)
{
    return s_warn_mask;
}

const char *MotionGetStateName(MotionState_t value)
{
    static const char *const s_names[] =
    {
        "IDLE", "S1_APPROACH", "S2_VERTICAL", "S2_LIFT", "S3_FRONT_TUCK",
        "S4_CLIMB", "S5_REAR_TUCK", "S6_SETTLE", "FINISH_CHECK", "DONE", "FAULT"
    };

    return (unsigned)value <= MOTION_FAULT ? s_names[value] : "?";
}
