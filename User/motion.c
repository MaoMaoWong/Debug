/* 单台阶流程。每周期采样 -> 判断状态 -> 规划位置、速度 -> CAN 输出。 */
#include "motion.h"
#include "motion_config.h"
#include "motion_bus.h"
#include "main.h"
#include "sensor.h"
#include "chassis.h"
#include "leg.h"
#include <math.h>

static volatile MotionState_t state;
static volatile MotionFault_t fault;
static volatile uint8_t startRequest, abortRequest;
static uint8_t outputsEnabled, waitingReady;
static uint32_t requestedMs;
static uint8_t busReady, secondGate, warnMask;
static uint32_t enteredMs;
static const float vertical[2] = STEP_VERTICAL_RAD;
static const float flat[2] = STEP_FLAT_RAD;
static float liftCmd[4], jointCmd[2];

typedef struct {
    uint32_t since;
    uint8_t tracking;
} StableTimer;

static StableTimer poseTimer, tuckTimer[4];

static uint8_t Stable(StableTimer *timer, uint8_t inside, uint32_t now)
{
    if (!inside)
    {
        timer->tracking = 0U;
        return 0U;
    }
    if (!timer->tracking)
    {
        timer->tracking = 1U;
        timer->since = now;
    }
    return now - timer->since >= STEP_STABLE_MS;
}

static float Ramp(float current, float target, float delta)
{
    if (target > current + delta) return current + delta;
    if (target < current - delta) return current - delta;
    return target;
}

static void Enter(MotionState_t next)
{
    state = next;
    enteredMs = HAL_GetTick();
    poseTimer.tracking = 0U;
}

static void StopDrive(void)
{
    ChassisSetSpeed(0.0f);
    LegStopTravel();
}

static void Fail(MotionFault_t reason)
{
    if (state == MOTION_FAULT) return;
    StopDrive();
    LegHold();
    fault = reason;
    Enter(MOTION_FAULT);
}

static uint8_t JointsAt(const float target[2])
{
    for (uint8_t i = 0; i < 2; ++i)
        if (fabsf(LegGetFrontJointAngle(i) - target[i]) > STEP_JOINT_TOL_RAD)
            return 0U;
    return 1U;
}

static uint8_t FrontClear(void)
{
    return JointsAt(flat) &&
           fabsf(LegGetLiftAngle(0) - STEP_TUCK_DEG) <= STEP_FRONT_CLEAR_DEG &&
           fabsf(LegGetLiftAngle(1) - STEP_TUCK_DEG) <= STEP_FRONT_CLEAR_DEG;
}

static void CheckTuck(uint32_t now)
{
    warnMask = 0U;
    for (uint8_t i = 0; i < 4; ++i)
    {
        uint8_t inside = fabsf(LegGetLiftAngle(i) - STEP_TUCK_DEG) <= STEP_LIFT_TOL_DEG;
        if (!Stable(&tuckTimer[i], inside, now))
            warnMask |= (uint8_t)(1U << i);
    }
}

static uint8_t ConfigValid(void)
{
    return STEP_LIFT_DEG <= LEG_LIFT_MAX_DEG &&
           STEP_LIFT_DEG > STEP_TUCK_DEG && STEP_TUCK_DEG >= LEG_LIFT_MIN_DEG &&
           STEP_LIFT_RATE_DEG_S > 0 && STEP_JOINT_RATE_RAD_S > 0 &&
           STEP_DISTANCE_M - STEP_DISTANCE_TOL_M >= STEP_DT35_MIN_M &&
           STEP_DISTANCE_M + STEP_DISTANCE_TOL_M <= STEP_DT35_MAX_M;
}

void MotionInit(void)
{
    outputsEnabled = waitingReady = abortRequest = 0U;
    startRequest = MOTION_AUTO_START;
    SensorInit();
    busReady = MotionBusInit();
    ChassisInit();
    if (busReady) LegInit();
    fault = busReady ? MOTION_FAULT_NONE : MOTION_FAULT_CAN;
    Enter(busReady ? MOTION_IDLE : MOTION_FAULT);
}

void MotionStart(void)
{
    if (state == MOTION_IDLE) startRequest = 1U;
}

void MotionAbort(void)
{
    abortRequest = 1U;
}

static void Begin(void)
{
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i)
    {
        liftCmd[i] = LegGetLiftAngle(i);
        tuckTimer[i].tracking = 0U;
    }
    for (uint8_t i = 0; i < 2; ++i) jointCmd[i] = LegGetFrontJointAngle(i);
    secondGate = 0U;
    warnMask = 0U;
    Enter(MOTION_S1_APPROACH);
}

/* 每周期消费一次去抖事件，只允许当前门触发。重复经过已完成的门不推进。 */
static uint8_t GateEvents(void)
{
    uint8_t mask = 0U;
    for (uint8_t i = 0; i < 4; ++i)
        if (PhotoGateTakeEnter(i)) mask |= (uint8_t)(1U << i);
    return mask;
}

static void Advance(uint32_t now, uint8_t gates, float distance)
{
    uint32_t elapsed = now - enteredMs;
    uint32_t timeout = 0U;
    switch (state)
    {
    case MOTION_S1_APPROACH:
        if (gates) { Fail(MOTION_FAULT_GATE); return; }
        if (distance < STEP_DISTANCE_M - STEP_DISTANCE_TOL_M)
        {
            Fail(MOTION_FAULT_DT35);
            return;
        }
        if (Stable(&poseTimer, distance <= STEP_DISTANCE_M + STEP_DISTANCE_TOL_M, now))
        {
            Enter(MOTION_S2_VERTICAL);
            return;
        }
        timeout = STEP_APPROACH_TIMEOUT_MS;
        break;
    case MOTION_S2_VERTICAL:
        if (gates) { Fail(MOTION_FAULT_GATE); return; }
        if (Stable(&poseTimer, JointsAt(vertical), now))
        {
            Enter(MOTION_S2_LIFT);
            return;
        }
        timeout = STEP_VERTICAL_TIMEOUT_MS;
        break;
    case MOTION_S2_LIFT:
        if (gates & 0x0EU) { Fail(MOTION_FAULT_GATE); return; }
        if (gates & 1U)
        {
            // 第一门确定抬升结束，后腿保持此时的支撑高度。
            for (uint8_t i = 0; i < 4; ++i) liftCmd[i] = LegGetLiftAngle(i);
            Enter(MOTION_S3_FRONT_TUCK);
            return;
        }
        timeout = STEP_LIFT_TIMEOUT_MS;
        break;
    case MOTION_S3_FRONT_TUCK:
        if (gates & 0x0CU) { Fail(MOTION_FAULT_GATE); return; }
        if (gates & 2U) secondGate = 1U;
        // 第二门先到时停车等避障完成，保留短脉冲；先避障完成则继续推进。
        if (Stable(&poseTimer, FrontClear(), now) && secondGate)
        {
            Enter(MOTION_S4_CLIMB);
            return;
        }
        timeout = STEP_FRONT_TIMEOUT_MS;
        break;
    case MOTION_S4_CLIMB:
        if (gates & 8U) { Fail(MOTION_FAULT_GATE); return; }
        if (gates & 4U) { Enter(MOTION_S5_REAR_TUCK); return; }
        timeout = STEP_CLIMB_TIMEOUT_MS;
        break;
    case MOTION_S5_REAR_TUCK:
        if (gates & 8U) { Enter(MOTION_S6_SETTLE); return; }
        timeout = STEP_REAR_TIMEOUT_MS;
        break;
    case MOTION_S6_SETTLE:
        if (elapsed >= STEP_STOP_DELAY_MS) Enter(MOTION_FINISH_CHECK);
        return;
    case MOTION_FINISH_CHECK:
        if (!warnMask && JointsAt(flat))
        {
            // 即使反馈已进入容差带，最终保持目标也应为标定值。
            for (uint8_t i = 0; i < 4; ++i) liftCmd[i] = STEP_TUCK_DEG;
            for (uint8_t i = 0; i < 2; ++i) jointCmd[i] = flat[i];
            Enter(MOTION_DONE);
            return;
        }
        timeout = STEP_FINISH_TIMEOUT_MS;
        break;
    default:
        return;
    }
    if (elapsed >= timeout) Fail(MOTION_FAULT_TIMEOUT);
}

static void ApplyTargets(float dt, float distance)
{
    float chassis = 0.0f;
    if (state == MOTION_S1_APPROACH && distance > STEP_DISTANCE_M + STEP_DISTANCE_TOL_M)
        chassis = distance > STEP_DISTANCE_M + STEP_SLOW_ZONE_M ? STEP_APPROACH_RPM : STEP_CREEP_RPM;
    if (state >= MOTION_S4_CLIMB && state <= MOTION_S6_SETTLE)
        chassis = STEP_CLIMB_RPM;
    ChassisSetSpeed(chassis);

    if (state == MOTION_S2_LIFT || (state == MOTION_S3_FRONT_TUCK && !secondGate))
        LegSetTravelSpeed(STEP_TRAVEL_RPM);
    else if (state == MOTION_S4_CLIMB)
        LegCoastTravel();
    else
        LegStopTravel();

    if (state >= MOTION_S2_VERTICAL)
    {
        const float *goal = state < MOTION_S3_FRONT_TUCK ? vertical : flat;
        for (uint8_t i = 0; i < 2; ++i)
        {
            jointCmd[i] = Ramp(jointCmd[i], goal[i], STEP_JOINT_RATE_RAD_S * dt);
            LegSetFrontJoint(i, jointCmd[i], 0.0f);
        }
    }
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (state == MOTION_S2_LIFT)
            liftCmd[i] = Ramp(liftCmd[i], STEP_LIFT_DEG, STEP_LIFT_RATE_DEG_S * dt);
        else if (state >= MOTION_S5_REAR_TUCK || (i < 2 && state >= MOTION_S3_FRONT_TUCK))
            liftCmd[i] = Ramp(liftCmd[i], STEP_TUCK_DEG, STEP_LIFT_RATE_DEG_S * dt);
        LegSetLiftTarget(i, liftCmd[i]);
    }
}

/* 先检查被动反馈，再使能关节并等待 J60 握手。 */
static MotionFault_t StartReadiness(uint8_t busOk, uint8_t rangeOk)
{
    if (!ConfigValid()) return MOTION_FAULT_CONFIG;
    if (!busOk) return MOTION_FAULT_CAN;
    if (!rangeOk) return MOTION_FAULT_DT35;
    if (!ChassisIsOnline()) return MOTION_FAULT_CHASSIS;
    uint8_t offline = LegGetOfflineCode();
    if (offline < LEG_LIFT_NUM || !LegIsTravelOnline()) return MOTION_FAULT_LEG;
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i)
    {
        if (PhotoGateIsBlocked(i) || sensor_gate[i].raw_blocked)
            return MOTION_FAULT_GATE;
        if (fabsf(LegGetLiftAngle(i) - STEP_TUCK_DEG) > STEP_LIFT_TOL_DEG)
            return MOTION_FAULT_START_POSE;
    }
    if (!outputsEnabled)
    {
        LegHold();
        LegEnableJoints();
        outputsEnabled = 1U;
        return MOTION_FAULT_LEG; // 下一周期再检查 J60 反馈
    }
    return offline == 0xFFU ? MOTION_FAULT_NONE : MOTION_FAULT_LEG;
}

void MotionUpdate(float dt_s)
{
    if (!busReady) return;
    uint8_t busOk = MotionBusPoll();
    SensorUpdate(dt_s);
    uint8_t gates = GateEvents();
    float distance;
    uint8_t rangeOk = MotionReadDistance(&distance);
    if (abortRequest)
    {
        startRequest = 0U;
        abortRequest = 0U;
        waitingReady = 0U;
        StopDrive();
        LegHold();
        fault = MOTION_FAULT_NONE;
        Enter(MOTION_IDLE);
    }
    else if (state == MOTION_IDLE)
    {
        if (startRequest && !waitingReady)
        {
            startRequest = 0U;
            requestedMs = HAL_GetTick();
            waitingReady = 1U;
        }
        if (waitingReady)
        {
            startRequest = 0U;
            MotionFault_t reason = StartReadiness(busOk, rangeOk);
            if (reason == MOTION_FAULT_NONE)
            {
                waitingReady = 0U;
                Begin();
            }
            else if (reason == MOTION_FAULT_CONFIG ||
                     HAL_GetTick() - requestedMs >= MOTION_START_TIMEOUT_MS)
            {
                waitingReady = 0U;
                Fail(reason);
            }
        }
    }

    if (state > MOTION_IDLE && state < MOTION_DONE)
    {
        if (!busOk) Fail(MOTION_FAULT_CAN);
        else if (dt_s <= 0.0f || dt_s > STEP_MAX_PERIOD_S) Fail(MOTION_FAULT_TIMING);
        else if (!ChassisIsOnline()) Fail(MOTION_FAULT_CHASSIS);
        else if (LegGetOfflineCode() != 0xFFU) Fail(MOTION_FAULT_LEG);
        else if (state == MOTION_S1_APPROACH && !rangeOk) Fail(MOTION_FAULT_DT35);
        else
        {
            uint32_t now = HAL_GetTick();
            CheckTuck(now);
            Advance(now, gates, distance);
            if (state != MOTION_FAULT) ApplyTargets(dt_s, distance);
        }
    }
    if (outputsEnabled)
    {
        ChassisUpdate(dt_s);
        LegUpdate(dt_s);
    }
}

MotionState_t MotionGetState(void) { return state; }
uint8_t MotionIsDone(void) { return state == MOTION_DONE; }
uint8_t MotionGetFaultCode(void) { return (uint8_t)fault; }
uint8_t MotionGetLegWarnMask(void) { return warnMask; }
const char *MotionGetStateName(MotionState_t value)
{
    static const char *const names[] = {
        "IDLE", "S1_APPROACH", "S2_VERTICAL", "S2_LIFT", "S3_FRONT_TUCK",
        "S4_CLIMB", "S5_REAR_TUCK", "S6_SETTLE", "FINISH_CHECK", "DONE", "FAULT"
    };
    return (unsigned)value <= MOTION_FAULT ? names[value] : "?";
}
