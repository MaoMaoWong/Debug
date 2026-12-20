/* 单台阶流程。每周期采样 -> 判断状态 -> 规划位置、速度 -> CAN 输出。 */
#include "motion.h"
#include "motion_config.h"
#include "motion_bus.h"
#include "main.h"
#include "motion_units.h"
#include "sensor.h"
#include "chassis.h"
#include "leg.h"
#include <math.h>

static volatile MotionState_t s_state;
static volatile MotionFault_t s_fault;
static volatile uint8_t s_start_request, s_abort_request;
// Watch 1 零力矩，2 锁当前位置，3 单独直立并保持，0 请求失能。调试后复位才可启动整车。
volatile uint8_t j60_calibrate;
// 0 空闲，1 标定中，2 CAN2 异常，3 周期异常，4 超时，5 请求被拒，6 总线初始化失败
// 7 等待双侧静止，8 位置保持中，9 反馈、跟随或发送异常
// 10 直立中，11 直立到位保持，12 起点不符或未静止（继续保持）
volatile uint8_t j60_cal_status;
static uint8_t s_calibration_only, s_calibrating;
static uint32_t s_cal_start_ms, s_cal_tx_ms;
// 仅手动流程上电握手。Watch 只读，失败或失能后需复位。
enum { BOOT_OFF, BOOT_SYNC, BOOT_ENABLE, BOOT_FEEDBACK, BOOT_READY,
       BOOT_CONTROL, BOOT_RELEASED, BOOT_FAILED };
volatile uint8_t j60_boot_status;
volatile uint8_t j60_boot_failed_at; // 保留故障发生前的阶段
static uint32_t s_boot_ms;
static uint8_t s_outputs_enabled, s_waiting_ready, s_joints_requested;
static uint32_t s_requested_ms;
static uint8_t s_bus_ready, s_second_gate, s_warn_mask;
static uint32_t s_entered_ms;
static const float s_vertical[LEG_FRONT_JOINT_NUM] = STEP_VERTICAL_RAD;
static const float s_flat[LEG_FRONT_JOINT_NUM] = STEP_FLAT_RAD;
static float s_lift_mm[LEG_LIFT_NUM], s_joint_cmd[LEG_FRONT_JOINT_NUM];

// Keil Watch 仅写 manual_cmd，程序每次读取后清零。步骤编号见 ManualStep。
volatile uint8_t manual_cmd, manual_step, manual_status, manual_fault;
// Watch：最后一次 0x08 的快照，恢复就绪后仍可查看。误差为实际位置减去阶段终点。
typedef struct {
    uint32_t count;
    uint8_t cmd, step, status, reason, mask;
    float lift_mm[LEG_LIFT_NUM], joint_deg[LEG_FRONT_JOINT_NUM];
} ManualReject;
volatile ManualReject manual_reject;
// 故障 3 的首次快照。kind 1 反馈或温度检查失败，2 升降误差(mm)，3 关节误差(rad)。
typedef struct {
    uint8_t kind, motor_code, can_id;
    float target, actual, error;
} ManualLegFault;
volatile ManualLegFault leg_fault;
volatile uint8_t leg_offline_now;
static uint8_t s_manual, s_front_returning;
static uint8_t s_parallel_return;
static uint8_t s_pending_lift_cmd;
static uint8_t s_run_after_vertical;
static uint32_t s_pending_lift_ms;
static const uint8_t s_gate_order[SENSOR_GATE_NUM] = SENSOR_GATE_FRONT_TO_REAR;
// Watch 按车头到车尾排列，gate_ms 是本次测试首次遮挡距启动的毫秒数。
typedef struct {
    uint32_t gate_ms[SENSOR_GATE_NUM];
    uint32_t avoid_move_ms[LEG_FRONT_JOINT_NUM]; // Gate confirmation to 1 deg, UINT32_MAX pending
    float avoid_peak_deg[LEG_FRONT_JOINT_NUM];
    uint8_t phase, seen, chassis_phase; // 底盘 9 推进，10 延时，11 停车
    uint8_t failed_at; // 故障发生时的原始阶段
    float speed_mm_s;
    // gate_ms 和以下阶段时间均从升起开始计，total_ms 另含一键启动的直立时间。
    uint32_t vertical_ms, lift_ready_ms, rear_start_ms, rear_ready_ms, brake_ms, total_ms;
    uint32_t rear_at_ms; // 收腿实测到位，不含最后的稳定等待
    float rear_delay_ms; // 本次后腿跟随滞后导致的累计轨迹延时
} RunTrace;
volatile RunTrace gate_run;
// 下台阶独立记录，clear_ms 按车头至车尾排列，时间相对本次倒车起点。
typedef struct {
    uint32_t clear_ms[SENSOR_GATE_NUM];
    uint8_t phase, seen, failed_at, dual_drive, waiting_support;
    float speed_mm_s;
    uint32_t second_wait_ms; // 第二门通光至允许回直的行驶时间
    uint32_t overrun_ms, support_stop_ms; // 首门至开始下降的总时间、其中零速等待时间
    float overrun_mm; // 首门后倒车指令积分，非实测位移
    float support_min_mm_s; // 首门至开始下降的最小倒车指令幅值
    uint8_t support_stop_mask; // 首次停轮原因：1 J60，2 前腿，4 后腿，8 稳定时间不足
    float rear_peak_lag_mm[2]; // 后腿伸出期间最大正向滞后，左后、右后
    uint32_t chassis_assist_ms; // J60 开始回直到退出底盘助推的时间
    uint32_t wheel_stop_ms; // 首门至下降前，两只腿轮反馈均低于停车阈值的累计时间
    uint32_t support_ready_ms; // 首门到支撑确认的时间，失稳后重新记录
    float spin_fraction; // 本轮后腿伸出时的预转比例，到达 1 后锁存
    float wheel_at_height_mm_s[2]; // 两侧后腿均达到台阶高度时的左右轮速，倒车为负
    uint8_t wheel_sampled;
} DownTrace;
volatile DownTrace down_run;
enum DownPhase {
    DOWN_OFF, DOWN_WAIT_LAST, DOWN_WAIT_SECOND, DOWN_WAIT_FIRST,
    DOWN_OVERRUN, DOWN_LAND, DOWN_BRAKE, DOWN_DONE,
    DOWN_PAUSED, DOWN_FAILED, DOWN_RELEASED
};
static uint32_t s_run_ms, s_phase_ms;
static uint32_t s_ascent_cmd_ms;
static uint8_t s_vertical_paused;
static float s_pause_rad[LEG_FRONT_JOINT_NUM];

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

// All ramped moves share signed velocity feedforward. Stop it at the endpoint.
static void RampJoint(uint8_t i, float goal, float rate, float dt, uint8_t avoiding)
{
    float previous = s_joint_cmd[i];
    float target = Ramp(previous, goal, rate * dt);
    float velocity = (target == goal || target == previous) ? 0.0f : copysignf(rate, target - previous);
    s_joint_cmd[i] = target;
    if (avoiding) LegSetAvoidTrajectory(i, target, velocity);
    else LegSetJointTrajectory(i, target, velocity);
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
    return JointsAt(s_flat) && fabsf(LegGetLiftMm(0) - STEP_TUCK_MM) <= STEP_FRONT_CLEAR_MM &&
           fabsf(LegGetLiftMm(1) - STEP_TUCK_MM) <= STEP_FRONT_CLEAR_MM;
}

static void CheckTuck(uint32_t now)
{
    uint8_t i;

    s_warn_mask = 0U;
    for (i = 0U; i < LEG_LIFT_NUM; i++){
        uint8_t inside = fabsf(LegGetLiftMm(i) - STEP_TUCK_MM) <= STEP_LIFT_TOL_MM;
        if (!Stable(&s_tuck_timer[i], inside, now)){
            s_warn_mask |= (uint8_t)(1U << i);
        }
    }
}

static uint8_t ConfigValid(float lift_target_mm)
{
    return CHASSIS_WHEEL_RADIUS_MM > 0 && LEG_TRAVEL_WHEEL_RADIUS_MM > 0 &&
           CHASSIS_GEARRATIO > 0 && LEG_GEARRATIO > 0 && LEG_LIFT_PITCH_RADIUS_MM > 0 &&
           STEP_HEIGHT_MM > 0 && STEP_LIFT_TOL_MM >= 0.0f && STEP_FRONT_CLEAR_MM >= 0.0f && lift_target_mm <= LEG_LIFT_MAX_MM &&
           lift_target_mm > STEP_TUCK_MM && STEP_TUCK_MM >= LEG_LIFT_MIN_MM && STEP_LIFT_RATE_MM_S > 0 &&
           STEP_JOINT_RATE_RAD_S > 0 && STEP_DISTANCE_MM - STEP_DISTANCE_TOL_MM >= STEP_DT35_MIN_MM &&
           STEP_DISTANCE_MM + STEP_DISTANCE_TOL_MM <= STEP_DT35_MAX_MM;
}

void MotionInit(void)
{
    manual_cmd = manual_step = manual_status = manual_fault = s_manual = 0U;
    s_parallel_return = 0U;
    gate_run = (RunTrace){0};
    down_run = (DownTrace){0};
    manual_reject = (ManualReject){0};
    leg_fault = (ManualLegFault){0};
    leg_offline_now = 0xFFU;
    s_pending_lift_cmd = 0U;
    s_run_after_vertical = 0U;
    s_vertical_paused = 0U;
    j60_calibrate = s_calibration_only = s_calibrating = 0U;
    s_outputs_enabled = s_waiting_ready = s_joints_requested = s_abort_request = 0U;
    s_start_request = MOTION_AUTO_START;
    SensorInit();
    s_bus_ready = MotionBusInit();
    ChassisInit();
    LegInit(); // 只初始化软件状态，允许独立诊断已正常启动的总线
    j60_cal_status = s_bus_ready ? 0U : 6U;
    j60_boot_status = BOOT_OFF;
    j60_boot_failed_at = 0U;
    if (s_bus_ready && !MOTION_AUTO_START){
        s_calibration_only = j60_calibrate = 1U;
        j60_boot_status = BOOT_SYNC;
        s_boot_ms = HAL_GetTick();
    }
    s_fault = s_bus_ready ? MOTION_FAULT_NONE : MOTION_FAULT_CAN;
    Enter(s_bus_ready ? MOTION_IDLE : MOTION_FAULT);
}

void MotionStart(void)
{
    if (s_state == MOTION_IDLE && !s_calibration_only){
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
        s_lift_mm[i] = LegGetLiftMm(i);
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
    // 状态机事件位从车头到车尾排列，最低位对应最前方光电门。
    uint8_t i;
    uint8_t mask = 0U;
    for (i = 0U; i < SENSOR_GATE_NUM; i++){
        if (PhotoGateTakeEnter(s_gate_order[i])){
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static void Advance(uint32_t now, uint8_t gates, float distance_mm)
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
        if (distance_mm < STEP_DISTANCE_MM - STEP_DISTANCE_TOL_MM){
            Fail(MOTION_FAULT_DT35);
            return;
        }
        if (Stable(&s_pose_timer, distance_mm <= STEP_DISTANCE_MM + STEP_DISTANCE_TOL_MM, now)){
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
                s_lift_mm[i] = LegGetLiftMm(i);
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
                s_lift_mm[i] = STEP_TUCK_MM;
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

static void ApplyTargets(float dt, float distance_mm)
{
    uint8_t i;
    float chassis_mm_s = 0.0f;
    if (s_state == MOTION_S1_APPROACH && distance_mm > STEP_DISTANCE_MM + STEP_DISTANCE_TOL_MM){
        chassis_mm_s = distance_mm > STEP_DISTANCE_MM + STEP_SLOW_ZONE_MM ? STEP_APPROACH_MM_S : STEP_CREEP_MM_S;
    }
    if (s_state >= MOTION_S4_CLIMB && s_state <= MOTION_S6_SETTLE){
        chassis_mm_s = STEP_CLIMB_MM_S;
    }
    ChassisSetOutputSpeed(WheelRpm(chassis_mm_s, CHASSIS_WHEEL_RADIUS_MM));

    if (s_state == MOTION_S2_LIFT || (s_state == MOTION_S3_FRONT_TUCK && !s_second_gate)){
        LegSetTravelSpeed(WheelRpm(STEP_TRAVEL_MM_S, LEG_TRAVEL_WHEEL_RADIUS_MM));
    }else if (s_state == MOTION_S4_CLIMB){
        LegCoastTravel();
    }else{
        LegStopTravel();
    }

    if (s_state >= MOTION_S2_VERTICAL){
        const float *goal = s_state < MOTION_S3_FRONT_TUCK ? s_vertical : s_flat;
        for (i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
            RampJoint(i, goal[i], STEP_JOINT_RATE_RAD_S, dt, 0U);
        }
    }
    for (i = 0U; i < LEG_LIFT_NUM; i++){
        if (s_state == MOTION_S2_LIFT){
            s_lift_mm[i] = Ramp(s_lift_mm[i], STEP_LIFT_MM, STEP_LIFT_RATE_MM_S * dt);
        }else if (s_state >= MOTION_S5_REAR_TUCK || (i < LEG_FRONT_JOINT_NUM && s_state >= MOTION_S3_FRONT_TUCK)){
            s_lift_mm[i] = Ramp(s_lift_mm[i], STEP_TUCK_MM, STEP_LIFT_RATE_MM_S * dt);
        }
        LegSetLiftMm(i, s_lift_mm[i]);
    }
}

/* 先检查被动反馈，再使能关节并等待 J60 握手。 */
static MotionFault_t StartReadiness(uint8_t bus_ok, uint8_t range_ok)
{
    uint8_t i;
    uint8_t offline;

    if (!ConfigValid(STEP_LIFT_MM)){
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

    if (!LegSampleLiftZero()) return MOTION_FAULT_START_POSE;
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
        if (fabsf(LegGetLiftMm(i) - STEP_TUCK_MM) > STEP_LIFT_TOL_MM){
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

static void StopCalibration(uint8_t status)
{
    s_run_after_vertical = 0U;
    if (status == 9U) LegCaptureJ60Fault();
    s_vertical_paused = 0U;
    if (j60_boot_status != BOOT_OFF){
        if (status) j60_boot_failed_at = j60_boot_status;
        j60_boot_status = status ? BOOT_FAILED : BOOT_RELEASED;
        if (s_calibrating) MotionBusCancelJ60();
    }
    if (s_calibrating){
        LegDisableJoints();
    }
    j60_cal_status = status;
    j60_calibrate = s_calibrating = s_abort_request = 0U;
}

// Peak absolute error per side, retained after shutdown until next start.
volatile float j60_peak_error_deg[LEG_FRONT_JOINT_NUM];

static uint8_t TestVertical(uint32_t now, uint8_t start)
{
    static float initial[LEG_FRONT_JOINT_NUM];
    static uint32_t start_ms;
    static StableTimer settled;
    static uint8_t reached;
    if (start){
        start_ms = now;
        settled.tracking = reached = 0U;
        uint8_t resume = s_vertical_paused;
        s_vertical_paused = 0U;
        for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
            j60_peak_error_deg[i] = 0.0f;
            initial[i] = LegGetFrontJointAngle(i);
            float reference = resume ? s_pause_rad[i] : 0.0f;
            if (fabsf(initial[i] - reference) > J60_TEST_START_TOL_RAD){
                return 12U;
            }
        }
    }
    uint32_t elapsed = now - start_ms;
    if (!reached && elapsed >= STEP_VERTICAL_TIMEOUT_MS){
        return 4U;
    }
    // 两侧共用同一条时间曲线，起点、终点的目标速度均为零。
    float t = elapsed < J60_TEST_VERTICAL_MS ? (float)elapsed / J60_TEST_VERTICAL_MS : 1.0f;
    float fraction = t * t * (3.0f - 2.0f * t);
    float fraction_rate = 6.0f * t * (1.0f - t) * (1000.0f / J60_TEST_VERTICAL_MS);
    uint8_t inside = elapsed >= J60_TEST_VERTICAL_MS && LegJ60Still();
    for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
        float target = initial[i] + (s_vertical[i] - initial[i]) * fraction;
        float velocity = (s_vertical[i] - initial[i]) * fraction_rate;
        LegSetJointTrajectory(i, target, velocity);
        float error_deg = fabsf(target - LegGetFrontJointAngle(i)) * 57.2957795f;
        if (error_deg > j60_peak_error_deg[i]) j60_peak_error_deg[i] = error_deg;
        if (fabsf(LegGetFrontJointAngle(i) - s_vertical[i]) > J60_TEST_END_TOL_RAD){
            inside = 0U;
        }
    }
    if (Stable(&settled, inside, now)){
        reached = 1U;
        return 11U;
    }
    return 10U;
}

static void PollCalibration(uint8_t bus_ok, float dt_s)
{
    static StableTimer still;
    static uint8_t holding, moving, rejected;
    uint32_t now = HAL_GetTick();
    uint8_t mode = j60_calibrate;
    s_start_request = 0U;
    if (!s_calibrating && !mode){
        s_abort_request = 0U;
        return;
    }
    if (mode < 1U || mode > 3U || s_abort_request){
        StopCalibration(0U);
        return;
    }
    if (!bus_ok || dt_s <= 0.0f || dt_s > STEP_MAX_PERIOD_S){
        if (!bus_ok) MotionBusCaptureJ60Fault();
        StopCalibration(!bus_ok ? 2U : 3U);
        return;
    }
    if (!s_calibrating){
        LegEnableJoints();
        s_cal_tx_ms = now;
    }
    if (mode != s_calibrating){
        if (mode == 1U) s_vertical_paused = 0U;
        if (mode == 2U && s_calibrating == 3U && j60_cal_status == 10U){
            s_vertical_paused = 1U;
            for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
                s_pause_rad[i] = LegGetFrontJointAngle(i);
            }
        }
        // 在保持与直立间切换时保持位置环闭合，不插入零力矩帧。
        holding = s_calibrating >= 2U && mode >= 2U && holding;
        if (holding && mode == 2U){
            for (uint8_t i = 0U; i < LEG_FRONT_JOINT_NUM; i++){
                LegSetFrontJoint(i, LegGetFrontJointAngle(i), 0.0f);
            }
        }
        s_calibrating = mode;
        moving = rejected = still.tracking = 0U;
        s_cal_start_ms = now;
        j60_cal_status = mode >= 2U ? 7U : 1U;
    }
    // 上电零力矩待机持续更新反馈，仅等待锁定时限制时间。
    if (mode == 1U) holding = moving = rejected = 0U;
    if (!holding && mode >= 2U && now - s_cal_start_ms >= 2000U){
        StopCalibration(4U);
        return;
    }
    if (now - s_cal_tx_ms < STEP_JOINT_PERIOD_MS){
        return;
    }
    // 上一组尚未发完时保留两个失能帧的空间。
    if ((j60_boot_status == BOOT_READY || j60_boot_status == BOOT_CONTROL) &&
        !MotionBusJ60Empty()){
        if (now - s_cal_tx_ms > STEP_MOTOR_TIMEOUT_MS){
            MotionBusCaptureJ60Fault();
            StopCalibration(2U);
        }
        return;
    }
    uint8_t capture = 0U;
    uint8_t ready = moving;
    if (mode >= 2U && !moving && !rejected && (!holding || mode == 3U)){
        ready = Stable(&still, LegJ60Still(), now);
        if (ready){
            capture = !holding;
            holding = 1U;
        }else if (holding && now - s_cal_start_ms >= 2000U){
            rejected = 1U;
        }
    }
    if (mode == 3U && ready){
        j60_cal_status = TestVertical(now, !moving);
        if (j60_cal_status == 4U){
            StopCalibration(4U);
            return;
        }
        rejected = j60_cal_status == 12U;
        moving = !rejected;
    }
    if (!LegPollJ60Calibration((float)(now - s_cal_tx_ms) * 0.001f, holding, capture, moving && j60_cal_status == 10U)){
        StopCalibration(9U);
        return;
    }
    s_cal_tx_ms = now;
    if (holding && !moving){
        j60_cal_status = rejected ? 12U : (mode == 2U ? 8U : 7U);
    }
}

// 1 直立，2 手动升起，0x0A 从初始就绪或直立到位开始连贯测试。
enum ManualStep {
    MS_VERTICAL = 1, MS_LIFT = 2, MS_CLEAR = 4, MS_RETRACT = 7, MS_FINISH = 9
};
enum ManualStatus { M_IDLE, M_BUSY, M_READY, M_PAUSED, M_FAULT, M_RELEASED, M_RECHECK };
// 进入复核时锁存：bit0~3 为四腿，bit4~5 为左右 J60。
volatile uint8_t manual_recheck_mask;

static uint8_t ManualNext(uint8_t step, uint8_t cmd)
{
    return (step == MS_LIFT && cmd == MS_CLEAR) ||
           (step == MS_CLEAR && cmd == MS_RETRACT) ||
           (step == MS_RETRACT && cmd == MS_FINISH);
}

// motor_code 0~3 升降，4~5 J60，6~7 后轮。必须在 ManualFreeze 覆盖目标前记录。
static void RecordLegFault(uint8_t code, uint8_t tracking)
{
    if (leg_fault.kind || code >= 8U) return;
    ManualLegFault f = { .kind = 1U, .motor_code = code };
    if (code < LEG_LIFT_NUM){
        LegCaptureLiftFault();
        f.can_id = code + 1U;
        if (tracking){
            f.kind = 2U;
            f.target = s_lift_mm[code];
            f.actual = LegGetLiftMm(code);
        }
    }else if (code < LEG_LIFT_NUM + LEG_FRONT_JOINT_NUM){
        uint8_t i = code - LEG_LIFT_NUM;
        f.can_id = LEG_J60_ID_BASE + i;
        if (tracking){
            f.kind = 3U;
            f.target = s_joint_cmd[i];
            f.actual = LegGetFrontJointAngle(i);
        }
    }else{
        f.can_id = 5U + code - LEG_LIFT_NUM - LEG_FRONT_JOINT_NUM;
    }
    f.error = f.target - f.actual;
    leg_fault = f;
}

static MotionFault_t ManualCheck(uint8_t bus_ok, float dt)
{
    if (!bus_ok) return MOTION_FAULT_CAN;
    if (dt <= 0.0f || dt > STEP_MAX_PERIOD_S) return MOTION_FAULT_TIMING;
    if (!ChassisIsOnline()) return MOTION_FAULT_CHASSIS;
    if (leg_offline_now != 0xFFU){
        RecordLegFault(leg_offline_now, 0U);
        return MOTION_FAULT_LEG;
    }
    if (!ConfigValid(MANUAL_LIFT_MM) || MANUAL_LIFT_RATE_MM_S <= 0 || MANUAL_JOINT_RAD_S <= 0) return MOTION_FAULT_CONFIG;
    return MOTION_FAULT_NONE;
}

static void ManualFreeze(void)
{
    LegHold();
    for (uint8_t i = 0; i < LEG_LIFT_NUM; i++) s_lift_mm[i] = LegGetLiftMm(i);
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++) s_joint_cmd[i] = LegGetFrontJointAngle(i);
}

static float ManualLiftGoal(uint8_t leg)
{
    return (manual_step >= MS_RETRACT || (manual_step >= MS_CLEAR && leg < 2U))
           ? STEP_TUCK_MM : MANUAL_LIFT_MM;
}

static float ManualJointGoal(uint8_t i)
{
    return manual_step == MS_CLEAR && !s_front_returning ? s_flat[i] : s_vertical[i];
}

static float ManualJointTolerance(void)
{
    if (manual_step == MS_RETRACT || manual_step == MS_FINISH) return J60_RETRACT_TOL_RAD;
    return manual_step == MS_LIFT ? MANUAL_PUSH_JOINT_TOL_RAD : J60_TEST_END_TOL_RAD;
}

// reason 1 顺序错误，2 尚未到位，3 暂停中，4 姿态复核，5 初始姿态不符。
static void RecordManualReject(uint8_t cmd, uint8_t reason)
{
    const float lift_tol = reason == 5U ? UP_START_LIFT_TOL_MM : STEP_LIFT_TOL_MM;
    ManualReject r = { .count = manual_reject.count + 1U, .cmd = cmd,
                       .step = manual_step, .status = manual_status, .reason = reason };
    for (uint8_t i = 0; i < LEG_LIFT_NUM; i++){
        float goal = s_manual ? ManualLiftGoal(i) : STEP_TUCK_MM;
        r.lift_mm[i] = LegGetLiftMm(i) - goal;
        if (!(fabsf(r.lift_mm[i]) <= lift_tol)) r.mask |= 1U << i;
    }
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        float delta = LegGetFrontJointAngle(i) - ManualJointGoal(i);
        r.joint_deg[i] = delta * 57.2957795f;
        if (fabsf(delta) > ManualJointTolerance()) r.mask |= 1U << (LEG_LIFT_NUM + i);
    }
    manual_reject = r;
}

static void RejectManual(uint8_t cmd, uint8_t reason)
{
    RecordManualReject(cmd, reason);
    manual_fault = MOTION_FAULT_START_POSE;
}

static void ManualReady(void)
{
    manual_status = M_READY;
    if (manual_fault == MOTION_FAULT_START_POSE) manual_fault = 0U;
}

static uint8_t JointTargetsReached(const float *goal, float tolerance)
{
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i){
        if (s_joint_cmd[i] != goal[i] ||
            !(fabsf(LegGetFrontJointAngle(i) - goal[i]) <= tolerance)) return 0U;
    }
    return 1U;
}

// 检查命令跟随误差和最终到位情况，停车后也持续检查。
static uint8_t ManualAtTarget(uint8_t *bad_motor)
{
    uint8_t mask = 0U;
    uint8_t returning = manual_step == MS_RETRACT && s_parallel_return;
    float joint_limit = fmaxf(J60_LOCK_ERROR_RAD, ManualJointTolerance());
    if (manual_status == M_BUSY && (manual_step == MS_CLEAR || returning)){
        joint_limit = (manual_step == MS_CLEAR && !s_front_returning)
                      ? J60_AVOID_TRACK_ERROR_RAD : J60_TRACK_ERROR_RAD;
    }
    float tol = manual_step == MS_LIFT && manual_status == M_READY ? MANUAL_PUSH_TOL_MM : STEP_LIFT_TOL_MM;
    for (uint8_t i = 0; i < LEG_LIFT_NUM; i++){
        float actual = LegGetLiftMm(i);
        float goal = ManualLiftGoal(i);
        // 收回时实际伸出量大于轨迹目标才算滞后。
        float limit = MANUAL_LIFT_ERROR_MM;
        if (manual_status == M_BUSY && s_lift_mm[i] > goal && actual > s_lift_mm[i]){
            if (i < 2U && manual_step == MS_CLEAR && s_lift_mm[i] < MANUAL_LIFT_MM)
                limit = MANUAL_FRONT_RETRACT_LAG_MM;
            if (i >= 2U && manual_step == MS_RETRACT)
                limit = MANUAL_REAR_RETRACT_LAG_MM;
        }
        if (*bad_motor == 0xFFU && fabsf(actual - s_lift_mm[i]) > limit) *bad_motor = i;
        if (s_lift_mm[i] != goal || fabsf(actual - goal) > tol) mask |= 1U << i;
    }
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        float actual = LegGetFrontJointAngle(i);
        float goal = ManualJointGoal(i);
        if (*bad_motor == 0xFFU && fabsf(actual - s_joint_cmd[i]) > joint_limit) *bad_motor = LEG_LIFT_NUM + i;
        if (s_joint_cmd[i] != goal || fabsf(actual - goal) > ManualJointTolerance()) mask |= 1U << (LEG_LIFT_NUM + i);
    }
    if (manual_step == MS_LIFT && manual_status == M_READY && mask) manual_recheck_mask = mask;
    return mask == 0U;
}

static float s_avoid_start[LEG_FRONT_JOINT_NUM];
static float s_avoid_speed[LEG_FRONT_JOINT_NUM];

static float TrapezoidFraction(float t, float duration, float ramp)
{
    if (t >= duration) return 1.0f;
    if (t < ramp) return t * t / (2.0f * ramp * (duration - ramp));
    float left = duration - t;
    if (left < ramp) return 1.0f - left * left / (2.0f * ramp * (duration - ramp));
    return (t - 0.5f * ramp) / (duration - ramp);
}

// Step 7: both rear legs share one trapezoidal profile. Never catch up by jumping
// the target after a delay. Limit total delay so a stalled motor still trips.
static float RearRetractFraction(uint32_t elapsed)
{
    static uint32_t last_ms;
    static float delay_ms;
    if (!elapsed){
        last_ms = 0U;
        delay_ms = 0.0f;
    }
    float lag = 0.0f;
    for (uint8_t i = 2U; i < LEG_LIFT_NUM; ++i)
        lag = fmaxf(lag, LegGetLiftMm(i) - s_lift_mm[i]);
    // Slow from 10 mm lag to a brief hold at 13 mm, below the 15 mm trip.
    float slow = fminf(1.0f, fmaxf(0.0f, (lag - 10.0f) / 3.0f));
    delay_ms = fminf(REAR_MAX_DELAY_MS, delay_ms + slow * (elapsed - last_ms));
    gate_run.rear_delay_ms = delay_ms;
    last_ms = elapsed;
    return TrapezoidFraction((float)elapsed - delay_ms, MANUAL_REAR_RETRACT_MS, REAR_RAMP_MS);
}

static void ManualTargets(float dt, uint32_t elapsed)
{
    static float lift_start[LEG_LIFT_NUM];
    float lift_fraction = manual_step == MS_LIFT
        ? TrapezoidFraction(elapsed, MANUAL_LIFT_DURATION_MS, MANUAL_LIFT_RAMP_MS) : 0.0f;
    float rear_fraction = manual_step == MS_RETRACT ? RearRetractFraction(elapsed) : 0.0f;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        float goal = ManualJointGoal(i);
        if (manual_step == MS_CLEAR && !s_front_returning){
            float actual = LegGetFrontJointAngle(i);
            float previous = s_joint_cmd[i];
            float remaining = fabsf(goal - previous);
            float brake_speed = sqrtf(2.0f * J60_AVOID_ACCEL_RAD_S2 * remaining);
            float speed = fminf(s_avoid_speed[i] + J60_AVOID_ACCEL_RAD_S2 * dt,
                                fminf(J60_AVOID_RAD_S, brake_speed));
            s_avoid_speed[i] = speed;
            RampJoint(i, goal, speed, dt, 1U);
            if (gate_run.seen & 1U){
                float progress = (actual - s_avoid_start[i]) * (goal > s_avoid_start[i] ? 1.0f : -1.0f);
                if (gate_run.avoid_move_ms[i] == UINT32_MAX && progress >= 0.017453293f)
                    gate_run.avoid_move_ms[i] = HAL_GetTick() - s_run_ms - gate_run.gate_ms[0];
                float error = fabsf(s_joint_cmd[i] - actual) * 57.2957795f;
                if (error > gate_run.avoid_peak_deg[i]) gate_run.avoid_peak_deg[i] = error;
            }
        }else{
            RampJoint(i, goal, MANUAL_JOINT_RAD_S, dt, 0U);
        }
    }
    for (uint8_t i = 0; i < LEG_LIFT_NUM; i++){
        // 前摆先行时，前腿保持原高度，后腿一直支撑到步骤 7。
        uint8_t front = i < 2U && manual_step == MS_CLEAR;
        if (elapsed == 0U) lift_start[i] = s_lift_mm[i];
        uint32_t delay_ms = front && !s_front_returning ? MANUAL_JOINT_LEAD_MS : 0U;
        if (elapsed < delay_ms) continue;
        float goal = ManualLiftGoal(i);
        uint32_t move_ms = elapsed - delay_ms;
        uint8_t retract = goal < lift_start[i];
        if (manual_step == MS_LIFT){
            s_lift_mm[i] = goal + (lift_start[i] - goal) * (1.0f - lift_fraction);
        }else if (front && retract){
            float fraction = TrapezoidFraction(move_ms, MANUAL_RETRACT_DURATION_MS, FRONT_RETRACT_RAMP_MS);
            s_lift_mm[i] = goal + (lift_start[i] - goal) * (1.0f - fraction);
        }else if (retract && i >= 2U && manual_step == MS_RETRACT){
            s_lift_mm[i] = goal + (lift_start[i] - goal) * (1.0f - rear_fraction);
        }else{
            uint32_t duration = retract ? MANUAL_RETRACT_DURATION_MS : MANUAL_LIFT_DURATION_MS;
            float rate = retract ? MANUAL_RETRACT_RATE_MM_S : MANUAL_LIFT_RATE_MM_S;
            float travel = rate * ((float)move_ms * 0.001f);
            s_lift_mm[i] = move_ms >= duration ? goal : Ramp(lift_start[i], goal, travel);
        }
        float gain = front && retract && !s_front_returning ? FRONT_RETRACT_FF_GAIN : LIFT_SPEED_FF_GAIN;
        LegSetLiftMmWithFF(i, s_lift_mm[i], gain);
    }
}

enum { RUN_OFF, RUN_LIFT, RUN_TO_FIRST, RUN_TO_THIRD, RUN_REAR_WAIT, RUN_REAR,
       RUN_DONE, RUN_CANCELLED, RUN_FAILED, RUN_CHASSIS, RUN_DELAY, RUN_STOP };
// GateEvents 位序按车身位置排列，对应 sensor_gate 下标 2、0、3、1。
enum { GATE_FRONT = 1U, GATE_SECOND = 2U, GATE_REAR = 4U };
static uint32_t s_chassis_ms;
static uint32_t s_exit_duration_ms;

static StableTimer s_stopped;
static StableTimer s_rear_settled;
static StableTimer s_gates_clear;
static uint8_t s_waiting_clear;
static uint8_t s_lift_drive_started;
static uint32_t s_lift_drive_ms;

static uint8_t GateOccupied(uint8_t position)
{
    uint8_t i = s_gate_order[position];
    return PhotoGateIsBlocked(i) || sensor_gate[i].raw_blocked;
}

// 单独检查升降位置，回直途中的 J60 仍由 ManualAtTarget 检查跟随误差。
static uint8_t LiftsAtGoal(void)
{
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
        float goal = ManualLiftGoal(i);
        if (s_lift_mm[i] != goal || !(fabsf(LegGetLiftMm(i) - goal) <= STEP_LIFT_TOL_MM)) return 0U;
    }
    return 1U;
}

static uint8_t CanOverlapRear(uint8_t inside)
{
    if (manual_step != MS_CLEAR || manual_status != M_BUSY || !LiftsAtGoal()) return 0U;
    // 第三门已触发时，前摆实测到位且双侧静止即可并行，省去最多一个稳定周期。
    return s_front_returning || (inside && JointTargetsReached(s_flat, J60_TEST_END_TOL_RAD) && LegJ60Still());
}

// 仅在连贯测试中生成下一步指令。
static MotionFault_t RunGates(uint8_t gates, uint32_t now, uint8_t inside, uint8_t *cmd)
{
    *cmd = 0U;
    uint8_t ready = manual_status == M_READY && inside;
    if (gate_run.phase == RUN_LIFT){
        // 低位时地面会遮挡光电门。低速推进后若提前遇到台阶，停止并报错。
        uint8_t clear = !GateOccupied(0) && !GateOccupied(2) && !GateOccupied(3);
        uint8_t stable_clear = Stable(&s_gates_clear, clear, now);
        gate_run.speed_mm_s = 0.0f;
        if (s_lift_drive_started && (!clear || (gates & (GATE_FRONT | GATE_REAR))))
            return MOTION_FAULT_GATE;
        if (!ready && manual_status == M_BUSY && stable_clear){
            uint8_t high = 1U;
            for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
                if (!(LegGetLiftMm(i) >= TEST_LIFT_DRIVE_START_MM)) high = 0U;
            }
            if (high && !s_lift_drive_started){
                s_lift_drive_started = 1U;
                s_lift_drive_ms = now;
            }
            if (high && now - s_lift_drive_ms < TEST_LIFT_DRIVE_MAX_MS)
                gate_run.speed_mm_s = TEST_LIFT_DRIVE_MM_S;
        }
        if (!s_waiting_clear){
            if (!ready) return MOTION_FAULT_NONE;
            gate_run.lift_ready_ms = now - s_run_ms;
            s_waiting_clear = 1U;
            s_phase_ms = now;
        }
        if (now - s_phase_ms >= TEST_GATE_CLEAR_TIMEOUT_MS) return MOTION_FAULT_GATE;
        if (ready && stable_clear){
            gate_run.phase = RUN_TO_FIRST;
            s_phase_ms = now;
        }
        return MOTION_FAULT_NONE;
    }
    for (uint8_t i = 0; i < SENSOR_GATE_NUM; ++i){
        uint8_t bit = 1U << i;
        if ((gates & bit) && !(gate_run.seen & bit)){
            gate_run.gate_ms[i] = now - s_run_ms;
            gate_run.seen |= bit;
        }
    }
    switch (gate_run.phase){
    case RUN_TO_FIRST:
    case RUN_TO_THIRD:
        if (now - s_phase_ms >= TEST_DRIVE_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
        if (gate_run.phase == RUN_TO_FIRST){
            if (gates & GATE_REAR) return MOTION_FAULT_GATE;
            if (!ready) return MOTION_FAULT_START_POSE;
            if (gates & GATE_FRONT){
                *cmd = MS_CLEAR;
                gate_run.phase = RUN_TO_THIRD;
            }
        }else if (gates & GATE_REAR){
            gate_run.phase = RUN_REAR_WAIT;
            gate_run.chassis_phase = RUN_CHASSIS;
            s_phase_ms = s_chassis_ms = now;
        }
        break;
    case RUN_REAR_WAIT:
        if (now - s_phase_ms >= MANUAL_LIFT_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
        break;
    }

    // 第三道门与前腿避障到位，两条件均满足后，后腿收回与 J60 回直并行。
    if (gate_run.phase == RUN_REAR_WAIT && manual_step == MS_CLEAR && (ready || CanOverlapRear(inside))){
        *cmd = MS_RETRACT;
        gate_run.phase = RUN_REAR;
        gate_run.rear_start_ms = now - s_run_ms;
        s_rear_settled.tracking = 0U;
    }

    // 升降到位即开始停车倒计时，不等 J60 回直。步骤 9 仍须等全部到位。
    if (gate_run.chassis_phase == RUN_CHASSIS){
        if (now - s_chassis_ms >= TEST_CHASSIS_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
        if (manual_step == MS_RETRACT && Stable(&s_rear_settled, LiftsAtGoal(), now)){
            gate_run.rear_at_ms = s_rear_settled.since - s_run_ms;
            s_exit_duration_ms = (uint32_t)(UP_EXIT_DISTANCE_MM * 1000.0f / TEST_CHASSIS_MM_S + 0.5f);
            gate_run.chassis_phase = RUN_DELAY;
            gate_run.rear_ready_ms = now - s_run_ms;
            s_chassis_ms = now;
        }
    }
    if (gate_run.chassis_phase == RUN_DELAY && now - s_chassis_ms >= s_exit_duration_ms){
        gate_run.chassis_phase = RUN_STOP;
        gate_run.brake_ms = now - s_run_ms;
        s_chassis_ms = now;
        s_stopped.tracking = 0U;
    }
    if (manual_step == MS_RETRACT && gate_run.chassis_phase >= RUN_DELAY){
        if (!LiftsAtGoal() || (manual_status == M_READY && !inside)) return MOTION_FAULT_START_POSE;
        gate_run.phase = gate_run.chassis_phase;
    }
    if (gate_run.chassis_phase == RUN_STOP){
        if (!Stable(&s_stopped, ChassisWithinSpeed(UP_STOP_MM_S), now)){
            if (now - s_chassis_ms >= UP_BRAKE_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
        }else if (ready && manual_step == MS_RETRACT){
            *cmd = MS_FINISH;
        }else if (ready && manual_step == MS_FINISH){
            gate_run.phase = RUN_DONE;
            gate_run.total_ms = now - s_ascent_cmd_ms;
        }
    }
    return MOTION_FAULT_NONE;
}

// 第二门首次遮挡后按时间减速，第三门接管时即使第二门漏检也直接给低速。
static float UpTravelSpeed(uint32_t now)
{
    if (gate_run.phase != RUN_TO_THIRD || !(gate_run.seen & GATE_SECOND)) return TEST_TRAVEL_MM_S;
    uint32_t elapsed = now - s_run_ms - gate_run.gate_ms[1];
    if (elapsed >= UP_SECOND_DECEL_MS) return UP_REAR_CLEAR_MM_S;
    return TEST_TRAVEL_MM_S + (UP_REAR_CLEAR_MM_S - TEST_TRAVEL_MM_S) *
           ((float)elapsed / UP_SECOND_DECEL_MS);
}

static void PollManual(uint8_t cmd, uint8_t bus_ok, float dt, uint8_t gates)
{
    static uint32_t started;
    static StableTimer settled, return_settled;
    uint32_t now = HAL_GetTick();
    if (manual_status == M_RELEASED && cmd != 100U) return;
    if (cmd == 100U || !j60_calibrate){
        if (gate_run.phase) gate_run.phase = RUN_CANCELLED;
        gate_run.speed_mm_s = 0.0f;
        StopDrive();
        if (!MotionBusZeroCurrents()) manual_fault = MOTION_FAULT_CAN;
        LegDisableJoints();
        j60_calibrate = j60_cal_status = s_calibrating = 0U;
        j60_boot_status = BOOT_RELEASED;
        manual_status = M_RELEASED;
        return;
    }
    MotionFault_t fault = ManualCheck(bus_ok, dt);
    uint8_t bad_motor = 0xFFU;
    uint8_t inside = ManualAtTarget(&bad_motor);
    if (bad_motor != 0xFFU && !fault && manual_status != M_FAULT){
        RecordLegFault(bad_motor, 1U);
        fault = MOTION_FAULT_LEG;
    }
    uint8_t running = (gate_run.phase >= RUN_LIFT && gate_run.phase <= RUN_REAR) ||
                      (gate_run.phase >= RUN_CHASSIS && gate_run.phase <= RUN_STOP);
    if (running && !fault && cmd != 99U && !s_abort_request && j60_calibrate == 3U){
        fault = RunGates(gates, now, inside, &cmd);
    }
    if (manual_status != M_FAULT){
        if (!fault && manual_step == MS_LIFT && manual_status == M_READY && !inside){
            // 保持原支撑目标，不重启伸出轨迹，也不缓存下一步指令。
            manual_status = M_RECHECK;
            settled.tracking = 0U;
        }
        if (cmd == 99U || s_abort_request || j60_calibrate != 3U){
            if (running) gate_run.phase = RUN_CANCELLED;
            ManualFreeze();
            manual_status = M_PAUSED;
            s_abort_request = 0U;
            j60_calibrate = 3U;
        }else if (cmd && !fault){
            uint8_t resume = manual_status == M_PAUSED && cmd == manual_step;
            uint8_t next = manual_status == M_READY && inside && ManualNext(manual_step, cmd);
            if (running && gate_run.phase == RUN_REAR && cmd == MS_RETRACT && CanOverlapRear(inside))
                next = 1U;
            if (cmd <= MS_FINISH && (resume || next)){
                if (next && cmd == MS_CLEAR) s_front_returning = 0U;
                if (cmd == MS_CLEAR && !s_front_returning){
                    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i){
                        s_avoid_speed[i] = 0.0f;
                        s_avoid_start[i] = LegGetFrontJointAngle(i);
                        if (next) gate_run.avoid_move_ms[i] = UINT32_MAX;
                    }
                    LegRequestJointUpdate();
                }
                if (next) s_parallel_return = cmd == MS_RETRACT && manual_status == M_BUSY;
                if (s_parallel_return) s_front_returning = 1U;
                return_settled.tracking = 0U;
                manual_step = cmd;
                manual_recheck_mask = 0U;
                manual_status = M_BUSY;
                manual_fault = 0U;
                started = now;
                settled.tracking = 0U;
            }else{
                RejectManual(cmd, manual_status == M_PAUSED ? 3U :
                                  !ManualNext(manual_step, cmd) ? 1U :
                                  manual_status == M_BUSY ? 2U : 4U);
            }
        }
        uint32_t elapsed = now - started;
        uint8_t lifting = manual_step == MS_LIFT || manual_step == MS_CLEAR || manual_step == MS_RETRACT;
        uint32_t timeout = lifting ? MANUAL_LIFT_TIMEOUT_MS : MANUAL_POSE_TIMEOUT_MS;
        if (manual_status == M_BUSY && elapsed >= timeout) fault = MOTION_FAULT_TIMEOUT;
        if (fault){
            // 首次故障时锁存本轮总线和关节反馈，避免停机后的断电掩盖现场。
            MotionBusCaptureJ60Fault();
            LegCaptureJ60Fault();
            ManualFreeze();
            manual_fault = fault;
            manual_status = M_FAULT;
        }else if (manual_status == M_RECHECK){
            if (Stable(&settled, inside, now)){
                ManualReady();
            }
        }else if (manual_status == M_BUSY || manual_status == M_READY){
            ManualTargets(dt, elapsed);
            if (manual_status == M_BUSY){
                inside = ManualAtTarget(&bad_motor);
                // 并行回直时目标先于实际关节到达，双侧实测稳定后才切回锁定容差。
                if (manual_step == MS_RETRACT && s_parallel_return &&
                    Stable(&return_settled, JointTargetsReached(s_vertical, ManualJointTolerance()), now)) s_parallel_return = 0U;
                if (Stable(&settled, inside, now)){
                    if (manual_step == MS_CLEAR && !s_front_returning){
                        // 前腿收回、前摆均稳定后开始回直。连贯模式允许同时收后腿。
                        s_front_returning = 1U;
                        settled.tracking = 0U;
                    }else{
                        ManualReady();
                    }
                }
            }
        }
    }
    if (running && manual_status == M_FAULT){
        gate_run.failed_at = gate_run.phase;
        gate_run.phase = RUN_FAILED;
    }
    if (gate_run.phase != RUN_OFF){
        uint8_t drive = gate_run.phase == RUN_TO_FIRST || gate_run.phase == RUN_TO_THIRD;
        if (gate_run.chassis_phase && (gate_run.phase == RUN_CANCELLED || gate_run.phase == RUN_FAILED))
            gate_run.chassis_phase = RUN_STOP;
        float chassis_speed = 0.0f;
        if (gate_run.chassis_phase == RUN_CHASSIS){
            chassis_speed = UP_REAR_CLEAR_MM_S;
        }else if (gate_run.chassis_phase == RUN_DELAY){
            chassis_speed = TEST_CHASSIS_MM_S;
        }
        if (gate_run.phase != RUN_LIFT)
            gate_run.speed_mm_s = drive ? UpTravelSpeed(now) : chassis_speed;
        if (drive || (gate_run.phase == RUN_LIFT && gate_run.speed_mm_s > 0.0f))
            LegSetTravelSpeed(WheelRpm(gate_run.speed_mm_s, LEG_TRAVEL_WHEEL_RADIUS_MM));
        else LegCoastTravel();
        if (gate_run.chassis_phase){
            ChassisSetOutputSpeed(WheelRpm(chassis_speed, CHASSIS_WHEEL_RADIUS_MM));
            ChassisUpdate(dt);
        }
        LegUpdate(dt);
    }else{
        LegSupportUpdate(dt);
    }
}

// 下台阶由独立指令启动。使用同一套电机反馈、跟随保护和车身光电门顺序。
static uint32_t s_down_start, s_down_phase_ms, s_down_front_ms;
static uint32_t s_down_return_start;
static uint8_t s_down_front_started;
static uint8_t s_down_returning[LEG_FRONT_JOINT_NUM];
static uint32_t s_down_target_ms[LEG_FRONT_JOINT_NUM];
static StableTimer s_down_stable;
static uint32_t s_support_tick;
static float s_support_speed;
static const float s_home[LEG_FRONT_JOINT_NUM] = {0};

static void DownEnter(uint8_t phase, uint32_t now)
{
    down_run.phase = phase;
    s_down_phase_ms = now;
    // 首门通光不打断已连续满足的支撑确认。
    if (phase != DOWN_OVERRUN) s_down_stable.tracking = 0U;
}

static uint8_t DownLiftAt(uint8_t first, float mm)
{
    const float tol = (down_run.phase == DOWN_BRAKE && mm == STEP_TUCK_MM)
                      ? DOWN_END_TUCK_TOL_MM : STEP_LIFT_TOL_MM;
    for (uint8_t i = first; i < first + 2U; i++){
        if (s_lift_mm[i] != mm || !(fabsf(LegGetLiftMm(i) - mm) <= tol)) return 0U;
    }
    return 1U;
}

static uint8_t DownJointAt(const float *goal)
{
    return JointTargetsReached(goal, J60_TEST_END_TOL_RAD) && LegJ60Still();
}

static uint8_t DownSupportReady(uint32_t now)
{
    return Stable(&s_down_stable, DownJointAt(s_vertical) &&
                  DownLiftAt(0U, MANUAL_LIFT_MM) && DownLiftAt(2U, MANUAL_LIFT_MM), now);
}

static float DownEase(float u)
{
    return u >= 1.0f ? 1.0f : u * u * (3.0f - 2.0f * u);
}

static MotionFault_t DownOverrun(uint32_t now, uint32_t elapsed)
{
    uint32_t ticks = now - s_support_tick;
    s_support_tick = now;
    down_run.overrun_ms = elapsed;
    if (down_run.waiting_support) down_run.support_stop_ms += ticks;
    if (LegTravelStopped()) down_run.wheel_stop_ms += ticks;
    down_run.overrun_mm += s_support_speed * (0.001f * ticks);
    uint8_t ready = DownSupportReady(now);
    if (elapsed >= DOWN_OVERRUN_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
    if (!ready) down_run.support_ready_ms = 0U;
    else if (!down_run.support_ready_ms) down_run.support_ready_ms = elapsed;

    // 仅实测姿态接近支撑位时允许延长滚行。下降仍须通过完整的连续稳定检查。
    uint8_t extended = JointsAt(s_vertical) && DownLiftAt(0U, MANUAL_LIFT_MM) &&
                       DownLiftAt(2U, MANUAL_LIFT_MM);
    float limit = extended ? DOWN_ROLL_LIMIT_MM : DOWN_CLEAR_MM;
    float left = fmaxf(0.0f, limit - down_run.overrun_mm);
    float accel = DOWN_DRIVE_MM_S * 1000.0f / DOWN_SUPPORT_RAMP_MS;
    // 沿用倒车巡航速度，仅按剩余距离限速。保护停车后不重新起步。
    s_support_speed = fminf(s_support_speed, sqrtf(2.0f * accel * left));
    down_run.support_min_mm_s = fminf(down_run.support_min_mm_s, s_support_speed);
    if (s_support_speed <= 0.0f && !ready && !down_run.support_stop_mask){
        uint8_t mask = 0U;
        if (!DownJointAt(s_vertical)) mask |= 1U;
        if (!DownLiftAt(0U, MANUAL_LIFT_MM)) mask |= 2U;
        if (!DownLiftAt(2U, MANUAL_LIFT_MM)) mask |= 4U;
        down_run.support_stop_mask = mask ? mask : 8U;
    }
    down_run.waiting_support = s_support_speed <= 0.0f;
    if (elapsed >= DOWN_LAND_EARLIEST_MS && ready && down_run.overrun_mm >= DOWN_CLEAR_MM){
        down_run.waiting_support = 0U;
        DownEnter(DOWN_LAND, now);
    }
    return MOTION_FAULT_NONE;
}

static MotionFault_t DownTracking(void)
{
    for (uint8_t i = 0; i < LEG_LIFT_NUM; i++){
        float lag = s_lift_mm[i] - LegGetLiftMm(i);
        if (i >= 2U && i < 4U && down_run.phase >= DOWN_WAIT_SECOND && down_run.phase < DOWN_LAND &&
            lag > down_run.rear_peak_lag_mm[i - 2U])
            down_run.rear_peak_lag_mm[i - 2U] = lag;
        if (!(fabsf(lag) <= MANUAL_LIFT_ERROR_MM)){
            RecordLegFault(i, 1U);
            return MOTION_FAULT_LEG;
        }
    }
    const float *goal = down_run.phase <= DOWN_WAIT_SECOND ? s_flat : s_vertical;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        float limit = s_joint_cmd[i] == goal[i] ? J60_LOCK_ERROR_RAD : J60_TRACK_ERROR_RAD;
        float error = LegGetFrontJointAngle(i) - s_joint_cmd[i];
        // 两侧独立收紧。只放宽回直滞后，越过目标仍执行原保护。
        if (s_down_returning[i] && down_run.phase >= DOWN_WAIT_FIRST && down_run.phase <= DOWN_OVERRUN){
            if (s_joint_cmd[i] == s_vertical[i] &&
                (fabsf(error) <= J60_TEST_END_TOL_RAD || HAL_GetTick() - s_down_target_ms[i] >= DOWN_J60_SETTLE_MS)){
                s_down_returning[i] = 0U;
            }else if (error * (s_flat[i] - s_vertical[i]) > 0.0f){
                limit = DOWN_J60_RETURN_LAG_RAD;
            }
        }
        if (!(fabsf(error) <= limit)){
            RecordLegFault(LEG_LIFT_NUM + i, 1U);
            return MOTION_FAULT_LEG;
        }
    }
    return MOTION_FAULT_NONE;
}

static void SetDownPairMm(uint8_t first, float mm)
{
    for (uint8_t i = first; i < first + 2U; i++){
        s_lift_mm[i] = mm;
        LegSetLiftMm(i, mm);
    }
}

// 对平滑速度曲线 3u²-2u³ 积分，起止速度和加速度均为零。四腿共用同一目标。
static void DownLand(uint32_t elapsed)
{
    const float ramp = DOWN_LAND_RAMP_MS;
    const float speed = (MANUAL_LIFT_MM - STEP_TUCK_MM) / (DOWN_LAND_MS - ramp);
    float t = fminf((float)elapsed, DOWN_LAND_MS);
    float edge = fminf(t, DOWN_LAND_MS - t);
    float mm;
    if (edge < ramp){
        float u = edge / ramp;
        float distance = speed * ramp * u * u * u * (1.0f - 0.5f * u);
        mm = t < ramp ? MANUAL_LIFT_MM - distance : STEP_TUCK_MM + distance;
    }else{
        mm = MANUAL_LIFT_MM - speed * (t - 0.5f * ramp);
    }
    SetDownPairMm(0U, mm);
    SetDownPairMm(2U, mm);
}

// 与四腿下降共用时间轴，从保护后的入口速度平滑降到零，不重新加速。
static float DownLandSpeed(uint32_t elapsed)
{
    if (elapsed >= DOWN_LAND_MS) return 0.0f;
    float remaining = (float)(DOWN_LAND_MS - elapsed) / (float)DOWN_LAND_MS;
    return s_support_speed * DownEase(remaining);
}

// 前后腿独立计时，按各自的电机轴峰值转速生成梯形伸出轨迹。
static float DownExtendMm(uint32_t elapsed, float goal, float peak_rpm, float ramp)
{
    const float stroke = goal - STEP_TUCK_MM;
    const float peak = peak_rpm * 6.283185307f * LEG_LIFT_PITCH_RADIUS_MM /
                       (60000.0f * LEG_GEARRATIO);
    const float speed = fminf(peak, stroke / ramp);
    const float end = stroke / speed + ramp;
    float t = (float)elapsed;
    if (t >= end) return goal;
    if (t < ramp) return STEP_TUCK_MM + 0.5f * speed * t * t / ramp;
    float left = end - t;
    if (left < ramp) return goal - 0.5f * speed * left * left / ramp;
    return STEP_TUCK_MM + speed * (t - 0.5f * ramp);
}

static MotionFault_t DownAdvance(uint32_t now, float dt)
{
    uint32_t elapsed = now - s_down_phase_ms;
    // 三个动作门启动时必须遮挡。只消费首次消抖通光，第三道门仅作记录。
    uint8_t cleared = 0U;
    for (uint8_t p = 0U; p < SENSOR_GATE_NUM; p++){
        uint8_t bit = 1U << p;
        if (!(down_run.seen & bit) && !PhotoGateIsBlocked(s_gate_order[p])){
            down_run.seen |= bit;
            down_run.clear_ms[p] = now - s_down_start;
            cleared |= bit;
        }
    }
    if (down_run.phase <= DOWN_WAIT_FIRST && elapsed >= DOWN_GATE_TIMEOUT_MS)
        return MOTION_FAULT_TIMEOUT;
    switch (down_run.phase){
    case DOWN_WAIT_LAST:
        if (cleared & 0x03U) return MOTION_FAULT_GATE;
        if (cleared & 0x08U) DownEnter(DOWN_WAIT_SECOND, now);
        break;
    case DOWN_WAIT_SECOND:
        if (cleared & 0x01U) return MOTION_FAULT_GATE;
        // 锁存第二门通光，保持倒车并继续前摆和伸腿。首门提前通光仍报错。
        if (down_run.seen & 0x02U){
            down_run.second_wait_ms = now - s_down_start - down_run.clear_ms[1];
            if (down_run.second_wait_ms >= DOWN_SUPPORT_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
            if (!DownJointAt(s_flat) || !DownLiftAt(0U, DOWN_FRONT_MM)) break;
            DownEnter(DOWN_WAIT_FIRST, now);
            s_down_return_start = now;
            down_run.dual_drive = 1U;
            for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++) s_down_returning[i] = 1U;
        }
        break;
    case DOWN_WAIT_FIRST:
        DownSupportReady(now);
        if (cleared & 0x01U){
            s_support_speed = DOWN_DRIVE_MM_S;
            down_run.support_min_mm_s = s_support_speed;
            s_support_tick = now;
            DownEnter(DOWN_OVERRUN, now);
        }
        break;
    case DOWN_OVERRUN:
        if (DownOverrun(now, elapsed)) return MOTION_FAULT_TIMEOUT;
        break;
    case DOWN_LAND:
        if (!JointsAt(s_vertical)) return MOTION_FAULT_START_POSE;
        if (elapsed >= DOWN_LAND_MS){
            DownLand(elapsed);
            DownEnter(DOWN_BRAKE, now);
        }
        break;
    case DOWN_BRAKE:
        if (elapsed >= TEST_BRAKE_TIMEOUT_MS) return MOTION_FAULT_TIMEOUT;
        if (Stable(&s_down_stable, ChassisStopped() && LegTravelStopped() &&
                   DownJointAt(s_vertical) && DownLiftAt(0U, STEP_TUCK_MM) &&
                   DownLiftAt(2U, STEP_TUCK_MM), now)){
            DownEnter(DOWN_DONE, now);
            manual_status = M_READY;
        }
        break;
    default:
        return MOTION_FAULT_CONFIG;
    }

    // 跨首门保持双驱，按实测回直角退出一次，避免关节抖动反复接管。
    if (down_run.phase >= DOWN_WAIT_FIRST && down_run.dual_drive){
        down_run.chassis_assist_ms = now - s_down_return_start;
        if (down_run.waiting_support || down_run.phase >= DOWN_LAND ||
            down_run.chassis_assist_ms >= DOWN_CHASSIS_ASSIST_MS || JointsAt(s_vertical))
            down_run.dual_drive = 0U;
    }
    const float *goal = down_run.phase <= DOWN_WAIT_SECOND ? s_flat : s_vertical;
    float rate = down_run.phase <= DOWN_WAIT_SECOND ? DOWN_J60_SWING_RAD_S : DOWN_J60_RETURN_RAD_S;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; i++){
        float previous = s_joint_cmd[i];
        RampJoint(i, goal[i], rate, dt, 0U);
        if (previous != s_vertical[i] && s_joint_cmd[i] == s_vertical[i] && goal == s_vertical)
            s_down_target_ms[i] = now;
    }
    if (down_run.phase < DOWN_LAND){
        if (!s_down_front_started && DownJointAt(s_flat)){
            s_down_front_started = 1U;
            s_down_front_ms = now;
        }
        if (s_down_front_started)
            SetDownPairMm(0U, DownExtendMm(now - s_down_front_ms, DOWN_FRONT_MM,
                                          DOWN_FRONT_PEAK_RPM, DOWN_FRONT_RAMP_MS));
        if (down_run.phase >= DOWN_WAIT_SECOND)
            SetDownPairMm(2U, DownExtendMm(now - s_down_start - down_run.clear_ms[3],
                                          MANUAL_LIFT_MM, DOWN_REAR_PEAK_RPM, DOWN_REAR_RAMP_MS));
    }else if (down_run.phase == DOWN_LAND){
        DownLand(now - s_down_phase_ms);
    }
    return MOTION_FAULT_NONE;
}

// Check measured positions because ManualFreeze holds the feedback at timeout.
static uint8_t AtAscentEnd(void)
{
    if (!ChassisStopped() || !LegTravelStopped() || !LegJ60Still()) return 0U;
    for (uint8_t i = 0; i < LEG_FRONT_JOINT_NUM; ++i){
        if (!(fabsf(LegGetFrontJointAngle(i) - s_vertical[i]) <= J60_RETRACT_TOL_RAD)) return 0U;
    }
    for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
        if (!(fabsf(LegGetLiftMm(i) - STEP_TUCK_MM) <= STEP_LIFT_TOL_MM)) return 0U;
    }
    return 1U;
}

static uint8_t StartDown(uint8_t bus_ok, float dt)
{
    leg_fault = (ManualLegFault){0};
    manual_fault = ManualCheck(bus_ok, dt);
    if (manual_fault) return 0U;
    if (!(DOWN_DRIVE_MM_S > 0 && DOWN_DRIVE_MM_S <= CHASSIS_MAX_SPEED_MM_S &&
          DOWN_SPIN_START_MM > STEP_TUCK_MM && DOWN_SPIN_START_MM < DOWN_SPIN_FULL_MM &&
          DOWN_SPIN_FULL_MM <= STEP_HEIGHT_MM && DOWN_SPIN_FULL_MM <= MANUAL_LIFT_MM &&
          DOWN_CLEAR_MM > 0.0f && DOWN_ROLL_LIMIT_MM >= DOWN_CLEAR_MM &&
          DOWN_DRIVE_MM_S <= LEG_TRAVEL_MAX_MM_S && DOWN_J60_SWING_RAD_S > 0.0f &&
          DOWN_J60_RETURN_RAD_S > 0.0f)){
        manual_fault = MOTION_FAULT_CONFIG;
        return 0U;
    }
    manual_fault = MOTION_FAULT_START_POSE;
    if (s_manual){
        if (!AtAscentEnd()) return 0U;
    }else{
        if (!ChassisStopped() || !LegJ60Still() || (!JointsAt(s_home) && !JointsAt(s_vertical))) return 0U;
        for (uint8_t i = 0; i < LEG_LIFT_NUM; ++i){
            if (!(fabsf(LegGetLiftMm(i) - STEP_TUCK_MM) <= STEP_LIFT_TOL_MM)) return 0U;
        }
    }
    for (uint8_t p = 0; p < SENSOR_GATE_NUM; ++p){
        uint8_t i = s_gate_order[p];
        if (p != 2U && (!PhotoGateIsBlocked(i) || !sensor_gate[i].raw_blocked)){
            manual_fault = MOTION_FAULT_GATE;
            return 0U;
        }
    }
    ManualFreeze();
    down_run = (DownTrace){0};
    s_down_start = HAL_GetTick();
    s_down_front_started = 0U;
    DownEnter(DOWN_WAIT_LAST, s_down_start);
    manual_step = 0x0BU;
    manual_status = M_BUSY;
    manual_fault = 0U;
    j60_boot_status = BOOT_CONTROL;
    j60_calibrate = 3U;
    j60_cal_status = 13U;
    s_manual = 1U;
    return 1U;
}

// 按较短一侧实测伸出量预转。跨越回直切换时继续同一斜坡，收腿时不反向降速。
static void DownSpinUp(void)
{
    float rear = fminf(LegGetLiftMm(2U), LegGetLiftMm(3U));
    if (rear > DOWN_SPIN_START_MM && down_run.spin_fraction < 1.0f){
        float u = (rear - DOWN_SPIN_START_MM) / (DOWN_SPIN_FULL_MM - DOWN_SPIN_START_MM);
        down_run.spin_fraction = fmaxf(down_run.spin_fraction, DownEase(u));
    }
    if (!down_run.wheel_sampled && rear >= STEP_HEIGHT_MM){
        for (uint8_t i = 0; i < LEG_TRAVEL_NUM; ++i)
            down_run.wheel_at_height_mm_s[i] = LegTravelSpeedMmS(i);
        down_run.wheel_sampled = 1U;
    }
}

static uint8_t DownDriving(void)
{
    return down_run.phase <= DOWN_LAND && !down_run.waiting_support &&
           (down_run.phase != DOWN_LAND || s_support_speed > 0.0f);
}

static void PollDown(uint8_t cmd, uint8_t bus_ok, float dt)
{
    uint32_t now = 0U;
    if (down_run.phase == DOWN_RELEASED) return;
    if (cmd == 100U || !j60_calibrate){
        down_run.phase = DOWN_RELEASED;
        down_run.waiting_support = 0U;
        down_run.dual_drive = 0U;
        down_run.speed_mm_s = 0.0f;
        PollManual(100U, bus_ok, dt, 0U);
        return;
    }
    if (down_run.phase <= DOWN_DONE){
        MotionFault_t fault = ManualCheck(bus_ok, dt);
        if (!fault) fault = DownTracking();
        now = HAL_GetTick();
        uint8_t pause = cmd == 99U || s_abort_request || j60_calibrate != 3U;
        if (!fault && !pause && down_run.phase != DOWN_DONE)
            fault = DownAdvance(now, dt);
        if (!fault && !pause && DownDriving() && !down_run.dual_drive &&
            down_run.phase >= DOWN_WAIT_FIRST &&
            !ChassisCoast()) fault = MOTION_FAULT_CAN;
        if (fault || pause){
            down_run.failed_at = down_run.phase;
            down_run.waiting_support = 0U;
            down_run.phase = fault ? DOWN_FAILED : DOWN_PAUSED;
            manual_status = fault ? M_FAULT : M_PAUSED;
            manual_fault = fault;
            s_abort_request = 0U;
            ManualFreeze();
        }
    }
    uint8_t driving = DownDriving();
    float speed = DOWN_DRIVE_MM_S;
    if (down_run.phase == DOWN_OVERRUN) speed = s_support_speed;
    if (down_run.phase == DOWN_LAND) speed = DownLandSpeed(now - s_down_phase_ms);
    down_run.speed_mm_s = driving ? -speed : 0.0f;
    if (driving && down_run.phase >= DOWN_WAIT_SECOND && down_run.phase < DOWN_LAND &&
        !down_run.wheel_sampled) DownSpinUp();
    if (!driving) down_run.dual_drive = 0U;
    else if (down_run.phase == DOWN_WAIT_SECOND && down_run.spin_fraction > 0.0f)
        down_run.dual_drive = 1U;

    uint8_t travel_only = driving && !down_run.dual_drive && down_run.phase >= DOWN_WAIT_FIRST;
    if (driving && down_run.spin_fraction > 0.0f){
        LegSetTravelSpeed(WheelRpm(down_run.speed_mm_s * down_run.spin_fraction, LEG_TRAVEL_WHEEL_RADIUS_MM));
    }else if (driving){
        LegCoastTravel();
    }else{
        LegStopTravel();
    }
    // 切到腿轮单驱后底盘滑行。停车等支撑时两组轮均闭环给零速。
    if (!travel_only){
        ChassisSetOutputSpeed(WheelRpm(down_run.speed_mm_s, CHASSIS_WHEEL_RADIUS_MM));
        ChassisUpdate(dt);
    }
    LegUpdate(dt);
}

// 每轮先收后发。握手完成前不缓存动作命令，不重复发送使能。
static void PollJ60Boot(uint8_t cmd, float dt)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - s_boot_ms;
    if (cmd == 100U || s_abort_request || !j60_calibrate){
        StopCalibration(0U);
        return;
    }
    if (cmd) RejectManual(cmd, 2U);
    j60_calibrate = 1U;
    if (dt <= 0.0f || dt > STEP_MAX_PERIOD_S){
        StopCalibration(3U);
        return;
    }
    if (j60_boot_status == BOOT_SYNC){
        // 保持轮询与失能处理，启动延时不占用 CAN2 同步超时。
        if (elapsed < J60_BOOT_DELAY_MS) return;
        if (!LegSampleLiftZero()){
            if (elapsed - J60_BOOT_DELAY_MS >= J60_BOOT_SYNC_MS){
                manual_fault = MOTION_FAULT_START_POSE;
                StopCalibration(12U);
            }
            return;
        }
        if (elapsed - J60_BOOT_DELAY_MS >= J60_BOOT_SYNC_MS){
            MotionBusCaptureJ60Fault();
            StopCalibration(2U);
        }else if (MotionBusJ60Synced() && MotionBusJ60Ready() && MotionBusJ60Empty()){
            s_calibrating = 1U;
            if (!LegEnableJoints()){
                StopCalibration(9U);
                return;
            }
            j60_boot_status = BOOT_ENABLE;
            s_boot_ms = s_cal_tx_ms = now;
        }
        return;
    }
    if (!MotionBusJ60Synced() || !MotionBusJ60Ready()){
        MotionBusCaptureJ60Fault();
        StopCalibration(2U);
        return;
    }
    uint8_t enabled = LegJ60EnableState();
    if (enabled == 2U){
        StopCalibration(9U);
        return;
    }
    if (elapsed >= J60_BOOT_REPLY_MS){
        StopCalibration(4U);
        return;
    }
    if (j60_boot_status == BOOT_ENABLE){
        if (enabled != 1U || !MotionBusJ60Empty()) return;
        j60_boot_status = BOOT_FEEDBACK;
        s_boot_ms = now;
    }
    if (now - s_cal_tx_ms < STEP_JOINT_PERIOD_MS || !MotionBusJ60Empty()) return;
    if (!LegPollJ60Calibration((float)(now - s_cal_tx_ms) * 0.001f, 0U, 0U, 0U)){
        StopCalibration(9U);
        return;
    }
    s_cal_tx_ms = now;
    if (LegSampleBootZero()){
        j60_boot_status = BOOT_READY;
        j60_cal_status = 1U;
        if (manual_fault == MOTION_FAULT_START_POSE) manual_fault = 0U;
    }
}

void MotionUpdate(float dt_s)
{
    uint8_t bus_ok, range_ok, gates;
    float distance_mm;
    MotionFault_t reason;

    // 手动、标定和 CAN 未就绪时也持续采样，遮挡事件只在本周期有效。
    SensorUpdate(dt_s);
    gates = GateEvents();
    bus_ok = MotionBusPoll();
    uint8_t cmd = manual_cmd;
    if (cmd) manual_cmd = 0U;
    if (cmd == 10U && !s_manual) s_ascent_cmd_ms = HAL_GetTick();
    // 只续接本次一键启动。新指令、暂停或异常取消续接。
    if (s_run_after_vertical){
        if (cmd || s_abort_request || !s_bus_ready || !bus_ok || manual_fault ||
            j60_boot_status != BOOT_CONTROL || j60_calibrate != 3U ||
            !s_calibration_only || manual_status == M_PAUSED || manual_status == M_FAULT){
            s_run_after_vertical = 0U;
        }else if (j60_cal_status == 11U && manual_status == M_READY){
            s_run_after_vertical = 0U;
            cmd = 10U;
        }
    }
    // 只在直立到位后重试启动检查，期间保持 J60 控制，不输出升降或推进命令。
    uint8_t retry = 0U;
    if (s_pending_lift_cmd){
        uint32_t elapsed = HAL_GetTick() - s_pending_lift_ms;
        if (!cmd && !s_abort_request && s_bus_ready && !s_manual &&
            j60_boot_status == BOOT_CONTROL && s_calibration_only &&
            j60_calibrate == 3U && j60_cal_status == 11U){
            if (elapsed <= MANUAL_START_RETRY_MS){
                cmd = s_pending_lift_cmd;
                retry = 1U;
            }else{
                manual_fault = MOTION_FAULT_LEG;
            }
        }
        s_pending_lift_cmd = 0U;
    }
    if (!s_bus_ready){
        j60_calibrate = 0U;
        if (cmd) manual_fault = MOTION_FAULT_CAN;
        return;
    }
    leg_offline_now = LegGetOfflineCode();
    if (down_run.phase != DOWN_OFF){
        PollDown(cmd, bus_ok, dt_s);
        return;
    }
    // 0x0C acknowledges an ascent timeout only. B requires a separate command.
    if (cmd == 0x0CU && s_manual){
        if (manual_status == M_FAULT && manual_fault == MOTION_FAULT_TIMEOUT &&
            gate_run.phase == RUN_FAILED &&
            (manual_step == MS_RETRACT || manual_step == MS_FINISH) &&
            !s_abort_request && !s_start_request && j60_calibrate == 3U &&
            !ManualCheck(bus_ok, dt_s) && AtAscentEnd()){
            s_parallel_return = 0U;
            gate_run.phase = RUN_DONE;
            manual_step = MS_FINISH;
            manual_fault = MOTION_FAULT_NONE;
            ManualReady();
        }else if (manual_status == M_FAULT){
            RecordManualReject(cmd, 4U);
        }
        cmd = 0U;
    }
    if (cmd == 0x0BU && !s_abort_request && !s_start_request && j60_calibrate &&
        ((s_manual && manual_status == M_READY && manual_step == MS_FINISH) ||
         (!s_manual && s_calibration_only && (j60_boot_status == BOOT_READY ||
          (j60_boot_status == BOOT_CONTROL && j60_cal_status == 11U))))){
        if (StartDown(bus_ok, dt_s)){
            PollDown(0U, bus_ok, dt_s);
            return;
        }
        cmd = 0U;
    }
    if (s_manual){
        PollManual(cmd, bus_ok, dt_s, gates);
        return;
    }
    if (j60_boot_status >= BOOT_SYNC && j60_boot_status <= BOOT_FEEDBACK){
        PollJ60Boot(cmd, dt_s);
        return;
    }
    if (j60_boot_status == BOOT_RELEASED || j60_boot_status == BOOT_FAILED){
        j60_calibrate = 0U;
        if (cmd && cmd != 100U) RejectManual(cmd, 1U);
        return;
    }
    if (j60_boot_status == BOOT_READY){
        if (cmd == 100U || s_abort_request || !j60_calibrate){
            StopCalibration(0U);
            return;
        }
        if (!MotionBusJ60Synced() || !MotionBusJ60Ready()){
            MotionBusCaptureJ60Fault();
            StopCalibration(2U);
            return;
        }
        if (!LegIsFrontJointOnline(0U) || !LegIsFrontJointOnline(1U)){
            StopCalibration(9U);
            return;
        }
        if (cmd == 10U && manual_step == 0U && j60_calibrate == 1U &&
            s_state == MOTION_IDLE && !s_outputs_enabled && !s_waiting_ready &&
            !s_start_request && bus_ok){
            s_run_after_vertical = 1U;
            cmd = MS_VERTICAL;
        }
        if (cmd == 1U || j60_calibrate == 2U || j60_calibrate == 3U)
            j60_boot_status = BOOT_CONTROL;
    }
    if (cmd == 1U && s_state == MOTION_IDLE && !s_outputs_enabled && !s_waiting_ready &&
        !s_start_request && !s_abort_request){
        j60_calibrate = 3U;
        manual_fault = 0U;
    }else if (cmd == 100U || s_abort_request){
        j60_calibrate = 0U;
    }else if (cmd == 99U && s_calibration_only && j60_calibrate == 3U){
        j60_calibrate = 2U;
    }else if ((cmd == MS_LIFT || cmd == 10U) && s_calibration_only && j60_calibrate == 3U && j60_cal_status == 11U){
        if (!retry) leg_fault = (ManualLegFault){0};
        manual_fault = ManualCheck(bus_ok, dt_s);
        if (manual_fault == MOTION_FAULT_LEG){
            uint32_t now = HAL_GetTick();
            if (!retry) s_pending_lift_ms = now;
            if (now - s_pending_lift_ms < MANUAL_START_RETRY_MS){
                s_pending_lift_cmd = cmd;
                manual_fault = MOTION_FAULT_NONE;
            }
        }else if (retry){
            leg_fault = (ManualLegFault){0};
        }
        if (!s_pending_lift_cmd && !manual_fault && (!JointsAt(s_vertical) || !LegJ60Still())) manual_fault = MOTION_FAULT_START_POSE;
        for (uint8_t i = 0; !s_pending_lift_cmd && !manual_fault && i < LEG_LIFT_NUM; i++){
            if (!(fabsf(LegGetLiftMm(i) - STEP_TUCK_MM) <= UP_START_LIFT_TOL_MM)) manual_fault = MOTION_FAULT_START_POSE;
        }
        if (manual_fault == MOTION_FAULT_START_POSE) RejectManual(cmd, 5U);
        if (!s_pending_lift_cmd && !manual_fault && cmd == 10U){
            if (!(TEST_TRAVEL_MM_S > 0 && TEST_TRAVEL_MM_S <= LEG_TRAVEL_MAX_MM_S &&
                  TEST_CHASSIS_MM_S > 0 && TEST_CHASSIS_MM_S <= CHASSIS_MAX_SPEED_MM_S &&
                  UP_REAR_CLEAR_MM_S > 0 && UP_REAR_CLEAR_MM_S <= TEST_TRAVEL_MM_S &&
                  UP_REAR_CLEAR_MM_S <= TEST_CHASSIS_MM_S &&
                  UP_EXIT_DISTANCE_MM >= 0.0f)){
                manual_fault = MOTION_FAULT_CONFIG;
            }
        }
        if (!manual_fault && !s_pending_lift_cmd){
            ManualFreeze();
            s_manual = 1U;
            manual_step = MS_LIFT;
            manual_status = M_PAUSED;
            j60_cal_status = 13U; // 手动分步接管
            PollManual(MS_LIFT, bus_ok, dt_s, 0U);
            if (cmd == 10U && manual_status == M_BUSY){
                gate_run = (RunTrace){ .phase = RUN_LIFT };
                s_lift_drive_started = s_waiting_clear = s_gates_clear.tracking = 0U;
                s_run_ms = HAL_GetTick();
                gate_run.vertical_ms = s_run_ms - s_ascent_cmd_ms;
            }
            return;
        }
    }else if (cmd){
        RejectManual(cmd, (cmd == MS_LIFT || cmd == 10U) && manual_step == MS_VERTICAL ? 2U : 1U);
    }
    if (j60_calibrate && !s_calibration_only){
        if (j60_calibrate <= 3U && s_state == MOTION_IDLE && !s_outputs_enabled &&
            !s_waiting_ready && !s_start_request && !s_abort_request){
            s_calibration_only = 1U;
        }else{
            j60_calibrate = 0U;
            j60_cal_status = 5U;
        }
    }
    if (s_calibration_only){
        PollCalibration(MotionBusJ60Ready(), dt_s);
        if (j60_calibrate == 3U){
            manual_step = MS_VERTICAL;
            if (j60_cal_status == 11U){
                if (manual_status != M_READY) ManualReady();
            }else{
                manual_status = j60_cal_status == 12U ? M_PAUSED : M_BUSY;
            }
        }else if (manual_step == MS_VERTICAL){
            manual_status = j60_calibrate == 2U ? M_PAUSED : (j60_cal_status ? M_FAULT : M_IDLE);
        }
        return;
    }
    range_ok = MotionReadDistanceMm(&distance_mm);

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
            Advance(now, gates, distance_mm);
            if (s_state != MOTION_FAULT){
                ApplyTargets(dt_s, distance_mm);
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
