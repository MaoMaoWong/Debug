#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#define MOTION_AUTO_START          0U // 0 等待 MotionStart()，1 上电就绪后自动运行一次
#define MOTION_START_TIMEOUT_MS    3000U // 启动就绪超时（ms）
#if MOTION_AUTO_START != 0U && MOTION_AUTO_START != 1U
#error MOTION_AUTO_START must be 0 or 1
#endif

/* 安装方向，1 正向，-1 反向 */
#define CHASSIS_DIRS               { 1, 1 }      // 底盘方向，左、右
#define LEG_LIFT_DIRS              { 1, 1, 1, 1 } // 升降方向，左前、右前、左后、右后
#define LEG_TRAVEL_DIRS            { 1, 1 }      // 后轮方向，左、右
#define CHASSIS_GEARRATIO          (3591.0f / 187.0f) // 底盘减速比
#define LEG_GEARRATIO              (3591.0f / 187.0f) // 升降减速比
#define CHASSIS_MAX_SPEED_RPM      6000.0f       // 底盘电机轴转速上限（rpm）
#define LEG_TRAVEL_MAX_RPM         200.0f        // 后轮输出轴转速上限（rpm）
#define LEG_LIFT_MIN_RAD           (-0.174532925f) // 升降角度下限（rad）
#define LEG_LIFT_MAX_RAD           3.4906585f     // 升降角度上限（rad）

/* DT35 格式 3，正对台阶 */
#define STEP_DT35_INDEX            0U            // CAN1 通道 0~3，对应 0x611~0x614
#define STEP_DT35_OFFSET_M         0.0f          // 测距加性偏移（m）
#define STEP_DT35_TIMEOUT_MS       50U           // 测距超时（ms）
#define STEP_DT35_MIN_M            0.05f         // 有效距离下限（m）
#define STEP_DT35_MAX_M            6.0f          // 有效距离上限（m）
#define STEP_DISTANCE_M            0.35f         // 停车距离（m）
#define STEP_DISTANCE_TOL_M        0.02f         // 停车距离容差（m）
#define STEP_SLOW_ZONE_M           0.15f         // 目标距离前的慢行区长度（m）
#define SENSOR_GATE_ACTIVE_LEVEL   0U            // 遮挡电平，0 低、1 高
#define SENSOR_GATE_DEBOUNCE_S     0.005f        // 消抖时间（s）

/* 行驶速度 */
#define STEP_APPROACH_RPM          1500.0f       // 底盘接近速度（电机轴 rpm）
#define STEP_CREEP_RPM             350.0f        // 底盘慢行速度（电机轴 rpm）
#define STEP_CLIMB_RPM             1500.0f       // 底盘接管速度（电机轴 rpm）
#define STEP_TRAVEL_RPM            40.0f         // 后轮推进速度（输出轴 rpm）

/* 升降输出轴 */
#define STEP_LIFT_RAD              2.61799388f    // 抬升目标（rad）
#define STEP_TUCK_RAD              0.0f           // 收回目标（rad），上电位置为零
#define STEP_LIFT_TOL_RAD          0.034906585f   // 收回容差（rad）
#define STEP_FRONT_CLEAR_RAD       STEP_LIFT_TOL_RAD // 前腿避障允许的剩余角度（rad）
#define STEP_LIFT_RATE_RAD_S       2.0943951f     // 升降目标变化率（rad/s）

/* J60 绝对角度 */
#define STEP_VERTICAL_RAD          { -1.5707963f, -1.5707963f } // 左、右竖直角（rad）
#define STEP_FLAT_RAD              { -0.1745329f, -0.1745329f } // 左、右避障角（rad）
#define STEP_JOINT_TOL_RAD         0.05f         // 关节到位容差（rad）
#define STEP_JOINT_RATE_RAD_S      1.5f          // 关节目标变化率（rad/s）
#define STEP_JOINT_PERIOD_MS       4U            // 关节发帧周期（ms）
#define STEP_MOTOR_TIMEOUT_MS      20U           // 电机反馈超时（ms）
#define STEP_M3508_TEMP_LIMIT_C    95U           // M3508 过热阈值（℃）

#define STEP_MAX_PERIOD_S          0.005f        // 控制周期上限（s）
#define STEP_STABLE_MS             100U          // 到位保持时间（ms）
#define STEP_APPROACH_TIMEOUT_MS   5000U         // 接近台阶超时（ms）
#define STEP_VERTICAL_TIMEOUT_MS   3000U         // 前腿竖直超时（ms）
#define STEP_LIFT_TIMEOUT_MS       5000U         // 抬升等门1超时（ms）
#define STEP_FRONT_TIMEOUT_MS      5000U         // 前腿避障等门2超时（ms）
#define STEP_CLIMB_TIMEOUT_MS      5000U         // 底盘接管等门3超时（ms）
#define STEP_REAR_TIMEOUT_MS       3000U         // 后腿回收等门4超时（ms）
#define STEP_FINISH_TIMEOUT_MS     3000U         // 停车后收腿超时（ms）
#define STEP_STOP_DELAY_MS         200U          // 门4触发后继续行驶时间（ms）
#if STEP_DT35_INDEX > 3 || STEP_JOINT_PERIOD_MS == 0
#error Invalid motion configuration
#endif
#endif
