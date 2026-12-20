#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#define MOTION_AUTO_START          0U // 0 上电 J60 零力矩握手，等待手动指令；1 原整车自动流程
#define MOTION_START_TIMEOUT_MS    3000U // 启动就绪超时（ms）
#if MOTION_AUTO_START != 0U && MOTION_AUTO_START != 1U
#error MOTION_AUTO_START must be 0 or 1
#endif

/* 安装方向，1 正向，-1 反向 */
#define CHASSIS_DIRS               { 1, -1 }     // 前进时底盘 ID1 正向，ID2 反向
#define LEG_LIFT_DIRS              { 1, -1, -1, 1 } // 伸出为正，左前（待复测）、右前、左后、右后
#define LEG_TRAVEL_DIRS            { 1, -1 }     // 前进时左后轮 ID5 角度增大，右后轮 ID6 角度减小

/* 长度 mm，线速度 mm/s。轮子按减速箱输出轴直连计算。 */
#define CHASSIS_WHEEL_RADIUS_MM      (103.0f / 2.0f) // 前轮 M3508，直径 103 mm
#define LEG_TRAVEL_WHEEL_RADIUS_MM   (40.0f / 2.0f)  // 后轮 M2006，直径 40 mm
#define CHASSIS_GEARRATIO          (3591.0f / 187.0f)
#define LEG_GEARRATIO              (3591.0f / 187.0f)
#define LIFT_ZERO_SAMPLES          50U           // Fresh sets of four motor positions
#define LIFT_ZERO_SPAN_MM          0.10f         // Maximum peak-to-peak motion
#define LIFT_ZERO_STILL_RPM        10.0f         // Rotor speed, absolute
#define LIFT_SPEED_FF_GAIN         0.70f         // Motor trajectory rpm -> outer PID output
#define FRONT_RETRACT_FF_GAIN      0.90f         // 第 4 步前腿收回速度前馈
#define CHASSIS_FF_RAW_PER_RPM     0.20f         // Speed target -> raw current command
#define CHASSIS_FF_MAX_RAW         500.0f
#define CHASSIS_MAX_SPEED_MM_S     1685.05f
#define LEG_TRAVEL_MAX_MM_S        800.0f

/* DT35 格式 3，正对台阶 */
#define STEP_DT35_INDEX            0U            // CAN1 通道 0~3，对应 0x611~0x614
#define STEP_DT35_OFFSET_MM        0.0f          // 测距加性偏移
#define STEP_DT35_TIMEOUT_MS       50U           // 测距超时（ms）
#define STEP_DT35_MIN_MM           50.0f
#define STEP_DT35_MAX_MM           6000.0f
#define STEP_DISTANCE_MM           350.0f        // 停车距离
#define STEP_DISTANCE_TOL_MM       20.0f         // 停车距离容差
#define STEP_SLOW_ZONE_MM          150.0f        // 目标距离前的慢行区长度
#define SENSOR_GATE_FRONT_TO_REAR  {2U, 0U, 3U, 1U} // 车头到车尾的 sensor_gate 下标
#define SENSOR_GATE_ACTIVE_LEVEL   1U            // NPN 常开，遮挡时光耦输出高电平
#define SENSOR_GATE_DEBOUNCE_S     0.005f        // 消抖时间（s）

/* 行驶速度（mm/s） */
#define DRIVE_SPEED_MM_S           600.0f
#define STEP_APPROACH_MM_S         DRIVE_SPEED_MM_S      // 底盘接近
#define STEP_CREEP_MM_S            DRIVE_SPEED_MM_S       // 底盘近距离接近
#define STEP_CLIMB_MM_S            DRIVE_SPEED_MM_S      // 底盘接管
#define STEP_TRAVEL_MM_S           DRIVE_SPEED_MM_S        // M2006 后轮推进

/* 连贯测试，速度单位 mm/s。 */
#define TEST_TRAVEL_MM_S           STEP_TRAVEL_MM_S
#define TEST_LIFT_DRIVE_START_MM   278.0f        // 四腿均到达后允许推进，梯形轨迹距到顶约 80 ms
#define TEST_LIFT_DRIVE_MM_S       DRIVE_SPEED_MM_S
#define TEST_LIFT_DRIVE_MAX_MS     200U
#define TEST_CHASSIS_MM_S          DRIVE_SPEED_MM_S        // sensor_gate[3] 触发时底盘 3508 接管
#define UP_REAR_CLEAR_MM_S         523.0f        // 260 ms 收腿期间比 600 mm/s 少走约 20 mm
#define UP_SECOND_DECEL_MS         100U          // 第二门首次遮挡起的线性减速时间
#if !UP_SECOND_DECEL_MS
#error Invalid ascent deceleration duration
#endif
#define UP_EXIT_DISTANCE_MM        120.0f        // 后腿收稳后继续前进的距离
#define TEST_CHASSIS_TIMEOUT_MS    5000U         // 底盘接管后等待后腿到位的上限
#define TEST_GATE_CLEAR_TIMEOUT_MS 2000U         // 升到位后等待动作门稳定通光的上限
#define TEST_DRIVE_TIMEOUT_MS      15000U        // 2006 推进至 sensor_gate[3] 的上限
#define TEST_STOP_MM_S             5.0f          // 底盘两轮低于此速度后确认停车
#define TEST_BRAKE_TIMEOUT_MS      2000U
#define UP_STOP_MM_S               10.0f         // 仅上台阶结束时的停车判定
#define UP_BRAKE_TIMEOUT_MS        3000U         // 已发停车指令后的确认上限

/* 下台阶 0x0B，速度为倒车速率，方向在输出时取负。 */
#define DOWN_DRIVE_MM_S            DRIVE_SPEED_MM_S
#define DOWN_J60_RETURN_RAD_S      5.40f         // 下台阶第二道门通光后，J60 回直角速度
#define DOWN_CHASSIS_ASSIST_MS     320U          // J60 回直期间底盘与腿轮同速驱动的最长时间
#define DOWN_J60_RETURN_LAG_RAD    0.24f         // 仅回直方向的跟随滞后，约 13.75°
#define DOWN_J60_SETTLE_MS         100U          // 目标到达竖直后保留跟随容差的最长时间
#define DOWN_FRONT_MM              MANUAL_LIFT_MM // 前后支撑等高
#define DOWN_FRONT_PEAK_RPM        4800U         // 下阶前腿伸出，3508 电机轴峰值
#define DOWN_REAR_PEAK_RPM         6000U         // 下阶后腿伸出，3508 电机轴峰值
#define DOWN_FRONT_RAMP_MS         40U           // 前腿伸出时加减速各用时
#define DOWN_REAR_RAMP_MS          60U           // 后腿伸出时加减速各用时
#define DOWN_SPIN_START_MM         200.0f        // 两侧后腿均伸至此处后开始预转
#define DOWN_SPIN_FULL_MM          280.0f        // 腿轮目标线速度与底盘一致
#define DOWN_CLEAR_MM              150.0f        // 首门后允许下降的最小指令位移
#define DOWN_ROLL_LIMIT_MM         240.0f        // 四腿伸出且关节接近竖直，等待稳定时的指令位移上限
#define DOWN_SUPPORT_RAMP_MS       200U          // 用于距离保护的满速制动时间
#define DOWN_OVERRUN_TIMEOUT_MS    2250U         // 保持原首门后的总超时
#if !DOWN_SUPPORT_RAMP_MS
#error Invalid support speed profile
#endif
#define DOWN_SUPPORT_TIMEOUT_MS    2000U         // 额外停车等回直和四腿到位的上限
#define DOWN_LAND_MS               620U
#define DOWN_END_TUCK_TOL_MM       3.0f          // 仅下阶落地停车时检查四腿收回位置
#define DOWN_LAND_EARLIEST_MS      151U          // 首门后最早请求，仍须达到最小位移并确认稳定
#if DOWN_LAND_EARLIEST_MS >= DOWN_OVERRUN_TIMEOUT_MS
#error Invalid earliest landing time
#endif
#define DOWN_LAND_RAMP_MS          120U          // 车身下降起步和落地各用时
#if !DOWN_LAND_RAMP_MS || 2U * DOWN_LAND_RAMP_MS > DOWN_LAND_MS
#error Invalid landing ramp
#endif
#define DOWN_GATE_TIMEOUT_MS       5000U
#if !DOWN_FRONT_PEAK_RPM || !DOWN_REAR_PEAK_RPM || !DOWN_FRONT_RAMP_MS || !DOWN_REAR_RAMP_MS || !DOWN_LAND_MS
#error Invalid descent duration
#endif

/* 分步与连贯测试共用的腿部轨迹。 */
#define MANUAL_LIFT_DURATION_MS    470U          // 四腿伸出总时间，含加减速
#define MANUAL_LIFT_RAMP_MS        80U           // 起步和到顶各用时
#define MANUAL_RETRACT_DURATION_MS 350U          // 前腿收回总时间，含加减速，不含前摆提前量
#define FRONT_RETRACT_RAMP_MS      50U           // 前腿收回起步和制动各用时
#define REAR_RAMP_MS               30U           // 上阶后腿收回时加速、制动各用时
#define REAR_MAX_DELAY_MS          100U          // Bounded stretch under load
#define MANUAL_REAR_RETRACT_MS     260U          // 第 7 步后腿收回，扣除单个斜坡后保持 230 ms
#define MANUAL_LIFT_ERROR_MM       10.0f
#define MANUAL_FRONT_RETRACT_LAG_MM 12.0f        // 步骤 4 前腿收回轨迹中的允许滞后
#define MANUAL_REAR_RETRACT_LAG_MM 15.0f         // 步骤 7 后腿收回轨迹中的允许滞后
#define MANUAL_PUSH_TOL_MM         1.0f          // 第2步已到位后手推保持就绪的容差
#define MANUAL_PUSH_JOINT_TOL_RAD  0.05235988f   // 第2步承重、手推及切换到第4步时 J60 允许偏差 ±3°
#define J60_AVOID_RAD_S            (15.49f * 0.90f) // 第 4 步前摆，J60-10 在 24 V 下最大转速的 90%
#define J60_AVOID_VELOCITY_FF_GAIN 1.0f          // 前摆按轨迹速度全量前馈
#define J60_AVOID_KP               90.0f         // 仅第 4 步前摆的位置比例增益
#define J60_AVOID_ACCEL_RAD_S2     200.0f        // 约 70 ms 加速到 13.941 rad/s
#define MANUAL_JOINT_RAD_S         3.5f          // 上阶回直
#define DOWN_J60_SWING_RAD_S       3.5f          // 下阶前摆
#define MANUAL_JOINT_LEAD_MS       130U          // 前摆先于前腿收回，0 表示同步
#define MANUAL_POSE_TIMEOUT_MS     8000U         // 非升降步骤
#define MANUAL_LIFT_TIMEOUT_MS     40000U        // 共用于伸出和收回
#if !MANUAL_LIFT_RAMP_MS || 2U * MANUAL_LIFT_RAMP_MS > MANUAL_LIFT_DURATION_MS || MANUAL_LIFT_DURATION_MS >= MANUAL_LIFT_TIMEOUT_MS
#error Invalid lift ramp or duration
#endif
#if !FRONT_RETRACT_RAMP_MS || 2U * FRONT_RETRACT_RAMP_MS > MANUAL_RETRACT_DURATION_MS || \
    MANUAL_RETRACT_DURATION_MS + MANUAL_JOINT_LEAD_MS >= MANUAL_LIFT_TIMEOUT_MS
#error Invalid front retraction duration
#endif
#if !REAR_RAMP_MS || 2U * REAR_RAMP_MS > MANUAL_REAR_RETRACT_MS || MANUAL_REAR_RETRACT_MS + REAR_MAX_DELAY_MS >= MANUAL_LIFT_TIMEOUT_MS
#error Invalid rear retraction duration
#endif

/* 齿轮直接驱动齿条，位移 = 分度圆半径 × 输出轴弧度。 */
#define LEG_LIFT_PITCH_RADIUS_MM   36.0f
#define STEP_HEIGHT_MM             300.0f        // 台阶高度
#define STEP_LIFT_MM               310.0f        // 四腿从完全收回起的伸出量
#define STEP_TUCK_MM               0.0f          // 完全收回上电
#define MANUAL_LIFT_MM             STEP_LIFT_MM  // 手动使用完整行程
#define MANUAL_LIFT_RATE_MM_S         ((MANUAL_LIFT_MM - STEP_TUCK_MM) * 1000.0f / (MANUAL_LIFT_DURATION_MS - MANUAL_LIFT_RAMP_MS))
#define MANUAL_RETRACT_RATE_MM_S      ((MANUAL_LIFT_MM - STEP_TUCK_MM) * 1000.0f / MANUAL_RETRACT_DURATION_MS)
#define LEG_LIFT_MIN_MM            (-3.141593f)
#define LEG_LIFT_MAX_MM            410.0f        // 软件上限，机械行程另有余量
#define STEP_LIFT_TOL_MM           3.0f
#define UP_START_LIFT_TOL_MM       5.0f          // 仅直立后启动顶升时检查四腿收回位置
#define STEP_FRONT_CLEAR_MM        STEP_LIFT_TOL_MM
#define STEP_LIFT_RATE_MM_S        37.6991f

/* J60 传动比 1:1，初始行驶姿态为机械零位。编码器偏移按左、右排列。
 * 从行驶姿态到竖直支撑，左负转，右顺时针正转。 */
#define LEG_J60_ID_BASE            3U            // CAN2 左前 ID3，右前 ID4
#define J60_ZERO_SAMPLES           25U           // Fresh feedback pairs at boot
#define J60_ZERO_SPAN_RAD          0.00349f      // Max peak-to-peak motion (0.2 deg)
#define J60_ZERO_RAD               { -0.182533264f, -0.047416687f }
#define J60_LOCK_STILL_RAD_S       0.1f          // 两侧连续静止后才锁存
#define J60_TRACK_ERROR_RAD        0.12f         // 常规关节跟踪误差上限
#define J60_AVOID_TRACK_ERROR_RAD  (9.0f * 0.01745329252f) // 仅第 4 步向前摆动避障，9°
#define J60_LOCK_ERROR_RAD         0.08f         // 偏离锁定点过大时退出
#define J60_VELOCITY_FF_GAIN       0.80f         // Fraction of signed trajectory velocity
#define J60_TEST_VERTICAL_MS       550U         // 71.625° 平滑过渡
#define J60_TEST_START_TOL_RAD     0.035f        // 两侧都应在机械零位附近（约 2°）
#define J60_RETRACT_TOL_RAD        0.08726646f   // Steps 7 and 9: +/-5 deg
#define J60_TEST_END_TOL_RAD       0.0174533f    // 直立到位容差（约 1°）
#define STEP_VERTICAL_DEG          (90.0f - 18.375f) // 行驶零位到直立的相对转角
#define STEP_VERTICAL_RAD          { -STEP_VERTICAL_DEG * 0.01745329252f, STEP_VERTICAL_DEG * 0.01745329252f }
#define STEP_AVOID_EXTRA_DEG       80.0f        // 从竖直继续向车头旋转
#define STEP_AVOID_RAD             ((STEP_VERTICAL_DEG + STEP_AVOID_EXTRA_DEG) * 0.01745329252f)
#define STEP_FLAT_RAD              { -STEP_AVOID_RAD, STEP_AVOID_RAD }
#define STEP_JOINT_TOL_RAD         0.05f         // 关节到位容差（rad）
#define STEP_JOINT_RATE_RAD_S      2.25f          // 关节目标变化率（rad/s）
#define J60_BOOT_DELAY_MS          2000U         // 上电或复位后，首次使能前等待 J60 初始化
#define J60_BOOT_SYNC_MS           3000U         // 等待结束后允许 CAN2 同步的时间
#define J60_BOOT_REPLY_MS          500U          // 使能应答、上电校零各自超时
#define STEP_JOINT_PERIOD_MS       4U            // 关节发帧周期（ms）
#define J60_AVOID_PERIOD_MS        2U            // 第 4 步前摆时两侧同步发帧
#define STEP_MOTOR_TIMEOUT_MS      20U           // 电机反馈超时（ms）
#define MANUAL_START_RETRY_MS      50U           // 直立转升降前等待腿部反馈恢复的最长时间
#define STEP_M3508_TEMP_LIMIT_C    95U           // M3508 过热阈值（℃）

#define STEP_MAX_PERIOD_S          0.005f        // 控制周期上限（s）
#define STEP_STABLE_MS             100U          // 到位保持时间（ms）
#define STEP_APPROACH_TIMEOUT_MS   5000U         // 接近台阶超时（ms）
#define STEP_VERTICAL_TIMEOUT_MS   10000U        // 前腿竖直超时（ms）
#if J60_TEST_VERTICAL_MS == 0 || J60_TEST_VERTICAL_MS + STEP_STABLE_MS >= STEP_VERTICAL_TIMEOUT_MS
#error Invalid J60 test duration
#endif
#define STEP_LIFT_TIMEOUT_MS       5000U         // 抬升等门1超时（ms）
#define STEP_FRONT_TIMEOUT_MS      5000U         // 前腿避障等门2超时（ms）
#define STEP_CLIMB_TIMEOUT_MS      5000U         // 底盘接管等门3超时（ms）
#define STEP_REAR_TIMEOUT_MS       3000U         // 后腿回收等门4超时（ms）
#define STEP_FINISH_TIMEOUT_MS     3000U         // 停车后收腿超时（ms）
#define STEP_STOP_DELAY_MS         200U          // 门4触发后继续行驶时间（ms）
#if STEP_DT35_INDEX > 3 || STEP_JOINT_PERIOD_MS == 0 || J60_AVOID_PERIOD_MS == 0
#error Invalid motion configuration
#endif
#endif
