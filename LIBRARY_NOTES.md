# 2027LIMITI-ROBOCON_underlying_library 通读笔记

> 位置：`.\2027LIMITI-ROBOCON_underlying_library`（分支 `main`，HEAD `edfe38f`，2026.12.07）
>
> **2026.12.07 拉取更新**（`0f8a2ce` → `edfe38f`，14 个提交）要点：
> 1. **DT35 的 CAN ID 改为 `0x611–0x614`**（原来 0x301–0x304），解析改为
>    `index = Identifier - DT35_ID_MIN`，头注释与代码不一致的老问题一并消解。
> 2. **新旧高擎的符号冲突已彻底解决**：`HighTorque_driver` 整体重写（`#error` 那段
>    已不存在，可编译）；S2 改名 `HighTorqueS2_t` / `HighTorqueS2[]` / `HIGHTORQUES2_NUM`。
> 3. **`peripheral_common/log_common.*`、`frame_unpack_common.*`、`tools/log_decoder.py`
>    全部删除** → CAN 日志那条链路已下线，日志只剩 `debuglog_sys`。
> 4. `upper_computer` 重构：`debuglog_receive` 删除，合并为新的 `communication_debuglog`
>    包；`USB_communication` 增加 `src/` 子目录。
> 5. 灯带 DMA bug 修复、码盘驱动小优化、新增 `patch/lower_computer.sct`。
> 6. **`MG4005_Init` 仍未给 `Motor->Handle` 赋值**（老 bug 依旧在，见 5.2）。
>
> 编码提醒：库里的 `.c/.h` 是 **GBK/GB2312** 编码（UTF-8 打开中文注释会乱码），
> 编辑时把编辑器编码切成 GBK，否则中文注释会被破坏。
> 用途：RoboCon 2027 下位机的**驱动库 + 算法库**，不含应用层逻辑。所有模块都是"零件"，
> 由各个工程（LEG / Handler_27 / MOTORTEST / VALVE / UPRE）按需拷进自己的
> `APP/common`、`APP/driver` 目录编译。
> 本文档记录：模块职责、统一接口范式、调试必知语义、以及已知缺陷清单。

---

## 1. 总体分层

```
应用层（不在本仓库）  Core/  main.c、freertos.c、各个 task
──────────────────────────────────────────────
算法层   algorithm_math_common/   PID / 模糊PID / 滤波 / 卡尔曼 / PLL / ILC / LADRC / 滑模 / MIT / 规划
数据结构 data_structure/          C++ 环形队列模板
调试层   debug_and_log/           debuglog_sys（UART+USB）、WS2812
外设层   peripheral_common/       FDCAN、串口防粘包、RS485、CAN 日志、USB CDC
驱动层   motor_driver/            14 种电机
        sensor_driver/            6 种传感器（含 DT35 的 L6360+IO-Link 全栈）
参考     vesc_firmware/           VESC bldc 固件全量源码（第三方，非自研）
```

**语言混合**：`math_common.cpp` / `filter_common.cpp` / `data_structure.hpp` /
`debuglog_sys.hpp` 是 **C++（模板、variant、array）**，其余是 C。STM32 工程必须开 C++ 编译。

---

## 2. 统一接口范式（所有驱动都长这样，这是理解本库的钥匙）

| 类别 | 命名 | 说明 |
|---|---|---|
| 初始化 | `XXXInit` / `XXXGroupInit` | 只能调一次；多数会写全局数组 |
| 周期调用 | `XXXUpdate` / `XXXGroupUpdate` | **不要在里面写死循环/延时**；算控制量并发送 |
| 反馈解析 | `XXXParseFeedback` / `XXXDataProcess` | 在 CAN/UART 接收回调里调，ID 分发给对应电机 |
| 目标设定 | `XXXSetSpeed/SetPosition/SetTorque/SetMIT` | 只改目标值，不动总线 |

**全局实例惯例**：数组在 `.c` 里定义、`.h` 里 `extern`（`M3508[]`、`GM6020[]`、`HT_Motor[]`、
`GO8010[]`、`MG4005_Group[]`、`Yis512`、`dt35_group`、`J100Group`…）。

**反馈结构体惯例**：每个驱动都有 `Ack`(0/1 在线)、`UpdateCount`、`LastUpdateMs`，
由 `XXXUpdate` 按超时清 `Ack`。超时普遍是 **50 ms**（M3508 例外，见驱动表）。

---

## 3. 模块清单

### 3.1 algorithm_math_common

| 文件 | 作用 | 关键点 |
|---|---|---|
| `pid_common` | 单环/串级/三级/并联 PID + Mamdani 模糊自整定 | **积分微分都不乘 dt** |
| `math_common` | 限幅、线性映射、CRC16-MODBUS、字节序、单位换算；C++ 矩阵（含 `Matrix<R,C>::Inverse()`） | Mat 运算输出不能与输入同数组 |
| `filter_common` | 一阶低通、滑动平均、变维卡尔曼（DIM ≤ 9）、带前馈 PLL | PLL 必须喂多圈角度 |
| `ilc_common` | 相位域迭代学习控制（补偿周期性重复扰动） | `ILC_PHASE_TRAVEL` 推荐 |
| `ladrc_common` | 单轴位置 LADRC | 默认 b0=32, wo=32, wc=6.4 |
| `smc_common` | 滑模控制（sign / 饱和边界层） | |
| `mit_common` | MIT 阻抗控制 `MIT_Update(posT, posA, velT, velA, ff)` | |
| `speed_planner` | 一维梯形速度规划 | 每个电机一个实例 |
| `local_trajectory_planner` | 滑动窗口 B 样条 + 曲率限速 + 时间参数化（2D 轨迹） | |

### 3.2 peripheral_common

| 文件 | 作用 | 关键点 |
|---|---|---|
| `fdcan_common` | 过滤器批量配置 + 发帧封装 | `DataLength` 是**字节数**；结构体必须清零 |
| `usart_rs485_common` | RS485 半双工 DMA 收发 + 环形缓冲 | 单写者(中断)/单读者(主循环) |
| `can_common` | 经典 CAN 极简封装 | |
| `usb_common` | USB CDC 收发 | 用库给的回调，别用官方回调 |

> 2026.12.07 起 `log_common`（CAN 日志）与 `frame_unpack_common`（串口解帧）已从库中删除，
> 日志统一走 `debug_and_log/debuglog_sys`。若老工程依赖它们，需要自己从历史提交取回
> （`git show edfe38f~N:peripheral_common/log_common.c`）。

### 3.3 debug_and_log

- `debuglog_sys`：**UART / USB 双通道**，两种格式二选一——`Json`（常态化，必须回 ACK）
  或 `VOFA_JustFloat`（临时看波形）。上位机 `upper_computer/debuglog_receive`（ROS2，
  默认 921600，输出 `.jsonl`）。
- `ledstrip_ws2812`：PWM+DMA 驱动 WS2812，PWM 周期必须 1.25 µs。

### 3.4 motor_driver（14 个驱动）

| 驱动 | 电机 | 总线 | 备注 |
|---|---|---|---|
| `m3508_driver` | C620 + M3508 | 经典 CAN，4 电机一帧 | 速度/位置/MIT/并联；PLL 测速 |
| `gm6020_driver` | GM6020 | 经典 CAN | 电流/电压双模式 |
| `m2006_driver` | C610 + M2006 | 经典 CAN | 超时自动发零电流 |
| `j60_driver` | J60 关节 | 经典 CAN | 内置梯形规划；上电行程 ≤80 rad |
| `rs01_driver` | RS01 关节 | CAN 扩展帧 | 运控/PP/速度/电流/CSP |
| `vesc_driver` | VESC 60 LIMITI MK2 | CAN 扩展帧 | duty/current/rpm/pos/多圈/MIT |
| `ho7213_driver` | HO7213 中空关节 | **FDCAN FD** | 500 µs 应答⇒1ms 最多 2 台 |
| `MG4005_driver` | MG4005 | 经典 CAN | **有 bug：Handle 未赋值** |
| `HT_driver` | 海泰 | 经典 CAN | |
| `HighTorque_driver` | 老高擎 | **FDCAN FD** 扩展 ID | 2026.12.2 重写，原先编译不过的问题已修 |
| `HighTorqueS2_driver` | 新高擎 GD | 经典 CAN 扩展 ID | 仅 MIT；已改名 `HighTorqueS2_t`，与老高擎不再冲突 |
| `GO_driver` | Unitree GO-M8010-6 | UART/RS485 | 阻塞单机 |
| `go8010_driver` | 同上 | RS485 | 非阻塞多机轮询；二者符号冲突 |
| `DrEmpower_can` | 大然 PDA-04 | 经典 CAN | 阻塞读 3 ms、save 200 ms |

### 3.5 sensor_driver（6 个）

| 传感器 | 接口 | 输出 | 备注 |
|---|---|---|---|
| BRT 码盘 | 经典 CAN，主站轮询 | 位移 m | 必须给两个**不同**安装角，否则 NaN |
| DT35 激光 | ① CAN **0x611–0x614** ② IO-Link | m | 两条路径互不相通（见 5.3） |
| J100 激光 | RS485 自定义协议 | **mm**（注意单位） | 无 DE 方向控制 |
| 光电门 | GPIO EXTI 双边沿 | 次数/时间戳 | 一次遮挡 **+2** |
| YIS512 IMU | CAN 扩展帧 0x0CF02959 / 0x0CF03059 | 欧拉°/四元数 | 字段序是 pitch,roll,yaw |
| L6360 + IO-Link | I2C + UART 半双工 | DT35 参数 | 阻塞初始化 2 s |

---

## 4. 调试必知的关键语义（最容易踩的）

### 4.1 PID 没有 dt
`pid_common.c:325-347`：
```c
Error1 = Error0;  Error0 = Target - Actual;
if (|Error0| < IntegralThreshold || 阈值<=0) {
    Integral += Ki * Error0;                      // ← 无 dt
    Integral  = LimitAbs(Integral, MaxIOut);
}
Out = LimitAbs(Kp*Error0 + Integral
             + Kd*(Error0 - Error1)               // ← 无 dt，且对误差微分
             + FeedForward, MaxOut);
```
- Ki/Kd 的单位是"**每控制周期**"。1 kHz 下调参，Ki=0.15 就是每毫秒 0.15·e。
- 微分作用于**误差**→目标阶跃有微分冲击。
- 只有积分限幅，**没有抗饱和回算**（饱和后积分仍会累到 MaxIOut）。

### 4.2 PLL 测速必须喂多圈角度
`filter_common.cpp:237`：`Theta_Guess += Omega_Guess*dt; err = Θ - Θ_guess; ...`
喂 0~2π 的单圈角度会周期性失锁。M3508 驱动用的是 `Angle`（连续多圈 rad），
原始转速低通后作前馈。建议 `Bandwidth*dt ≤ 0.3`。

### 4.3 FDCAN 封装的两个陷阱
1. `FDCAN_SendMessageTypedef` 的 0 值就是默认值（标准帧/经典 CAN/BRS off/FIFO），
   **结构体必须先清零**，否则忘设 `FDFormat=FDCAN_FD_CAN` 会静默降级成经典 CAN。
2. `DataLength` 是**字节数**，不是 DLC。
3. `FDCANSendMessage` 返回 `void`，FIFO 满**不可见**，也不判 NULL handle。

### 4.4 阻塞调用不要放进控制循环 / 中断
| 函数 | 阻塞时长 |
|---|---|
| `dt35_reset()` | 最多 1 s（忙等自旋） |
| `L6360_Init` | 2 s |
| `dl_reconnection_handler` | 1 s |
| `dt35_driver` 的 ISDU 写 | `while(od==0x01)` **无超时** |
| `J100GroupUpdate` 每帧 | 10 ms/探头 |
| `DrEmpower` `read_property` / `save_config` | 3 ms / 200 ms |

### 4.5 上电零点
M3508/M2006/C620 系列**上电首帧角度即零点**；J60 上电必须使能；HO7213 上电 3 s 内抖动、
别解析；GO8010 用首帧做软件零点（不持久化）。

---

## 5. 已知缺陷清单（接手前必须知道）

### 5.1 编译/链接级问题
- ~~**`HighTorque_driver.c:405-408`** 的 `#error FDCAN unsupported` 无条件触发~~ →
  **2026.12.2 已随文件重写消失**，现在可正常编译。
- **`go8010_driver.h` 与 `GO_driver.h` 符号冲突**（`GO_MODE_FOC` 枚举 vs 宏）——**仍在**。
- ~~**`HighTorque_driver` 与 `HighTorqueS2_driver` 全面冲突**~~ → **已解决**：S2 改名
  `HighTorqueS2_t` / `HighTorqueS2[]` / `HIGHTORQUES2_NUM`，可同时链进一个工程。
- `iolink_master_dl.c:24` 的 `extern uint16_t processData;` **全库无定义**，
  应用不定义就链接失败。

### 5.2 逻辑级问题（会静默失效）
- **`MG4005_Init` 从不赋值 `Motor->Handle`**（`GroupInit` 的 hfdcan/Filter 参数未使用）
  → 每次发帧都是 NULL handle，怀疑直接 HardFault；且没装过滤器。
  **⚠ 2026.12.07 复核：`MG4005_driver.c:12-26` 仍未赋值，`MG4005_Send` 第 34 行依旧用
  `Motor->Handle`（初值为 0）——此 bug 在 main 分支上依然存在，用 MG4005 前必须自己补。**
- `HT_driver`：位置模式**拒绝负目标**（不发帧，电机保持上一条指令）；离线或 ≥90 ℃
  时每个周期都发 `HT_TurnOff()` 刷屏。
- `HighTorqueS2`：反馈 ID 掩码 `0x7F` 可到 127，但数组只有 0..126 → **越界一字节**；
  浮点转 u16/u12 前不做限幅。
- `vesc_driver`：`VESC_Update` 会重发上一条命令（仅 cmd ≤74）；`VESC_SetPos` 的
  2000° 角度检查在 `fmodf` 之前，实际是死代码。
- `DrEmpower`：`angle_speed_torque_state` 不等新帧，返回**过期数据**。
- `BRT` 码盘：两个安装角相同 → 除零 → `Distance_X/Y` 变 **NaN**。`UpdateFlag` 在校验
  payload 之前置位。
- `J100`：NAK 也 `UpdateCount++`、刷 `LastUpdateMs` → 一直报错的探头永远"在线"。
- `YIS512`：`UpdateFlag` 只在四元数分支置 1。

### 5.3 DT35 的四层结构是**断的**
```
L6360_driver.c  (I2C 寄存器 + UART C/Q 半双工, 硬编码 huart1/hi2c1/PA12)
   └ iolink_master_dl.c  (Type 2.2 M-sequence, 6bit checksum seed 0x52, ISDU 分段)
        └ dt35_driver.c  (6 个 ISDU 参数 setter, 只管**写参数**)
             ↑ 没有"读测量值"的函数，也没有把 PD 写成 dt35_group 的代码
dt35_receive.c  (独立的 CAN 路径, 只吃 FDCAN **0x611–0x614**)
```
→ **IO-Link 栈与 `dt35_group` 之间零连接**，glue 代码必须自己写；且 PD 是**大端**、
CAN 侧按**小端**解，补 glue 时必须换字节序。
另：2026.12.6 已把 CAN ID 从 0x301–0x304 改成 **0x611–0x614**
（`DT35_ID_MIN 0X611` / `DT35_ID_MAX 0X614`，`index = Identifier - DT35_ID_MIN`），
头注释与代码不一致的老问题随之消解。

### 5.4 命名/注释不一致
`BRTEEncoderInit` vs `BRTEncoder*`、`L6360_Set_Buadrate`、`Yis512_Update(Yis512_Typedef *Yis512)`
形参遮蔽全局、`dt35_group.dt35_group[]` 同名嵌套、`HAL_Delay(0)` 当延时用了 3 处。

---

## 6. 调试工作流（本库给出的工具链）

1. **车上打日志**：只剩一套（2026.12.7 起）
   - ~~`log_common` → CAN 输出 → `tools/log_decoder.py`~~ **已从库中删除**
   - `debuglog_sys` → UART/USB → ROS2 节点 `upper_computer/communication_debuglog`（921600）
   - 老工程若还依赖 CAN 日志，从历史提交取回：
     `git show edfe38f~5:peripheral_common/log_common.c`（`tools/log_decoder.py` 同理）。
2. **看波形**：`Log_Init(..., VOFA_JustFloat, ...)` → VOFA+ 上位机；与 Json 模式**不可共存**。
3. **半主机/标准库裁剪**：`patch/armv6_O0default_fix.c` 提供 `_sys_*` 桩函数
   （`_sys_exit` 死循环）。
4. **资料**：`docs/数据手册/` 有 20 份电机/传感器 CAN 协议 PDF；`docs/V3女娲补天.pdf`、
   `docs/国际赛规则_v1.pdf`。

---

## 7. 库仓库状态（2026-12-07）

- 当前检出分支 **`main`**，HEAD `edfe38f`（2026.12.07 彭彦熙「修改新高擎设置零点bug」）。
  远端默认分支也是 `main`。本地另有 `maomao`（`0f8a2ce`，2026.12.02，含王鸿旭未合并的
  「日志模块与解帧工具」提交）和三个 `backup-*` 历史分支；`maomao` 已落后 main 14 个提交。
  其他分支：`dev`、`DaO`、`KG`、`PHYMAN`、`go8010`、`pyx`、`vesc_driver`、`xhy`。
- `lower_computer/` **没有纳入版本管理**（`.git/info/exclude` 里 `lower_computer/`），
  是某次 STM32H723 测试工程的本地残留：只有 MDK 编译产物（`.o`/`.d`/`.map`/`.axf`），
  **源码已不在仓库也不在本机**。它记录了真实的工程布局：
  ```
  Core/Inc  Core/Src  Drivers/  APP/common/  APP/driver/  MDK-ARM/
  ```
  且 `APP/common/j60.h`、`APP/driver/m3508_driver.h` 这种"库文件拷进 APP 并可能改名"的
  用法 —— 注意 `j60_debug_task.c` 引的是 `APP/common/j60.h`（库里的名字是
  `j60_driver.h`），说明**拷进去后改过名**。
- 该测试工程实际编译过的模块：DT35(L6360+IO-Link)、J100、J60、M3508、RS01 +
  fdcan/filter/math/pid/speed_planner + FreeRTOS(heap_4/port/tasks/queue/…)。
  **VESC / GO / GM6020 / M2006 / HO7213 / MG4005 / HighTorque / DrEmpower / 日志 / USB
  从未参与过编译验证** —— 这些是需要重点怀疑的部分。
- `upper_computer/` 是 ROS2 工作空间（`communication_debuglog`、`USB_communication`）。

---

## 8. 接入 UPRE 工程的建议步骤

1. 把要用的驱动从库里拷进 `Core/` 之外的新目录（建议 `APP/common` + `APP/driver`，
   保持文件名与库一致，别像 lower_computer 那样改名，会与库后续更新脱节）。
2. 检查每个要用的驱动：`Handle` 是否真被赋值、过滤器是否装了、ID 是否冲突
   （库里**没有集中的 CAN ID 表**，DT35 0x611-614 / VESC 0x900+ / YIS512 扩展帧，
   全靠人肉核对）。
3. 用 `FDCANFilterGroupInit_AndStart` 一次性配完所有过滤器，再把 FDCAN 交给各驱动。
4. 上电顺序：HAL/CubeMX 外设 → FDCAN Start + 过滤器 → 各驱动 Init → `dt35_reset()`
   （必须在 FDCAN Start 之后）→ 开中断 → FreeRTOS 任务开始跑控制。
5. Keil 工程记得开 **C++ 编译**（库里有 `.cpp`）。