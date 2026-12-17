# patch —— 从底层库 `patch/` 移植过来的两个补丁

来源：`2027LIMITI-ROBOCON_underlying_library/patch/`（作者：黄霄宇）
两个补丁已经**接进 `MDK-ARM/UPRE.uvprojx`**，下面是它们各自解决什么、怎么验证。

---

## 1. `armv6_O0default_fix.c` —— 半主机（semihosting）卡死补丁

**解决的现象**：程序一调用 `printf` / `snprintf` / `malloc` 等标准库函数，
就在 `BKPT 0xAB` 处**卡死**，或者连 `main` 都进不去直接进 HardFault。

**原因**：本工程 `useUlib = 0`（Keil 里 **没勾 Use MicroLIB**）。ARM 标准 C 库在
没被重定向时会走 semihosting，用 `BKPT` 请求调试器代劳 I/O；脱机运行（或调试器
没开 semihosting）时这条通路是死的。

**做法**：提供 `_sys_open/_sys_close/_sys_write/_sys_read/_ttywrch/_sys_istty/_sys_seek/
_sys_flen/_sys_exit/_sys_command_string` 十个桩函数，把 I/O 全部空实现掉
（`_sys_exit` 死循环，避免退出后跑飞）。

**注意**：
- 一旦改用 **MicroLIB**（`useUlib=1`），这套 `_sys_*` 就不需要了，改用 `fputc` 重定向；
  两者别同时开。
- 想让 `printf` 真正从串口出数据，还得重定向 `fputc`/`_sys_write` 到 UART——
  本补丁里是**空实现**，即"能安全调用但不出字"。调试打印建议直接用底层库的
  `debuglog_sys`（UART/USB 通道），不要依赖 printf。

---

## 2. `UPRE.sct` —— 把 DMA 缓冲区放进 AXI SRAM

**解决的现象**：DMA 中断能进，但缓冲区数据不更新 / 全 0 / 写出去的是旧值。

**原因**：STM32H7 的 **DTCM（0x2000_0000，128 KB）DMA 访问不到**，
而 Keil 默认把 `.bss/.data` 全放 DTCM。任何 `static uint8_t buf[64];`
只要被 DMA 用，就会踩这个坑。

**做法**：改用自定义分散加载文件，把 `*(.dma_buffer)` 段单独放到
**AXI SRAM（0x2400_0000，320 KB）**。普通变量仍在 DTCM（零等待，速度快）。

**用法**：
```c
uint8_t uart_dma_buf[256] __attribute__((section(".dma_buffer")));
// 或者一整段：
#pragma arm section zidata = ".dma_buffer"
uint8_t fdcan_rx_buf[512];
#pragma arm section zidata
```

**工程侧改动**（已做）：`UPRE.uvprojx` 里
`<umfTarg>1</umfTarg>` → `0`（取消 "Use Memory Layout from Target Dialog"），
`<ScatterFile>` 指向 `..\patch\UPRE.sct`。

**注意**：
- 改用 sct 之后，Target 对话框里 IRAM1/IRAM2 的设置**不再生效**，改内存分配只能改 sct。
- 如果 CubeMX 重新生成工程，`umfTarg` 可能会被改回 1、这个文件也可能被移出工程列表，
  重新生成后要复查这两处。

---

## 3. 附带修掉的坑：本工程必须用 **ARM Compiler 6**

CubeMX 生成的 `UPRE.uvprojx` 里**没有 `<uAC6>` 标签**，Keil 就按 AC5（ARMCC V5.06）编译，
结果是 FreeRTOS 的 `portable/RVDS/ARM_CM4F/portmacro.h` 全线报错：

```
error: #18: expected a ")"    __asm volatile( "mrs %0, ipsr" : "=r"( ... ) );
```

原因：这份 portmacro.h 用的是 **GCC 风格扩展内联汇编**（`__asm volatile("..." : "=r"(x))`），
只有 armclang（AC6）认；AC5 的 `__asm` 只支持 `__asm{...}` / `__asm("字符串")`。
AC5 下这一处就炸出 **83 个错误**，整个工程编不过。

**改动**：`UPRE.uvprojx` 的 `<Target>` 下加了 `<uAC6>1</uAC6>`，
现在用 **V6.24** 编译（`E:\Keli5\ARM\ARMCLANG\Bin`），0 error。

> 判断方式：编译日志第一行 `*** Using Compiler 'V5.06 ...'` 就是踩坑了，
> 应该是 `*** Using Compiler 'V6.24'`。团队其他工程（LEG / MOTORTEST / Handler_27）
> 本来都是 AC6，只有这个新工程漏了标签。

## 4. J60 驱动补丁

本工程使用独立底层库的 J60 速度前馈和位置增益字段。以底层库提交 `2db0e37` 为基线，在工程根目录依次执行以下命令。

```powershell
git -C 2027LIMITI-ROBOCON_underlying_library apply ../patch/j60_velocity_ff.patch
git -C 2027LIMITI-ROBOCON_underlying_library apply ../patch/j60_position_kp.patch
```

底层库已包含 `velocity_feedforward` 时跳过第一条，已包含对应的 `position_kp` 改动时跳过第二条。
