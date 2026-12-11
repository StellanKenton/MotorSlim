# App

MotorSlim 电机控制固件，运行在 STM32G431CBU6 上。硬件见 [Shared/Docum/hardware.md](../Shared/Docum/hardware.md)，通用规则见 [Rule/rule.md](../Rule/rule.md) 和 [Rule/coderule.md](../Rule/coderule.md)，本文只写 App 的差异。

## 1. 已定方案

| 项目 | 结论 |
|---|---|
| 调度 | 裸机，不用 RTOS；主循环 + `taskmanager` 周期任务（见第 3 节） |
| 驱动库 | 只用 STM32CubeG4 LL（G4 没有标准库），从零搭，不用 CubeMX |
| 构建 | CMake + Ninja + arm-none-eabi-gcc |
| 时钟 / 频率 | SYSCLK 170 MHz（range 1 boost）；PWM 20 kHz 中心对齐，电流环 20 kHz（待实现） |
| 位置传感器 | AS5600（I2C1，待实现） |
| 日志 | `LOG_*` → SEGGER RTT 通道 0 |
| 调试命令行 | console，RTT 下行通道 0 输入，回复走 `LOG_*`，见 [console.md](User/module/console/console.md) |
| 上位机通信 | USART3（待实现） |
| 升级 | 暂不做，App 占满 flash，从 0x08000000 运行 |

## 2. 目录

| 路径 | 内容 |
|---|---|
| `CMakeLists.txt` | 编译列表、编译选项、`flash` / `rtt` 目标 |
| `CMakePresets.json` | `debug`、`release` 两个预设，输出到 `build/<preset>/` |
| `cmake/arm-none-eabi.cmake` | 交叉工具链 |
| `stm32g431cb.ld` | 链接脚本：FLASH 128 KB，RAM 32 KB（SRAM1 + SRAM2 + CCM 别名连续区），栈 2 KB，无堆 |
| `Firmware/` | 厂商代码，保持原样（见第 5 节） |
| `User/app/` | `main.*` 启动流程、任务表和主循环；`taskmanager.*` 周期任务调度与统计（文件模板） |
| `User/app/safety/` | `safetytask.*` 软件保护：母线电压、温度、传感器合理性 |
| `User/app/sensor/` | `sensortask.*` 传感器采集：AS5600 位置、母线电压和温度等慢速模拟量，滤波后供其他任务使用 |
| `User/app/comm/` | `commtask.*` 上位机 USART3 收发、协议解析、遥测 |
| `User/app/alarm/` | `alarmtask.*` 故障收集、消抖、锁存、处理动作 |
| `User/app/system/` | `systemtask.*` 系统状态与心跳；`sysdebug.*` 系统 console 命令 |
| `User/app/background/` | `backgroundtask.*` 最低优先级杂务：轮询 console |
| `User/bsp/` | 板级：`bspclock.*` 电源与时钟树，`bsptick.*` SysTick 1 ms 节拍和 DWT 周期计数 |
| `User/module/log/` | 日志 core + RTT port，见 [log.md](User/module/log/log.md) |
| `User/module/console/` | 调试命令行 core + RTT port，见 [console.md](User/module/console/console.md) |

`User/` 分层：`app`（应用和调度）→ `module`（与芯片无关的功能模块，含 port）→ `bsp`（直接操作 LL 的板级代码）。上层可以调用下层，下层不调用上层。后续外设驱动（TIM1、ADC、OPAMP、I2C、USART）放在 `User/bsp/`。

## 3. 任务

所有任务都在主循环里由 `taskmanager` 按周期调用，不抢占：每个任务必须很快返回、不能阻塞。`main.c` 的 `gMainTasks[]` 表依次调用各任务的 `xxxTaskInit()`，成功（返回 1）才注册；同一轮里有多个任务到期时按表中顺序执行。

| 顺序 | 任务 | 周期 | 职责 | 现状 |
|---|---|---|---|---|
| 1 | sensor | 1 ms | 读 AS5600、慢速模拟量（母线电压、温度），滤波后发布 | 空壳 |
| 2 | safety | 5 ms | 慢速保护量检查，故障报给 alarm | 空壳 |
| 3 | comm | 2 ms | USART3 收发、协议、遥测 | 空壳 |
| 4 | alarm | 10 ms | 故障收集、消抖、锁存、处理动作 | 空壳 |
| 5 | system | 10 ms | 系统状态；每 1 s 打一行心跳；注册系统命令 | 只有心跳和命令 |
| 6 | background | 10 ms | 轮询 console，执行命令 | 已实现 |

不放进任务的部分：

- 20 kHz 电流环和相电流采样在 ADC 中断里跑（优先级 0 或 1），不在任务里。
- 硬件过流在 TIM1 刹车输入上直接关 PWM，safety 任务只做软件保护。

周期和顺序在各任务 `.h` 的 `XXXTASK_PERIOD_MS` 和 `gMainTasks[]` 里改。用 console 的 `task` 命令可以查看每个任务的最长执行时间。

## 4. 构建、烧录、看日志

```bash
cd App
cmake --preset debug             # 首次或改了 CMakeLists 后
cmake --build --preset debug     # 产物：build/debug/app.elf / .hex / .bin / .map
cmake --build --preset debug --target flash   # J-Link 烧录并运行
cmake --build --preset debug --target rtt     # JLinkRTTLogger 把 RTT 通道 0 打到终端，Ctrl+C 退出
```

`flash` 和 `rtt` 需要 J-Link 已连接。在 WSL2 里，要先在 Windows 侧用 `usbipd attach --wsl --busid <id>` 把 J-Link 转进来。也可以用 `JLinkRTTViewerExe` 图形界面看日志（Device 选 `STM32G431CB`，接口 SWD）。

正常输出：

```
[    0.000] I/main: MotorSlim app start, sysclk 170000000 Hz
[    1.000] I/system: alive, uptime 1000 ms
```

### console

`rtt` 目标（JLinkRTTLogger）只能看输出，不能输入命令。要输入命令，用下面任一种方式：

- `JLinkRTTViewerExe`：在底部输入框输入命令，回车发送（Input → Sending 选 "Send on Enter"）。
- 一个终端运行 `JLinkExe -device STM32G431CB -if SWD -speed 4000 -autoconnect 1` 保持连接，另一个终端运行 `JLinkRTTClient`（或 `telnet localhost 19021`），输入命令后回车。

输入 `help` 列出全部命令。`task` 的输出格式（数字仅示意）：

```
[   12.345] I/task: name       period       runs      max
[   12.345] I/task: sensor        1ms      12340      0us
...
```

## 5. 厂商代码版本

| 目录 | 来源 | 版本 | 内容 |
|---|---|---|---|
| `Firmware/CMSIS/Include/` | STMicroelectronics/cmsis-core | v5.9.0_20250520 | Cortex-M4 所需的 5 个头文件 |
| `Firmware/CMSIS/Device/ST/STM32G4xx/` | STMicroelectronics/cmsis-device-g4 | v1.2.6 | G431 头文件、`system_stm32g4xx.c`、GCC 启动文件 |
| `Firmware/STM32G4xx_HAL_Driver/` | STMicroelectronics/stm32g4xx-hal-driver | v1.2.7 | 只取 LL（不含依赖 HAL 的 `ll_fmc`、`ll_usb`） |
| `Firmware/SEGGER_RTT/` | SEGGERMicro/RTT | V8.58 | RTT 核心和默认配置 |

只编译用到的 `.c`；LL 的大多数函数是头文件里的内联函数，不需要 `.c`。

## 6. 工程规则（对 coderule.md 的补充）

| 项目 | App 的约定 |
|---|---|
| 时基 | `bspTickGetMs()`，SysTick 1 ms，优先级 15（最低）。超时写成 `(uint32_t)(bspTickGetMs() - lStart) >= timeoutMs` |
| 允许的无限循环 | 只有 `main()` 末尾的主循环 |
| 浮点 | 允许 `float`（硬件 FPU，`-mfloat-abi=hard`），禁止 `double`；编译开 `-Wdouble-promotion` |
| 栈 | 链接脚本 `_Min_Stack_Size` = 2 KB，RAM 不够时链接失败；单个函数用栈看 `build/<preset>/**/*.su`（`-fstack-usage`） |
| 动态内存 | 禁止；不链接 nosys，链接到 malloc/sbrk 即视为违规 |
| 文件模板 | `User/app/taskmanager.h` / `taskmanager.c` 的文件头、函数注释和文件尾 |
| 任务 | 新任务放在 `User/app/<name>/<name>task.*`，提供 `xxxTaskInit()`（成功返回 1）和 `xxxTaskRun()`，加入 `main.c` 的 `gMainTasks[]`；`TASKMANAGER_MAX_TASKS` 为 8 |
| console 命令 | 由所属模块注册，不改 `console.c`；处理函数在 background 任务里同步执行，不能耗时 |
| 日志 | 只在主循环上下文调用；log core 与 Boot 共用，只改 `portlog.*` |
| 中断优先级 | 4 位抢占优先级（复位默认分组）。RTT 写入时用 BASEPRI 屏蔽优先级 ≥ 2 的中断（`SEGGER_RTT_MAX_INTERRUPT_PRIORITY` = 0x20），所以电流环 ADC 中断必须设为 0 或 1；SysTick 为 15 |

## 7. 待办

| 项目 | 说明 |
|---|---|
| BOOT0 选项字节 | PB8 有上拉，需把 `nSWBOOT0` 写成 0、`nBOOT0` 写成 1，否则断电重启进系统 Bootloader。计划由 App 启动时检查并改写 |
