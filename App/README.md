# App

MotorSlim 电机控制固件，运行在 STM32G431CBU6 上。硬件见 [Shared/Docum/hardware.md](../Shared/Docum/hardware.md)，通用规则见 [Rule/rule.md](../Rule/rule.md) 和 [Rule/coderule.md](../Rule/coderule.md)，本文只写 App 的差异。

## 1. 已定方案

| 项目 | 结论 |
|---|---|
| 调度 | 裸机，不用 RTOS；主循环 + `taskmanager` 周期任务 |
| 驱动库 | 只用 STM32CubeG4 LL（G4 没有标准库），从零搭，不用 CubeMX |
| 构建 | CMake + Ninja + arm-none-eabi-gcc |
| 时钟 / 频率 | SYSCLK 170 MHz（range 1 boost）；PWM 20 kHz 中心对齐，电流环 20 kHz（待实现） |
| 位置传感器 | AS5600（I2C1，待实现） |
| 日志 | `LOG_*` → SEGGER RTT 通道 0 |
| 上位机通信 | USART3（待实现） |
| 升级 | 暂不做，App 占满 flash，从 0x08000000 运行 |

## 2. 目录

| 路径 | 内容 |
|---|---|
| `CMakeLists.txt` | 编译列表、编译选项、`flash` / `rtt` 目标 |
| `CMakePresets.json` | `debug`、`release` 两个预设，输出到 `build/<preset>/` |
| `cmake/arm-none-eabi.cmake` | 交叉工具链 |
| `stm32g431cb.ld` | 链接脚本：FLASH 128 KB，RAM 32 KB（SRAM1 + SRAM2 + CCM 别名连续区），栈 2 KB，无堆 |
| `Firmware/` | 厂商代码，保持原样（见第 4 节） |
| `User/app/` | `main.*` 启动流程和主循环；`taskmanager.*` 周期任务（文件模板） |
| `User/bsp/` | 板级：`bspclock.*` 电源与时钟树，`bsptick.*` SysTick 1 ms 节拍 |
| `User/module/log/` | 日志 core + RTT port，见 [log.md](User/module/log/log.md) |

`User/` 分层：`app`（应用和调度）→ `module`（与芯片无关的功能模块，含 port）→ `bsp`（直接操作 LL 的板级代码）。上层可以调用下层，下层不调用上层。后续外设驱动（TIM1、ADC、OPAMP、I2C、USART）放在 `User/bsp/`。

## 3. 构建、烧录、看日志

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
[    1.000] I/main: alive, uptime 1000 ms
```

## 4. 厂商代码版本

| 目录 | 来源 | 版本 | 内容 |
|---|---|---|---|
| `Firmware/CMSIS/Include/` | STMicroelectronics/cmsis-core | v5.9.0_20250520 | Cortex-M4 所需的 5 个头文件 |
| `Firmware/CMSIS/Device/ST/STM32G4xx/` | STMicroelectronics/cmsis-device-g4 | v1.2.6 | G431 头文件、`system_stm32g4xx.c`、GCC 启动文件 |
| `Firmware/STM32G4xx_HAL_Driver/` | STMicroelectronics/stm32g4xx-hal-driver | v1.2.7 | 只取 LL（不含依赖 HAL 的 `ll_fmc`、`ll_usb`） |
| `Firmware/SEGGER_RTT/` | SEGGERMicro/RTT | V8.58 | RTT 核心和默认配置 |

只编译用到的 `.c`；LL 的大多数函数是头文件里的内联函数，不需要 `.c`。

## 5. 工程规则（对 coderule.md 的补充）

| 项目 | App 的约定 |
|---|---|
| 时基 | `bspTickGetMs()`，SysTick 1 ms，优先级 15（最低）。超时写成 `(uint32_t)(bspTickGetMs() - lStart) >= timeoutMs` |
| 允许的无限循环 | 只有 `main()` 末尾的主循环 |
| 浮点 | 允许 `float`（硬件 FPU，`-mfloat-abi=hard`），禁止 `double`；编译开 `-Wdouble-promotion` |
| 栈 | 链接脚本 `_Min_Stack_Size` = 2 KB，RAM 不够时链接失败；单个函数用栈看 `build/<preset>/**/*.su`（`-fstack-usage`） |
| 动态内存 | 禁止；不链接 nosys，链接到 malloc/sbrk 即视为违规 |
| 文件模板 | `User/app/taskmanager.h` / `taskmanager.c` 的文件头、函数注释和文件尾 |
| 日志 | 只在主循环上下文调用；log core 与 Boot 共用，只改 `portlog.*` |
| 中断优先级 | 4 位抢占优先级（复位默认分组）。RTT 写入时用 BASEPRI 屏蔽优先级 ≥ 2 的中断（`SEGGER_RTT_MAX_INTERRUPT_PRIORITY` = 0x20），所以电流环 ADC 中断必须设为 0 或 1；SysTick 为 15 |

## 6. 待办

| 项目 | 说明 |
|---|---|
| BOOT0 选项字节 | PB8 有上拉，需把 `nSWBOOT0` 写成 0、`nBOOT0` 写成 1，否则断电重启进系统 Bootloader。计划由 App 启动时检查并改写 |
