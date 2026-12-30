# App

MotorSlim 电机控制固件，运行在 STM32G431CBU6 上。硬件见 [Shared/Docum/hardware.md](../Shared/Docum/hardware.md)，通用规则见 [Rule/rule.md](../Rule/rule.md) 和 [Rule/coderule.md](../Rule/coderule.md)，本文只写 App 的差异。

## 1. 已定方案

| 项目 | 结论 |
|---|---|
| 调度 | 裸机，不用 RTOS；主循环 + `taskmanager` 周期任务（见第 3 节） |
| 驱动库 | 只用 STM32CubeG4 LL（G4 没有标准库），从零搭，不用 CubeMX |
| 构建 | CMake + Ninja + arm-none-eabi-gcc |
| 时钟 / 频率 | SYSCLK 170 MHz（range 1 boost）；PWM 20 kHz 中心对齐，电流环 20 kHz（待实现） |
| PWM（TIM1） | ARR 4250 中心对齐模式 1；CHx / CHxN 高有效；死区 DTG 34 = 200 ns（示波器实测确认 FD6288 自带死区叠加在 TIM1 死区上，按手册最坏值加余量取）；MOE = 0 时六路输出都为低（OSSI = 1）；调试器暂停内核时 TIM1 冻结、输出关闭。见 `bsppwm.*` |
| 位置传感器 | AS5600（I2C1，400 kHz，中断收发，1 kHz 读 RAW ANGLE），驱动见 [as5600.md](User/module/as5600/as5600.md)。机械角和转速已有（M 法），2026-12-21 已上板验证；电角度零点固定为 9.1°（`motorctrlcfg.h` 的 `MOTORCTRL_ELEC_ZERO_MDEG`，只对 M1 这台电机和它的磁铁有效；2026-12-23 和 12-28 两次 ±50 Hz 正反转修正都得到 9.1°），`motor align` 只用来检查；电角度已按转速外推到 20 kHz 中断的每一拍（2026-12-23 已上板验证：±10、±50 Hz 方向正确，没有 1 ms 台阶），`motor iq`、`motor torque`、`motor speed` 和 `motor pos` 用它做闭环，其他命令只观察 |
| 日志 | `LOG_*` → SEGGER RTT 通道 0 |
| 调试命令行 | console，RTT 下行通道 0 输入，回复走 `LOG_*`，见 [console.md](User/module/console/console.md) |
| 实时曲线（波形采集统一按此） | scope，二进制帧走 RTT 上行通道 1，电脑端用 [Upper](../Upper/README.md) 画图，见 [scope.md](User/module/scope/scope.md)。两条路：**1 kHz 连续流**看慢变量和稳态（id/iq、转速、电压）：控制中断里每 20 拍取平均后 `scopeQueuePush()`，角度类量取最新值不平均；**20 kHz 触发抓取**看快过程（电流环阶跃、振荡、高速相电流）：控制中断里 `scopeCaptureSample()`，在施加阶跃的同一拍先 `scopeCaptureTrigger()`，抓满后由 comm 任务上传。2026-12-14 实测两条路同时跑都不丢帧，连续流只占 RTT 上限（约 200 KB/s）的 16%，见 [Upper/README.md](../Upper/README.md) 2.2 节。Ozone 采样和串口不作为看波形的手段 |
| 快速中断 | TIM6 20 kHz（优先级 1），在 TIM1 触发的 ADC 中断写好之前代替电流环中断，用来搭数据通路和测耗时。S1 第 ⑦ 步起默认不启动（`focdebug.h` 的 `FOCDEBUG_FAST_LOOP_ENABLE` = 0），scope 交给 ADC 中断；改成 1 才恢复 focdebug 测试信号，两者不能同时写 scope |
| 上位机通信 | USART3（待实现） |
| 升级 | 不用 Bootloader、不做升级，App 占满 flash，从 0x08000000 运行，用 J-Link 烧录 |
| BOOT0 选项字节 | PB8 有上拉，`nSWBOOT0` 必须为 0、`nBOOT0` 为 1，否则断电重启进系统 Bootloader。这块板子已经是对的（2026-12-11 读到 `OPTR = 0xFBEFF8AA`），2026-12-15 断电冷启动直接运行 App。App 不在启动时检查或改写；换新板子时先用 J-Link 读一次 `OPTR` |

## 2. 目录

| 路径 | 内容 |
|---|---|
| `CMakeLists.txt` | 编译列表、编译选项、`flash` / `rtt` 目标 |
| `CMakePresets.json` | `debug`、`release` 两个预设，输出到 `build/<preset>/` |
| `cmake/arm-none-eabi.cmake` | 交叉工具链 |
| `stm32g431cb.ld` | 链接脚本：FLASH 128 KB，RAM 22 KB（SRAM1 + SRAM2，放变量和 2 KB 栈，无堆），CCM SRAM 10 KB（前 6 KB 放电流环中断的代码，后 4 KB 放 scope 的 RTT 缓冲） |
| `Firmware/` | 厂商代码，保持原样（见第 5 节） |
| `User/app/` | `main.*` 启动流程、任务表和主循环；`taskmanager.*` 周期任务调度与统计（文件模板） |
| `User/app/safety/` | `safetytask.*` 软件保护：母线电压、温度、传感器合理性 |
| `User/app/sensor/` | `sensortask.*` 每 1 ms 取一次 AS5600 角度，发布机械角、多圈位置和转速（`sensorGetMotion()`，仅主循环）；`rotorspeed.*` 角度展开和 M 法测速（4 ms 滑动窗口，晚约 2 ms；2026-12-29 从 16 ms 改来，已上板验证），不 include 芯片头文件；`sensordebug.*` 提供 `sensor` 命令。温度等慢速模拟量待实现 |
| `User/app/comm/` | `commtask.*` 上位机链路：现在调 `focDebugRun()` 把 scope 连续流和抓取上传出去；以后 USART3 收发、协议解析、遥测 |
| `User/app/alarm/` | `alarmtask.*` 故障收集、消抖、锁存、处理动作 |
| `User/app/system/` | `systemtask.*` 系统状态；`sysdebug.*` 系统 console 命令 |
| `User/app/background/` | `backgroundtask.*` 最低优先级杂务：轮询 console |
| `User/app/motorlib/` | `focmath.*` FOC 坐标变换（等幅值 Clarke / 逆 Clarke、Park / 逆 Park）和 SVPWM（Min-Max 零序注入），float，由 foclearn `sim/focmath.py` 移植；不 include 任何芯片头文件，同一份文件也在 PC 上编成 `libfoc.so` 做 SIL。`focpi.*` 电流 PI，同样不 include 芯片头文件、编进 `libfoc.so`：`focPiStep()` 单轴（前馈、限幅、抗饱和），由 foclearn `sim/current_pi.py` 移植，SIL 已和 Python 版一致；`focPiDqStep()` 让 d、q 两轴共用一个电压矢量上限，d 轴优先，q 轴用剩下的，SIL 按规则检查通过（2026-12-28）；`focPiDqFeedForward()` 算出抵消转速影响的前馈电压（−ωe·L·iq 和 ωe·(L·id + ψf)），SIL 用电机模型检查通过（2026-12-28）。`focspeed.*` 斜坡和速度环，同样编进 `libfoc.so`，由 foclearn `sim/speed_loop.py` 移植，单位全部是机械角 rad/s：`focRampStep()` 让转速命令按固定加速度走到目标，`focSpeedStep()` 做斜坡、加速度前馈和 PI（直接用 `focPiStep()`），输出 iq 命令，出错时状态和输出都不变；SIL 已和 Python 版一致（2026-12-29），由 `motor speed` 在控制中断里每来一个新角度调用一次（2026-12-29 已上板验证：板上的 iq 和用同一份 C 代码重放录下的角度，相差 2.5 到 3.9 mA，和电流采样噪声一样大）。`focpos.*` 梯形规划和位置环，同样编进 `libfoc.so`，由 foclearn `sim/pos_loop.py` 移植，单位 rad 和 rad/s，角度多圈累加：`focPlannerStep()` 每 1 ms 把规划的角度和转速往目标走一步，`focPosStep()` 做规划、位置 P 和转速前馈，把速度命令限制在上限以内，再调用 `focSpeedStep()` 输出 iq 命令，出错时状态和输出都不变；SIL 已和 Python 版一致（2026-12-29），由 `motor pos` 调用（2026-12-29 已上板验证）。电流 PI 的使用：`motor cur` 用 `focpi.*` 做 d 轴闭环（2026-12-28 已上板验证），`motor iq` 用它做 q 轴闭环（2026-12-28 已上板验证：手捏住转子，0 → 300 mA 和 300 → −300 mA，1 kHz 带宽）。`motor*` 是电机控制，每个文件管什么见下面的“motorlib 的分工”。`focdebug.*` console 命令 `foc`（DWT 测耗时、固定向量对比、scope 测试）；`FOCDEBUG_FAST_LOOP_ENABLE` = 1 时，TIM6 20 kHz 快速中断里跑 50 Hz 开环电压矢量和一相 RL 模型（2.55 Ω、0.9 mH），产生 scope 连续流、抓取数据和 Ozone 观察变量 `gFocDebugScope`；默认 0，不启动 TIM6、不配置 scope |
| `User/bsp/` | 板级：`bspccm.*` 把中断代码复制到 CCM SRAM（`main()` 第一行调用），`bspclock.*` 电源与时钟树，`bspcordic.*` 用 CORDIC 一次算出 sin 和 cos（只给电流环中断用，console 和 SIL 仍用 `sinf` / `cosf`），`bsptick.*` SysTick 1 ms 节拍和 DWT 周期计数，`bspfasttick.*` TIM6 快速周期中断（默认 20 kHz，优先级 1，回调里不能调 RTT；现在只有 focdebug 在开关为 1 时使用），`bsppwm.*` TIM1 三相互补 PWM（启动时输出关闭），`bspi2c.*` I2C1 主机（PA15 / PB9，400 kHz，中断优先级 3，带超时和总线恢复），`bspbutton.*` SW1 按键输入（PC10，高有效，板上下拉和 RC 消抖，软件消抖在主循环） |
| `User/module/as5600/` | AS5600 磁编码器驱动：滤波配置、带时间戳的非阻塞读角度、掉线重连，见 [as5600.md](User/module/as5600/as5600.md) |
| `User/module/log/` | 日志 core + RTT port，见 [log.md](User/module/log/log.md) |
| `User/module/console/` | 调试命令行 core + RTT port，见 [console.md](User/module/console/console.md) |
| `User/module/scope/` | 上位机实时曲线 core + RTT 通道 1 port，见 [scope.md](User/module/scope/scope.md) |

`User/` 分层：`app`（应用和调度）→ `module`（与芯片无关的功能模块，含 port）→ `bsp`（直接操作 LL 的板级代码）。上层可以调用下层，下层不调用上层。后续外设驱动（USART 等）放在 `User/bsp/`。

### motorlib 的分工

`motor*` 从上往下调用，下层不调用上层。只有 `motorctrl.c` 改状态机的状态；下面的模块每拍返回一个结果：继续（`MOTORCTRL_BEAT_OK`）、正常结束回 IDLE（`MOTORCTRL_BEAT_DONE`）或故障位。

| 文件 | 管什么 | 在哪里运行 |
|---|---|---|
| `motordebug.*` | `motor` 命令：一张命令表（名字、处理函数、能带几个参数、默认值）加一个通用解析器；PWM 和 ADC 初始化 | 主循环 |
| `motorreport.*` | 打印状态、跳闸记录和中断的答复。`Upper/mlinker/motorcmd.py` 按文字解析这些行，要改就两边一起改 | 主循环 |
| `motorrequest.*` | 每个命令对应一个函数：查范围，把 mV、mA、rpm 换算成 V、A、rad/s，算出 PI 参数，再交给 `motorctrl` | 主循环 |
| `motorctrl.*` | ADC JEOS 中断入口和状态机（IDLE / CALIB / CHARGE / RUN / FAULT）、原始值换算、启动 / 停止 / 清除的交接、offset 发布；公用类型、错误码和故障位 | 中断 + 主循环接口 |
| `motorctrlcfg.h` | 所有可调的数：板子、电机、编码器、各模式的范围和默认值 | — |
| `motormode.*` | RUN 里做什么：模式表 `gMotorModeTable` 和 `motor start`、`hold`、`step`、`spin`、`cur` / `iq` / `aw`、`torque`、`if` 的单拍函数 | 中断 |
| `motorservo.*` | `motor speed` 和 `motor pos`：每来一个新角度跑一次外环（算法在 `focspeed.*`、`focpos.*`），保存 `motor limit` 的设置 | 中断，目标和限制由主循环写 |
| `motoralign.*` | `motor align`：测一次电角度零点并和固定值比较 | 中断 |
| `motorfoc.*` | 每拍的电流环：算 id、iq（三相 Clarke + Park），PI + 前馈 + 角度提前，逆 Park + SVPWM 写占空比；保存 `motor ff`、`motor lead` 的设置 | 中断，开关由主循环写 |
| `motorangle.*` | 把 AS5600 的角度换成当拍的电角度和电角速度，判断角度是否新鲜 | 中断 + 主循环 |
| `motorprotect.*` | 过流 / 欠压 / 过压 / 超速阈值和消抖 | 中断 |
| `motorstats.*` | 四路 1024 点均值和标准差（offset 来源） | 中断采，主循环算 |
| `motorscope.*` | scope 连续流（可换成原始角度）和抓取 | 中断 + 主循环 |
| `motortiming.*` | 中断耗时统计：平均和最长时间、中断在峰值后多久开始、占空比在峰值后最晚多久写完（谷底在峰值后 25 µs，之后才写就晚一个周期生效，计入 late；2026-12-29 已上板验证） | 中断记，主循环打印 |

一次运行的过程：`motordebug` 解析命令 → `motorrequest` 检查和换算 → `motorCtrlPostStart()` 交给中断 → IDLE 里 `motorModeConfigure()` 收下参数 → CALIB、CHARGE 每拍 `motorModePrepare()` → 进 RUN 时 `motorModeStart()` 清零 → RUN 每拍 `motorModeRun()`。

加东西时改哪里：

| 想加 | 要改 |
|---|---|
| 一个可调参数 | `motorctrlcfg.h` |
| 一个 RUN 模式 | ① `motorctrl.h` 的 `eMotorCtrlMode` 加一项，需要新参数就加进 `stMotorCtrlArgs`；② `motormode.c` 写单拍函数，在 `gMotorModeTable` 加一行；③ `stm32g431cb.ld` 的 `.ccmtext` 加上函数名（不加也能运行，但会从 flash 执行，变慢）；④ `motorrequest.*` 加检查和换算；⑤ `motordebug.c` 加处理函数和一行命令 |
| 一个 `motor` 命令 | `motordebug.c`：处理函数和 `gMotorDebugCommands` 里一行 |
| 一个错误码 | `motorctrl.h` 加码，`motordebug.c` 的 `gMotorDebugReasons` 加一行说明 |

`.ccmtext` 按函数名匹配：改了中断里函数的名字，链接脚本要一起改，否则不报错，只是悄悄变慢。改完用 `arm-none-eabi-nm` 看地址，在 `0x1000xxxx` 才对。

以上分工是 2026-12-30 重构的结果，不改控制行为，**未上板验证**：在电脑上用模拟器分别运行新旧固件（debug 和 release，25 个场景），占空比、scope 数据和日志逐条相同，只有两句报错里的文件名改成了 `motorctrlcfg.h`。本文其他地方写的“已上板验证”都是重构之前的固件。

## 3. 任务

所有任务都在主循环里由 `taskmanager` 按周期调用，不抢占：每个任务必须很快返回、不能阻塞。`main.c` 的 `gMainTasks[]` 表依次调用各任务的 `xxxTaskInit()`，成功（返回 1）才注册；同一轮里有多个任务到期时按表中顺序执行。

| 顺序 | 任务 | 周期 | 职责 | 现状 |
|---|---|---|---|---|
| 1 | sensor | 1 ms | 读 AS5600，算机械角和转速；慢速模拟量（温度） | 只有 AS5600 |
| 2 | safety | 5 ms | 慢速保护量检查，故障报给 alarm | 空壳 |
| 3 | comm | 2 ms | USART3 收发、协议、遥测；现在先跑 `focDebugRun()`（scope 队列出队、抓取上传） | 只有 scope 上传 |
| 4 | alarm | 10 ms | 故障收集、消抖、锁存、处理动作 | 空壳 |
| 5 | system | 10 ms | 系统状态；注册系统、`foc`、`motor` 命令，初始化 PWM（输出关闭）和 ADC；`FOCDEBUG_FAST_LOOP_ENABLE` = 1 时启动 TIM6 快速中断 | 只有命令，不打心跳（运行时长用 `time` 命令看） |
| 6 | background | 10 ms | 轮询 console，执行命令 | 已实现 |

不放进任务的部分：

- 20 kHz 电流环和相电流采样在 ADC 中断里跑（优先级 0），不在任务里。TIM6 快速中断（`bspfasttick`，优先级 1）只在 `FOCDEBUG_FAST_LOOP_ENABLE` = 1 时跑 focdebug 的测试信号，默认关闭。
- 硬件过流（COMP1/2/3 + DAC 内部接到 TIM1 刹车输入，直接关 PWM）**还没有实现**。现在的过流保护是 ADC 中断里的软件判断，见第 4 节“保护”段；safety 任务还是空壳。

周期和顺序在各任务 `.h` 的 `XXXTASK_PERIOD_MS` 和 `gMainTasks[]` 里改。用 console 的 `task` 命令可以查看每个任务的最长执行时间。

## 4. 构建、烧录、看日志

```bash
cd App
cmake --preset debug             # 首次或改了 CMakeLists 后
cmake --build --preset debug     # 产物：build/debug/app.elf / .hex / .bin / .map
cmake --build --preset debug --target flash   # J-Link 烧录并运行
cmake --build --preset debug --target reset   # J-Link 复位并运行
cmake --build --preset debug --target rtt     # JLinkRTTLogger 把 RTT 通道 0 打到终端，Ctrl+C 退出
cmake --build --preset debug --target console # 交互式 RTT：看日志并输入 console 命令，Ctrl+C 退出
```

J-Link 默认走远程服务器 `127.0.0.1:19020`（和 Ozone、Upper 一样，经 SSH 隧道）；探头直接插在本机 USB 时用 `cmake --preset debug -DAPP_JLINK_IP=` 重新配置。`console` 目标在后台让 JLinkExe 保持连接（RTT telnet 端口用 19031，避开其他工具默认的 19021），前台用 JLinkRTTClient。同一时间只保留一个 console：读 RTT 会取走数据，两个同时读会把日志分走，所以新开的 console 会先关掉还在运行的旧 console。等终端里出现 `RTT ready` 再输入命令，之前输入的会丢。用 `MotorSlim.code-workspace` 打开工程时，VS Code 状态栏左下角有 Build / Flash / Reset / RTT 四个按钮（需要 `usernamehw.commands` 扩展），对应工作区里的 `App: *` 任务，RTT 按钮就是 `console` 目标。在 WSL2 里，要先在 Windows 侧用 `usbipd attach --wsl --busid <id>` 把 J-Link 转进来。也可以用 `JLinkRTTViewerExe` 图形界面看日志（Device 选 `STM32G431CB`，接口 SWD）。

正常输出：

```
[    0.000] I/main: MotorSlim app start, sysclk 170000000 Hz
```

### console

`rtt` 目标（JLinkRTTLogger）只能看输出，不能输入命令。要输入命令，用下面任一种方式：

- `JLinkRTTViewerExe`：在底部输入框输入命令，回车发送（Input → Sending 选 "Send on Enter"）。
- 一个终端运行 `JLinkExe -device STM32G431CB -if SWD -speed 4000 -autoconnect 1` 保持连接，另一个终端运行 `JLinkRTTClient`（或 `telnet localhost 19021`），输入命令后回车。
- 上位机 [Upper](../Upper/README.md) 的控制台：日志和命令都在同一个窗口里。

输入 `help` 列出全部命令。`task` 的输出格式（数字仅示意）：

```
[   12.345] I/task: name       period       runs      max
[   12.345] I/task: sensor        1ms      12340      0us
...
```

`foc` 命令（`foc scope on|off`、`foc step`、`foc flood` 需要 `FOCDEBUG_FAST_LOOP_ENABLE` = 1，默认 0 时这几个命令报错退出；`foc scope` 不带参数总能用，打印丢帧数和队列溢出数）：

| 命令 | 作用 |
|---|---|
| `foc bench` | DWT 测 `sinf + cosf`、`focMathInvPark + focMathSvpwm` 的耗时，各跑 100 次（θ 扫一圈），打印最小值和平均值 |
| `foc cordic` | 在 −2π 到 2π 取 4097 个角度，打印 CORDIC 和 `sinf` / `cosf` 的最大误差和耗时。CORDIC 归 20 kHz 中断专用，ADC 在运行时会拒绝，先 `motor adc off` |
| `foc vec` | 9 组固定 (θ, ud, uq, Vdc) 经 `invPark + svpwm`，输入和占空比按 float 原始位（hex）打印；foclearn 的 `sim/check_board.py` 用它和 Python 版对比 |
| `foc scope [on\|off]` | 开关 1 kHz 连续流（默认开）。快速中断每 50 µs 算一次 uq = 6 V、Vdc = 12 V、50 Hz 电频率的电压矢量和 RL 模型，每 20 拍取平均（θ 取最新值）作为 scope 通道 `u,i,theta,da,db,dc` 发出；不带参数时打印快速中断平均 / 最长耗时、丢帧数、队列溢出数、链路空闲字节 |
| `foc step` | 布置一次 20 kHz 抓取（1024 点 × 6 通道，触发前 20%），触发时把 RL 模型的电压在 0 V 和 1 V 之间切换一次；抓满后由 comm 任务上传，上位机得到 τ = L/R ≈ 0.353 ms 的电流阶跃 |
| `foc cap` | 打印抓取状态、编号、点数、上传次数、放弃次数和上次上传耗时 / 字节数 |
| `foc flood [on\|off]` | 在主循环里尽量写满 scope 链路，测 RTT 吞吐上限；`off` 时打印发出的帧数和用时。测试期间连续流暂停，`off` 后恢复 |

`sensor` 命令（S3）：

| 命令 | 作用 |
|---|---|
| `sensor` | 打印 AS5600 是否在线、成功 / 失败次数、连接次数、最后一次错误码；在线时再打印磁铁状态、AGC、磁场强度、CONF，以及原始角度、毫度、多圈位置和转速（0.1 rpm）。开机时没接传感器不会报日志，用这条命令看 |
| `sensor watch` | 开关每 100 ms 一行的角度和转速，手转电机时用 |

`motor` 命令（S1 第 ⑧ 步起由状态机管理）。ADC 运行时，状态、MOE 和 CCR1–3 只由 ADC 中断改，主循环（console、SW1）只提交请求，中断在下一拍处理。状态：IDLE → CALIB（测 offset，MOE = 0，CCR 预置 0）→ CHARGE（CCR = 0、MOE = 1，200 拍 = 10 ms 给自举电容充电）→ RUN；任何状态下保护跳闸都进 FAULT。RUN 做什么由启动请求决定：`motor hold` 输出静止电压矢量，`motor step` 输出一次电压阶跃，`motor cur` 和 `motor iq` 做一次 d 轴或 q 轴电流闭环阶跃，`motor align` 检查电角度零点，到时自动回 IDLE；`motor torque` 保持固定的 iq，直到 `motor stop`、保护跳闸或满 10 s；`motor speed` 保持给定转速，直到 `motor stop` 或保护跳闸；`motor pos` 转到给定角度并停在那里，直到 `motor stop` 或保护跳闸；`motor spin` 输出旋转电压矢量，直到 `motor stop` 或保护跳闸；`motor start` 不写 CCR，保持 CALIB 时预置的 0（三相下管全开，零电压），直到 `motor stop`。原来 RUN 固定输出的 50 / 25 / 75 % 测试占空比已删除：接上电机时它会产生约 1.2 A 的直流。

保护（ADC 中断里每拍判断，FAULT 以外的所有状态）：offset 生效后任一相 |i| > 1.8 A 当拍跳闸（2026-12-28 已上板验证：RUN 中用调试器改零点来模拟电流，三相正负各一次，±1.6 A 不跳、±2.0 A 跳；没有用真的大电流测过，也没有计时）；VBUS > 17 V 连续 20 拍（1 ms）跳闸；VBUS < 11.5 V 连续 20 拍跳闸**只在 MOE 打开时（CHARGE、RUN）**判断：MOE 关着时没有输出可保护，`motor offset` 在 11 V 也要能测。过压在 IDLE 也判，因为电机滑行时会经体二极管给母线充电。电频率绝对值 > 100 Hz 连续 60 拍（3 ms，约 3 次测速更新）跳闸，同样只在 MOE 打开时判断，故障位 `0x100`（2026-12-28 已上板验证：±50、±100 mA 空转共 13 次，每次都跳闸）；测速晚约 2 ms，加速时真实速度会更高：50 mA 关输出时约 100–101 Hz，100 mA 约 106–109 Hz（2026-12-29 实测，正反转各一次）；传感器掉线时速度读作 0，超速保护不起作用，用转子角的模式由 `0x80` 保护，`motor spin` 没有。跳闸那一拍清 MOE、不写 CCR、记录故障位和当拍采样、触发一次抓取（`scopeCaptureTriggerNow()`）。FAULT 只能人工清除：`motor clear` 或按 SW1（PC10，高有效，主循环 20 ms 消抖）。清除请求由中断按当拍的瞬时值判断，仍越限就拒绝并打印原因；清除后回到 IDLE，不自动重新启动。**启动准备最多 1 s**：所有会打开输出的命令，收下后 1 s 内没能离开 CALIB（电压不在范围内、转子还太快等）就作废，回 IDLE 并打印 `start given up` 和原因；之后电压恢复也不会自己启动，要重新发命令（2026-12-28 已上板验证：11.2 V 下 10 条命令都在约 1 s 后作废，升到 12 V 后不动；1 s 内升回 12 V 则照常启动。转子太快这个原因没有在板上测）。`motor offset` 不打开输出，不受限制。阈值见 `motorprotect.h`，欠压阈值的来历见 [hardware.md](../Shared/Docum/hardware.md) 第 5 节。

| 命令 | 作用 |
|---|---|
| `motor` | 打印状态和故障位（有过跳闸时还打印最后一次跳闸的 VBUS、三相电流和抓取是否触发）、PWM 频率、ARR、DTG（死区 ns）、MOE、当前占空比（从 CCR 读回）、ADC 开关、最近一次 U、V、W、VBUS 原始值和 VBUS 伏特数、开机时用 VREFINT 测得的 VDDA、最近测得的三相偏置和标准差；offset 生效后还打印三相电流（mA）；转子电角度（mdeg，没有零点或样本过期时显示 invalid）和电角速度（mrad/s）；以及上次查看以来 ADC 中断的平均 / 最长耗时和峰值后多久进中断（打印后清零）。首次采样前原始值均为 0 |
| `motor start` | 必要时启动 ADC，然后 CALIB → CHARGE → RUN。RUN 保持零占空比（下管全开）直到 `motor stop`。只在 IDLE 且没有挂起请求时接受；CALIB 结束时 VBUS 不在 11.5–17 V 内，或转子还在 100 Hz 以上，就停在 CALIB、不开 MOE，最多等 1 s（见上面“保护”段）；过压持续 1 ms 照常跳 FAULT |
| `motor hold [deg [mV]]` | 静止电压矢量（S1 第 ⑨ 步，S2 第 ② 步加电压参数）。和 `motor start` 一样经 CALIB → CHARGE 进 RUN，然后每拍以 θ = deg（电角度，整数，−360 到 360，省略为 0）、ud = mV（整数，1 到 2500，省略为 1000；超出范围拒绝）、uq = 0 做逆 Park + SVPWM（vdc 用当拍实测 VBUS）写 CCR，1 s（20000 拍）后自动回 IDLE、关 MOE。第一次写 CCR 的那一拍触发抓取，t = 0 那个点是加电压前采的：新 CCR 在下一个谷底才装入，电压比 t = 0 晚 25 µs。抓取忙时不顺延，主循环打印 `hold or step capture rejected`。默认电压、上限和时长见 `motorctrlcfg.h` 的 `MOTORCTRL_OPEN_LOOP_UD_MV`、`MOTORCTRL_HOLD_UD_MAX_MV` 和 `MOTORCTRL_HOLD_SECONDS`；用 `msupper.grab --command "motor hold 0 2000"` 接收抓取 |
| `motor align` | 检查电角度零点（S3 第 ⑤ 步；2026-12-28 起只测量和比较，不再改控制用的零点）。AS5600 不在线或最新样本超过 5 ms 时拒绝。经 CALIB → CHARGE 进 RUN，ud = 2000 mV、uq = 0：先在 θ = 90° 保持 300 ms（避开 180° 死点），再在 θ = 0 至少保持 200 ms，之后每来一个新角度就看最近 20 个连续样本，最大减最小 ≤ 2 格即判停稳；再检查从 90° 到 0° 转过的格数，理论 146 格（4096 / 7 / 4），要求 100–190 格且方向正确，否则打印 `align failed: rotor moved … counts`（电机线没接、轴卡住、相线接反或方向号写错都会到这里；2026-12-23 实测正常 145–152 格，捏住转子 4–8 格，拔掉相线 0 格，相线接反没有上板测）。通过后以最新样本为基准展开取平均，零点 = 方向 × 极对数 × 平均机械角，回绕到 [0, 2π)，回 IDLE 并打印固定零点、这次测到的零点和两者之差，差超过 10° 时告警（单次测量实测最多差 4.5°）。约定 θe = 方向 × 极对数 × θm − 零点（M1：方向 −1、7 对极）。启动准备和两段保持各有 1 s 超时，准备超时和其他命令相同。`motor` 会打印固定零点和最近一次成功的测量结果，开机后没测过则打印 `no align check since boot`。参数见 `motorctrlcfg.h` 的 `MOTORCTRL_ALIGN_*`、`MOTORCTRL_POLE_PAIRS`、`MOTORCTRL_ENCODER_DIR`。2026-12-21 M1 实测：同一转子位置重复 ±0.15°；7 个极对位置的零点在 5.5–10.1° 之间。从两侧接近（同为 2 V、矢量拉住时读数）每处都差 0.7–1.35°，高低形状相同，所以位置之间约 4.4° 的差来自传感器读数误差（推断为磁铁偏心或磁场弱），摩擦停偏每侧约 0.5°，各处一样。MOE 关闭后转子会滑到齿槽稳定点，最多 17 格（约 10° 电角度），所以零点和位置只能在矢量拉住转子时读 |
| `motor step <mV1> <mV2>` | d 轴电压阶跃（S2 第 ④ 步，测 Ls）。经 CALIB → CHARGE 进 RUN，在 θ = 0 先输出 mV1 50 ms，再跳到 mV2 50 ms，然后自动回 IDLE、关 MOE。要求 0 < mV1 < mV2 ≤ 2500。**第一次写 mV2 占空比的那一拍**触发抓取，t = 0 那个点仍是跳变前采的，新电压从 t = 25 µs 开始。先用 `motor hold 0` 把转子对齐到 0°。时长见 `motorctrlcfg.h` 的 `MOTORCTRL_STEP_TICKS`；用 `msupper.grab --command "motor step 1000 2000"` 接收抓取 |
| `motor cur <mA1> <mA2> [Hz]` | d 轴电流闭环阶跃（S4 第 ③ 步，2026-12-28 已上板验证：1 kHz 时 100 → 400 mA 到 63 % 用 163 µs，稳态误差小于 1 mA）。经 CALIB → CHARGE 进 RUN，θ 固定 0°、iq 给定 0，id 给定先是 mA1 保持 50 ms，再跳到 mA2 保持 50 ms，然后自动回 IDLE、关 MOE。两个电流都要在 1–500 mA，可以升也可以降；带宽 100–2000 Hz，省略为 500，Kp = L·ωc、Ki = R·ωc（M1 的 Rs、Ls 见 `motorctrlcfg.h` 的 `MOTORCTRL_MOTOR_*`）。电压矢量上限 2.5 V，没有前馈，进 RUN 时积分器清零。**给定值变成 mA2 的那一拍**触发抓取：t = 0 那个点是跳变前采的，按它算出的电压从 t = 25 µs 开始。先用 `motor hold 0 2000` 把转子对齐到 0°。抓取忙时和 `motor hold` 一样不顺延；用 `msupper.grab --command "motor cur 100 400 1000"` 接收 |
| `motor iq <mA1> <mA2> [Hz]` | q 轴电流闭环阶跃（S4 第 ④ 步，2026-12-28 已上板验证；RUN 中停止读角度会报故障 0x80 并关输出，没有真的拔线测过）。**会出转矩，必须先捏住转子**：300 mA 时松手，约 50 ms 就会超过 100 Hz 电频率，由超速保护关输出（这个命令松手的情况没有单独测过）。流程、时长、触发、带宽和 `motor cur` 相同，区别是：d 轴用传感器角 `theta_e`（Park 和逆 Park 都用采样时刻的角度，没有加延时补偿），id 给定 0，两个 iq 给定在 −300 到 300 mA，可以为 0，正负号决定转矩方向（正 = 电角度增大的方向）。AS5600 不在线或样本超过 5 ms 时拒绝；运行中角度失效，当拍跳 FAULT 并关输出（故障位 `0x80`，用 `motor clear` 清除）。先用 `motor align` 检查零点 |
| `motor aw on` / `motor aw off` | 抗饱和对比实验（S4 验收，2026-12-28 已上板验证，各 4 次）：和 `motor cur 250 50 500` 相同，但电压上限临时降到 0.6 V，电流最多约 215 mA，所以前 50 ms 到不了 250 mA。`on` 用正常的 PI；`off` 让 d 轴积分器在限幅时继续积分，看目标降到 50 mA 后电流要拖多久：实测 `on` 为 0.73 ms，`off` 为 20.6 ms。跑完回 IDLE，只影响这一次，其他命令始终有抗饱和 |
| `motor torque <mA> [Hz]` | 固定推力（S4 第 ⑤ 步，2026-12-28 已上板验证）。经 CALIB、CHARGE 进入 RUN，id 给定 0，iq 给定固定，−100 到 100 mA，正 = 电角度增大的方向，0 = 闭环但不出力。Hz 是电流环带宽，省略为 500。`motor stop`、保护跳闸或满 10 s 时结束。**转子会自由加速**：不加负载时会一直加速到 100 Hz 电频率，由超速保护关输出，然后滑停；实测 100 mA 约 0.13 s，50 mA 约 0.39 s，滑停约 0.3 s（克服摩擦约需 28 mA，更小的电流可能转不起来）。100 mA 在约 95 Hz 以上碰到 2.5 V 电压上限，iq 会低约 11 mA。前馈见 `motor ff`，角度提前见 `motor lead`。启动时不抓波形，跳闸会自动抓一次，运行中看 1 kHz 连续流或用 `motor cap`。AS5600 的要求和 `motor iq` 相同 |
| `motor speed <rpm> [Hz]` | 速度环（S5 第 ④ 步，2026-12-29 已上板验证：±100、±300、±500 rpm，10 和 20 Hz，平均误差 0.07 % 以内，0 → 500 rpm 冲过头 1.4 % 和 2.8 %；中断平均 14.45 µs，最长 19.7 µs，debug 版。运行中从 300 改到 500 rpm 正常；300 rpm 时用手指加载，iq 从 27 升到 86 mA，转速保持在 295 rpm 以上，按停 0.8 s 再松开，约 0.1 s 恢复，最高 321 rpm。低速（20 Hz、空载）：±30 rpm 不停顿，转速标准差约 6 rpm，主要来自齿槽；10 rpm 时几乎停住，5 rpm 会停顿约 30 ms。减速和 700 rpm 见 `motor limit`）。经 CALIB、CHARGE 进入 RUN，机械转速 −700 到 700 rpm，正 = 正 iq 推的方向，0 = 闭环停在零速。Hz 是速度环带宽，5 到 20，省略为 10；电流环固定 500 Hz。命令转速按 5000 rpm/s 走到目标，iq 命令限制在 ±100 mA，两个值用 `motor limit` 改。每来一个新角度（约 1 ms）在 ADC 中断里测速（M 法 4 ms）并算一次速度环，两次之间 iq 命令不变。**转着的时候可以再发 `motor speed <rpm>` 改目标**，斜坡从当前命令接着走，带宽不变；这时带上 Hz 会被拒绝，先 `motor stop`。一直转到 `motor stop`（关输出，自由滑停）或跳闸：没有有效角度报 0x80（主循环卡住也算，角度由它启动读取），电频率超过 100 Hz（857 rpm）报 0x100。滑行中重新启动时，CHARGE 的 10 ms 会先把转子刹下来。**电机转着的时候不要断开或重新连接 J-Link**：芯片会被暂停 1 到 2 s，恢复后测速把这段滑行算进几毫秒里，得到约 500 Hz 的假转速，报 0x100 关输出（500 rpm 时重现过，先 `motor stop` 就没有这个问题）。RUN 时 `motor` 多显示一行目标、斜坡命令、测得的转速和 iq 命令 |
| `motor pos <度>` | 位置环（S5 第 ⑦ 步，2026-12-29 已上板验证，按传感器读数：±90 度共 6 次，1 s 后误差 0.18 度以内，冲过头最多 0.79 度，132 到 331 ms 内进入 ±0.5 度；转 10 圈再回来误差 0.09 度以内；停住 8 s 在 ±0.18 度以内，没有来回摆，没有跳闸。300 rpm 时改目标反向也正常，冲过头 0.53 度以内。用手把转子推开 9 到 117 度再松手，10 次都自己回到目标，冲过头最多 1.8 度；按住转子让它落后 672 度再松手，最高 406 rpm，0.45 s 到位，没有跳闸）。第一版中断平均 15.05 µs，最长 25.6 µs（debug 版），超过限值 15 和 23 µs。现在 `motor speed` 和 `motor pos` 都先用上一次的 iq 命令算电流环、写占空比，再算外环，新的 iq 命令从下一拍起用（晚 50 µs）；23 µs 的限值改为管占空比写完的时刻。2026-12-29 已上板验证：占空比在峰值后最晚 11.0 µs 写完，没有一次过谷底；中断平均最高 14.91 µs（离 15 只差 0.09），最长 25.2 µs。经 CALIB、CHARGE 进入 RUN，零度 = 进入 RUN 时转子所在的位置，目标 −3600 到 3600 度（10 圈），整数，正 = 正 iq 推的方向；`motor pos 0` 就地保持。规划成梯形：最高 300 rpm，加速度 5000 rpm/s；位置环 5 Hz，里面的速度环 20 Hz，iq 上限用 `motor limit` 的值。角度多圈累加，每个新角度（约 1 ms）算一次。**转着或停着的时候可以再发 `motor pos <度>` 改目标**，零度不变；`motor stop` 之后再启动，零度重新取。一直保持到 `motor stop` 或跳闸，故障和 `motor speed` 相同（0x80、0x100）。RUN 时 `motor` 多显示一行目标、规划、测得的角度（毫度）和 iq 命令。位置环给速度环的命令限制在 ±400 rpm：按住转子时规划照样往前走，落后的角度会一直变大，松手后最高约 410 rpm（不限制的话，仿真里落后 720 度时会超速，报 0x100） |
| `motor limit <mA> [rpm/s]` | 设置速度环的 iq 上限和斜坡（S5 第 ⑤ 步，2026-12-29 已上板验证：斜坡 50000 rpm/s、20 Hz，从 500 和 700 rpm 刹到 0，100 和 300 mA 各 2 次，没有跳闸，母线电压的 1 ms 平均值最多升高 0.02 V）。50 到 300 mA；1000 到 50000 rpm/s，省略为 5000，加速和减速都用它。只在 IDLE 接受，从下一次 `motor speed` 起生效（`motor pos` 只用 iq 上限，不用斜坡），上电恢复 100 mA、5000 rpm/s，`motor` 会显示当前值。斜坡太快时，减速由 iq 上限决定：100 mA 实测约 13000 rpm/s；300 mA 按转动惯量算是 33000 rpm/s。**超过约 150 mA 要先固定电机**：M1 直接放在桌上时，300 mA 会让外壳跟着转，传感器测的是转子相对外壳的转速，所以实测减速变成 44000 到 47000 rpm/s，停下前转速还会反弹到 60 到 75 rpm |
| `motor ff on` / `motor ff off` | 打开或关闭前馈（S4 第 ⑤ 步，2026-12-28 已上板验证），只在 IDLE 接受，上电默认打开，`motor` 的状态行显示当前设置。对用转子角的 `motor iq`、`motor torque`、`motor speed`、`motor pos` 起作用，`motor if` 按命令转速也用它：按测得的转速和**电流给定值**算出前馈电压，加在限幅之前。转速晚约 2 ms，少的部分由积分器补。以前测速晚 8 ms 时实测 100 mA、500 Hz 加速时，iq 误差从 2.1 mA 降到 0.2 mA 以内，超速关断时 q 轴积分器从 2.48 V 降到 0.35 V。前馈让中断多用约 0.2 µs，最长 15.2 µs（debug 版） |
| `motor lead on` / `motor lead off` | 打开或关闭电压角度提前（S4 第 ⑤ 步，2026-12-28 已上板验证：开和关相差 53 ± 4 µs），只在 IDLE 接受，上电默认打开，状态行显示 `lead=`。电压比采样晚约 50 µs 起作用，所以逆 Park 用 θ + ωe × 50 µs，100 Hz 时是 1.8°；测电流的 Park 仍用采样时的角度。对 `motor iq`、`motor torque`、`motor speed`、`motor pos` 和 `motor if` 起作用。让中断多用约 0.2 µs，最长 15.4 µs（debug 版） |
| `motor spin <Hz> [mV/Hz]` | V/F 开环旋转（S2 第 ⑥ 步）。从 IDLE 经 CALIB、CHARGE 进入 RUN，ud = 1 V + 斜率 × 当前电频率的绝对值，uq = 0。斜率省略为 22 mV/Hz（2π × 0.0035 Wb，抵消 2804 的反电动势），写 0 则电压固定 1 V；目标频率对应的 ud 超过 2500 mV 就拒绝（22 mV/Hz 时约 68 Hz）。电频率设到 100 Hz 以上时，转子跟上就会超速跳闸。**失步时相电流低于 1.8 A 的过流阈值，保护不会跳闸**，要有人看着，异常就 `motor stop`。电频率从零按 5 Hz/s 爬升到目标后保持。支持正负十进制数，最多三位小数，负数反转。例如 `motor spin 50`、`motor spin -2.5`、`motor spin 50 0`。运行中换向或改速先发 `motor stop`。拒绝 0 Hz 和绝对值达到采样率一半的输入。开环给定频率不代表转子实测转速 |
| `motor if <Hz> [mA]` | I/F 旋转（S4 第 ⑥ 步，2026-12-28 已上板验证：±50 Hz、300 mA，转子落后约 4°，磁链 3.45 mWb）：角度由命令给，电流由电流环保持不变。±80 Hz 以内，100 到 300 mA，省略为 300；带宽固定 500 Hz。经 CALIB、CHARGE 进入 RUN，先在 90° 拉 0.5 s，再在 0° 停 1 s（避开转子正好在对面、推力为 0 的位置），然后每秒加 5 Hz，到目标后一直转，直到 `motor stop` 或跳闸。控制不用传感器，AS5600 只用来看转子有没有跟上：命令角和测到的角相差超过 90° 连续 5 ms，报故障 0x200 并关输出；没有有效角度时拒绝启动，运行中丢失报 0x80。停止后滑停。加速经过 7–15 Hz 和 22–26 Hz 时，转子会以约 23 Hz 晃动，最大约 30°，没有跟丢。跟丢保护只在电脑上测过，没有在板上挡住转子测。中断平均 14.2 µs，最长 16.2 µs（debug 版） |
| `motor stop` | 中止 CALIB / CHARGE / RUN，下一拍直接清 MOE，回到 IDLE，不做减速。FAULT 时拒绝（输出已经关了，用 `motor clear`） |
| `motor clear` | 在 FAULT 时请求清除，结果由主循环打印（`fault cleared to IDLE` 或拒绝原因） |
| `motor adc on\|off` | 启动或停止 TIM1 触发的 ADC 采样。`off` 只在 IDLE 且没有挂起请求时接受，等 ADC 停止最多 1 ms（超时报 `ADC stop timed out`）；停的那一拍恰好跳闸时会重新启动 ADC 并拒绝（FAULT 后还要靠中断抓波形和判断清除条件） |
| `motor offset` | 只做 CALIB：MOE = 0 时采 U、V、W、VBUS 各 1024 点，完成后回到 IDLE，打印三相偏置和标准差、VBUS 的均值和标准差（counts 和按实测 VDDA 换算的伏特）。只在 IDLE 时接受 |
| `motor cap` | ADC 运行且 `FOCDEBUG_FAST_LOOP_ENABLE` = 0 时，手动触发一次 768 点（50 µs/点，共 38.4 ms，触发前 204 点 = 10.2 ms）的 `ia,ib,theta,theta_e,id,iq,ud,uq`；`theta`、`ud`、`uq` 在 `motor hold`、`motor step`、`motor cur`、`motor iq`、`motor torque`、`motor speed`、`motor pos`、`motor spin` 和 `motor align` 的 RUN 里是当拍写入的值（`motor cur`、`motor iq`、`motor torque`、`motor speed`、`motor pos` 的 `ud`、`uq` 是 PI 的输出，后四个的 `theta` 是 `theta_e` 加上角度提前），其他时候为 0；`theta_e`（rad）是 AS5600 外推到当拍的电角度，掉线或样本超过 5 ms 时为 0。`id`、`iq` 用三相 Clarke 和 Park 每拍计算：`motor hold`、`motor step`、`motor cur`、`motor align` 以命令角为 d 轴，其他模式以传感器角 `theta_e` 为 d 轴，`theta_e` 无效时为 0；回到 IDLE 后沿用上一次启动的模式。`ud`、`uq` 是以命令角 `theta` 为 d 轴的命令电压，所以 `motor spin` 时和 `id`、`iq` 不在同一个坐标系。母线电压不在波形里，跳闸那一拍的数值用 `motor` 看。抓取一直 armed，触发前历史还没写满时等写满再触发；已有手动请求、正在抓或正在上传时拒绝。用 `msupper.grab --command "motor cap"` 接收；跳闸自动触发的抓取也按同样方式上传 |
| `motor raw on` / `motor raw off` | 把 1 kHz 连续流的 `ia`、`ib`、`theta` 换成 `raw`、`age_us`、`vbus`，或换回来（S5 第 ① 步采集测速数据用，2026-12-29 已上板验证：静止、`motor torque` ±50 和 ±100 mA、`motor if` 5 和 ±50 Hz；打开时 `motor if` 的中断平均 14.2 µs，最长 16.7 µs，debug 版）。`raw` 是 AS5600 的 RAW ANGLE（0–4095，不平均、不外推，掉线时为 −1），`vbus` 是母线电压的 20 拍平均（V）。`age_us` 是从开始读这个角度到这一帧最后一拍进中断的时间，所以读角度的时刻 = 帧号 × 1 ms − `age_us`。同一个角度可能连续出现在两帧里，这时 `age_us` 正好多 1000。主循环忙的时候（例如上传抓取）读角度会晚约 0.3 ms，所以算转速要用读角度的时刻，不能当作固定 1 ms。CALIB 结束会重开平均窗口，前后两段的帧号不能连着算。`iq` 仍是 20 拍平均，时间中心比帧末早 0.475 ms。只在 IDLE 接受；通道名会变，所以 ADC 在运行时先停再开。上电默认 `off`；`motor cap` 抓取的通道不变，仍有 `ia`、`ib`、`theta` |

`motorRequestSpin()` 仅供主循环调用，参数为带符号的电频率（mHz）和 V/F 斜率（mV/Hz）。ADC 中断在 IDLE 接收请求时保存目标值。每次进入 RUN 都从零相位、零频率开始，每拍更新频率并回绕相位，转换成 [0, 2π) rad 后与 HOLD 共用逆 Park 和基于实测 VBUS 的 SVPWM。20 kHz 下每拍频率增量为 0.00025 Hz，1 s 到达 ±5 Hz。可在旋转期间用 `motor cap` 手动抓取。

第 ④、⑤ 步分别在 11 V、12 V、13 V 下执行 `motor offset` 并记录输出：三相偏置和标准差看第 ④ 步，VBUS 和电源面板读数比较看第 ⑤ 步（相差 < 0.2 V）。测量时 J-Link 不要给板子供电（只连 SWD 数据线）：J-Link 供电会把 +3.3V 顶到约 3.44 V，相电流噪声从约 0.7 LSB 增加到约 4 LSB，VBUS 也读偏。

### 看实时曲线

推荐用上位机：`cd Upper && .venv/bin/python -m msupper`，选 J-Link 连接即可看到 scope 通道的曲线（`FOCDEBUG_FAST_LOOP_ENABLE` = 1 时是 focdebug 的 `u,i,theta,da,db,dc`；默认 0 时是 ADC 中断送出的通道），控制台也能直接发命令。等一次 20 kHz 抓取并存成 CSV + PNG 用 `msupper.grab`。只想给转速或位置目标、看响应时，用同目录的 `python -m mlinker`。见 [Upper/README.md](../Upper/README.md)。

也可以用 Ozone（基于内存采样，经 IP J-Link 约 480 Hz）：调试工程在仓库根目录的 [Ozone/](../Ozone/README.md)，打开 `Ozone/motorslim.jdebug`，开始调试会话后，Timeline 的 Data 面板显示 `gFocDebugScope.da` / `.db` / `.dc`（`FOCDEBUG_FAST_LOOP_ENABLE` = 1 时 `gFocDebugScope.count` 每 50 µs 加 1）。快速中断里的矢量是 50 Hz，480 Hz 采样每个周期不到 10 个点，看波形用上位机，Ozone 只适合看慢变量。

抓取（`foc step`）和链路吞吐的命令行测试见 [Upper/README.md](../Upper/README.md) 的 `msupper.bench`。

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
| 浮点 | 允许 `float`（硬件 FPU，`-mfloat-abi=hard`），禁止 `double`；编译开 `-Wdouble-promotion`；`-fno-math-errno` 让 `sqrtf` 在 Debug 下也编成一条 `vsqrt`，不调用 flash 里的库函数 |
| 栈 | 链接脚本 `_Min_Stack_Size` = 2 KB，RAM 不够时链接失败；单个函数用栈看 `build/<preset>/**/*.su`（`-fstack-usage`） |
| CCM 代码 | 20 kHz 中断每拍都跑的函数和跳闸路径在 CCM SRAM 里执行，没有 flash 等待（2026-12-23 实测，`motor spin 10`、debug 固件：平均 17.6 → 13.2 µs，最长 20.2 → 15.6 µs）。名单在 `stm32g431cb.ld` 的 `.ccmtext`，`bspCcmInit()` 在 `main()` 第一行把代码从 flash 复制过去。中断里新增或改名函数时要同步名单，漏了不会报错，只会变慢：在 `.map` 里查地址是不是 `0x1000xxxx`。对齐、hold、step 等一次性流程仍在 flash |
| 动态内存 | 禁止；不链接 nosys，链接到 malloc/sbrk 即视为违规 |
| 文件模板 | `User/app/taskmanager.h` / `taskmanager.c` 的文件头、函数注释和文件尾 |
| 任务 | 新任务放在 `User/app/<name>/<name>task.*`，提供 `xxxTaskInit()`（成功返回 1）和 `xxxTaskRun()`，加入 `main.c` 的 `gMainTasks[]`；`TASKMANAGER_MAX_TASKS` 为 8 |
| console 命令 | 由所属模块注册，不改 `console.c`；处理函数在 background 任务里同步执行，不能耗时 |
| 日志 | 只在主循环上下文调用；log core 与芯片无关，不随工程改，只改 `portlog.*` |
| 中断优先级 | 4 位抢占优先级（复位默认分组）。RTT 写入时用 BASEPRI 屏蔽优先级 ≥ 2 的中断（`SEGGER_RTT_MAX_INTERRUPT_PRIORITY` = 0x20），所以电流环 ADC 中断必须设为 0 或 1；I2C1 为 3，被屏蔽时总线只是停下来等；SysTick 为 15 |

## 7. 待办

暂无。
