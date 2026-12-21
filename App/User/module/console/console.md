---
module: console
port_files:
  - User/module/console/portconsole.h
  - User/module/console/portconsole.c
---

# console

调试命令行（`debug` 层）：从 RTT 下行通道 0 读入命令行，按名字查表调用各模块注册的处理函数，回复统一走 `LOG_*`。

core（`console.*`）取自 VentMcm 的 `module/log/console.*`（ventblower、NewCprSensor 同一份），行编辑、注册、分发逻辑不变。只有两处改动：

- 链路访问从 `logPortGetOps(CONSOLE_INPUT_LINK)` 改为 `portconsole.*`，因为本工程的 log core 只有单一输出、没有多链路 ops 表。
- 大括号改为同行风格。

## 文件

| 文件 | 层 | 职责 |
|---|---|---|
| `console.h` / `console.c` | core | 行编辑（退格、CR/LF、超长丢弃）、命令注册与分发、`consoleDrain` |
| `portconsole.h` | port | 开关和尺寸：`CONSOLE_ENABLE`、`CONSOLE_ECHO_ENABLE`、`CONSOLE_COMMAND_MAX_LENGTH`；RTT 通道号 |
| `portconsole.c` | port | 读 RTT 下行缓冲 0、回显写 RTT 上行缓冲 0、查上行积压、ms 时基 |

RTT 由 `logInit()` 初始化，console 没有单独的 init。下行缓冲在 `CMakeLists.txt` 的 `BUFFER_SIZE_DOWN=128` 里设置（SEGGER 默认 16 byte，`Firmware/` 不改）。

## 公共接口

| 接口 | 调用上下文 | 说明 |
|---|---|---|
| `consoleRegisterCommand(cmd)` | 主循环 | 返回 `CONSOLE_STATUS_*`；同一描述符重复注册视为成功，重名返回 `DUPLICATE`；描述符必须一直有效（用 `static const`） |
| `consoleProcess()` | 仅 background 任务 | 读完当前所有输入，执行完整的命令行；处理函数在该任务里同步运行 |
| `consoleShowHelp()` | 主循环 | 列出所有命令 |
| `consoleDrain(maxPending, timeoutMs)` | 主循环 | 忙等上行积压降到 `maxPending` 以下，会阻塞所有任务；只在 reboot 前或大量输出时用 |

ISR 中一律禁止调用。处理函数签名 `int8_t handler(const char *arguments)`，`arguments` 是命令名之后去掉首尾空白的剩余部分（可能是空串），返回非 `CONSOLE_STATUS_OK` 时 core 打印 `command failed`。

## 配置

| 宏（`portconsole.h`） | 默认 | 说明 |
|---|---|---|
| `CONSOLE_ENABLE` | 1 | 为 0 时 system 不注册命令，background 不调用 `consoleProcess` |
| `CONSOLE_ECHO_ENABLE` | 0 | 在没有本地回显的终端里手敲时设为 1 |
| `CONSOLE_COMMAND_MAX_LENGTH` | 128 byte | 与 `LOG_LINE_MAX` 相同；超长行整行丢弃 |
| `CONSOLE_REGISTERED_COMMAND_MAX` | 32 | 在 `console.h`，满了返回 `FULL` |

## port 必填项

| 函数 | 要求 |
|---|---|
| `portConsoleRead(buf, size)` | 不阻塞，返回读到的字节数，没有数据返回 0 |
| `portConsoleWrite(data, len)` | 仅回显用，不阻塞 |
| `portConsolePending()` | 已写入但主机还没取走的字节数；没有这个概念的链路返回 0 |
| `portConsoleGetTickMs()` | 开机后 ms，不允许失败 |

## 已注册命令

| 命令 | 注册位置 | 作用 |
|---|---|---|
| `help` | `app/system/sysdebug.c` | 列出所有命令 |
| `reboot` | 同上 | 等输出发完（最多 100 ms）后复位 |
| `time` | 同上 | 运行时间和 SYSCLK |
| `task` / `task reset` | 同上 | 各任务周期、运行次数、最长执行时间（us，DWT 计时）；`reset` 清零 |
| `foc bench` / `foc vec` / `foc scope [on\|off]` | `app/motorlib/focdebug.c`（由 system 任务 init 注册） | focmath 耗时、固定向量占空比、Ozone 观察变量开关，见 [App README](../../../README.md) 第 4 节 |
| `sensor` / `sensor watch` | `app/sensor/sensordebug.c`（由 sensor 任务 init 注册） | AS5600 状态、角度和转速，见 [App README](../../../README.md) 第 4 节 |

新增模块命令：在模块自己的 `xxxdebug.c` 里放 `static const stConsoleCommand` 表，在模块 init 里调用 `consoleRegisterCommand()`，用 `#if CONSOLE_ENABLE` 包住。`help` 保留给 system。

## 改哪里

| 需求 | 改 | 不改 |
|---|---|---|
| 换输入链路（例如 USART3） | `portconsole.*` | `console.*` |
| 开回显、改行长 | `portconsole.h` | `console.*` |
| 新增命令 | 所属模块的 debug 文件 | `console.c` |
| 行解析、分发逻辑 | `console.c`，并同步 VentMcm 等工程 | — |
