---
module: scope
port_files:
  - User/module/scope/portscope.h
  - User/module/scope/portscope.c
---

# scope

把实时变量打成二进制帧发给上位机画曲线（`debug` 层）。两条路：

- **连续流**：float 通道，一个任务直接发（`scopeSend()`），或一个 ISR 入队（`scopeQueuePush()`）、任务里 `scopeRun()` 出队发送。受 RTT 带宽限制，适合 1 kHz 左右。
- **触发抓取**：一个 ISR 每拍把 int16 样本写进 RAM 环形缓冲（`scopeCaptureSample()`），触发后再记满剩下的点就冻结；`scopeRun()` 在链路有空间时分帧上传，不丢点。适合 20 kHz 电流环的瞬态。

帧格式见 [Shared/Docum/scope.md](../../../../Shared/Docum/scope.md)，上位机见 [Upper/README.md](../../../../Upper/README.md)。core 只管组帧，换链路（例如 USART3）只改 `portscope.*`。

## 文件

| 文件 | 层 | 职责 |
|---|---|---|
| `scope.h` / `scope.c` | core | 通道配置、组 DATA / META / CAP_META / CAP_DATA 帧、CRC-16、`seq` 计数、丢帧统计；ISR → 任务的连续流队列；抓取环形缓冲和上传状态机 |
| `portscope.h` / `portscope.c` | port | App：RTT 上行缓冲 1（`Scope`，4 KB，`NO_BLOCK_SKIP`），整帧写入 |

## 公共接口

| 接口 | 调用上下文 | 说明 |
|---|---|---|
| `scopeInit()` | 主循环，开机一次，`logInit()` 之后 | 初始化 port；失败返回 port 的负数状态码，之后 `scopeSend()` 返回 `SCOPE_ERR_NOT_READY` |
| `scopeConfig(names, count, periodUs)` | 与 `scopeSend()` 同一上下文 | `names` 用 `,` 分隔，个数必须等于 `count`（1–8），总长 ≤ 245 byte；`seq` 归零，下一次发送先发 META |
| `scopeSend(values, count)` | 任务或 ISR，但始终是同一个上下文 | `count` 必须等于配置值；链路满时整帧丢弃、返回 port 状态码，`seq` 照样加 1 |
| `scopeQueuePush(values)` | 一个 ISR | 通道数取配置值；队列（`SCOPE_QUEUE_DEPTH` = 64 拍）满时丢弃并计数，返回 `SCOPE_ERR_FULL` |
| `scopeRun(nowMs)` | 主循环任务，每几 ms | 把队列发完；有抓好的数据时上传（每次只发链路放得下的帧，并给连续流留 2048 byte） |
| `scopeGetDropCount()` | 任意 | 开机以来 port 丢弃的帧数 |
| `scopeGetQueueOverflowCount()` | 任意 | 开机以来队列满丢掉的样本数 |
| `scopeGetFreeBytes()` | 与 `scopeSend()` 同一上下文 | port 当前可写字节数 |

抓取接口：

| 接口 | 调用上下文 | 说明 |
|---|---|---|
| `scopeCaptureConfig(names, count, periodUs, scales)` | 主循环，抓取空闲时 | `scales[i]` 是第 i 通道 int16 一个刻度代表的物理量；环形缓冲 12 KB，点数 = 12288 / (2 × `count`)，6 通道为 1024 点，8 通道为 768 点 |
| `scopeCaptureArm(preSamples)` | 主循环 | 开始往环形缓冲写；写够 `preSamples` 个点后才接受触发。不是空闲时返回 `SCOPE_ERR_BUSY` |
| `scopeCaptureIsReady()` | 与 `scopeCaptureSample()` 同一 ISR | 现在触发会不会被接受 |
| `scopeCaptureTrigger()` | 同一 ISR，在本拍 `scopeCaptureSample()` 之前 | 本拍的样本就是第 `preSamples` 个点 |
| `scopeCaptureTriggerNow()` | 同一 ISR，在本拍 `scopeCaptureSample()` 之前 | 不等触发前历史写满：ARMED 但已写的点少于 `preSamples` 时，把这次的 `preSamples` 缩成已写点数再触发（CAP_META 的 `trigger` 报实际值，下次 arm 恢复）。给故障触发和 `motor hold` 加电压那一拍用，事件发生在刚开始采样时也不丢 |
| `scopeCaptureSample(values)` | 一个 ISR | ARMED / TRIGGERED 时存一个点（按 scale 换成 int16，超出范围饱和），其他状态直接返回 |
| `scopeCaptureCancel()` | 主循环 | 放弃还没抓满的抓取；已抓满或正在上传的保留 |
| `scopeCaptureGetState()` / `scopeCaptureGetInfo()` | 任意 / 主循环 | 状态（IDLE → ARMED → TRIGGERED → DONE → UPLOADING → IDLE）；编号、点数、上传和放弃次数、上次上传耗时和字节数 |

上传 2 s 没有进展（上位机没在读）就放弃，`aborts` 加 1，回到 IDLE。

连续流只允许一个生产者：`scopeSend()` 和 `scopeQueuePush()` 二选一，`scopeConfig()` 不能和生产者并发（例如主循环配置、ISR 入队时，要先配置再启动 ISR）。帧缓冲是文件作用域静态变量，`scopeSend()` 和 `scopeRun()` 必须在同一个任务上下文，不可重入。抓取也只允许一个 ISR 写入。

## 当前使用者

| 模块 | 通道 | 周期 | 位置 |
|---|---|---|---|
| focdebug（仅 `FOCDEBUG_FAST_LOOP_ENABLE` = 1） | `u,i,theta,da,db,dc`（RL 模型电压、电流，50 Hz 开环电压矢量的角度和 SVPWM 占空比） | 连续流 1 ms（TIM6 20 kHz 中断每 20 拍平均一次入队）；抓取 50 µs | `app/motorlib/focdebug.c`，`foc scope off` 停连续流，`foc step` 抓一次 |
| motorctrl（默认，S1 第 ⑦ 步起） | `ia,ib,theta,theta_e,id,iq,ud,uq`（`theta`、`ud`、`uq` 是 `motor hold`、`motor step`、`motor cur`、`motor iq`、`motor torque`、`motor if`、`motor spin` 或 `motor align` 当拍的角度和电压（`motor cur`、`motor iq`、`motor torque`、`motor if` 的电压是 PI 的输出；`motor lead on` 时 `motor iq`、`motor torque` 的 `theta` 比 `theta_e`、`motor if` 的 `theta` 比命令角，多出 50 µs 转过的角度），其他状态为 0；`theta_e` 是 AS5600 外推到当拍的电角度 rad，与状态无关，掉线或样本过期时为 0；`id`、`iq` 用三相 Clarke 和 Park 每拍计算：`motor hold`、`motor step`、`motor cur`、`motor if`、`motor align` 以命令角为 d 轴，其他模式以传感器角 `theta_e` 为 d 轴，`theta_e` 无效时为 0；回到 IDLE 后沿用上一次启动的模式。`ud`、`uq` 是以命令角 `theta` 为 d 轴的命令电压，所以 `motor spin` 时和 `id`、`iq` 不在同一个坐标系） | 连续流 1 ms（ADC 中断每 20 拍平均一次入队，`theta`、`theta_e` 取最新值）；抓取 50 µs，ADC 运行期间一直 armed、滚动写环形缓冲，`motor cap` 手动触发，保护跳闸那一拍和 `motor hold` 第一次写 CCR 那一拍用 `scopeCaptureTriggerNow()` 自动触发；上传完由 comm 任务（`motorCtrlServiceCapture()`）立即重新 arm | `app/motorlib/motorscope.c`（由 `motorctrl.c` 的 ADC 中断调用） |

两者只能有一个：`focdebug.h` 的 `FOCDEBUG_FAST_LOOP_ENABLE` 默认 0，TIM6 不启动、focdebug 不配置 scope。不论谁产生数据，`scopeRun()` 都由 comm 任务经 `focDebugRun()` 调用。ADC 中断照 focdebug 的做法：每拍 `scopeCaptureSample()`，每 N 拍平均一次 `scopeQueuePush()`。

## 配置

| 宏 | 默认 | 说明 |
|---|---|---|
| `PORTSCOPE_RTT_CHANNEL` | 1 | RTT 上行缓冲号；0 留给日志 |
| `PORTSCOPE_RTT_BUFFER_SIZE` | 4096 byte | 静态缓冲，占 RAM |
| `SCOPE_MAX_CHANNELS` | 8 | 协议上限，不要改大 |
| `SCOPE_META_INTERVAL` | 100 帧 | 两次 META 之间的 DATA 帧数 |
| `SCOPE_QUEUE_DEPTH` | 64 | 连续流队列深度（拍），能扛住主循环卡顿的时间 = 64 × 连续流周期 |
| `SCOPE_CAPTURE_BUFFER_BYTES` | 12288 byte | 抓取环形缓冲，占 RAM |
| `SCOPE_CAPTURE_RESERVE_BYTES` | 2048 byte | 上传抓取时给连续流留的链路空间。实测 512 byte 时远程 J-Link 读取偶尔停顿超过 15 ms，连续流会丢约 0.75% 的帧；2048 byte 时为 0 |
| `SCOPE_CAPTURE_STALL_MS` | 2000 ms | 上传没有进展多久后放弃 |

## port 必填项

| 函数 | 要求 | 失败语义 |
|---|---|---|
| `portScopeInit()` | 打开链路 | 返回负数，core 不就绪 |
| `portScopeWrite(data, len)` | 整帧写出或整帧放弃，不阻塞，可在 ISR 调用 | 写不下返回 `PORTSCOPE_ERR_FULL` |
| `portScopeGetFree()` | 现在能写多少字节而不丢；与 `portScopeWrite()` 同一上下文 | 链路没打开时返回 0 |

最小 port 骨架：

```c
#include "portscope.h"

#include <stddef.h>

int8_t portScopeInit(void) {
    /* open the link */
    return PORTSCOPE_OK;
}

int8_t portScopeWrite(const uint8_t *data, uint32_t len) {
    if ((data == NULL) || (len == 0U)) {
        return PORTSCOPE_ERR_PARAM;
    }
    /* queue all len bytes or none, never block */
    return PORTSCOPE_OK;
}

uint32_t portScopeGetFree(void) {
    return 0U; /* free bytes in the link buffer */
}
```

## 改哪里

| 需求 | 改 | 不改 |
|---|---|---|
| 换链路（USART3） | `portscope.*` | `scope.*`、上位机解析 |
| 加一组观察变量 | 使用者模块里调 `scopeConfig()` / `scopeSend()` 或 `scopeQueuePush()`；抓取用 `scopeCaptureConfig()` 等 | `scope.*` |
| 改帧格式 | `scope.*`、`Shared/Docum/scope.md`、Upper `msupper/protocol.py` 一起改 | — |
