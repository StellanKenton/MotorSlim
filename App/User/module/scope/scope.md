---
module: scope
port_files:
  - User/module/scope/portscope.h
  - User/module/scope/portscope.c
---

# scope

把实时变量（float 通道）打成二进制帧发给上位机画曲线（`debug` 层）。帧格式见 [Shared/Docum/scope.md](../../../../Shared/Docum/scope.md)，上位机见 [Upper/README.md](../../../../Upper/README.md)。core 只管组帧，换链路（例如 USART3）只改 `portscope.*`。

## 文件

| 文件 | 层 | 职责 |
|---|---|---|
| `scope.h` / `scope.c` | core | 通道配置、组 DATA / META 帧、CRC-16、`seq` 计数、丢帧统计 |
| `portscope.h` / `portscope.c` | port | App：RTT 上行缓冲 1（`Scope`，4 KB，`NO_BLOCK_SKIP`），整帧写入 |

## 公共接口

| 接口 | 调用上下文 | 说明 |
|---|---|---|
| `scopeInit()` | 主循环，开机一次，`logInit()` 之后 | 初始化 port；失败返回 port 的负数状态码，之后 `scopeSend()` 返回 `SCOPE_ERR_NOT_READY` |
| `scopeConfig(names, count, periodUs)` | 与 `scopeSend()` 同一上下文 | `names` 用 `,` 分隔，个数必须等于 `count`（1–8），总长 ≤ 245 byte；`seq` 归零，下一次发送先发 META |
| `scopeSend(values, count)` | 任务或 ISR，但始终是同一个上下文 | `count` 必须等于配置值；链路满时整帧丢弃、返回 port 状态码，`seq` 照样加 1 |
| `scopeGetDropCount()` | 任意 | 开机以来 port 丢弃的帧数 |

只允许一个生产者：`scopeConfig()` 和 `scopeSend()` 不能并发（例如主循环配置、ISR 发送时，要先停 ISR 再配置）。帧缓冲是文件作用域静态变量，`scopeSend()` 不可重入。

## 当前使用者

| 模块 | 通道 | 周期 | 位置 |
|---|---|---|---|
| focdebug | `theta,da,db,dc`（1 Hz 开环电压矢量的 SVPWM 占空比） | 10 ms（system 任务） | `app/motorlib/focdebug.c`，`foc scope off` 停止 |

20 kHz 电流环接入后，在 ADC 中断里调用 `scopeSend()`，并在配置时传 `periodUs = 50`。RTT 经 IP J-Link 的带宽有限，必要时在中断里抽样（每 N 拍发一帧，`periodUs` 相应放大）。

## 配置

| 宏 | 默认 | 说明 |
|---|---|---|
| `PORTSCOPE_RTT_CHANNEL` | 1 | RTT 上行缓冲号；0 留给日志 |
| `PORTSCOPE_RTT_BUFFER_SIZE` | 4096 byte | 静态缓冲，占 RAM |
| `SCOPE_MAX_CHANNELS` | 8 | 协议上限，不要改大 |
| `SCOPE_META_INTERVAL` | 100 帧 | 两次 META 之间的 DATA 帧数 |

## port 必填项

| 函数 | 要求 | 失败语义 |
|---|---|---|
| `portScopeInit()` | 打开链路 | 返回负数，core 不就绪 |
| `portScopeWrite(data, len)` | 整帧写出或整帧放弃，不阻塞，可在 ISR 调用 | 写不下返回 `PORTSCOPE_ERR_FULL` |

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
```

## 改哪里

| 需求 | 改 | 不改 |
|---|---|---|
| 换链路（USART3） | `portscope.*` | `scope.*`、上位机解析 |
| 加一组观察变量 | 使用者模块里调 `scopeConfig()` / `scopeSend()` | `scope.*` |
| 改帧格式 | `scope.*`、`Shared/Docum/scope.md`、Upper `msupper/protocol.py` 一起改 | — |
