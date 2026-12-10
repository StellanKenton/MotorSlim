---
module: log
port_files:
  - User/module/log/portlog.h
  - User/module/log/portlog.c
---

# log

分级日志。core（`log.*`、`logfmt.*`）与 Boot 共用，不随工程改；换输出通道、换时间戳来源只改 `portlog.*`。

## 文件

| 文件 | 层 | 职责 |
|---|---|---|
| `log.h` / `log.c` | core | `LOG_E/W/I/D` 宏、等级过滤、拼一行、交给 port |
| `logfmt.h` / `logfmt.c` | core | 精简格式化，替代 newlib `snprintf`（后者会链接 malloc/sbrk） |
| `portlog.h` / `portlog.c` | port | App：SEGGER RTT 通道 0 输出，`bspTickGetMs()` 作时间戳 |

## 公共接口

| 接口 | 调用上下文 | 说明 |
|---|---|---|
| `logInit()` | 主循环，开机一次 | 初始化 port；失败返回 port 的负数状态码 |
| `LOG_E/W/I/D(tag, fmt, ...)` | 仅主循环，禁止 ISR | 返回 `LOG_OK` 或负数；未 `logInit()` 时返回 `LOG_ERR_NOT_READY` |
| `LOG_LEVEL` | 编译期 | 默认 `LOG_LEVEL_DEBUG`；低于该等级的宏编译为空 |

输出格式：`[sss.mmm] L/tag: message\r\n`，整行最长 `LOG_LINE_MAX`（128 byte），超长截断但保留换行。

## 格式支持（logfmt）

| 支持 | 不支持（输出 `<?>` 并停止该行格式化） |
|---|---|
| `%d %i %u %x %X %c %s %p %%`；标志 `-` `0`；宽度；长度 `l` `h` `z`；`%s` 的精度 | `%f %e %g`、`%ll`、`%n`、整数精度 |

`uint32_t` 在本平台是 `unsigned long`，用 `%lu`；`int8_t` 等小类型用 `%d`。参数类型由编译器 `-Wformat` 检查。

## port 必填项

| 函数 | 要求 | 失败语义 |
|---|---|---|
| `portLogInit()` | 初始化输出通道 | 返回负数，core 保持未就绪，后续日志全部丢弃 |
| `portLogWrite(data, len)` | 整行写出，不阻塞 | 写不下返回负数（App 的 RTT 为 skip 模式：整行丢弃） |
| `portLogGetTickMs()` | 返回开机后 ms | 不允许失败 |

最小 port 骨架：

```c
#include "portlog.h"

int8_t portLogInit(void) {
    /* open the output channel */
    return PORTLOG_OK;
}

int8_t portLogWrite(const char *data, uint32_t len) {
    if ((data == NULL) || (len == 0U)) {
        return PORTLOG_ERR_PARAM;
    }
    /* write len bytes, never block */
    return PORTLOG_OK;
}

uint32_t portLogGetTickMs(void) {
    return 0U; /* project ms tick */
}
```
