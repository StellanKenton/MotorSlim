# scope 数据帧协议

MCU 把实时变量（电流、角度、占空比等）打成二进制帧发给上位机画曲线。有两种数据：连续流（DATA + META，float32，边采边发）和触发抓取（CAP_META + CAP_DATA，int16，先存在 MCU 的 RAM 里，抓满后再整批上传）。App 的 `User/module/scope/` 负责组帧和发送，Upper 的 `msupper/protocol.py` 负责解析。两边改动必须同时改本文。

## 1. 链路

| 链路 | 通道 | 状态 |
|---|---|---|
| J-Link RTT | 上行缓冲 1（名字 `Scope`，4 KB，`NO_BLOCK_SKIP`） | 已实现 |
| USART3 | 同一帧格式直接发 | 待实现 |

RTT 通道 0 仍是日志（上行）和 console 命令（下行），与 scope 互不干扰。连续流在缓冲区满时整帧丢弃，不会只写半帧；上位机靠 `seq` 的跳变统计丢帧。抓取帧只在缓冲区放得下（并给连续流留出 2048 byte，1 kHz × 6 通道约 60 ms，足够跨过 J-Link 读取的停顿）时才写，所以不丢；上位机 2 s 不读，MCU 就放弃这次上传。

## 2. 帧格式

所有多字节字段都是小端。

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | `sync0` | 固定 `0xA5` |
| 1 | 1 | `sync1` | 固定 `0x5A` |
| 2 | 1 | `type` | `0x01` DATA，`0x02` META，`0x03` CAP_META，`0x04` CAP_DATA |
| 3 | 1 | `len` | payload 字节数，0–250 |
| 4 | `len` | `payload` | 见第 3–5 节 |
| 4 + `len` | 2 | `crc` | CRC-16/CCITT-FALSE（多项式 `0x1021`，初值 `0xFFFF`，不反转，不异或），范围 `type`、`len`、`payload` |

帧长 = `len` + 6，最长 256 byte。

## 3. DATA（`type` = 0x01）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 4 | `seq` | 采样序号，`uint32`，每帧加 1，回绕后继续 |
| 4 | 4 × N | `value[i]` | 第 i 个通道的值，IEEE-754 `float32` |

N = (`len` − 4) / 4，1 ≤ N ≤ 8。时间轴 = `seq` × META 的 `periodUs`。

## 4. META（`type` = 0x02）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 4 | `periodUs` | 采样周期，µs，`uint32` |
| 4 | 1 | `count` | 通道数 N，1–8 |
| 5 | `len` − 5 | `names` | 通道名，ASCII，用 `,` 分隔，不含结束符，个数必须等于 `count` |

MCU 在配置通道后的第一帧之前发一次 META，之后每 `SCOPE_META_INTERVAL`（100）帧再发一次，上位机随时接入都能拿到通道名。

## 5. 触发抓取

一次抓取 = 1 帧 CAP_META + 若干帧 CAP_DATA，按顺序发。抓取有自己的通道名和周期，与连续流的 META 无关，两者的帧可以交错。

### 5.1 CAP_META（`type` = 0x03）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2 | `id` | 抓取编号，`uint16`，每次布置加 1 |
| 2 | 4 | `periodUs` | 采样周期，µs，`uint32` |
| 6 | 2 | `samples` | 每通道点数，`uint16`，≥ 1 |
| 8 | 2 | `trigger` | 触发点的下标（触发那一拍的样本），`uint16`，< `samples` |
| 10 | 1 | `count` | 通道数 N，1–8 |
| 11 | 4 × N | `scale[i]` | 第 i 通道 int16 一个刻度代表的物理量，`float32`；物理值 = 原始值 × `scale[i]` |
| 11 + 4N | 其余 | `names` | 通道名，同 META |

时间轴：第 k 点的时间 = (k − `trigger`) × `periodUs`，触发点为 0。

### 5.2 CAP_DATA（`type` = 0x04）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2 | `id` | 与 CAP_META 相同 |
| 2 | 2 | `first` | 本帧第一个点的下标，`uint16` |
| 4 | 2 × N × M | `raw` | M 个完整的点，`int16`，按点排列：点 `first` 的 N 个通道，再点 `first` + 1… |

M = (`len` − 4) / (2N)，每帧最多 ⌊246 / 2N⌋ 个点（6 通道为 20 点）。MCU 在 RAM 里按 int16 存，超出 ±32767 的值饱和。

### 5.3 接收

| 情况 | 处理 |
|---|---|
| 收到 CAP_META | 丢掉没收完的上一次抓取，按新的 `id`、`samples`、N 开缓冲 |
| CAP_DATA 的 `id` 与当前 CAP_META 不同，或还没收到 CAP_META | 丢弃 |
| CAP_DATA 长度不是 2N 的整数倍，或 `first` + M > `samples` | 丢弃 |
| `samples` 个点都收到 | 这次抓取完成，交给界面或脚本 |

## 6. 接收方规则

| 情况 | 处理 |
|---|---|
| 不是 `A5 5A` | 丢 1 字节，继续找同步头 |
| `len` > 250 或 CRC 不对 | 记 1 次校验错误，丢 1 字节重新同步 |
| 未知 `type` | CRC 正确时整帧跳过 |
| 还没收到 META | 通道名用 `ch0`、`ch1`…，周期按 1 ms 显示 |
| `seq` 跳变 k（k > 1） | 丢帧数加 k − 1 |
| `seq` 变小（不是回绕） | 认为 MCU 复位，清空已收数据 |
| DATA 的 N 与 META 的 `count` 不一致 | 丢弃该帧，等下一次 META |
| CAP_META 的 `count` 不在 1–8、`periodUs` 或 `samples` 为 0、`trigger` ≥ `samples`、通道名个数不等于 `count` | 记 1 次坏帧，丢弃 |

## 7. 示例

一帧 DATA，`seq` = 1，两个通道 0.5、−1.0：

```
A5 5A 01 0C  01 00 00 00  00 00 00 3F  00 00 80 BF  <crc_lo> <crc_hi>
```
