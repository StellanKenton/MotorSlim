# Upper

MotorSlim 的电脑上位机：经 J-Link RTT 实时画 MCU 上报的变量曲线，并提供 RTT 控制台（看日志、发 console 命令）。Python + PyQt6 + pyqtgraph，iOS 风格界面，支持浅色/深色切换和高分屏。帧格式见 [Shared/Docum/scope.md](../Shared/Docum/scope.md)，固件端见 [App/User/module/scope/scope.md](../App/User/module/scope/scope.md)。

## 1. 安装和运行

```bash
cd Upper
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python -m msupper                          # 启动界面
.venv/bin/python -m unittest discover -s tests -t .  # 单元测试
```

需要 SEGGER J-Link 软件（`libjlinkarm.so`，本机在 `/opt/SEGGER/JLink/`）。Windows 下装好 J-Link 软件包即可，`venv` 里的路径换成 `.venv\Scripts\python`。

## 2. 使用

| 步骤 | 操作 |
|---|---|
| 1 | 烧录带 scope 模块的 App 固件（`cmake --build --preset debug --target flash`） |
| 2 | 连接卡片选 **J-Link**，地址填 J-Link 远程服务器（默认 `127.0.0.1:19020`；留空表示 USB 直连），芯片 `STM32G431CB` |
| 3 | 点 **连接**，约 5 s 后状态变绿；`App/build/debug/app.elf` 存在时直接用其中的 `_SEGGER_RTT` 地址，否则自动搜索 |
| 4 | 通道卡片里的开关控制曲线显示，右侧是最新值；顶部选时间窗（1 / 5 / 10 / 30 s） |
| 5 | **暂停** 后曲线拿到整个缓存：拖动 / 拉伸曲线下方概览条里的选框，或在曲线上拖动、滚轮缩放，查看任意时段；实时状态下拖选框会自动暂停 |
| 6 | **X 光标** / **Y 光标**（默认关闭）：两条竖线读出 X1、X2、Δt、1/Δt 和各可见通道在光标处的值（取最近的采样点）及差值；两条横线读出 Y1、Y2、ΔY。直接拖动光标线；实时时竖线跟随屏幕位置，暂停后固定在时刻上，换时间窗或拖概览条都不动 |
| 7 | **● 录制** 把收到的数据流边收边写进文件，再点一次停止；断开连接时自动停止并保存 |
| 8 | 控制台输入命令回车发送（`help`、`foc bench`、`foc scope off`…） |

界面现在只画连续流；20 kHz 触发抓取用第 2.3 节的 `msupper.grab` 接收。

没有板子时选 **演示**：本地生成 1 kHz、6 通道的模拟数据，用来看界面。

### 2.1 缓存、录制和回放

| 功能 | 说明 |
|---|---|
| 缓存 | “记录”卡片里选 1 / 10 / 60 分钟，按固件上报的采样周期换算点数（每点 8 B 时间 + 每通道 4 B），总内存上限 512 MB，超过时自动缩短并提示；切换时保留最新的数据 |
| 录制 | 文件默认存到 `~/MotorSlim/recordings/scope_YYYYMMDD_HHMMSS.msrec`，同名 `.log` 存控制台文本；时长只受磁盘限制（100 Hz × 4 通道约 2.6 KB/s、1 小时约 9 MB；1 kHz × 6 通道约 34 KB/s） |
| 回放 | 断开状态下点 **打开录制…**，整个文件读进内存，曲线处于暂停状态，用概览条浏览；再点 **连接** 回到实时 |
| 导出 CSV | 导出当前缓存（回放时是整个文件），列为 `time_s` 和各通道 |

`.msrec` 文件格式：`b"MSREC1\n"` + `uint32` 小端头长度 + UTF-8 JSON 头（软件版本、开始时间、链路、通道名、采样周期）+ 链路收到的原始字节流（帧格式同 [scope.md](../Shared/Docum/scope.md)，开头补一帧 META）。在自己的脚本里读取：

```python
from msupper.recording import read_recording

rec = read_recording("scope_20261211_180131.msrec")
rec.names, rec.period_s, rec.duration_s, rec.dropped
t, da = rec.t, rec.values[rec.names.index("da")]   # numpy 数组，丢帧处时间轴留空档
```

窗口大小、主题、链路、地址、缓存时长、录制目录、隐藏的通道保存在 Qt 设置里（Linux 为 `~/.config/MotorSlim/Upper.conf`）。

### 2.2 链路测试（命令行）

`msupper.bench` 不开界面，直接连 J-Link，对 App 的 focdebug 测试信号测 RTT 链路能带多少数据。先关掉界面、Ozone 和其他 J-Link 工具。

**前提**：固件要用 `FOCDEBUG_FAST_LOOP_ENABLE = 1`（[focdebug.h](../App/User/app/motorlib/focdebug.h)）编译，测试信号才在跑；默认是 0，scope 归电流环中断用，这时 `foc step`、`foc flood` 会被拒绝。

```bash
.venv/bin/python -m msupper.bench stream  --seconds 20                  # 1 kHz 连续流：帧率、丢帧、校验错误
.venv/bin/python -m msupper.bench flood   --seconds 10                  # foc flood：链路吞吐上限（KB/s）
.venv/bin/python -m msupper.bench capture --count 10 --out bench_out    # 连续 10 次 foc step：抓取完整性和上传耗时
```

`capture` 把每次抓到的 RL 电流阶跃和解析解（τ = L/R，参数同 `focdebug.h`）比较，`--out` 时把最后一次存成 CSV 和 PNG。公共参数：`--address`（默认 `127.0.0.1:19020`，空字符串 = USB）、`--device`、`--elf`、`--poll-ms`（默认 5，和界面一致）。

2026-12-14 实测（远程 J-Link `127.0.0.1:19020`，SWD 4 MHz，debug 固件）：

| 项目 | 结果 |
|---|---|
| 1 kHz × 6 通道连续流 | 20 s 收 20046 帧，1000.5 帧/s，33.5 KB/s，丢帧 0，校验错误 0 |
| 链路吞吐上限（`flood`） | 188–211 KB/s；主机轮询 1 / 5 / 20 ms 差别很小，瓶颈在远程 J-Link 读目标 RAM |
| 20 kHz 抓取（6 通道 × 1024 点，12.9 KB） | 20/20 完整；上传 50–150 ms，命令到收完 250–360 ms；i 与解析解最大误差 0.05 mA（int16 半个 LSB），上升时间 0.80 ms（理论 0.78） |
| 抓取上传时的 1 kHz 流 | 丢帧 0（给连续流预留 2048 byte；512 byte 时丢约 0.75%） |
| 20 kHz 中断耗时 | 平均 7.65 µs，最长 10.38 µs，约占 15% CPU（含 sinf/cosf、SVPWM、RL 模型、抓取和平均） |

结论：RTT 足够支撑“1 kHz 连续流 + 20 kHz 触发抓取”，连续流只用了链路的约 16%。

### 2.3 接收一次抓取（命令行）

`msupper.grab` 等一次完整的 20 kHz 抓取，存成 CSV 和 PNG，并打印每个通道的统计。通道名、scale 和触发点都从 CAP_META 帧里取，所以不管哪个模块在抓（focdebug 或电流环）都能用。

```bash
.venv/bin/python -m msupper.grab --command "motor cap" --out cap_out   # 发命令触发，然后等
.venv/bin/python -m msupper.grab --timeout 30 --out cap_out             # 只等，由 MCU 自己触发
```

| 参数 | 说明 |
|---|---|
| `--command` | 连上后发给 console 的命令；空 = 只等 |
| `--timeout` | 等一次完整抓取的最长时间，默认 10 s |
| `--after` | 收完后再发的命令，默认 `foc scope`（打印 MCU 侧的丢帧和队列溢出）；空 = 不发 |
| `--out` | 输出目录，存 `capture_<编号>.csv`（`t_ms` + 各通道，t = 0 为触发点）和 `.png`（每通道一格，虚线为触发点） |
| 公共参数 | `--address`、`--device`、`--elf`、`--poll-ms`，同第 2.2 节 |

打印的统计：每个通道全部点和触发前部分的平均值、标准差、最小、最大；等待期间主机收到的 1 kHz 流帧数、丢帧和校验错误。

MCU 打印的 `frames dropped` 是开机以来的累计值，没人读 RTT 的时候也在涨；判断本次有没有丢帧，看主机侧的丢帧，或者比较前后两次 `foc scope` 的差值。

## 3. 目录

| 路径 | 内容 |
|---|---|
| `msupper/__main__.py` | 入口：高分屏缩放策略、Fusion 样式、字体 |
| `msupper/protocol.py` | 帧编码 / 增量解析（DATA、META、CAP_META、CAP_DATA）、CRC-16/CCITT-FALSE（与固件 `scope.c` 对应） |
| `msupper/capture.py` | `CaptureAssembler`：把 CAP_META + CAP_DATA 拼成一次抓取（`Capture`，已按 scale 换成物理量，时间以触发点为 0） |
| `msupper/bench.py` | 命令行链路测试：连续流、吞吐上限、触发抓取（第 2.2 节） |
| `msupper/grab.py` | 命令行接收一次抓取：CSV、PNG、每通道统计（第 2.3 节） |
| `msupper/store.py` | 线程安全环形缓冲（容量按时长和内存上限换算）、`seq` 丢帧和 MCU 复位检测、概览包络 |
| `msupper/recording.py` | 录制文件写入（`Recorder`）和读取（`read_recording`、回放用的 `read_into`） |
| `msupper/transport.py` | 链路：`RttTransport`（pylink，RTT 上行 1 = scope，上行 0 = 日志，下行 0 = console）、`DemoTransport` |
| `msupper/session.py` | 后台线程：轮询链路（5 ms）、解析、写入缓冲和录制文件，日志经 Qt 信号送到界面 |
| `msupper/theme.py` | iOS 系统色（浅色 / 深色）、样式表、字体 |
| `msupper/widgets.py` | QPainter 自绘控件：开关、分段控件、卡片、状态点、通道行 |
| `msupper/mainwindow.py` | 主窗口：连接 / 通道 / 记录 / 统计侧栏，曲线和概览条，控制台 |
| `tests/test_protocol.py` | 协议和缓冲的单元测试 |
| `tests/test_recording.py` | 缓存容量、概览包络、录制读写的单元测试 |
| `tests/test_capture.py` | 抓取帧编解码和拼装（乱序、缺帧、编号不符）的单元测试 |
| `tests/test_grab.py` | 抓取统计（全部 / 触发前）和 CSV 写出的单元测试 |

## 4. 链路规则

| 规则 | 说明 |
|---|---|
| 一个 J-Link 同时只给一个工具 | 用上位机时关掉 Ozone 和 `rtt` 目标，否则 RTT 数据会被别的工具读走 |
| 连接时丢弃旧数据 | RTT 缓冲里积压的是没人读时留下的旧帧，连接后先清空，统计从 0 开始 |
| 丢帧 | `seq` 跳变累计；固件侧也有计数（`foc scope` 打印 `frames dropped` 和 `queue overflow`） |
| MCU 复位 | `seq` 变小时清空曲线，统计里记一次“复位” |

## 5. 待办

| 项目 | 说明 |
|---|---|
| 串口链路 | 固件 USART3 写好后，加一个 `SerialTransport`（pyserial），协议不变 |
| 界面显示抓取 | 把 `CaptureAssembler` 接进 `session.py`，抓到后在单独的曲线页显示 |
| 打包 | 需要给别人用时用 PyInstaller 打成单文件 |
