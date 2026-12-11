# Ozone

App 的 SEGGER Ozone 调试工程。Ozone 用来单步调试和看寄存器；编译仍在 `App/` 里用 CMake。只看实时曲线时用 [Upper](../Upper/README.md) 更方便（固件主动推送，不丢点）。两者共用一个 J-Link，同一时间只开一个。

## 文件

| 文件 | 内容 |
|---|---|
| `motorslim.jdebug` | 工程脚本：器件、J-Link 连接、SVD、RTT、Data Sampling 变量、程序文件 |
| `stm32g431.svd` | STM32G431xx 外设寄存器描述（ST 官方 v1.9，取自 cmsis-svd-data，Apache-2.0，换行改为 LF），Ozone 自带的 SVD 里没有 G4 |
| `.gitignore` | 忽略 `motorslim.jdebug.user`（Ozone 自动保存的窗口布局和会话状态，每人一份） |

## 工程设置

| 项目 | 值 | 改哪里 |
|---|---|---|
| 程序文件 | `../App/build/debug/app.elf` | `File.Open` |
| 器件 / 接口 / 速度 | STM32G431CB / SWD / 4 MHz | `Project.SetDevice`、`SetTargetIF`、`SetTIFSpeed` |
| J-Link | IP `127.0.0.1`，默认端口 19020 | `Project.SetHostIF`；直连 USB 时改成 `("USB", "")` |
| 寄存器视图 | Cortex-M4F 内核 + `stm32g431.svd` 外设 | `Project.AddSvdFile` |
| RTT | 打开；Terminal 窗口显示日志，也可以输入 console 命令（如 `foc bench`） | `Project.SetRTT` |
| Data Sampling | `gFocDebugScope.da` / `.db` / `.dc`，请求 1 kHz（经 IP J-Link 实际约 480 Hz） | `Window.Add`、`Edit.SysVar(VAR_HSS_SPEED, …)` |

## 使用

1. 先编译：`cd App && cmake --build --preset debug`。
2. 打开工程：`/opt/SEGGER/Ozone_V350b/Ozone Ozone/motorslim.jdebug`（或 Ozone 里 File → Open）。
3. Debug → Start Debug Session（F5）：Ozone 下载 `app.elf`、复位并停在 `main`，再按 F5 运行。
4. 看曲线：Timeline 窗口的 Data 面板显示 da、db、dc 三条 1 Hz 马鞍波。

第一次打开（还没有 `motorslim.jdebug.user`）时，曲线默认是隐藏的，需要手动设置一次，Ozone 会记在 `.user` 文件里：

- 在 Timeline 的 Data 图例里勾选三条曲线右侧的复选框；
- 工具栏的时间刻度选 `500 ms / Div`；
- 关掉 Power、Code 两个面板（工具栏按钮），只留 Data。

要换别的变量，在 Data Sampling 窗口右键 Add Expression，或改 `motorslim.jdebug` 里的 `Window.Add`。变量必须是全局或静态变量，大小不超过 8 byte。

## 已知现象

| 现象 | 原因 | 处理 |
|---|---|---|
| 会话开始时 Console 里有十几行 `RTT: Failed to load RTT control block` | Ozone 停在 `main` 时 `logInit()` 还没执行，RTT 控制块尚未初始化 | 运行后自动恢复，不用处理 |
| 运行中刚添加表达式时，前几行采样数据错列 | 添加表达式时采样集合正在变化 | 添加完后在 Data Sampling 右键 Reset Data |
