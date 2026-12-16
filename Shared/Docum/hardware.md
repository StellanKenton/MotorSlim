# 硬件说明：STM32G431 开发板 + 2804 电机

App、Upper 等各工程共用的硬件事实。引脚、换算系数以本文为准；改板或换电机时同步更新本文。

## 1. 速查

| 项目 | 结论 |
|---|---|
| 主控 | `STM32G431CBU6`（UFQFPN48，128 KB flash） |
| 时钟 | HSE `24 MHz`（PF0/PF1），无 LSE（PC14/PC15 悬空）；SYSCLK 官方例程 `160 MHz`，最高 `170 MHz` |
| 电机 | 2804 表贴式 PMSM，`7` 对极（12N14P），额定 `12V / 0.5A`，最大 `2A` |
| 电流采样 | 下桥臂三电阻 `5 mΩ`，片内 OPAMP1/2/3 Standalone + 外部电阻，增益 `22/3`，偏置 `VDDA/2` |
| 母线电压 | PA0 → `ADC2_IN1`，分压比 `26` |
| 电位器 | PB12 → `ADC1_IN11`，板载 `10kΩ` 电位器 R1（给定），无 NTC |
| 位置传感器 | 当前用 **AS5600**（I2C 磁编码器，接 H16 的 I2C1，模块需自带上拉）；TIM4 CH1–3 霍尔/ABZ、SPI1 磁编码器为备选 |
| 栅极驱动 | `FD6288T`，无 EN、无 nFAULT，无外部 `TIM1_BKIN` 走线 |
| 通信 | USART3（PB10/PB11），FDCAN1（PA12 TX / PA11 RX，收发器 L9616，板载 120Ω 终端） |
| 调试 | SWD（PA13/PA14） |

## 2. 引脚分配

| 引脚 | 网络 | 外设 / 复用 | 用途 |
|---|---|---|---|
| PA8 / PA9 / PA10 | TIM1_CH1/2/3 | TIM1 | FD6288T HIN1/2/3（上桥） |
| PB13 / PB14 / PB15 | TIM1_CH1N/2N/3N | TIM1 | FD6288T LIN1/2/3（下桥） |
| PA1 / PA2 / PA3 | OP1_VINP / VOUT / VINM | OPAMP1 | U 相电流 |
| PA7 / PA6 / PA5 | OP2_VINP / VOUT / VINM | OPAMP2 | V 相电流 |
| PB0 / PB1 / PB2 | OP3_VINP / VOUT / VINM | OPAMP3 | W 相电流 |
| PA0 | ADC_IN1 | ADC2_IN1 | 母线电压 VDC |
| PB12 | ADC_IN11 | ADC1_IN11 | 电位器 R1 |
| PB6 / PB7 / PB8 | HA / HB / HC | TIM4_CH1/2/3 | 霍尔 A/B/C 或编码器 A/B/Z（PB8 = BOOT0，见第 7 节） |
| PA4 / PB3 / PB4 / PB5 | SPI_NSS / SCLK / MISO / MOSI | SPI1 | 外接 SPI 磁编码器（预留） |
| PB9 / PA15 | I2C_SDA / I2C_SCL | I2C1 | 外接 I2C 器件（预留，板上无上拉） |
| PB10 / PB11 | UART3_TX / RX | USART3 | 唯一串口，引到 H17 |
| PA12 / PA11 | FDCAN_TX / RX | FDCAN1 | CAN |
| PA13 / PA14 | SWDIO / SWCLK | SWD | 调试 |
| PC4 | LED1（红，`.ioc` 名 LED2） | GPIO 输出 | 低电平点亮 |
| PC6 | LED3（红，`.ioc` 名 LED1） | GPIO 输出 | 低电平点亮 |
| PC10 / PC11 / PC13 | SW1 / SW2 / SW3 | GPIO 输入 / EXTI | 按键，高电平有效（100kΩ 下拉，330Ω + 100nF 消抖） |
| PG10 | NRST | — | SW4 复位，低有效 |
| PF0 / PF1 | OSC_IN / OSC_OUT | HSE | 24 MHz 晶振，C8 = C9 = 10pF |

PB3 复用为 SPI1_SCK 后 SWO 不可用；PA15、PB4 默认是 JTAG 脚，只用 SWD 时可直接复用。

## 3. 时钟配置

| 方案 | PLLM | PLLN | PLLR | SYSCLK | 备注 |
|---|---|---|---|---|---|
| 官方例程 | 3 | 40 | 2 | 160 MHz | APB1/APB2/ADC/FDCAN 均 160 MHz |
| 最高性能 | 6 | 85 | 2 | 170 MHz | 需 `PWR_REGULATOR_VOLTAGE_SCALE1_BOOST` |

## 4. 模拟量换算

### 4.1 相电流

| 参数 | 值 | 位号 |
|---|---|---|
| 采样电阻 | 5 mΩ（并 1nF） | R42 / R43 / R44 |
| 输入电阻 Rin | 1.5 kΩ | R58/R59、R60/R61、R65/R66 |
| 反馈电阻 Rf | 11 kΩ | R56、R57、R64 |
| 偏置分压 | 22 kΩ / 22 kΩ（+3.3V–AGND） | R52/R53、R54/R55、R62/R63 |
| 增益 | 11 / 1.5 = 7.333 | — |
| 偏置 | 1.65 V（约 2048 LSB） | — |
| 灵敏度 | 36.67 mV/A | — |
| 量程 | ±45 A | — |
| 分辨率 | 21.97 mA/LSB | — |

```
I = (adc - offsetAdc) * 3.3 / (4096 * 0.005 * 7.3333) ≈ (adc - offsetAdc) * 0.021973 A
```

`offsetAdc` 每相单独标定：上电后、PWM 输出前多次采样取平均。

### 4.2 母线电压

R45 = 75kΩ（上）、R46 = 3kΩ（下），C58 = 33nF。分压比 26，满量程 85.8 V。

```
vbus = adc * VDDA / 4096 * 26
```

ADC 的满量程是 VDDA，不是固定的 3.3 V。固件开机用 VREFINT 测 VDDA（`bspAdcGetVddaMv()`），换算都用实测值。这块板子只用母线供电时 VDDA 约 3.29 V（VREFINT）/ 3.27 V（万用表）；J-Link 给板子供电时被顶到约 3.44 V，相电流噪声也从约 0.7 LSB 增加到约 4 LSB。测量时 J-Link 不要给板子供电。
相电流公式里的 3.3 同样应换成实测 VDDA：3.29 V 时 1 LSB = 21.9 mA。

### 4.3 电位器

R1 = 10kΩ，接在 +3.3V 和 AGND 之间，抽头并 C16 = 33nF，经 R16 = 0Ω 接 PB12。

## 5. 电源

| 轨 | 来源 | 负载 |
|---|---|---|
| VDC | DC1（DC-005）或 CN1 Pin 4/5，C31 = C70 = 100uF | 全桥、U3 |
| +12V | U3 SCT2A10STER | FD6288T、U6 |
| +5V | U6 SCT2230TVBR | CAN 收发器、H16、U4 |
| +3.3V | U4 AMS1117-3.3 | MCU、LED2 电源灯 |
| VDDA / VREF+ | +3.3V 经磁珠 L1 | ADC、OPAMP |

GND 与 AGND 经 R31（0Ω）单点相连。母线建议 12–15 V。实测（2026-12-16）：**冷启动要约 11.5 V 以上**，11 V 直接上电时 +12V 轨打嗝（峰值约 9 V），MCU 反复复位，SWD 连不上；起来以后降到 11 V 仍正常工作。电源电流一直很小，不是限流；U3 的 EN 直接接 VCC，也不是 EN 门限；原因还没查清，怀疑某个芯片的欠压保护有回差。U3 把 VDC 降到 +12V，母线低于 12 V 时 U3 进入压差状态，+12V 轨跟着往下掉，也会触发 FD6288T 欠压锁定。软件欠压阈值不能低于板子实际能工作的最低电压。

## 6. 功率级

- 栅极驱动 U10 = FD6288T，VCC = +12V，自举电容 C52/C53/C54 = 100nF。
- MOSFET Q1–Q6 = BSC0702LS，门极电阻 R85–R90 = 33Ω，并联快关断二极管。
- 输出端子 CN1 Pin 1/2/3 = U/V/W（测试点 TP5/TP6/TP7）。

## 7. 软件约束

| 约束 | 原因 | 做法 |
|---|---|---|
| 必须把选项字节设成 `nSWBOOT0 = 0`、`nBOOT0 = 1` | PB8 = BOOT0，HC 网络带 10kΩ 上拉。出厂默认 `nSWBOOT0 = 1` 时，上电读到高电平会进系统 Bootloader | 烧录时写一次选项字节，或由 App 上电检查后改写 |
| 不要使能外部 `TIM1_BKIN` 引脚 | 没有走线 | 硬件过流用 COMP1/2/3 + DAC 内部路由到 TIM1 BKIN |
| 软件保护 | 驱动芯片没有故障输出 | 母线欠压/过压（例如 < 10 V、> 17 V）、软件过流（例如 > 1.8 A），停机时关 MOE |
| 小电流分辨率低 | 0.5 A 只有约 23 LSB | 电流环限幅 0.5–1.0 A；可先用电压模式验证电角度。可选改硬件：采样电阻换成 50 mΩ 或 100 mΩ |
| I2C 需外部上拉 | 板上没有上拉 | 外接模块要自带 4.7kΩ 上拉 |

## 8. 电机参数（2804）

| 参数 | 值 | 说明 |
|---|---|---|
| 极对数 Pn | 7 | 12N14P |
| 电压 | 7.4–16 V，额定 12 V | 瞬时最大 20 V |
| 电流 | 额定 0.5 A，最大 2 A | 1 A 以内温升正常 |
| 相电阻 Rs | 2.55 Ω | 线电阻 5.1 Ω |
| 相电感 Ls | 0.9 mH | 线电感 1.8 mH @ 1kHz；Ld ≈ Lq |
| 磁链 ψf | 0.0035 Wb | 观测器 / 前馈 |
| KV | 220 RPM/V | 12 V 空载约 2600 RPM |
| Ke（线电压） | 0.0434 V/(rad/s) | 由 KV 推得 |
| Kt（FOC，相电流峰值） | 1.5 · Pn · ψf ≈ 0.0368 Nm/A | 力矩模式按这个换算 |
| 力矩 | 0.03 Nm | — |
| 转动惯量 J | 3.7 × 10⁻⁶ kg·m² | — |
| 机械尺寸 | 外径 34.5 mm，高 15 mm（含磁环 19.5 mm），37 g | 预装径向磁环，可配 MT6701 / AS5047P / AS5600 |

## 9. 排针

### H16（15P，传感器）

| Pin | 网络 | Pin | 网络 |
|---|---|---|---|
| 1 | AGND | 9 | HA（PB6） |
| 2 | +3.3V | 10 | HB（PB7） |
| 3 | SPI_NSS（PA4） | 11 | HC（PB8 / BOOT0） |
| 4 | SPI_SCLK（PB3） | 12 | I2C_SDA（PB9） |
| 5 | SPI_MISO（PB4） | 13 | I2C_SCL（PA15） |
| 6 | SPI_MOSI（PB5） | 14 | +3.3V |
| 7 | +5V | 15 | AGND |
| 8 | AGND | | |

HA/HB/HC 每路：1.8kΩ 串阻 + 10kΩ 上拉 + 10pF。

### H17（8P，调试与通信）

| Pin | 网络 | Pin | 网络 |
|---|---|---|---|
| 1 | AGND | 5 | UART3_TX（PB10） |
| 2 | +3.3V | 6 | UART3_RX（PB11） |
| 3 | SWCLK（PA14） | 7 | CAN_H |
| 4 | SWDIO（PA13） | 8 | CAN_L |
