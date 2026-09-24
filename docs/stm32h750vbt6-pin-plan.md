# STM32H750VBT6 引脚规划与网络别名

## 1. 目的与边界

本文档面向当前双电机 BLDC/FOC 第一版控制板，主控为 STM32H750VBT6（LQFP100）。目标是先冻结“功能—封装引脚—原理图网络别名”的对应关系，便于嘉立创原理图和 PCB 布线。本文不展开 CubeMX 的点击步骤；具体 GPIO 电气属性、定时器计数模式和 ADC 采样参数在工程配置阶段再确认。

已知系统约束：两路 DRV8301、每路六路 PWM、每路两路低侧分流电流采样、三相电压采样、W25Q128 QSPI、CH340C 串口、TJA1050 CAN、12–24 V 母线、逻辑电源 `+3V3_SYS`。功率地使用 `PGND`，模拟地使用 `AGND`，数字地使用 `GND`。

## 2. 真实资料与核对方法

- ST 官方数据手册：<https://www.st.com/resource/en/datasheet/stm32h750vb.pdf>，重点核对 LQFP100 封装引脚表、Table 7 的 I/O 结构和 Table 8 的复用功能。
- ST 官方产品页：<https://www.st.com/en/microcontrollers-microprocessors/stm32h750vb.html>。
- 本机 STM32CubeMX 官方数据库：`C:\Users\G\.stm32cubemx\databases\DB.6.0.170\db\mcu\STM32H750VBTx.xml`。该文件用于逐项确认端口、封装脚号和可用外设复用，避免仅凭经验猜测。

核对结论：STM32H750VBT6 LQFP100 有 82 个可用 I/O；下表中的外设功能均能在上述 XML 中找到对应复用项。`FT`/`FT_fh` 等电气类型仍须以数据手册 Table 7 为准，不能仅由端口名称推断。

## 3. 分配原则

1. Motor1 使用 PE8–PE13 的连续区域，Motor2 使用 TIM8 的 PC6–PC8、PA5、PB0、PB1，减少 PWM 跨板出线。
2. 两路 DRV8301 共用 SPI3，总线集中在 PC10–PC12；片选使用相邻 PD14/PD15。
3. QSPI 使用 PB2、PB10、PD11–PD13、PE2，靠近主控一侧集中布线。
4. CAN 固定使用 PB8/PB9 的 FDCAN1；这两个脚为 5 V 容忍型，适合 TJA1050 的 RXD 输出。
5. 电流和电压采样只使用 ADC 模拟脚，采样回路靠近 DRV/分流器，数字线不得穿越模拟地回路。
6. 所有网络别名显式区分 `DRV1/DRV2`、`MOTOR1/MOTOR2`；共享总线保留统一名称。

## 4. 已冻结的功能引脚与别名

### 4.1 两路六 PWM

| 封装脚 | MCU 功能 | 原理图别名 | 说明 |
|---:|---|---|---|
| 38 PE8 | TIM1_CH1N | `DRV1_PWM_UL` | Motor1 低侧 U |
| 39 PE9 | TIM1_CH1 | `DRV1_PWM_UH` | Motor1 高侧 U |
| 40 PE10 | TIM1_CH2N | `DRV1_PWM_VL` | Motor1 低侧 V |
| 41 PE11 | TIM1_CH2 | `DRV1_PWM_VH` | Motor1 高侧 V |
| 42 PE12 | TIM1_CH3N | `DRV1_PWM_WL` | Motor1 低侧 W |
| 43 PE13 | TIM1_CH3 | `DRV1_PWM_WH` | Motor1 高侧 W |
| 63 PC6 | TIM8_CH1 | `DRV2_PWM_UH` | Motor2 高侧 U |
| 29 PA5 | TIM8_CH1N | `DRV2_PWM_UL` | Motor2 低侧 U |
| 64 PC7 | TIM8_CH2 | `DRV2_PWM_VH` | Motor2 高侧 V |
| 34 PB0 | TIM8_CH2N | `DRV2_PWM_VL` | Motor2 低侧 V |
| 65 PC8 | TIM8_CH3 | `DRV2_PWM_WH` | Motor2 高侧 W |
| 35 PB1 | TIM8_CH3N | `DRV2_PWM_WL` | Motor2 低侧 W |

TIM1/TIM8 均为高级定时器，后续软件应使用互补输出和死区；`EN_GATE` 仍作为 DRV 硬件使能，不能用 PWM 软件逻辑替代。

### 4.2 DRV8301 控制、SPI 与故障

| 封装脚 | MCU 功能/类型 | 原理图别名 | 方向 |
|---:|---|---|---|
| 78 PC10 | SPI3_SCK | `DRV_SPI_SCLK` | MCU→两片 DRV |
| 79 PC11 | SPI3_MISO | `DRV_SPI_MISO` | DRV→MCU |
| 80 PC12 | SPI3_MOSI | `DRV_SPI_MOSI` | MCU→两片 DRV |
| 61 PD14 GPIO | GPIO 输出 | `DRV1_NCS` | MCU→DRV1 |
| 62 PD15 GPIO | GPIO 输出 | `DRV2_NCS` | MCU→DRV2 |
| 2 PE3 GPIO | GPIO 输出 | `DRV1_EN_GATE` | MCU→DRV1 |
| 3 PE4 GPIO | GPIO 输出 | `DRV1_DC_CAL` | MCU→DRV1 |
| 4 PE5 GPIO | GPIO 输入 | `DRV1_NFAULT` | DRV1→MCU |
| 5 PE6 GPIO | GPIO 输入 | `DRV1_NOCTW` | DRV1→MCU |
| 37 PE7 GPIO | GPIO 输出 | `DRV2_EN_GATE` | MCU→DRV2 |
| 44 PE14 GPIO | GPIO 输出 | `DRV2_DC_CAL` | MCU→DRV2 |
| 45 PE15 GPIO | GPIO 输入 | `DRV2_NFAULT` | DRV2→MCU |
| 57 PD10 GPIO | GPIO 输入 | `DRV2_NOCTW` | DRV2→MCU |

`DRV1/DRV2` 的 SPI 数据线是共享网络，片选必须独立。DRV8301 的 `SO1/SO2` 诊断输出和 `SP/SN` 电流采样不应与数字 SPI 混接。

### 4.3 QSPI Flash（W25Q128JVSIQ）

| 封装脚 | MCU 功能 | 原理图别名 |
|---:|---|---|
| 36 PB2 | QUADSPI_CLK | `MCU_QSPI_CLK` |
| 46 PB10 | QUADSPI_BK1_NCS | `MCU_QSPI_NCS` |
| 58 PD11 | QUADSPI_BK1_IO0 | `MCU_QSPI_IO0` |
| 59 PD12 | QUADSPI_BK1_IO1 | `MCU_QSPI_IO1` |
| 1 PE2 | QUADSPI_BK1_IO2 | `MCU_QSPI_IO2` |
| 60 PD13 | QUADSPI_BK1_IO3 | `MCU_QSPI_IO3` |

Flash 的 `WP#`、`HOLD#/RESET#` 按器件要求上拉到 `+3V3_SYS`；时钟和数据线串联电阻位置可预留但不在本表冻结阻值。

### 4.4 CAN 与 CH340C

| 封装脚 | MCU 复用 | 原理图别名 | 备注 |
|---:|---|---|---|
| 95 PB8 | FDCAN1_RX | `CAN_RXD` | 5 V 容忍；接 TJA1050 `RXD` |
| 96 PB9 | FDCAN1_TX | `CAN_TXD` | 接 TJA1050 `TXD` |
| 55 PD8 | USART3_TX | `USB_UART_TX` | 接 CH340C RXD |
| 56 PD9 | USART3_RX | `USB_UART_RX` | 接 CH340C TXD |

TJA1050 的逻辑供电和终端网络按其数据手册处理；PB8/PB9 的 5 V 容忍特性不能推广到其他 MCU 脚。CH340C 仅用于调试/下载串口，USB 数据线网络名建议保持 `USB_DP`、`USB_DM`。

### 4.5 ADC 采样

| 封装脚 | ADC 复用 | 原理图别名 | 建议归属 |
|---:|---|---|---|
| 15 PC0 | ADC1/2/3_INP10 | `MOTOR1_CURRENT_U` | 电流采样 U |
| 32 PC4 | ADC1/2_INP4 | `MOTOR1_CURRENT_V` | 电流采样 V |
| 16 PC1 | ADC1/2/3_INP11 | `MOTOR2_CURRENT_U` | 电流采样 U |
| 33 PC5 | ADC1/2_INP8 | `MOTOR2_CURRENT_V` | 电流采样 V |
| 22 PA0 | ADC1_INP16 | `MOTOR1_VOLTAGE_U` | 相电压 U |
| 24 PA2 | ADC1/2_INP14 | `MOTOR1_VOLTAGE_V` | 相电压 V |
| 28 PA4 | ADC1/2_INP18 | `MOTOR1_VOLTAGE_W` | 相电压 W |
| 23 PA1 | ADC1_INP17 | `MOTOR2_VOLTAGE_U` | 相电压 U |
| 25 PA3 | ADC1/2_INP15 | `MOTOR2_VOLTAGE_V` | 相电压 V |
| 17 PC2_C | ADC3_INP0 | `MOTOR2_VOLTAGE_W` | 相电压 W |
| 18 PC3_C | ADC3_INP1 | `BUS_VOLTAGE` | 母线分压 |

ADC 实例和采样顺序应在 CubeMX 中按同步采样需求配置；PCB 上 `AGND` 回流只走模拟区域。`PC2_C/PC3_C` 是 ADC3 专用候选，不能当作普通 3.3 V 数字输入使用。

## 5. 未来编码器预留

第一版暂不强制装配编码器接口，但先把资源和别名固定，避免后续改板时重排核心 PWM。

| 封装脚 | 外设功能 | 原理图别名 | 用途 |
|---:|---|---|---|
| 30 PA6 | TIM3_CH1 | `MOTOR1_ENC_A` | 编码器 1 A |
| 31 PA7 | TIM3_CH2 | `MOTOR1_ENC_B` | 编码器 1 B |
| 92 PB6 | TIM4_CH1 | `MOTOR2_ENC_A` | 编码器 2 A |
| 93 PB7 | TIM4_CH2 | `MOTOR2_ENC_B` | 编码器 2 B |
| 97 PE0 GPIO/EXTI | GPIO | `MOTOR1_ENC_Z` | 编码器 1 Z/Index |
| 98 PE1 GPIO/EXTI | GPIO | `MOTOR2_ENC_Z` | 编码器 2 Z/Index |
| 52 PB13 | SPI2_SCK | `ENC_SPI_SCLK` | 未来 SPI 编码器 |
| 53 PB14 | SPI2_MISO | `ENC_SPI_MISO` | 未来 SPI 编码器 |
| 54 PB15 | SPI2_MOSI | `ENC_SPI_MOSI` | 未来 SPI 编码器 |
| 85 PD4 GPIO | GPIO 输出 | `MOTOR1_ENC_NCS` | 编码器 1 片选 |
| 86 PD5 GPIO | GPIO 输出 | `MOTOR2_ENC_NCS` | 编码器 2 片选 |
| 67 PA8 | I2C3_SCL | `ENC_I2C_SCL` | 未来 I2C 编码器 |
| 66 PC9 | I2C3_SDA | `ENC_I2C_SDA` | 未来 I2C 编码器 |

SPI/I2C 接口应预留上拉、电平和连接器位置；本阶段只保留网络名，不强制放置器件。

## 6. I/O 使用统计

统计基准为 LQFP100 的 82 个 I/O，不将 `VDD/VSS/VDDA/VSSA/VREF+/VBAT/VCAP/NRST` 等专用管脚计入。这里的“已预留”表示本版原理图可以只放网络名或连接器焊盘，但 PCB 不应再挪作其他功能。

| 状态 | I/O 数量 | 占比 | 含义 |
|---|---:|---:|---|
| 已使用 | 46 | 56.1% | 当前第一版必须连接 MCU 的功能 |
| 已预留 | 13 | 15.9% | 未来编码器 SPI/I2C/ABZ 接口 |
| 系统固定 | 6 | 7.3% | 时钟和 SWD 调试，不作为一般 GPIO |
| 可分配 | 17 | 20.7% | 未占用，可作后续扩展 |
| 合计 | 82 | 100% | LQFP100 全部 I/O |

### 6.1 已使用 I/O 汇总

| 功能组 | 数量 | 封装脚（端口） |
|---|---:|---|
| Motor1 六 PWM | 6 | 38 PE8、39 PE9、40 PE10、41 PE11、42 PE12、43 PE13 |
| Motor2 六 PWM | 6 | 29 PA5、34 PB0、35 PB1、63 PC6、64 PC7、65 PC8 |
| DRV8301 SPI/控制/故障 | 13 | 2 PE3、3 PE4、4 PE5、5 PE6、37 PE7、44 PE14、45 PE15、57 PD10、61 PD14、62 PD15、78 PC10、79 PC11、80 PC12 |
| QSPI Flash | 6 | 1 PE2、36 PB2、46 PB10、58 PD11、59 PD12、60 PD13 |
| CAN | 2 | 95 PB8、96 PB9 |
| CH340C 串口 | 2 | 55 PD8、56 PD9 |
| 电流/电压 ADC | 11 | 15 PC0、16 PC1、17 PC2_C、18 PC3_C、22 PA0、23 PA1、24 PA2、25 PA3、28 PA4、32 PC4、33 PC5 |
| 合计 | 46 | — |

### 6.2 已预留 I/O 汇总

| 功能组 | 数量 | 封装脚（端口） |
|---|---:|---|
| 编码器 AB/Z | 6 | 30 PA6、31 PA7、92 PB6、93 PB7、97 PE0、98 PE1 |
| 编码器 SPI2 | 5 | 52 PB13、53 PB14、54 PB15、85 PD4、86 PD5 |
| 编码器 I2C3 | 2 | 66 PC9、67 PA8 |
| 合计 | 13 | — |

### 6.3 系统固定 I/O

| 封装脚 | 默认用途 | 处理要求 |
|---:|---|---|
| 8 PC14-OSC32_IN | 32.768 kHz 晶振输入 | 不作 GPIO |
| 9 PC15-OSC32_OUT | 32.768 kHz 晶振输出 | 不作 GPIO |
| 12 PH0-OSC_IN | HSE 晶振输入 | 不作 GPIO |
| 13 PH1-OSC_OUT | HSE 晶振输出 | 不作 GPIO |
| 72 PA13 | SWDIO | 保留调试接口 |
| 76 PA14 | SWCLK | 保留调试接口 |

### 6.4 当前未使用、可后续分配的 I/O

| 封装脚 | 可用的已核对复用功能（节选） | 建议用途/限制 |
|---:|---|---|
| 7 PC13 | RTC、唤醒、GPIO | 用户按键、RTC 中断；低速脚，不用于高速接口 |
| 47 PB11 | I2C2_SDA、USART3_RX、TIM2_CH4、GPIO | 备用 I2C/串口 |
| 51 PB12 | TIM1_BKIN、FDCAN2_RX、SPI2_NSS、GPIO | 优先保留给 Motor1 硬件刹车/保护输入 |
| 68 PA9 | TIM1_CH2、USART1_TX、SPI2_SCK、GPIO | 备用高速定时器或串口 |
| 69 PA10 | TIM1_CH3、USART1_RX、GPIO | 与 PA9 配对作为备用串口 |
| 70 PA11 | USB_OTG_FS_DM、FDCAN1_RX、GPIO | 建议成对保留给原生 USB FS |
| 71 PA12 | USB_OTG_FS_DP、FDCAN1_TX、GPIO | 建议成对保留给原生 USB FS |
| 77 PA15 | SPI3_NSS、TIM2_CH1、GPIO | 调试/额外片选；若关闭 JTAG 可用 |
| 81 PD0 | FDCAN1_RX、UART4_RX、GPIO | 备用 CAN/UART 接收 |
| 82 PD1 | FDCAN1_TX、UART4_TX、GPIO | 与 PD0 配对 |
| 83 PD2 | SDMMC1_CMD、TIM3_ETR、GPIO | 备用外部触发/存储接口 |
| 84 PD3 | SPI2_SCK、USART2_NSS、GPIO | 备用 SPI/UART 控制 |
| 87 PD6 | USART2_RX、SPI3_MOSI、GPIO | 备用串口接收 |
| 88 PD7 | USART2_CK、SPI1_MOSI、GPIO | 备用串口/SPI |
| 89 PB3 | SWO、SPI1/3_SCK、TIM2_CH2、GPIO | 若不用 SWO，可作备用 SPI；不作为调试必需脚 |
| 90 PB4 | SPI1/2/3_MISO、TIM3_CH1、GPIO | 若关闭 JTAG 的 NJTRST 可作普通 GPIO |
| 91 PB5 | FDCAN2_RX、SPI1/3_MOSI、TIM3_CH2、GPIO | 备用 SPI/FDCAN2 |

注意：PA11/PA12 当前未占用，但建议整体保留给原生 USB FS；PB3/PB4/PA15 与完整 JTAG/Trace 有复用关系，如未来要使用这些脚，须在调试配置中明确关闭对应 JTAG/Trace 功能。PB12 的 `TIM1_BKIN` 是当前最有价值的安全扩展脚，建议先在原理图上引至测试点或比较器预留焊盘。

## 7. 系统固定脚与未使用脚处理

- `VDD` 接 `+3V3_SYS`；`VDDA` 经磁珠/滤波接模拟 3.3 V；`VSS` 接 `GND`；`VSSA` 接 `AGND`；`VREF+` 按数据手册连接 VDDA/去耦；`VBAT` 按最小系统方案连接。
- `VCAP1/VCAP2` 仅接规定的 2.2 µF 陶瓷电容，不外引网络。
- `NRST` 保留复位按键/调试测试点；`BOOT0` 使用既定上下拉和跳帽网络。
- SWDIO、SWCLK、NRST、3V3、GND 保留调试接口；SWO 可不装。
- 本次不分配温度采样、制动电阻控制、额外 PWM 输入、FDCAN2 和 SPI4；这些脚可作为后续扩展，但不得在原理图中与已冻结网络重名。
- 未使用 GPIO 在 CubeMX 中设为模拟输入或明确的安全默认状态，避免悬空和上电误动作。

## 8. PCB 聚类建议

1. PE8–PE13 与 DRV1 控制端放在同一侧，六根 PWM 等长、短回路；PC6–PC8/PB0/PB1 与 DRV2 同理。
2. 高侧/低侧 PWM 只连接 DRV 输入，不与电机相线平行长距离走线。
3. DRV 的 `SPx/SNx` 使用真正 Kelvin 采样：从分流电阻焊盘独立引出，先到 DRV，再到 ADC RC；功率铜流不能经过采样线。
4. 母线大电流回路、MOSFET 开关节点和 `PGND` 与 MCU/ADC 区域分区；`AGND` 只在指定单点通过 0 Ω 与 `GND` 汇接，`GND` 再在母线电容负端附近通过另一颗 0 Ω 与 `PGND` 汇接。
5. QSPI、SPI3、CAN、USART3 走线集中靠近 MCU，避免穿越模拟采样区域。

## 9. 冻结前检查清单

- 在最终 CubeMX 工程中确认 TIM1/TIM8 没有被其他功能自动抢占，且 PWM 输出极性、互补关系和死区符合 DRV8301 输入定义。
- 确认 ADC1/ADC2/ADC3 的实际采样时刻、通道序列和 DMA 资源；特别核对 `PC2_C/PC3_C` 的 ADC3 归属。
- 确认 PB8/PB9 的 GPIO 速度、上下拉和 FDCAN1 复用；TJA1050 的 RXD 不得接到非 5 V 容忍脚。
- 对照嘉立创封装库逐个检查 LQFP100 1 脚方向、焊盘编号和散热/地过孔，防止封装镜像。
- 原理图 ERC 中允许未连接的扩展脚，但所有已冻结别名必须能在 MCU 与外设之间形成完整网络。
