# STM32H750VBT6 引脚使用表

> 适用对象：双 DRV8301、双 BLDC/FOC 控制板第一版。  
> MCU：STM32H750VBT6，LQFP100。  
> 状态定义：**已用**表示已纳入当前原理图/PCB 规划；**预留**表示不与其他功能复用，但接口可暂不装配；**空闲**表示当前可分配。  
> 复用功能已按 STM32CubeMX 官方 MCU 数据库 `STM32H750VBTx.xml` 核对；实际 CubeMX 参数不在本文档展开。

## 1. 电机 PWM

| 状态 | 封装脚 | MCU 引脚 / 复用 | 网络别名 | 说明 |
|---|---:|---|---|---|
| 已用 | 38 | PE8 / TIM1_CH1N | `DRV1_PWM_UL` | Motor1 U 低侧 PWM |
| 已用 | 39 | PE9 / TIM1_CH1 | `DRV1_PWM_UH` | Motor1 U 高侧 PWM |
| 已用 | 40 | PE10 / TIM1_CH2N | `DRV1_PWM_VL` | Motor1 V 低侧 PWM |
| 已用 | 41 | PE11 / TIM1_CH2 | `DRV1_PWM_VH` | Motor1 V 高侧 PWM |
| 已用 | 42 | PE12 / TIM1_CH3N | `DRV1_PWM_WL` | Motor1 W 低侧 PWM |
| 已用 | 43 | PE13 / TIM1_CH3 | `DRV1_PWM_WH` | Motor1 W 高侧 PWM |
| 已用 | 63 | PC6 / TIM8_CH1 | `DRV2_PWM_UH` | Motor2 U 高侧 PWM |
| 已用 | 29 | PA5 / TIM8_CH1N | `DRV2_PWM_UL` | Motor2 U 低侧 PWM |
| 已用 | 64 | PC7 / TIM8_CH2 | `DRV2_PWM_VH` | Motor2 V 高侧 PWM |
| 已用 | 34 | PB0 / TIM8_CH2N | `DRV2_PWM_VL` | Motor2 V 低侧 PWM |
| 已用 | 65 | PC8 / TIM8_CH3 | `DRV2_PWM_WH` | Motor2 W 高侧 PWM |
| 已用 | 35 | PB1 / TIM8_CH3N | `DRV2_PWM_WL` | Motor2 W 低侧 PWM |

## 2. DRV8301 控制与通信

| 状态 | 封装脚 | MCU 引脚 / 复用 | 网络别名 | 方向 / 说明 |
|---|---:|---|---|---|
| 已用 | 78 | PC10 / SPI3_SCK | `DRV_SPI_SCLK` | MCU → 两片 DRV |
| 已用 | 79 | PC11 / SPI3_MISO | `DRV_SPI_MISO` | 两片 DRV → MCU |
| 已用 | 80 | PC12 / SPI3_MOSI | `DRV_SPI_MOSI` | MCU → 两片 DRV |
| 已用 | 61 | PD14 / GPIO | `DRV1_NCS` | DRV1 片选 |
| 已用 | 62 | PD15 / GPIO | `DRV2_NCS` | DRV2 片选 |
| 已用 | 2 | PE3 / GPIO | `DRV1_EN_GATE` | DRV1 使能 |
| 已用 | 3 | PE4 / GPIO | `DRV1_DC_CAL` | DRV1 校准 |
| 已用 | 4 | PE5 / GPIO、EXTI | `DRV1_NFAULT` | DRV1 故障输入 |
| 已用 | 5 | PE6 / GPIO、EXTI | `DRV1_NOCTW` | DRV1 过温警告输入 |
| 已用 | 37 | PE7 / GPIO | `DRV2_EN_GATE` | DRV2 使能 |
| 已用 | 44 | PE14 / GPIO | `DRV2_DC_CAL` | DRV2 校准 |
| 已用 | 45 | PE15 / GPIO、EXTI | `DRV2_NFAULT` | DRV2 故障输入 |
| 已用 | 57 | PD10 / GPIO、EXTI | `DRV2_NOCTW` | DRV2 过温警告输入 |

## 3. ADC 模拟采样

| 状态 | 封装脚 | MCU 引脚 / ADC 通道 | 网络别名 | 说明 |
|---|---:|---|---|---|
| 已用 | 15 | PC0 / ADC1/2/3_INP10 | `MOTOR1_CURRENT_U` | Motor1 U 相电流 |
| 已用 | 32 | PC4 / ADC1/2_INP4 | `MOTOR1_CURRENT_V` | Motor1 V 相电流 |
| 已用 | 16 | PC1 / ADC1/2/3_INP11 | `MOTOR2_CURRENT_U` | Motor2 U 相电流 |
| 已用 | 33 | PC5 / ADC1/2_INP8 | `MOTOR2_CURRENT_V` | Motor2 V 相电流 |
| 已用 | 22 | PA0 / ADC1_INP16 | `MOTOR1_VOLTAGE_U` | Motor1 U 相电压 |
| 已用 | 24 | PA2 / ADC1/2_INP14 | `MOTOR1_VOLTAGE_V` | Motor1 V 相电压 |
| 已用 | 28 | PA4 / ADC1/2_INP18 | `MOTOR1_VOLTAGE_W` | Motor1 W 相电压 |
| 已用 | 23 | PA1 / ADC1_INP17 | `MOTOR2_VOLTAGE_U` | Motor2 U 相电压 |
| 已用 | 25 | PA3 / ADC1/2_INP15 | `MOTOR2_VOLTAGE_V` | Motor2 V 相电压 |
| 已用 | 17 | PC2_C / ADC3_INP0 | `MOTOR2_VOLTAGE_W` | Motor2 W 相电压；仅作模拟输入 |
| 已用 | 18 | PC3_C / ADC3_INP1 | `BUS_VOLTAGE` | 母线电压；仅作模拟输入 |

## 4. 存储、调试通信与总线

| 状态 | 封装脚 | MCU 引脚 / 复用 | 网络别名 | 说明 |
|---|---:|---|---|---|
| 已用 | 36 | PB2 / QUADSPI_CLK | `MCU_QSPI_CLK` | W25Q128 时钟 |
| 已用 | 46 | PB10 / QUADSPI_BK1_NCS | `MCU_QSPI_NCS` | W25Q128 片选 |
| 已用 | 58 | PD11 / QUADSPI_BK1_IO0 | `MCU_QSPI_IO0` | W25Q128 IO0 |
| 已用 | 59 | PD12 / QUADSPI_BK1_IO1 | `MCU_QSPI_IO1` | W25Q128 IO1 |
| 已用 | 1 | PE2 / QUADSPI_BK1_IO2 | `MCU_QSPI_IO2` | W25Q128 IO2 |
| 已用 | 60 | PD13 / QUADSPI_BK1_IO3 | `MCU_QSPI_IO3` | W25Q128 IO3 |
| 已用 | 95 | PB8 / FDCAN1_RX | `CAN_RXD` | 接 TJA1050 RXD；经典 CAN |
| 已用 | 96 | PB9 / FDCAN1_TX | `CAN_TXD` | 接 TJA1050 TXD |
| 已用 | 55 | PD8 / USART3_TX | `USB_UART_TX` | MCU TX → CH340N RXD |
| 已用 | 56 | PD9 / USART3_RX | `USB_UART_RX` | CH340N TXD → MCU RX |

## 5. 编码器接口

| 状态 | 封装脚 | MCU 引脚 / 复用 | 网络别名 | 接口用途 |
|---|---:|---|---|---|
| 已用 | 30 | PA6 / TIM3_CH1 | `MOTOR1_ENC_A` | Motor1 ABZ：A |
| 已用 | 31 | PA7 / TIM3_CH2 | `MOTOR1_ENC_B` | Motor1 ABZ：B |
| 已用 | 97 | PE0 / GPIO、EXTI | `MOTOR1_ENC_Z` | Motor1 ABZ：Z/Index |
| 已用 | 92 | PB6 / TIM4_CH1 | `MOTOR2_ENC_A` | Motor2 ABZ：A |
| 已用 | 93 | PB7 / TIM4_CH2 | `MOTOR2_ENC_B` | Motor2 ABZ：B |
| 已用 | 98 | PE1 / GPIO、EXTI | `MOTOR2_ENC_Z` | Motor2 ABZ：Z/Index |
| 已用 | 52 | PB13 / SPI2_SCK | `ENC_SPI_SCLK` | 两个 SPI 编码器共用时钟 |
| 已用 | 53 | PB14 / SPI2_MISO | `ENC_SPI_MISO` | 两个 SPI 编码器共用数据输出 |
| 已用 | 54 | PB15 / SPI2_MOSI | `ENC_SPI_MOSI` | 两个 SPI 编码器共用数据输入 |
| 已用 | 85 | PD4 / GPIO | `MOTOR1_ENC_NCS` | Motor1 SPI 编码器片选 |
| 已用 | 86 | PD5 / GPIO | `MOTOR2_ENC_NCS` | Motor2 SPI 编码器片选 |
| 已用 | 67 | PA8 / I2C3_SCL | `ENC_I2C_SCL` | I2C 编码器共用时钟；上拉至 3.3V |
| 已用 | 66 | PC9 / I2C3_SDA | `ENC_I2C_SDA` | I2C 编码器共用数据；上拉至 3.3V |

> 编码器供电可为 `+5V_ENC`，但 MCU 侧逻辑必须保持 3.3V；外部编码器若输出 5V 逻辑，必须加电平转换。I2C 总线只装一组 4.7kΩ 上拉至 3.3V。

## 6. 显示、按键与扩展

| 状态 | 封装脚 | MCU 引脚 / 复用 | 网络别名 | 说明 |
|---|---:|---|---|---|
| 已用 | 89 | PB3 / SPI1_SCK | `LCD_SPI_SCK` | 显示扩展 SPI 时钟；不用 SWO |
| 已用 | 90 | PB4 / SPI1_MISO | `LCD_SPI_MISO` | 显示扩展 SPI 数据输入；关闭 JTAG NJTRST |
| 已用 | 91 | PB5 / SPI1_MOSI | `LCD_SPI_MOSI` | 显示扩展 SPI 数据输出 |
| 已用 | 87 | PD6 / GPIO | `LCD_NCS` | 显示片选 |
| 已用 | 88 | PD7 / GPIO | `LCD_DC` | 显示数据/命令选择 |
| 已用 | 77 | PA15 / GPIO | `LCD_RST` | 显示复位；关闭 JTAG JTDI；10k 上拉至 3.3V |
| 已用 | 47 | PB11 / GPIO | `WS2812_DATA` | WS2812 数据输出；经 33Ω 串阻与 3.3V→5V 电平转换器 |
| 已用 | 81 | PD0 / GPIO、EXTI | `USER_KEY1_N` | 按键到 GND；启用内部上拉 |
| 已用 | 82 | PD1 / GPIO、EXTI | `USER_KEY2_N` | 按键到 GND；启用内部上拉 |
| 已用 | 83 | PD2 / GPIO、EXTI | `USER_KEY3_N` | 按键到 GND；启用内部上拉 |
| 已用 | 84 | PD3 / GPIO、EXTI | `USER_KEY4_N` | 按键到 GND；启用内部上拉 |

## 7. 系统固定脚

| 封装脚 | 引脚 | 用途 | 要求 |
|---:|---|---|---|
| 8 | PC14-OSC32_IN | LSE 32.768kHz | 不作 GPIO |
| 9 | PC15-OSC32_OUT | LSE 32.768kHz | 不作 GPIO |
| 12 | PH0-OSC_IN | HSE 晶振输入 | 不作 GPIO |
| 13 | PH1-OSC_OUT | HSE 晶振输出 | 不作 GPIO |
| 72 | PA13 | SWDIO | 保留 SWD 接口 |
| 76 | PA14 | SWCLK | 保留 SWD 接口 |

`VDD/VSS/VDDA/VSSA/VREF+/VBAT/VCAP1/VCAP2/NRST/BOOT0` 属于电源、复位或启动专用脚，不纳入 82 个通用 I/O 统计；连接方式按最小系统原理图执行。

## 8. 空闲与安全预留 I/O

| 状态 | 封装脚 | MCU 引脚 | 建议用途 / 限制 |
|---|---:|---|---|
| 空闲 | 7 | PC13 | 低速 GPIO、RTC/唤醒、用户中断；不作高速接口 |
| 安全预留 | 51 | PB12 / TIM1_BKIN | 优先用于 Motor1 硬件刹车/过流保护；暂不挪用 |
| 空闲 | 68 | PA9 | USART1_TX、TIM1_CH2 或 GPIO |
| 空闲 | 69 | PA10 | USART1_RX、TIM1_CH3 或 GPIO |
| 空闲 | 70 | PA11 | 原生 USB FS `USB_OTG_FS_DM`；与 PA12 成对保留 |
| 空闲 | 71 | PA12 | 原生 USB FS `USB_OTG_FS_DP`；与 PA11 成对保留 |

## 9. 使用统计

统计基准：LQFP100 可用 I/O 共 82 个。

| 状态 | 数量 | 说明 |
|---|---:|---|
| 已用 | 70 | PWM、DRV、ADC、QSPI、CAN、UART、编码器、显示、WS2812、按键 |
| 安全预留 | 1 | PB12，建议保留 TIM1_BKIN |
| 空闲 | 5 | PC13、PA9、PA10、PA11、PA12 |
| 系统固定 | 6 | HSE、LSE、SWD |
| 合计 | 82 | 全部 I/O |

## 10. 配置与 PCB 约束

- PA15、PB3、PB4 复用 JTAG/SWO；调试方式固定为 SWD 后，关闭 JTAG 与 SWO 对应功能再使用显示接口。
- `PD0`–`PD3` 使用 MCU 内部上拉、下降沿 EXTI，并在软件中消抖；不装外部上拉电阻也可正常工作。
- 未使用 GPIO 在 CubeMX 中配置为模拟输入或明确的安全状态，禁止悬空。
- ADC 网络只走模拟区域，参考 `AGND`；相电压分压器靠近 MOS，相电压 RC 末级靠近 ADC。
- PWM、栅极驱动、相线与 ADC/编码器/I2C/SPI 走线分区，避免并行长距离耦合。
