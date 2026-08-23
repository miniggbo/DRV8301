# STM32H750VBT6 最小系统实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在嘉立创 EDA 中完成可供电、可复位、可启动并可通过 SWD 下载调试的 STM32H750VBT6 最小系统原理图。

**Architecture:** 由 DRV8301 Buck 提供 5V，TLV75733PDBVR 产生 3.3V_SYS，再通过磁珠产生模拟电源 3.3V_A。STM32H750VBT6 使用内部 LDO、25MHz HSE、默认片内 Flash 启动和标准 Cortex SWD 接口；所有功能引脚留待 CubeMX 规划。

**Tech Stack:** 嘉立创 EDA、STM32H750VBT6 LQFP100、TLV75733PDBVR、ST STM32H750VB 官方数据手册、TI TLV757P 官方数据手册、万用表、ST-Link/J-Link。

---

## 文件与交付物

- 参考规格：`docs/superpowers/specs/2026-08-23-stm32h750-minimum-system-design.md`
- 实施计划：`docs/superpowers/plans/2026-08-23-stm32h750-minimum-system-implementation.md`
- 用户交付：嘉立创 EDA 工程及每阶段清晰原理图截图
- 审查记录：后续在 `docs/reviews/` 中按截图阶段记录，不在本计划中提前创建空文件

### Task 1: 核对器件符号和封装

- [ ] **Step 1: 放置 MCU 与 LDO**

在嘉立创 EDA 原理图中放置：

```text
U1 = STM32H750VBT6，封装 LQFP-100
U2 = TLV75733PDBVR，封装 SOT-23-5/DBV
```

- [ ] **Step 2: 对照官方引脚表核对符号**

逐项核对 U1 的全部 VDD、VSS、VDDA、VSSA、VREF+、VBAT、VCAP1、VCAP2、PDR_ON、内部稳压器配置脚、OSC_IN、OSC_OUT、OSC32_IN、OSC32_OUT、NRST、BOOT0、PA13、PA14 和 PB3；核对 U2 的 IN、GND、EN、NC、OUT。

预期结果：符号引脚号、名称和封装焊盘号三者一致；没有把网络名称当成物理引脚号。

- [ ] **Step 3: 截图审查**

提供 U1、U2 的器件属性和所有电源相关引脚清晰截图。未通过核对前不连接电源。

### Task 2: 绘制 5V 转 3.3V 电源

- [ ] **Step 1: 建立网络**

创建以下网络名：

```text
+5V
+3V3_SYS
GND
LDO_EN
```

- [ ] **Step 2: 连接 TLV75733PDBVR**

按 TI 最新 TLV757P 数据手册的 DBV 引脚表连接：

```text
IN  → +5V
OUT → +3V3_SYS
GND → GND
EN  → LDO_EN
NC  → 不连接并标注 No Connect
```

`LDO_EN` 通过 10kΩ 上拉到 `+5V`，并设置测试点。

- [ ] **Step 3: 放置输入输出电容**

```text
输入：10µF/10V/X7R || 100nF/10V/X7R，+5V 到 GND
输出：10µF/10V/X7R || 100nF/10V/X7R，+3V3_SYS 到 GND
```

电容靠近 U2 对应引脚，不跨越连接器或长导线。

- [ ] **Step 4: 增加指示与测试点**

在 `+3V3_SYS` 上增加 LED 与 1.5kΩ 串联到 GND，增加 `+5V`、`+3V3_SYS`、`GND` 测试点。

- [ ] **Step 5: 截图审查**

截图必须完整显示 U2、EN 上拉、四颗电容、电源灯、网络名和测试点。

### Task 3: 绘制 STM32 数字与模拟电源

- [ ] **Step 1: 连接数字电源**

所有 U1 的 VDD 接 `+3V3_SYS`，所有 VSS 接 `GND`。每组 VDD/VSS 各配置一颗独立 100nF，U1 附近另放 4.7µF 和 1µF。

- [ ] **Step 2: 连接 VBAT**

VBAT 接 `+3V3_SYS`，VBAT 到 GND 放置 100nF。

- [ ] **Step 3: 建立模拟电源**

```text
+3V3_SYS → 600Ω@100MHz磁珠 → +3V3_A
```

磁珠两端预留可替换的 0Ω方案，但禁止磁珠与 0Ω同时贴装。VDDA、VREF+ 接 `+3V3_A`；VSSA 接 `GND`。VDDA 和 VREF+ 各按官方数据手册要求就近配置 100nF 与 1µF。

- [ ] **Step 4: 连接 VCAP 与内部稳压配置**

VCAP1、VCAP2 分别通过独立 2.2µF/6.3V/X7R 低 ESR 电容接 GND。PDR_ON、内部稳压器配置脚和 USB 独立电源脚严格按 STM32H750VB 官方数据手册中“内部 LDO 启用、内部 POR/PDR 启用、USB暂不使用”的典型连接处理。

- [ ] **Step 5: 逐脚点名检查**

使用嘉立创 EDA 的网络高亮功能逐个点击每个 VDD、VSS、VDDA、VSSA、VREF+、VBAT、VCAP1、VCAP2及稳压配置脚。

预期结果：同类网络全部高亮且无遗漏；VCAP网络只连接对应引脚与对应电容。

- [ ] **Step 6: 截图审查**

分别提供数字电源、模拟电源、VCAP/稳压配置三个局部截图，以及能看清 U1 全部电源单元的总览截图。

### Task 4: 绘制 HSE 与可选 LSE

- [ ] **Step 1: 连接 25MHz HSE**

25MHz 晶振直接位于 OSC_IN 与 OSC_OUT 之间；两端各放一颗初始值 12pF、C0G/NP0 电容到 GND。

- [ ] **Step 2: 预留调试器件**

晶振两端并联预留 1MΩ反馈电阻并标注默认不贴；OSC_OUT 与晶振之间预留 0～33Ω串联电阻，默认贴 0Ω。

- [ ] **Step 3: 连接可选 LSE**

在 OSC32_IN 与 OSC32_OUT 之间预留 32.768kHz 晶振及两颗负载电容，晶振和负载电容均标注默认不贴。

- [ ] **Step 4: 截图审查**

截图显示晶振频率、负载电容值、默认贴装状态和连接到 U1 的准确引脚名。

### Task 5: 绘制复位和启动配置

- [ ] **Step 1: 连接 NRST**

```text
NRST → 10kΩ → +3V3_SYS
NRST → 100nF → GND
NRST → 复位按键 → GND
```

在 NRST 上设置测试点。

- [ ] **Step 2: 连接 BOOT0**

```text
BOOT0 → 10kΩ → GND
BOOT0 → 2Pin跳线/按键 → +3V3_SYS
```

默认状态必须为低电平，从片内 Flash 启动。

- [ ] **Step 3: 截图审查**

截图显示 NRST、BOOT0、阻容、按键/跳线及网络名。

### Task 6: 绘制 SWD/SWO 调试接口

- [ ] **Step 1: 放置 Cortex Debug 连接器**

使用 2×5、1.27mm连接器，按照所选 ST-Link/J-Link 的 Cortex 10Pin 定义逐脚标注，不凭记忆排列。

- [ ] **Step 2: 连接调试信号**

```text
VTref → +3V3_SYS
SWDIO → PA13
SWCLK → PA14
SWO   → PB3
NRST  → NRST
GND   → 至少三个接口地脚
```

SWDIO、SWCLK 各串联预留 22～47Ω，默认贴 0Ω。VTref 只标注为目标电压参考，不作为整板供电输入。

- [ ] **Step 3: 增加调试测试点**

SWDIO、SWCLK、NRST各增加测试点，旁边增加至少一个 GND测试点。

- [ ] **Step 4: 截图审查**

截图同时显示连接器物理Pin 1标识、信号名、MCU引脚名和串联电阻。

### Task 7: ERC 与整图审查

- [ ] **Step 1: 标记未使用引脚**

普通未使用 GPIO 标记为 No Connect，不连接 GND。未使用的电源、参考、复位及内部稳压器引脚不得标记为 No Connect。

- [ ] **Step 2: 运行 ERC**

运行嘉立创 EDA ERC。

预期结果：无未解释错误；允许保留的警告必须逐条截图并说明原因。

- [ ] **Step 3: 核对网络清单**

确认至少存在以下网络：

```text
+5V
+3V3_SYS
+3V3_A
GND
LDO_EN
NRST
BOOT0
SWDIO
SWCLK
SWO
```

- [ ] **Step 4: 提交最终截图**

提供完整原理图总览、ERC结果和全部局部高清截图。审查通过前不开始 PCB布局，也不添加FOC功能引脚。

### Task 8: 上电与下载验证

- [ ] **Step 1: 裸电源限流上电**

不安装或不连接电机功率级，以5V限流电源供电，初始限流100mA。若触发限流，立即断电检查短路。

- [ ] **Step 2: 测量电源轨**

预期测量值：

```text
+5V：与输入设定一致
+3V3_SYS：3.3V附近
+3V3_A：与+3V3_SYS接近
NRST：稳定高电平
BOOT0：稳定低电平
```

- [ ] **Step 3: 连接调试器**

使用SWD连接STM32CubeProgrammer或调试器工具读取芯片ID。

预期结果：能够稳定识别STM32H750VBT6并重复连接、复位和擦除片内Flash。

- [ ] **Step 4: 验证HSE**

在CubeMX生成只包含时钟和GPIO的最小测试工程，配置25MHz HSE并输出一个低频GPIO翻转信号。通过示波器确认GPIO频率符合时钟树计算结果。

- [ ] **Step 5: 记录验证结果**

记录输入电流、3.3V电压、LDO温升、调试器连接结果和HSE验证结果，作为进入CubeMX功能引脚规划的门槛。
