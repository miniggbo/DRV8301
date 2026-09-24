# 安全 ADC 诊断固件 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 生成一份不启动功率级、仅输出已换算电压的串口诊断固件。

**Architecture:** 将 ADC 电压比例换算放在可由主机测试的 `motor_control_logic` 中；`main.c` 只读取 DMA 缓冲、强制关闭驱动、按固定周期发送诊断行。电流注入组不在本次固件中冒充有效数据。

**Tech Stack:** C11、STM32H7 HAL、USART3、ADC DMA、GCC 主机测试、CMake Debug。

---

### Task 1: 测试和实现电压换算

**Files:**
- Modify: `DRV8301_DualFOC/tests/motor_control_logic_test.c`
- Modify: `DRV8301_DualFOC/Core/Inc/motor_control_logic.h`
- Modify: `DRV8301_DualFOC/Core/Src/motor_control_logic.c`

- [ ] **Step 1: 写入失败测试**

在 `motor_control_logic_test.c` 加入：

```c
static void test_voltage_conversion(void)
{
  assert(fabsf(motor_voltage_from_adc(0U, 3.3f, 65535U, 150000.0f, 18000.0f)) < 0.001f);
  assert(fabsf(motor_voltage_from_adc(25520U, 3.3f, 65535U, 150000.0f, 18000.0f) - 12.0f) < 0.02f);
}
```

并在 `main()` 调用 `test_voltage_conversion()`。

- [ ] **Step 2: 验证测试失败**

运行：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/motor_control_logic_test.c Core/Src/motor_control_logic.c -lm -o build/motor_control_logic_test.exe
```

预期：因 `motor_voltage_from_adc` 未定义而失败。

- [ ] **Step 3: 最小实现**

在头文件声明：

```c
float motor_voltage_from_adc(uint32_t sample, float reference_voltage, uint32_t full_scale,
                             float top_resistor_ohms, float bottom_resistor_ohms);
```

在源文件实现：

```c
float motor_voltage_from_adc(uint32_t sample, float reference_voltage, uint32_t full_scale,
                             float top_resistor_ohms, float bottom_resistor_ohms)
{
  if (full_scale == 0U || reference_voltage <= 0.0f || bottom_resistor_ohms <= 0.0f || top_resistor_ohms < 0.0f) return 0.0f;
  return (float)sample * reference_voltage * (top_resistor_ohms + bottom_resistor_ohms) /
         ((float)full_scale * bottom_resistor_ohms);
}
```

- [ ] **Step 4: 验证测试通过**

运行：

```powershell
build/motor_control_logic_test.exe
```

预期：退出码 0。

### Task 2: 将主程序切换为安全诊断模式

**Files:**
- Modify: `DRV8301_DualFOC/Core/Src/main.c`

- [ ] **Step 1: 删除功率级启动路径**

移除 `foc_init()`、按键启动分支、`drv8301_init()` 和 `foc_startup_run()` 调用。初始化完成后执行：

```c
HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, GPIO_PIN_RESET);
```

- [ ] **Step 2: 用明确通道读取和物理单位输出替换 `print_adc_values()`**

使用 `motor_adc1_dma[0]`、`motor_adc2_dma[0]`、`motor_adc1_dma[2]`、`motor_adc3_dma[1]`，并调用 `motor_voltage_from_adc(..., 3.3f, 65535U, 150000.0f, 18000.0f)`；发送：

```c
"RAW U=%u V=%u W=%u BUS=%u | V U=%.3f V=%.3f W=%.3f BUS=%.3f | I=M1 injected ADC not armed\\r\\n"
```

- [ ] **Step 3: 固定 500 ms 诊断周期**

在主循环仅调用 `print_adc_values()` 和 `HAL_Delay(500U)`；禁止调用任何 `foc_` 或 `drv8301_` 运行接口。

- [ ] **Step 4: 编译验证**

运行：

```powershell
cmake --build --preset Debug
```

预期：Debug 目标构建成功。

### Task 3: 连接板级验证

**Files:**
- Verify only: `DRV8301_DualFOC/build/Debug/DRV8301_DualFOC.elf`

- [ ] **Step 1: 烧录前检查**

确认母线可接但电机不会被驱动，PE3/PE7 都为低电平。

- [ ] **Step 2: 烧录并读取串口**

烧录 Debug ELF；USART3 用 115200、8N1 打开。12 V 母线时确认 `BUS` 换算约 12 V。

- [ ] **Step 3: 记录当前采样状态**

记录每个通道的 RAW 与换算值；电流字段必须保持“injected ADC not armed”，直到另一个独立改动完成 ADC 注入同步触发和零偏校准。
