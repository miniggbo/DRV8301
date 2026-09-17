# DRV8301 安全六步启动实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用可测试的纯逻辑模块和受保护的 HAL 适配层替换当前错误六步测试，使 DRV8301 功率级能在低占空比、故障锁存和启动斜坡下安全试转。

**Architecture:** 新增 `motor_control_logic` 保存 SPI 帧编码、六步状态表、斜坡和故障锁存等纯 C 逻辑，主机端可直接测试；`drv8301` 只负责真实 16 位 SPI 和寄存器读写；`foc` 负责 TIM1 输出应用与功率级安全关断。`main` 仅驱动按键启动状态机和 LED，不再直接写 CCER。

**Tech Stack:** C11、STM32H7 HAL、TIM1互补 PWM、SPI3、GCC 主机测试、CMake/Ninja ARM 构建、EasyEDA Agent。

---

### Task 1: 纯逻辑接口与失败测试

**Files:**
- Create: `DRV8301_DualFOC/Core/Inc/motor_control_logic.h`
- Create: `DRV8301_DualFOC/Core/Src/motor_control_logic.c`
- Create: `DRV8301_DualFOC/tests/motor_control_logic_test.c`

- [ ] **Step 1: 编写 SPI 帧失败测试**

测试读命令 `0x9000`、向控制寄存器 1写入 `0x0155` 得到 `0x1155`，并校验地址常量为 0、1、2、3。

- [ ] **Step 2: 编译并确认 RED**

Run:

```powershell
gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/motor_control_logic_test.c Core/Src/motor_control_logic.c -o build/motor_control_logic_test.exe
```

Expected: FAIL，因为接口尚未实现或断言失败。

- [ ] **Step 3: 实现最小 SPI 编码接口**

```c
uint16_t drv8301_make_read_frame(uint8_t address)
{
  return (uint16_t)(0x8000U | ((uint16_t)(address & 0x0FU) << 11));
}

uint16_t drv8301_make_write_frame(uint8_t address, uint16_t data)
{
  return (uint16_t)(((uint16_t)(address & 0x0FU) << 11) | (data & 0x07FFU));
}
```

- [ ] **Step 4: 运行测试并确认 GREEN**

Run: `build/motor_control_logic_test.exe`

Expected: exit code 0。

- [ ] **Step 5: 提交**

```powershell
git add DRV8301_DualFOC/Core/Inc/motor_control_logic.h DRV8301_DualFOC/Core/Src/motor_control_logic.c DRV8301_DualFOC/tests/motor_control_logic_test.c
git commit -m "test: 添加电机控制纯逻辑测试"
```

### Task 2: 六步状态表与启动斜坡

**Files:**
- Modify: `DRV8301_DualFOC/Core/Inc/motor_control_logic.h`
- Modify: `DRV8301_DualFOC/Core/Src/motor_control_logic.c`
- Modify: `DRV8301_DualFOC/tests/motor_control_logic_test.c`

- [ ] **Step 1: 编写六步唯一性和斜坡失败测试**

六个状态依次为 `UH+VL`、`UH+WL`、`VH+WL`、`VH+UL`、`WH+UL`、`WH+VL`。每一步必须恰有一个高侧 PWM、一个低侧常导通和一个浮空相。斜坡周期必须从 20 ms 单调下降到不低于 5 ms，占空比必须限制在 `PWM_PERIOD/10`。

- [ ] **Step 2: 运行测试并确认 RED**

Run: `gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/motor_control_logic_test.c Core/Src/motor_control_logic.c -o build/motor_control_logic_test.exe && build/motor_control_logic_test.exe`

Expected: FAIL，因为状态表和斜坡尚未实现。

- [ ] **Step 3: 实现状态表、占空比钳位和线性周期斜坡**

使用以下数据结构：

```c
typedef enum { MOTOR_PHASE_U, MOTOR_PHASE_V, MOTOR_PHASE_W } motor_phase_t;
typedef struct {
  motor_phase_t pwm_high;
  motor_phase_t low_on;
  motor_phase_t floating;
} motor_six_step_t;
```

提供 `motor_six_step_get()`、`motor_clamp_duty()` 和 `motor_ramp_period_us()`，所有越界输入返回安全值而非未定义状态。

- [ ] **Step 4: 运行测试并确认 GREEN**

Run: `build/motor_control_logic_test.exe`

Expected: exit code 0。

- [ ] **Step 5: 提交**

```powershell
git add DRV8301_DualFOC/Core DRV8301_DualFOC/tests/motor_control_logic_test.c
git commit -m "feat: 添加安全六步状态和启动斜坡"
```

### Task 3: 故障锁存逻辑

**Files:**
- Modify: `DRV8301_DualFOC/Core/Inc/motor_control_logic.h`
- Modify: `DRV8301_DualFOC/Core/Src/motor_control_logic.c`
- Modify: `DRV8301_DualFOC/tests/motor_control_logic_test.c`

- [ ] **Step 1: 编写故障锁存失败测试**

验证驱动故障、过温/过流警告和软件过流均使状态锁存；锁存后普通启动请求无效；仅在输出关闭且外部故障引脚恢复时显式清除。

- [ ] **Step 2: 运行测试并确认 RED**

Run: `gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/motor_control_logic_test.c Core/Src/motor_control_logic.c -o build/motor_control_logic_test.exe && build/motor_control_logic_test.exe`

Expected: FAIL，因为故障状态机尚未实现。

- [ ] **Step 3: 实现最小故障状态机**

```c
typedef enum {
  MOTOR_FAULT_NONE = 0,
  MOTOR_FAULT_DRIVER = 1U << 0,
  MOTOR_FAULT_OCTW = 1U << 1,
  MOTOR_FAULT_OVERCURRENT = 1U << 2,
  MOTOR_FAULT_SPI = 1U << 3
} motor_fault_t;
```

提供锁存、查询和受条件保护的清除函数。

- [ ] **Step 4: 运行测试并确认 GREEN**

Run: `build/motor_control_logic_test.exe`

Expected: exit code 0。

- [ ] **Step 5: 提交**

```powershell
git add DRV8301_DualFOC/Core DRV8301_DualFOC/tests/motor_control_logic_test.c
git commit -m "feat: 添加电机故障锁存"
```

### Task 4: 修正 DRV8301 真实 SPI 驱动

**Files:**
- Modify: `DRV8301_DualFOC/Core/Inc/drv8301.h`
- Modify: `DRV8301_DualFOC/Core/Src/drv8301.c`
- Modify: `DRV8301_DualFOC/Core/Src/spi.c`

- [ ] **Step 1: 用纯逻辑测试锁定寄存器定义和帧格式**

Run: `build/motor_control_logic_test.exe`

Expected: PASS。

- [ ] **Step 2: 将 SPI3 改为 16 位模式**

把 `hspi3.Init.DataSize` 改为 `SPI_DATASIZE_16BIT`，保持模式 0、MSB first 和软件 NSS。

- [ ] **Step 3: 重写 DRV8301 访问接口**

删除不存在的 CONTROL3/OCP/CSA/VENDOR 地址。一次 HAL 传输发送一个 16 位字；初始化读取状态 2的 Device ID，写控制寄存器 1/2并读回核对。函数返回 `HAL_StatusTypeDef` 或明确布尔结果，禁止死循环闪灯。

- [ ] **Step 4: ARM 构建验证**

Run: `cmake --build --preset Debug`

Expected: build success。

- [ ] **Step 5: 提交**

```powershell
git add DRV8301_DualFOC/Core/Inc/drv8301.h DRV8301_DualFOC/Core/Src/drv8301.c DRV8301_DualFOC/Core/Src/spi.c
git commit -m "fix: 修正DRV8301寄存器和16位SPI"
```

### Task 5: TIM1 安全六步输出适配层

**Files:**
- Modify: `DRV8301_DualFOC/Core/Inc/foc.h`
- Modify: `DRV8301_DualFOC/Core/Src/foc.c`
- Modify: `DRV8301_DualFOC/Core/Src/tim.c`

- [ ] **Step 1: 确认纯逻辑六步测试覆盖六个状态**

Run: `build/motor_control_logic_test.exe`

Expected: PASS。

- [ ] **Step 2: 实现安全停止**

`foc_emergency_stop()` 的顺序固定为清 MOE、清 CCER、三个 CCR 归零、EN_GATE 拉低，并锁存故障原因。

- [ ] **Step 3: 实现单步输出**

切换前清 MOE；浮空三相；仅为目标高侧配置 PWM、目标低侧配置强制有效；写入 CCR 后恢复指定输出和 MOE。禁止直接复用同一 CCR 的互补波形模拟低侧常导通。

- [ ] **Step 4: 保留保守参数**

PWM 周期保持 5999，初始占空比使用 5%，硬限制为 10%。TIM1 Break 先保持禁用，直到板上 nFAULT 是否连接到可用 BKIN 得到硬件确认；软件 EXTI 仍立即关断。

- [ ] **Step 5: ARM 构建验证并提交**

Run: `cmake --build --preset Debug`

Expected: build success。

```powershell
git add DRV8301_DualFOC/Core/Inc/foc.h DRV8301_DualFOC/Core/Src/foc.c DRV8301_DualFOC/Core/Src/tim.c
git commit -m "fix: 实现安全六步功率输出"
```

### Task 6: 主循环、启动斜坡和故障 EXTI

**Files:**
- Modify: `DRV8301_DualFOC/Core/Src/main.c`
- Modify: `DRV8301_DualFOC/Core/Src/stm32h7xx_it.c`

- [ ] **Step 1: 删除 main 中直接写 CCER 的测试循环**

主循环只调用 `foc_startup_run()`；按键释放或返回失败时调用安全停止。

- [ ] **Step 2: 增加定位与启动斜坡**

固定第一步、5% 占空比定位 300 ms；随后从每步 20 ms 逐步降低到 5 ms。任意时刻检查按键和故障锁存，失败立即返回。

- [ ] **Step 3: 增加 EXTI 快速关断**

`HAL_GPIO_EXTI_Callback()` 对 DRV1 nFAULT/nOCTW 调用 `foc_emergency_stop()`，不在中断内执行 SPI、延时或 LED 更新。

- [ ] **Step 4: ARM 构建验证并提交**

Run: `cmake --build --preset Debug`

Expected: build success。

```powershell
git add DRV8301_DualFOC/Core/Src/main.c DRV8301_DualFOC/Core/Src/stm32h7xx_it.c
git commit -m "feat: 添加低速六步启动和故障关断"
```

### Task 7: 电流偏置与软件过流保护

**Files:**
- Modify: `DRV8301_DualFOC/Core/Inc/foc.h`
- Modify: `DRV8301_DualFOC/Core/Src/foc.c`
- Modify: `DRV8301_DualFOC/Core/Src/main.c`
- Modify: `DRV8301_DualFOC/Core/Src/adc.c`

- [ ] **Step 1: 添加电流换算失败测试**

在纯逻辑测试中使用 16 位 ADC、3.3 V参考、10 V/V增益和 5 mΩ分流电阻，验证偏置差值转换以及正负阈值比较。

- [ ] **Step 2: 运行测试并确认 RED**

Expected: FAIL，因为换算函数尚未实现。

- [ ] **Step 3: 实现换算并确认 GREEN**

电流计算为 `(sample-offset) * 3.3 / 65535 / (10 * 0.005)`，比较绝对值；首次阈值设为 1 A，连续多次超限才锁存，避免单个开关尖峰触发。

- [ ] **Step 4: 恢复 ADC 配置并接入采样**

删除 main 对 ADC3 的二次重配置；EN_GATE 关闭时完成偏置采样。运行阶段只在可确认的采样点读取电流；若暂时无法建立同步采样，则保持软件过流功能禁用并明确记录，不能用异步噪声采样假装保护已完成。

- [ ] **Step 5: 全量测试、ARM 构建并提交**

Run:

```powershell
build/motor_control_logic_test.exe
cmake --build --preset Debug
```

Expected: tests pass；build success。

### Task 8: EasyEDA DTC 修复与板级验证

**Files:**
- Modify: EasyEDA 原理图中 U2/R26、U11/R96 的实际连接

- [ ] **Step 1: 通过会话版本门禁和 health**

Run: `easyeda update --check --exit-code` 和 `easyeda health --project <实际工程名>`。

Expected: READY，且目标工程和连接器可验证。

- [ ] **Step 2: 读取真实连接基线**

导出所有页 connectivity，确认 R26/R96 一端连接对应 DTC，另一端当前连接 +3V3_SYS，并记录 primitive ID。

- [ ] **Step 3: 修改为接地并回读**

分别断开 +3V3_SYS，连接到正确 GND；每次断连检查 `alsoDisconnectedPins[]`，写入后逐脚回读，最后显式保存。

- [ ] **Step 4: 运行原理图与 PCB 检查**

运行 `sch gate --strict`、`pcb check --strict`、`pcb drc`。PCB DRC 需要 EasyEDA 窗口保持前台；报告所有 WARN/ERROR，不把未运行阶段记为通过。

- [ ] **Step 5: 最终验证**

Run:

```powershell
git diff --check
cmake --build --preset Debug
build/motor_control_logic_test.exe
```

Expected: 无空白错误、ARM 构建成功、主机测试通过；EasyEDA 检查结果单独列出。
