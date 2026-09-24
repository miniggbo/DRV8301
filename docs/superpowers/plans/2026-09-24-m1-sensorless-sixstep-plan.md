# M1 无感六步换相实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让 M1 在 45Hz 正弦开环后切入六步开环，并在反电动势连续过零有效时由无感换相接管。

**Architecture:** 保留现有 U/V/W 注入 ADC 采样和 `motor1_openloop_apply_step()` 六步输出。将过零确认逻辑抽成可测试的纯函数；主程序负责状态切换、硬件 PWM 输出与故障关断。

**Tech Stack:** STM32H750、TIM1 六路 PWM、ADC1/ADC2 注入转换、C11、CMake/Ninja。

---

### Task 1: 反电动势过零纯逻辑

**Files:**

- Modify: `DRV8301_DualFOC/Core/Inc/motor_control_logic.h`
- Modify: `DRV8301_DualFOC/Core/Src/motor_control_logic.c`
- Test: `DRV8301_DualFOC/tests/motor_control_logic_test.c`

- [ ] 写入失败测试：同一符号不触发、连续三次反向符号触发、复位后不触发。
- [ ] 运行 GCC 测试确认函数不存在。
- [ ] 实现 `motor_bemf_observer_reset()` 与 `motor_bemf_observer_sample()`。
- [ ] 运行单元测试确认通过。

### Task 2: M1 正弦到六步接管

**Files:**

- Modify: `DRV8301_DualFOC/Core/Src/main.c`

- [ ] 当实际正弦频率达到 45Hz 时关闭正弦输出，启用扇区 0 的六步输出。
- [ ] 使用浮空相和三相中点喂入过零观察器；连续六个有效扇区后设置 `motor1_sensorless_active`。
- [ ] 无感状态下按过零延时半扇区换相。
- [ ] 反电动势超时仅设置故障待处理标志；主循环关闭 PWM、栅极并打印故障。

### Task 3: 验证与烧录

**Files:**

- Input: `DRV8301_DualFOC/build/Debug/DRV8301_DualFOC.elf`

- [ ] 运行 GCC 单元测试和 `cmake --build build\\Debug`。
- [ ] 烧录并验证 ELF。
- [ ] 空载按 `SPEED 20`、`SPEED 45`、`SPEED 70`、`SPEED 100` 分级测试；故障时立即 `STOP`。
