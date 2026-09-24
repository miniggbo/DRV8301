# M1 开环 180Hz 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将 M1 开环速度范围扩展至 180Hz，保留渐升和全部过流保护。

**Architecture:** 在纯逻辑模块提供 M1 频率合法性函数，串口与按键共用该边界。调制曲线仍使用 `motor_openloop_modulation_percent()`，不改变相序、M2 或保护门限。

**Tech Stack:** STM32H750、C11、GCC、CMake/Ninja、STM32CubeProgrammer。

---

### Task 1: 统一 M1 180Hz 速度上限

**Files:**

- Modify: `DRV8301_DualFOC/Core/Src/main.c`
- Test: `DRV8301_DualFOC/tests/motor_control_logic_test.c`

- [ ] **Step 1: 写入失败测试**

在 `motor_control_logic_test.c` 断言 1 至 180Hz 合法、181Hz 非法：

```c
static void test_openloop_frequency_limit(void)
{
  assert(motor_openloop_frequency_valid(1U));
  assert(motor_openloop_frequency_valid(180U));
  assert(!motor_openloop_frequency_valid(0U));
  assert(!motor_openloop_frequency_valid(181U));
}
```

并在 `main()` 调用该测试。

- [ ] **Step 2: 运行测试确认失败**

```powershell
gcc -std=c11 -Wall -Wextra -I Core\Inc tests\motor_control_logic_test.c Core\Src\motor_control_logic.c -lm -o build\motor_control_logic_test.exe
```

预期：未定义 `motor_openloop_frequency_valid`，编译失败。

- [ ] **Step 3: 最小实现**

在 `motor_control_logic.h` 声明、`motor_control_logic.c` 定义：

```c
bool motor_openloop_frequency_valid(uint32_t frequency_hz)
{
  return frequency_hz >= 1U && frequency_hz <= 180U;
}
```

串口 `SPEED` 使用 `motor_openloop_frequency_valid(hz)`；KEY2 上限改为 `180000U`；启动提示更新为 `SPEED <1..180>`。

- [ ] **Step 4: 验证测试与固件构建**

```powershell
gcc -std=c11 -Wall -Wextra -I Core\Inc tests\motor_control_logic_test.c Core\Src\motor_control_logic.c -lm -o build\motor_control_logic_test.exe
.\build\motor_control_logic_test.exe
cmake --build build\Debug
```

预期：测试通过且 ELF 链接成功。

- [ ] **Step 5: 提交**

```powershell
git add Core/Inc/motor_control_logic.h Core/Src/motor_control_logic.c Core/Src/main.c tests/motor_control_logic_test.c
git commit -m "feat: raise M1 open-loop limit to 180Hz"
```

### Task 2: 烧录与空载验证

**Files:**

- Input: `DRV8301_DualFOC/build/Debug/DRV8301_DualFOC.elf`

- [ ] **Step 1: 烧录**

```powershell
& 'D:\Study\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe' -c port=SWD freq=400 mode=UR sn=1A250315C216303030303032 -w '.\build\Debug\DRV8301_DualFOC.elf' -v -rst
```

预期：`Download verified successfully`。

- [ ] **Step 2: 分级空载测试**

依次发送：

```text
SPEED 60
SPEED 100
SPEED 140
SPEED 180
```

若出现异响、失步、强烈振动或过流，立即发送 `STOP`，以前一档为当前安全上限。
