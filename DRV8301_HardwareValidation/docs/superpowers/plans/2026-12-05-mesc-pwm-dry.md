# MESC真实CCR提交关桥实施计划

按executing-plans逐项执行；延续用户自主推进授权，不另行请求常规实现确认，不启动电机、不提交Git。仅在E:/Motor/DRV8301_HardwareValidation操作。

目标：新增独立MescControlPwmDry，真实U/V→既有MESC整链→原run_submit写CCR→原TIM1周期中断读回确认，桥CCER/MOE始终零。固定版本上游和既有保护保持。

设计：复用mesc_adc的同帧校准缓存和mesc_control执行模型入口，增加返回完整影子计划的内部适配API。新阶段不记录旧电感原始归档。首有效帧的执行模型仅以模拟中性1500作为无电压区间的预热种子，随后比较值取原run_state.applied，提交/更新由原后端核对；source全程SYNTHETIC，不能声称关桥时施加了真实相电压。所有计划仍不授予通桥资格。

计时边界：与原受限FOC运行入口一致，6000周期数学门覆盖换算、模型、观测、PI和规划；通过后才能调用原run_submit。提交保留原临界区、模式/peer/故障、同帧、epoch前后、CCR读回、3210..5820、周期年龄门，整IRQ另记body最大并检查末尾截止。当前零CCR ADC阶段的总计时定义不变；新阶段不能拿不同边界冒充速度提升。

改动边界：
- Core/Inc/mesc_adc.h、Core/Src/mesc_adc.c：仅新阶段消费实际同帧执行快照，返回计划并统计，不接受外部换算电流。
- Core/Src/foc_run.c：新宏分支执行完整链后调用未改逻辑的原run_submit；旧阶段保留。256个控制帧后依新统计自动停机；报告数学/整IRQ/真实CCR更新计数。
- Core/Src/mesc_bench_app.c、Core/Src/foc_run_app.c：新阶段说明和原IN​DDRY硬锁命令，不开放ARM/通电。
- CMakeLists.txt、CMakePresets.json、cmake/mesc-validation.cmake：新增MESC_CONTROL_PWM_DRY，复用成熟数学和ITCM优化，禁止全部旧通电选项。
- tests/mesc_pwm_adapter_test.py：用真实foc_run.c和HAL寄存器模型验证递交/读回、零CCER/MOE、PWM窗口、输入/故障/截止。
- tools/verify_workspace.py、tools/mesc_control_board_check.py及阶段测试：新构建审计和关桥上板证据，ITCM逐字读回。

- [x] 测试先行：新增模式未实现时失败；使用原故障注入夹具，不重复发明硬件模型。
- [x] 适配器与原提交分支实现；首帧预热模拟来源清晰，后续必须核对实际applied/epoch，故障不可恢复继续。
- [x] 所有旧阶段和原阈值保留；零输出命令及故障测试、O0/O2/O3/LTO通过。
- [x] 独立ARM构建、来源/布局/源码散列检查、只读审查。
- [x] 有连接则只做新关桥提交采集，结束独立核对两桥关闭、ITCM一致；不重复启动电机。
- [x] 记录真实提交计数、数学/整IRQ/末尾时间和未覆盖的通电及交接条件。

结果：320帧，256计划/实际CCR提交，255更新确认，无故障；math_max=5129/6000，body_max=9699，原末尾窗口门通过；38592字节ITCM逐字一致。证据evidence/mesc-pwm-board-result.json；未覆盖的实桥边界见docs/mesc-power-boundary-notes.md。当前仍无通电授权或接管资格。

风险边界：该阶段会改变CCR1..3，但CCER/MOE及M2保持关闭；异常立即走原emergency_off。真实电机试验仍需要独立单次现场观察授权，当前计划不包含该行为。
