# 无感 FOC 验证版 v4

v4 新增周期电压残差记录，关桥和实桥镜像均已通过构建审计，离线验证覆盖时间戳回绕及缺帧拒绝。v4 尚待关桥上板验证，不能用于宣称无感接管。

## 初版开发说明（历史）

# DRV8301硬件可行性验证

这是独立测试工程。目标：以成熟MESC无感FOC主干验证STM32H750＋DRV8301＋U/V双低侧采样的实际运行能力。原工程E:/Motor/DRV8301_DualFOC保留。

## 当前边界

已完成MESC输入适配、初始化、低信号判断及影子角度交接；已烧录MescAdcDry并通过关桥上板验证：合成24000帧最大2072周期；真实ADC入口320帧、254帧新数学链最大5913/6000周期。电压明确为影子合成来源，没有启动电机或实际无感接管。完整状态和局限见docs/current-status.md。手工10Ω电感测量不作为移植前置条件。

默认BASELINE_DRY使用既有验证过的原始ADC采集与保护：输出禁止，只接受RUN1 INDDRY/STATUS/CLEAR及STOP。电流R等效每相0.2421Ω来自四线线间约0.4842Ω；L=7.5µH仍是参考值。

## 目录

- Core、Drivers、cmake、启动/链接文件：独立本地基线，原始来源见docs/baseline-origin.json，明确适配见docs/baseline-adaptations.json。
- third_party/MESC_Firmware：固定提交的上游源码及原始许可；不在上游目录内直接改算法。
- tests：本地保护/命令/采集回归与独立构建约束检查。
- tools：本地映像与日志检查，不依赖旧工程Python模块。
- hardware_reference：原CubeMX引脚参考，尚未为新工程重新生成；构建以本目录CMake为准。
- docs：接入边界、实施计划；evidence：本工程验证记录。

## 构建

```powershell
Set-Location E:/Motor/DRV8301_HardwareValidation
cmake --preset BaselineDry
cmake --build --preset BaselineDry
```

产物位于build/BaselineDry/DRV8301_HardwareValidation.elf。构建使用已安装的ARM GCC及Ninja，不复用原工程build目录。

同目录libmesc_validation.a用于MESC的ARM编译验证，未链接进上述固件。构建还需Python，用于校验固定源码SHA并原样抽取上游角度依赖。

MescBenchDry预置额外链接MESC并在启动时做一次关桥合成计时；MescAdcDry还在原ADC入口运行真实电流、合成影子电压的新链。可将上述两条命令的BaselineDry替换成相应预置名。两个构建都只开放原关桥CLI，不授权电机输出；当前板上是MescAdcDry。模型参数与计时结果不能冒充真实带电闭环资格。

## 实际验收顺序

1. 独立构建、采样配对、真实时标、PWM影子提交和原始保护保持。
2. 固定上游版本，运行其实际观测核心；核对电流/电压量纲、积分区间、坐标和角度约定。
3. 接入成熟启动与角度交接/失锁处理，完成禁止输出全链验证。
4. 单次现场观察下验证开环启动、实际观测角接管和故障停桥。接管后须脱离指令角持续运行，不能用指令角转动冒充无感。

风险提示：当前产物只用于关桥基线；不要发送电机启动命令，不得把普通探头地夹接电机相线。
