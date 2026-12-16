# 无感 FOC 验证版 v4

工程在 [DRV8301_HardwareValidation](DRV8301_HardwareValidation)。v4 新增周期电压残差记录，关桥和实桥镜像均已通过构建审计，离线验证覆盖时间戳回绕及缺帧拒绝。v4 尚待关桥上板验证，不能用于宣称无感接管。

最近的实桥记录是 v3。600 mA、0.40 V 限压、5 电Hz 指令、连续 5 秒，结束后确认两桥关闭。观测器继续旁路，原 20 电Hz 关断条件有效。v3 的实桥结果见项目的 evidence 目录。

原 [master](https://github.com/miniggbo/DRV8301/tree/master) 保存双电机固件。磁编码器工程见 [codex/encoder-foc](https://github.com/miniggbo/DRV8301/tree/codex/encoder-foc)。

克隆时可使用 `git clone --recurse-submodules --branch codex/sensorless-validation-v4 https://github.com/miniggbo/DRV8301.git`。在项目目录以 `cmake --preset MescBridgeRotateR101600TraceDry` 配置，再以 `cmake --build --preset MescBridgeRotateR101600TraceDry` 构建。若本机 Ninja 路径不同，配置时用 `-DCMAKE_MAKE_PROGRAM=<Ninja绝对路径>` 指定。需 ARM GNU Toolchain 和 Python。
