# MT6701 磁编码器验证版

工程在 [DRV8301_EncoderFOC](DRV8301_EncoderFOC)。包含关桥 EncoderDry、独立 ABZ 读取程序、MT6701 帧解析和角度校验源码。串口已验证能持续输出。转动时的有效计数、零点标定及有感闭环仍待验证。

原 [master](https://github.com/miniggbo/DRV8301/tree/master) 保存双电机固件。无感 FOC 验证工程见 [codex/sensorless-validation-v4](https://github.com/miniggbo/DRV8301/tree/codex/sensorless-validation-v4)。

克隆时可使用 `git clone --recurse-submodules --branch codex/encoder-foc https://github.com/miniggbo/DRV8301.git`。在项目目录使用 `cmake --preset EncoderDry` 和 `cmake --build --preset EncoderDry`。若本机 Ninja 路径不同，配置时用 `-DCMAKE_MAKE_PROGRAM=<Ninja绝对路径>` 指定。最小 ABZ 程序按项目内 minimal_abz/README.md 单独构建。
