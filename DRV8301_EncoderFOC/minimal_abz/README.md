# A接口最小ABZ测试

独立镜像，仅HSI64MHz、门驱低电平GPIO、TIM3 PA6/PA7 AB计数、PE0 Z电平、USART3 PD8发送。115200-8N1，每100ms打印ABZ_MIN。UART中断发送，主循环不等待整行发送，使用普通循环不进入WFI休眠。无串口接收和启停命令、无FOC、无ADC/SPI/驱动器初始化、无PWM初始化。

GPIOE PE3/PE7固定低；TIM1/TIM8未开时钟。不需要也不能用本镜像驱动电机。计数仅原始16位值，分辨率未知，Z只电平。1X/4X或电角未标定。

构建：cmake -S minimal_abz -B build/MinimalABZ -G Ninja，然后cmake --build build/MinimalABZ。输出build/MinimalABZ/ABZ_Minimal.elf。主程序main.c。HAL驱动/CMSIS与启动文件从父目录只读引用；启动文件与链接脚本保留ST许可证。当前链接后Flash约16.8KB，无FOC/ADC/SPI函数。

当前已烧录普通主循环版本，整镜像独立读回一致，门驱关闭，串口计时每100ms递增。CNT仍0是当前输入结果，不证明编码器坏；若磁铁旋转仍不计数，需要继续核对输出模式、磁场及信号通路。
