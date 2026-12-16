# 编码器FOC当前状态

## 2026-12-12 独立最小ABZ固件已上板

用户要求纯测试代码排除阻塞。新增minimal_abz独立CMake/主程序/链接脚本，不链接或初始化FOC、ADC、SPI、DRV8301；仅HSI64MHz、GPIO门驱低、TIM3四倍频、PE0Z、USART3 PD8TX中断发送。默认100ms打印CNT/ABZ/T_MS/CPU_HZ，只有A接口，不接收命令，不驱动电机。两门驱PE3/PE7始终低，TIM1/TIM8未开时钟。

首版WFI能持续打印，但HOTPLUG出现DeviceID异常、整镜像读回错误、UR复位失败；不以该读回当成功。已改普通NOP循环，低频HOTPLUG调试时钟寄存器写恢复尝试失败；随后NORMAL连接成功烧录并校验，恢复正常HOTPLUG后整镜像逐字一致。最终独立确认两桥关闭，串口连续样本T_MS=27300/27400/27500，CPU_HZ64000000，CNT0/A0/B0/Z1。当前串口已释放，默认持续打印。无任何实际电机启动。

构建Flash约16.8KB/DTCM2.4KB/ITCM0。独立只读审查无P1/P2，源码/符号核对无FOC/ADC/SPI及阻塞UART发送函数。当前证据说明主循环与发送持续工作，不证明实际AB信号或编码器健康；原0↔65535单步不能当阻塞证据。下一步用户用最小版本观察磁铁旋转时CNT变化。

最终证据evidence/minimal-abz-final-result.json、完整串口与读回文件，源码minimal_abz/main.c；保留首版错误日志，不覆盖为成功。

## 2026-12-12 ABZ实时串口显示完成并关桥验证

新增ENC STREAM ON/OFF，每100ms输出两组原始CNT、A/B/Z和T_MS。默认关，STOP取消串流；进入任何控制采样active自动关闭，避免打印侵占原6000周期实时路径。每次读取沿用双桥CCER/MOE及双门驱低检查，输出不包含未经确认的角度/CRC/磁场状态。

原实现审查发现STOP与ON竞态（仅显示），已按现有generation短临界区模式修复：核对generation并开启，恢复IRQ后回复，不在临界区发送。O0/O2/O3-LTO的节流、停止、环绕、失效、活动控制禁止打印及旧ON/待决STOP测试通过。EncoderDry构建通过，硬锁/默认无自动电机输出不变。

最终修正版已烧录并验证连续输出、OFF后不再输出，ITCM逐字一致，结束独立确认两桥关闭，无电机启动。为用户实时观察，最后只开启纯输入串流，串口已释放；用户可打开COM23/115200-8N1查看。当前两组计数仍0，不代表已读取到编码器运动。

证据evidence/encoder-stream-v2-result.json、完整boot和SWD读回；竞态分支主机测试evidence/encoder-stream-command-race-test.c。

## 2026-12-12 双ABZ接口关桥检查

用户提出可能接口选择错误，要求试另一接口。已扩展同一关桥固件支持ENC1=TIM3/PA6PA7/PE0和ENC2=TIM4/PB6PB7/PE1，两者TI12四倍频；未改输出使能或保护，只允许关桥读数。旧ENC1接口保持，非法通道索引拒绝。O0/O2/O3-LTO主机测试及独立只读审查通过。

烧录双通道EncoderDry，SHA256 09b109a3558ac802ff89914fee8022f71f1dbbf11df1071809eecda46aca81c3；ITCM读回一致，前后独立确认两桥关闭。两组输入计数均保持启用，无电机启动。静态初读ENC1 CNT0/A0/B0/Z1，ENC2 CNT0/A0/B0/Z0；尚未手转采集，不能据静态0判断哪组接到编码器。串口为单命令槽，后续读数逐条发送等待响应，不批量连发。

下一步请用户保持接线原样、手转约四分之一圈，不回转，再同时读取两组计数。先不要求换线，避免带电插拔。证据：evidence/encoder-abz-dual-result.json及boot/独立读回。

## 2026-12-12 手转半圈后仍为零

用户反馈手转半圈后，未复位/未重新START，连续五次串口READ仍CNT0/A0/B0/Z1。结束独立确认两桥关闭。只读检查TIM3 CR1=1、SMCR=3、CCMR1=0x101、CCER=0x11、PSC0、ARR65535；GPIO PA6/PA7均AF2复用模式，当前输入均低。支持TIM3软件配置与使能已正常，但未观测到计数增量，不能断言MT6701坏或确定无瞬时跳变。

下一步确认磁铁是否与转子同轴并同步转动、MT6701实际供电和AB输出连接，不盲目改SPI/定时器或启动电机。证据：evidence/encoder-abz-half-turn-result.json与encoder-abz-half-turn-config.json。

## 2026-12-12 ABZ输入上板初读

用户确认MT6701接A电机ABZ接口。当前按硬件源码PA6/PA7 TIM3、PE0 Z实现纯输入诊断，不走SSI帧解析。TIM3改TI12四倍频，串口ENC1 START/READ/STOP；START/READ核对两桥CCER/MOE关闭及两路门驱实际低。Z仅当前电平，无索引捕获或角度标定；PPR未确认，不换算角度。

GCC O0/O2/O3-LTO及独立只读审查通过，新增对称关桥变化和失败清零测试。EncoderDry构建/源码隔离/关桥配置核对通过；只烧录此关桥固件，ITCM19112字节逐字一致，启动前后独立SWD确认两桥关闭，无电机启动。固件SHA256 10c149efd80685ea541b72bf1a932ad48be939c685d87b97964dce6230ac14e0。

ENC1 START成功，4次初读均CNT=0、A=0、B=0、Z=1。此时未要求用户转动，不能据静态0证明接线正确或错误、编码器身份/磁铁正常或已读到转角。TIM3输入计数保持运行，STOP已发、两桥关闭；下一步仅让用户手动缓慢转动后再读CNT验证AB脉冲。

ABZ无SSI CRC或磁场状态反馈，不能伪造这些字段；固定CNT也不能区分静止与断线。后续角度有效性需单独确认每转计数、方向、极对数与电角零偏，不调用SSI角度层冒充ABZ输入。风险提示：保持驱动关闭、禁止带电插拔编码器或改接线。

证据：evidence/encoder-abz-initial-result.json、boot及SWD寄存器/ITCM读回；build/encoder-abz-audit.json。

2026-12-12：分支codex/encoder-foc，独立工作树C:/Users/G/.codex/worktrees/encoder-foc/DRV8301，工程子目录DRV8301_EncoderFOC。原E:/Motor无感工作目录保持原分支及未提交内容，不在原目录新增文件。新文件目前未提交。

已完成第一步：当前无感源码2141文件快照核对；参考F:/Project/FOC_Motor的G431编码器项目，原样复用MT6701帧解析并记录来源SHA；新增纯软件机械角/电角换算、方向/机械零偏、CRC/磁场、序号、时间间隔/年龄、跳变拒绝。未标定只有机械角有效，drive_authorized恒false。32位序号和时钟环绕测试通过；方向/零偏覆盖14位全角域。

EncoderDry固件构建通过，继承的通桥阶段硬拒绝；O0/O2/O3-LTO主机测试通过。独立审查无待修复P1/P2。未烧录、未启动，也没有SPI真实角度或电流闭环上板结论。角度接口已保留在固件，尚无串口读角命令、SPI硬件绑定或FOC角来源替换。

下一步需确认本H750板的编码器型号及实际连接接口。SPI1当前PB3/PB4/PB5、低极性；G431参考SPI1高极性，且读24位后补最后一位，必须按H7外设时序验证，不能照搬。TIM3 PA6/PA7当前TI1模式，非已验证AB四倍频方案。不要带电接线；通桥测试仍需单次现场观察授权，全部原保护保持。

源码快照docs/encoder-baseline-snapshot.json；参考docs/encoder-reference.json；验证docs/encoder-verification.json；计划docs/encoder-plan.md。
