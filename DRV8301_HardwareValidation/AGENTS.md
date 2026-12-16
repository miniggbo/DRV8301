# 独立硬件验证工程

全程中文。BASELINE_DRY只允许关桥采集；MESC_BENCH_DRY额外运行关桥合成数学链计时，两阶段都禁止启动电机。计时后回到原关桥命令入口，不能因为要验证硬件而直接通桥。

MESC_ADC_DRY在原关桥ADC入口额外消费真实U/V电流和明确标记的合成影子电压；保留原提交、原始保护和6000周期截止。MESC只输出影子状态，不改变原固定1500比较值，不作为无感接管资格。M1驱动可沿用原关桥采样的电流放大器使能，PWM输出仍禁用；M2保持硬锁。

验收目标是固定版本成熟无感主干在本板完成受限接管；基线构建成功、采样成功或离线估角通过均不能冒充接管成功。

MESC_CONTROL_BENCH_DRY仅运行观测、交接、受限PI及PWM规划的合成整链计时。MESC_CONTROL_ADC_DRY消费真实U/V帧，执行完整影子数学链；CCR1..3全程零，不提交模拟占空或新PI计划。1500比较值及applied/submitted字段只描述source=1/SYNTHETIC软件模型，不是CCR读回、真实装载确认或实测端电压。原6000周期总截止、电流/母线/模式/窗口/看门狗/M2门保留；非零CCR或异常pending必须停机。此阶段不验证真实PWM提交预算，不授予输出资格。

MESC_CONTROL_PWM_DRY独立验证真实CCR写入和原周期确认。CCER/MOE仍由FOC_INDUCTANCE_DRY硬锁关闭，M2保持锁定。数学6000周期覆盖换算、执行模型、观测、PI和规划；提交沿用原run_submit的临界区、模式/故障/peer、epoch前后、读回、窗口和年龄门，另报整IRQ耗时并核对末尾截止。不得把此数学计时与零CCR阶段含归档的总计时直接对比。首帧中性1500只作无区间的模拟预热种子，此后比较值取后端确认的applied；关桥电压仍为SYNTHETIC，不宣称实际相电压或无感接管。

只在本目录修改。原工程E:/Motor/DRV8301_DualFOC保留；禁止从旧build链接对象或把旧源码路径写进编译依赖。

MESC_BRIDGE_PWM_DRY在原受保护ADC/CCR后端验证真实OFF边界：64帧标定后8个中性计划、7次确认；bridge_enabled/continuous始终实际false，首帧没有虚构的1500 applied确认，不预热MESC/PI。CCER/MOE仍由原FOC_INDUCTANCE_DRY硬锁，命令保持只允许INDDRY/STATUS/CLEAR/STOP。模型来源标记EXECUTION_MODEL仅为未激活执行模型，电压NOT_APPLIED；不能声称实际ON区间、有效估角或接管。HAL仅编译-Os，源文件和初始化参数不改。

MESC_BRIDGE_PROBE_DRY与MESC_BRIDGE_PROBE为独立的固定电角度200ms候选，Id在100ms渐入400mA，0.40V限压，全部原保护保持。Dry强制FOC_INDUCTANCE_DRY=1、编译排除开启；通桥版仅该明确预设允许FOC_INDUCTANCE_DRY=0，仍默认关桥、无自动启动。只允许专用BRIDGEARM/BRIDGESTART两阶段命令，3秒单次消费；BRIDGEDRY仅8个OFF中性计划。首次开启须原后端确认唯一OFF中性计划及首边沿提前量，并立即核对CCER/MOE读回。200ms全程保持ALIGN，不允许观测器接管；期满或异常先硬件关断再清数学状态。没有现场单次观察授权时，只能烧录Dry版和发送BRIDGEDRY，不得烧录后启动通桥版。

现有6000周期预算、原始3500raw/2A、4..14V母线、150µs看门狗、3210..5820窗口及M2硬锁保持。过流使用未经辨识侧滤波的原始数据。

third_party/MESC_Firmware固定提交aa159cc6f0b55aee0d07dabd10055dfd89d20317，保留版权及许可附加说明。先做输入量纲/时标/电压模型适配，再移植完整观测、启动和失锁流程；避免重新引入旧512帧拟合主干。

烧录前必须核对目标文件来自本工程，检查ITCM布局；烧录确认校验和复位，启动后ITCM逐字读回。实际电机试验需要明确单次现场观察授权，结束独立确认关桥。

Probe v6仅在执行电压模型显式启用低电流连续死区修正：每腿deadtime_ticks×clamp(I/0.2A,−1,1)，0.2A为待验证候选，不是保护阈值或已辨识参数。默认旧符号模型保留；真实硬件DTG=60、CCR与全部保护不变。关桥报告必须model_dt=60、model_soft_ma=200，不把OFF计时冒充新增ON计算预算；旧零补偿预检不能授权新候选。

MESC_BRIDGE_ROTATE_DRY/MESC_BRIDGE_ROTATE为独立旋转候选，复用Probe安全后端但禁止使用固定角命令。100ms渐入400mA、总300ms对齐、2电Hz/s升至5电Hz、0.40V上限、总5秒；全程只允许ALIGN/OPEN和COMMAND，合格观测也不能进入BLEND/TRACK。新增ROTATEARM/ROTATESTART/ROTATEDRY，保持3秒单次ARM、默认关桥及全部原保护。Dry只8个OFF中性计划；只有新的现场单次观察授权后才能执行旋转Live，不能沿用200ms固定角授权。100000帧主机调度夹具中的人为低资格只用于测试，不进入固件，不冒充机电或ON预算证明。

旋转v2仅新增尾部首条失败冻结：原周期号/CNT5820/UIF/年龄24000短路顺序、一次读取及run_submit保持；actual在判断时局部捕获，硬件先关断再写冻结。site0不能当已定位，site1..4只表示原顺序首先命中，不等于物理最早变化。冻结辅助与紧急关断必须ITCM；旧v1无原始先发值不能回推，新的实桥捕获仍须单次观察授权，不宣称记录零开销。

旋转v3仅在原ADC门后等价内联读取JDR1，完整断言构建及旧模式保留HAL；原清标志、HAL State、原始门和DWT/CNT代码位置不变。等价关系绑定当前HAL函数实现，更新驱动须重跑黄金对照；OFF少量周期收益不冒充ON稳定，首次CNT5823冻结证据保留。

旋转v4仅本次快照ADC公共CCR/U-V JSQR，各读一次、全部原位门保留，其他模式旧路径；不跨帧缓存。等价结论限配置运行中固定、注入队列关闭；不是原子快照，不保证动态配置变更时的旧读取时序。关桥收益不当ON稳定性，原提交、时间戳与保护保持。

MESC_BRIDGE_HOLD_DRY/MESC_BRIDGE_HOLD为独立直流平均电压测量候选，专用HOLDDRY/HOLDARM/HOLDSTART；原200ms Probe及5秒Rotate不改。固定角100ms渐入400mA、0.40V上限、总2秒，40000计划/39999数学帧全程ALIGN，不允许OPEN/BLEND/TRACK或接管。仅改变对齐保持长度，原限流、过速、时序、窗口、看门狗、M2锁及单次授权保持。Dry仍只有8个OFF计划，不能把OFF计时或主机完整调度当成2秒ON预算证明；延长时长须新的单次现场观察授权。
