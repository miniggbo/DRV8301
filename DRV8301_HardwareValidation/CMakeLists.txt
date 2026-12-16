cmake_minimum_required(VERSION 3.22)

# 独立硬件基线只允许关桥，成熟主干接入另行增加明确构建阶段。
set(VALIDATION_STAGE "BASELINE_DRY" CACHE STRING "硬件验证阶段")
option(DRV8301_SCOPE_MARKER_DRY "关桥验证 PE0 示波器标记" OFF)
if(DRV8301_SCOPE_MARKER_DRY AND NOT VALIDATION_STAGE STREQUAL "BASELINE_DRY")
    message(FATAL_ERROR "示波器标记仅允许硬锁关桥基线")
endif()
option(DRV8301_PHASE_ADC_DRY "关桥校验三相端电压 ADC" OFF)
option(DRV8301_PHASE_ADC_SYNC_DRY "关桥比较统一触发时规则与注入 ADC" OFF)
option(DRV8301_PHASE_ADC_DMA_DRY "持续关桥验证端电压 DMA 与电流注入组" OFF)
option(DRV8301_PHASE_ADC_SWEEP_DRY "关桥验证相电压分时采样" OFF)
if(DRV8301_PHASE_ADC_SWEEP_DRY AND (NOT DRV8301_PHASE_ADC_SYNC_DRY OR DRV8301_PHASE_ADC_DMA_DRY))
    message(FATAL_ERROR "分时采样必须使用独立关桥触发及轮询")
endif()
if(DRV8301_PHASE_ADC_DMA_DRY AND NOT DRV8301_PHASE_ADC_SYNC_DRY)
    message(FATAL_ERROR "持续 DMA 仅允许统一触发关桥构建")
endif()
if(DRV8301_PHASE_ADC_SYNC_DRY AND NOT DRV8301_PHASE_ADC_DRY)
    message(FATAL_ERROR "统一触发校验必须采用独立关桥端电压构建")
endif()
if(DRV8301_PHASE_ADC_DRY AND NOT VALIDATION_STAGE STREQUAL "BASELINE_DRY")
    message(FATAL_ERROR "端电压 ADC 校验仅允许独立关桥构建")
endif()
option(DRV8301_GAIN_VERIFY_DRY "仅关桥验证 DRV8301 的 20 倍增益" OFF)
option(DRV8301_INJECTION_WINDOW_DRY "关桥记录外部注流开关窗口" OFF)
option(DRV8301_ADC2_LINEARITY_DRY "关桥注流对照中增加 ADC2 线性校准" OFF)
option(MESC_HOLD_CURRENT_CAL "独立实桥候选验证电流增益和 ADC2 线性校准" OFF)
option(MESC_HOLD_R101 "实桥候选采用 101 mΩ 线间电阻" OFF)
option(MESC_HOLD_VOLTAGE "R101 定角分时线电压采集" OFF)
option(MESC_HOLD_DEADTIME_CURVE "R101 定角渐入死区模型对照" OFF)
if(MESC_HOLD_DEADTIME_CURVE AND NOT MESC_HOLD_VOLTAGE)
    message(FATAL_ERROR "渐入死区模型仅适用于 R101 定角端电压候选")
endif()
if(MESC_HOLD_VOLTAGE AND (NOT MESC_HOLD_R101 OR NOT VALIDATION_STAGE MATCHES "^MESC_BRIDGE_HOLD(_DRY)?$"))
    message(FATAL_ERROR "线电压采集仅适用于 R101 定角候选")
endif()
option(MESC_ROTATE_600MA "R101 旋转对照采用 600 mA 参考" OFF)
option(MESC_ROTATE_TRACE "R101 旋转对照的连续帧保留" OFF)
if(MESC_ROTATE_TRACE AND (NOT MESC_ROTATE_600MA OR NOT VALIDATION_STAGE MATCHES "^MESC_BRIDGE_ROTATE(_DRY)?$"))
    message(FATAL_ERROR "旋转连续帧记录仅允许 600mA 旋转预设")
endif()
if(MESC_ROTATE_600MA AND (NOT MESC_HOLD_R101 OR NOT VALIDATION_STAGE MATCHES "^MESC_BRIDGE_ROTATE(_DRY)?$"))
    message(FATAL_ERROR "600 mA 仅适用于 R101 旋转对照")
endif()
if(MESC_HOLD_R101 AND NOT MESC_HOLD_CURRENT_CAL)
    message(FATAL_ERROR "R101 候选需要电流校准")
endif()
if(MESC_HOLD_CURRENT_CAL AND NOT VALIDATION_STAGE MATCHES "^MESC_BRIDGE_HOLD(_DRY)?$")
    if(NOT MESC_HOLD_R101 OR NOT VALIDATION_STAGE MATCHES "^MESC_BRIDGE_ROTATE(_DRY)?$")
        message(FATAL_ERROR "电流校准仅允许定角或 R101 旋转预设")
    endif()
endif()
if(DRV8301_ADC2_LINEARITY_DRY AND NOT DRV8301_INJECTION_WINDOW_DRY)
    message(FATAL_ERROR "ADC2 线性校准对照仅允许关桥连续注流版")
endif()
if(DRV8301_INJECTION_WINDOW_DRY AND NOT DRV8301_GAIN_VERIFY_DRY)
    message(FATAL_ERROR "连续注流记录仅允许关桥增益验证版")
endif()
if(DRV8301_GAIN_VERIFY_DRY AND NOT VALIDATION_STAGE STREQUAL "BASELINE_DRY")
    message(FATAL_ERROR "增益验证仅允许硬锁关桥基线")
endif()
if(NOT VALIDATION_STAGE MATCHES "^(BASELINE_DRY|MESC_BENCH_DRY|MESC_ADC_DRY|MESC_CONTROL_BENCH_DRY|MESC_CONTROL_ADC_DRY|MESC_CONTROL_PWM_DRY|MESC_BRIDGE_PWM_DRY|MESC_BRIDGE_PROBE_DRY|MESC_BRIDGE_PROBE|MESC_BRIDGE_ROTATE_DRY|MESC_BRIDGE_ROTATE|MESC_BRIDGE_HOLD_DRY|MESC_BRIDGE_HOLD)$")
    message(FATAL_ERROR "当前只实现BASELINE_DRY，尚未开放成熟主干通电")
endif()
set(MESC_CODE_STAGE "${VALIDATION_STAGE}")
if(VALIDATION_STAGE MATCHES "^MESC_BRIDGE_(PWM_DRY|PROBE_DRY|PROBE|ROTATE_DRY|ROTATE|HOLD_DRY|HOLD)$")
    set(MESC_CODE_STAGE "MESC_CONTROL_PWM_DRY")
endif()
foreach(required FOC_RUNTIME_ONLY FOC_INDUCTANCE_DRY)
    if(required STREQUAL "FOC_INDUCTANCE_DRY" AND VALIDATION_STAGE MATCHES "^MESC_BRIDGE_(PROBE|ROTATE|HOLD)$")
        if(DEFINED FOC_INDUCTANCE_DRY AND FOC_INDUCTANCE_DRY)
            message(FATAL_ERROR "通桥候选须使用独立PROBE预设，禁止混入关桥配置")
        endif()
        set(FOC_INDUCTANCE_DRY OFF CACHE BOOL "独立200ms通桥候选" FORCE)
        continue()
    endif()
    if(DEFINED ${required} AND NOT ${required})
        message(FATAL_ERROR "硬件验证基线禁止关闭${required}")
    endif()
    set(${required} ON CACHE BOOL "关桥基线必选" FORCE)
endforeach()
foreach(blocked FOC_ENABLE_SYNTHETIC_BENCH FOC_PHASE_BENCH FOC_TRANSFER_BENCH FOC_TRANSFER_CHAIN_BENCH
    FOC_SAME_FRAME_DRY FOC_SAME_FRAME_LTO FOC_SAME_FRAME_STIMULUS FOC_PHASE_CHAIN FOC_PHASE_CAPTURE
    FOC_PHASE_TRACE FOC_PHASE_TRACE_LONG FOC_SPEED20_DIAGNOSTIC FOC_SPEED30_DIAGNOSTIC
    FOC_RESISTANCE_PROBE FOC_RESISTANCE_PHASE_MAP FOC_OBSERVER_PROFILE FOC_OBSERVER_LAG_CANDIDATE FOC_OBSERVER_LAG_POSTSTOP)
    if(DEFINED ${blocked} AND ${blocked})
        message(FATAL_ERROR "独立硬件基线禁止混入${blocked}")
    endif()
    set(${blocked} OFF CACHE BOOL "关桥基线禁用" FORCE)
endforeach()

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME DRV8301_HardwareValidation)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
option(FOC_ENABLE_SYNTHETIC_BENCH "链接大体积FOC合成计时诊断" OFF)
option(FOC_PHASE_BENCH "独立关桥分帧PLL计时，不允许通电" OFF)
option(FOC_TRANSFER_BENCH "独立关桥坐标与PI衔接分段计时" OFF)
option(FOC_TRANSFER_CHAIN_BENCH "独立关桥合成数学链联合计时" OFF)
option(FOC_TRANSFER_CHAIN_PROFILE "联合链内部七段计时；关闭时只保留整链DWT预算" ON)
option(FOC_SAME_FRAME_DRY "独立关桥ADC同帧观测与选角整合" OFF)
option(FOC_INDUCTANCE_DRY "独立电感准备原始噪声采集，禁止通电" OFF)
option(FOC_SAME_FRAME_LTO "仅同帧关桥数学模块跨文件优化" OFF)
option(FOC_SAME_FRAME_STIMULUS "仅同帧关桥的合成阶段覆盖" OFF)
if(FOC_SAME_FRAME_STIMULUS AND (NOT FOC_SAME_FRAME_DRY OR NOT FOC_SAME_FRAME_LTO))
    message(FATAL_ERROR "合成激励仅允许同帧LTO关桥配置")
endif()
if(FOC_SAME_FRAME_LTO AND NOT FOC_SAME_FRAME_DRY)
    message(FATAL_ERROR "同帧LTO仅允许独立关桥配置")
endif()
if(FOC_TRANSFER_CHAIN_BENCH AND NOT FOC_TRANSFER_BENCH)
    message(FATAL_ERROR "合成数学链须依附禁止通电的衔接计时构建")
endif()
if(FOC_TRANSFER_BENCH AND (NOT FOC_PHASE_BENCH OR NOT FOC_RUNTIME_ONLY OR FOC_SPEED20_DIAGNOSTIC OR FOC_PHASE_CAPTURE))
    message(FATAL_ERROR "衔接计时必须使用禁止通电的独立关桥构建")
endif()
option(FOC_PHASE_CHAIN "分帧PLL旁路联合链，不参与选角" OFF)
option(FOC_PHASE_CAPTURE "受限ROT6工况的新PLL旁路采集" OFF)
option(FOC_PHASE_TRACE "冻结含完整捕获前史的相位拒绝输入" OFF)
option(FOC_PHASE_TRACE_LONG "独立8192帧稳定段相位输入窗口，不接管" OFF)
option(FOC_SPEED20_DIAGNOSTIC "独立20电Hz指令角升速诊断，不接管" OFF)
option(FOC_SPEED30_DIAGNOSTIC "独立30电Hz指令角信号对照，不接管" OFF)
if(FOC_SPEED30_DIAGNOSTIC AND NOT FOC_SPEED20_DIAGNOSTIC)
    message(FATAL_ERROR "30电Hz诊断必须依附原长窗口升速保护配置")
endif()
option(FOC_RESISTANCE_PROBE "独立定角分级电流压降诊断，不接管" OFF)
option(FOC_RESISTANCE_PHASE_MAP "独立六方向正负电流压降诊断，不接管" OFF)
option(FOC_RUNTIME_ONLY "仅链接受限FOC电流环入口" OFF)
option(FOC_OBSERVER_PROFILE "记录旁路观测器分段DWT耗时" OFF)
option(FOC_OBSERVER_LAG_CANDIDATE "仅限关桥验证的实时补偿实验，不授予通电资格" OFF)
option(FOC_OBSERVER_LAG_POSTSTOP "停止后计算名义补偿诊断，不增加实时数学计算" OFF)
if(FOC_INDUCTANCE_DRY AND (NOT FOC_RUNTIME_ONLY OR FOC_SAME_FRAME_DRY OR FOC_PHASE_CHAIN OR FOC_PHASE_CAPTURE OR FOC_PHASE_TRACE OR FOC_PHASE_BENCH OR FOC_RESISTANCE_PROBE OR FOC_OBSERVER_LAG_CANDIDATE OR FOC_OBSERVER_LAG_POSTSTOP))
    message(FATAL_ERROR "电感关桥采集必须独立受限构建")
endif()
if(FOC_RESISTANCE_PHASE_MAP AND NOT FOC_RESISTANCE_PROBE)
    message(FATAL_ERROR "六方向压降诊断须依附独立定角构建")
endif()
if(FOC_RESISTANCE_PROBE AND (NOT FOC_RUNTIME_ONLY OR FOC_PHASE_CHAIN OR FOC_PHASE_CAPTURE OR FOC_PHASE_TRACE OR FOC_PHASE_BENCH OR FOC_OBSERVER_LAG_CANDIDATE OR FOC_OBSERVER_LAG_POSTSTOP))
    message(FATAL_ERROR "定角诊断须使用独立受限构建")
endif()
if(FOC_SAME_FRAME_DRY AND (NOT FOC_RUNTIME_ONLY OR NOT FOC_OBSERVER_LAG_CANDIDATE OR NOT FOC_PHASE_CHAIN OR FOC_PHASE_BENCH OR FOC_TRANSFER_BENCH OR FOC_PHASE_CAPTURE OR FOC_PHASE_TRACE OR FOC_SPEED20_DIAGNOSTIC OR FOC_RESISTANCE_PROBE OR FOC_OBSERVER_LAG_POSTSTOP))
    message(FATAL_ERROR "同帧整合必须使用禁止通电的独立流式PLL关桥构建")
endif()
if(FOC_PHASE_CHAIN AND NOT (FOC_PHASE_BENCH OR FOC_PHASE_CAPTURE OR FOC_SAME_FRAME_DRY))
    message(FATAL_ERROR "联合候选须明确选择关桥计时或受限旁路采集")
endif()
if(FOC_PHASE_CAPTURE AND (NOT FOC_PHASE_CHAIN OR NOT FOC_RUNTIME_ONLY OR NOT FOC_OBSERVER_LAG_POSTSTOP OR FOC_PHASE_BENCH OR FOC_OBSERVER_LAG_CANDIDATE))
    message(FATAL_ERROR "旁路采集须独立受限运行、开启新PLL和停机记录，禁止与关桥实验混用")
endif()
if(FOC_PHASE_TRACE AND NOT FOC_PHASE_CAPTURE)
    message(FATAL_ERROR "相位拒绝冻结仅用于受限旁路采集配置")
endif()
if(FOC_PHASE_TRACE_LONG AND NOT FOC_PHASE_TRACE)
    message(FATAL_ERROR "长窗口须依附受限相位冻结构建")
endif()
if(FOC_SPEED20_DIAGNOSTIC AND NOT FOC_PHASE_TRACE_LONG)
    message(FATAL_ERROR "20电Hz诊断须依附受限长窗口构建")
endif()
if(FOC_OBSERVER_LAG_CANDIDATE AND FOC_OBSERVER_LAG_POSTSTOP)
    message(FATAL_ERROR "实时补偿实验与停机诊断必须独立构建")
endif()
if(FOC_PHASE_BENCH AND NOT FOC_OBSERVER_LAG_CANDIDATE)
    message(FATAL_ERROR "分帧PLL计时需要关桥硬锁配置")
endif()
if(FOC_RUNTIME_ONLY AND FOC_ENABLE_SYNTHETIC_BENCH)
    message(FATAL_ERROR "受限运行与大体积合成诊断必须独立构建")
endif()

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY
    LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/STM32H750xx_FLASH.ld")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
include(cmake/mesc-validation.cmake)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/ws2812.c
    Core/Src/foc.c
    Core/Src/foc_math.c
    Core/Src/foc_run.c
    Core/Src/foc_run_app.c
    Core/Src/motor_foc_run_shadow.c
    Core/Src/motor_bemf_filter_gain_50hz.c
    Core/Src/motor_foc_observation.c
    Core/Src/motor_current_pi.c
    Core/Src/motor_pwm_plan.c
    Core/Src/motor_pwm_execution.c
    Core/Src/motor_foc_shadow.c
    Core/Src/drv8301.c
    Core/Src/motor_control_logic.c
    Core/Src/motor_coast.c
    Core/Src/motor_current_frame.c
    Core/Src/foc_current.c
    Core/Src/foc_bus.c
    Core/Src/foc_epoch.c
    Core/Src/foc_pwm_probe.c
    Core/Src/motor_timer_bounds.c
    Core/Src/motor_foc_handover.c
    Core/Src/motor_foc_startup.c
    Core/Src/motor_foc_startup_shadow.c
    Core/Src/motor_foc_sensorless_shadow.c
    Core/Src/motor_bemf_model.c
    Core/Src/motor_bemf_track.c
    Core/Src/motor_bemf_pll.c
)
if(FOC_OBSERVER_LAG_CANDIDATE OR FOC_OBSERVER_LAG_POSTSTOP)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_bemf_lag.c)
endif()
if(FOC_OBSERVER_LAG_CANDIDATE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_bemf_lag_50hz.c)
endif()
if(FOC_PHASE_BENCH OR FOC_PHASE_CHAIN)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE tools/foc_phase_pll_float_experiment.c)
    set_source_files_properties(tools/foc_phase_pll_float_experiment.c PROPERTIES
        COMPILE_OPTIONS "-O2;-fno-math-errno" COMPILE_DEFINITIONS "PHASE_STREAM_CAPTURE=1")
endif()
if(FOC_PHASE_TRACE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_phase_trace.c)
    set_source_files_properties(Core/Src/motor_phase_trace.c PROPERTIES COMPILE_OPTIONS "-O2")
endif()
if(FOC_TRANSFER_BENCH)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_foc_frame_transfer.c Core/Src/motor_foc_transfer_probe.c)
    set_source_files_properties(Core/Src/motor_foc_frame_transfer.c PROPERTIES COMPILE_OPTIONS "-O3")
    set_source_files_properties(Core/Src/motor_foc_transfer_probe.c PROPERTIES COMPILE_OPTIONS "-O2")
endif()
if(FOC_TRANSFER_CHAIN_BENCH)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_foc_chain_probe.c)
    set_source_files_properties(Core/Src/motor_foc_chain_probe.c PROPERTIES COMPILE_OPTIONS "-O2;-Wno-misleading-indentation")
endif()
if(FOC_SAME_FRAME_DRY)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_foc_same_frame.c Core/Src/motor_foc_frame_transfer.c)
    set_source_files_properties(Core/Src/motor_foc_same_frame.c Core/Src/motor_foc_frame_transfer.c PROPERTIES COMPILE_OPTIONS "-O3")
endif()
if(FOC_SAME_FRAME_STIMULUS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_foc_same_frame_stimulus.c)
    set_source_files_properties(Core/Src/motor_foc_same_frame_stimulus.c PROPERTIES COMPILE_OPTIONS "-O3;-flto")
endif()
if(FOC_RESISTANCE_PROBE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_resistance_probe.c)
    set_source_files_properties(Core/Src/motor_resistance_probe.c PROPERTIES COMPILE_OPTIONS "-O2")
endif()
if(FOC_INDUCTANCE_DRY)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/motor_inductance_capture.c)
    set_source_files_properties(Core/Src/motor_inductance_capture.c PROPERTIES COMPILE_OPTIONS "-O2")
endif()

# 实时计算独立优化，保留工程其余Debug设置及正常浮点异常检查。
set_source_files_properties(
    Core/Src/foc_math.c
    Core/Src/motor_foc_observation.c
    Core/Src/motor_current_pi.c
    Core/Src/motor_pwm_plan.c
    Core/Src/motor_pwm_execution.c
    Core/Src/motor_foc_shadow.c
    Core/Src/motor_current_frame.c
    Core/Src/foc_current.c
    PROPERTIES COMPILE_OPTIONS "-O2"
)
set_source_files_properties(Core/Src/foc_epoch.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(Core/Src/motor_current_pi.c Core/Src/motor_foc_observation.c Core/Src/motor_pwm_plan.c Core/Src/motor_pwm_execution.c PROPERTIES COMPILE_OPTIONS "-O3")
set_source_files_properties(Core/Src/foc_run.c PROPERTIES COMPILE_OPTIONS "-O2")
if(FOC_SAME_FRAME_DRY OR MESC_CODE_STAGE MATCHES "^MESC_(ADC|CONTROL_ADC|CONTROL_PWM)_DRY$")
    set_source_files_properties(Core/Src/foc_run.c PROPERTIES COMPILE_OPTIONS "-O3")
endif()
set_source_files_properties(Core/Src/motor_foc_run_shadow.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(Core/Src/motor_bemf_lag.c PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno")
set_source_files_properties(Core/Src/foc_run_app.c PROPERTIES COMPILE_OPTIONS "-Os")
set_source_files_properties(Core/Src/foc_pwm_probe.c PROPERTIES COMPILE_OPTIONS "-Os")
set_source_files_properties(Core/Src/foc_bus.c PROPERTIES COMPILE_OPTIONS "-Os")
set_source_files_properties(Core/Src/motor_timer_bounds.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(Core/Src/motor_foc_handover.c PROPERTIES COMPILE_OPTIONS "-O3")
set_source_files_properties(Core/Src/motor_foc_startup.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(Core/Src/motor_foc_startup_shadow.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(Core/Src/motor_foc_sensorless_shadow.c Core/Src/motor_bemf_model.c
    Core/Src/motor_bemf_track.c Core/Src/motor_bemf_pll.c PROPERTIES COMPILE_OPTIONS "-O2")
# 这些路径不读取errno；保留IEEE语义和显式有限值门，仅允许直接使用硬件平方根。
set_source_files_properties(Core/Src/motor_foc_run_shadow.c Core/Src/motor_bemf_model.c
    Core/Src/motor_bemf_track.c PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno")

# Add include paths
set_source_files_properties(Core/Src/motor_current_pi.c PROPERTIES
    COMPILE_DEFINITIONS "MOTOR_CURRENT_PI_IEEE_HYPOT;MOTOR_CURRENT_PI_SATURATION_CERTIFICATE"
)
if(FOC_SAME_FRAME_LTO)
    set_property(SOURCE
        Core/Src/foc_math.c Core/Src/motor_foc_same_frame.c Core/Src/motor_foc_frame_transfer.c
        Core/Src/motor_foc_observation.c Core/Src/motor_current_frame.c Core/Src/motor_current_pi.c
        Core/Src/motor_pwm_plan.c Core/Src/motor_pwm_execution.c Core/Src/motor_foc_shadow.c
        Core/Src/motor_foc_run_shadow.c Core/Src/motor_foc_startup.c Core/Src/motor_foc_handover.c
        Core/Src/motor_bemf_model.c Core/Src/motor_bemf_track.c Core/Src/motor_bemf_pll.c
        Core/Src/motor_bemf_lag.c Core/Src/motor_bemf_lag_50hz.c Core/Src/motor_bemf_filter_gain_50hz.c
        tools/foc_phase_pll_float_experiment.c APPEND PROPERTY COMPILE_OPTIONS -flto)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -flto -flto-partition=one -O3)
endif()
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    DRV8301_GAIN_VERIFY_DRY=$<BOOL:${DRV8301_GAIN_VERIFY_DRY}>
    DRV8301_INJECTION_WINDOW_DRY=$<BOOL:${DRV8301_INJECTION_WINDOW_DRY}>
    DRV8301_ADC2_LINEARITY_DRY=$<BOOL:${DRV8301_ADC2_LINEARITY_DRY}>
    MESC_HOLD_CURRENT_CAL=$<BOOL:${MESC_HOLD_CURRENT_CAL}>
    MESC_HOLD_R101=$<BOOL:${MESC_HOLD_R101}>
    DRV8301_SCOPE_MARKER_DRY=$<BOOL:${DRV8301_SCOPE_MARKER_DRY}>
    MESC_ROTATE_TRACE=$<BOOL:${MESC_ROTATE_TRACE}>
    MESC_HOLD_VOLTAGE=$<BOOL:${MESC_HOLD_VOLTAGE}>
    MESC_HOLD_DEADTIME_CURVE=$<BOOL:${MESC_HOLD_DEADTIME_CURVE}>
    MESC_ROTATE_600MA=$<BOOL:${MESC_ROTATE_600MA}>
    FOC_INDUCTANCE_DRY=$<BOOL:${FOC_INDUCTANCE_DRY}>
    FOC_SAME_FRAME_STIMULUS=$<BOOL:${FOC_SAME_FRAME_STIMULUS}>
    FOC_SAME_FRAME_LTO=$<BOOL:${FOC_SAME_FRAME_LTO}>
    FOC_SAME_FRAME_DRY=$<BOOL:${FOC_SAME_FRAME_DRY}>
    FOC_TRANSFER_CHAIN_PROFILE=$<BOOL:${FOC_TRANSFER_CHAIN_PROFILE}>
    FOC_TRANSFER_CHAIN_BENCH=$<BOOL:${FOC_TRANSFER_CHAIN_BENCH}>
    FOC_TRANSFER_BENCH=$<BOOL:${FOC_TRANSFER_BENCH}>
    FOC_SPEED20_DIAGNOSTIC=$<BOOL:${FOC_SPEED20_DIAGNOSTIC}>
    FOC_SPEED30_DIAGNOSTIC=$<BOOL:${FOC_SPEED30_DIAGNOSTIC}>
    FOC_PHASE_TRACE_LONG=$<BOOL:${FOC_PHASE_TRACE_LONG}>
    FOC_RESISTANCE_PHASE_MAP=$<BOOL:${FOC_RESISTANCE_PHASE_MAP}>
    FOC_RESISTANCE_PROBE=$<BOOL:${FOC_RESISTANCE_PROBE}>
    FOC_PHASE_TRACE=$<BOOL:${FOC_PHASE_TRACE}>
    FOC_PHASE_CAPTURE=$<BOOL:${FOC_PHASE_CAPTURE}>
    FOC_PHASE_CHAIN=$<BOOL:${FOC_PHASE_CHAIN}>
    FOC_PHASE_BENCH=$<BOOL:${FOC_PHASE_BENCH}>
    FOC_ENABLE_SYNTHETIC_BENCH=$<BOOL:${FOC_ENABLE_SYNTHETIC_BENCH}>
    DRV8301_PHASE_ADC_DRY=$<BOOL:${DRV8301_PHASE_ADC_DRY}>
    DRV8301_PHASE_ADC_SYNC_DRY=$<BOOL:${DRV8301_PHASE_ADC_SYNC_DRY}>
    DRV8301_PHASE_ADC_DMA_DRY=$<BOOL:${DRV8301_PHASE_ADC_DMA_DRY}>
    DRV8301_PHASE_ADC_SWEEP_DRY=$<BOOL:${DRV8301_PHASE_ADC_SWEEP_DRY}>
    FOC_RUNTIME_ONLY=$<BOOL:${FOC_RUNTIME_ONLY}>
    FOC_OBSERVER_PROFILE=$<BOOL:${FOC_OBSERVER_PROFILE}>
    FOC_OBSERVER_LAG_CANDIDATE=$<BOOL:${FOC_OBSERVER_LAG_CANDIDATE}>
    FOC_OBSERVER_LAG_POSTSTOP=$<BOOL:${FOC_OBSERVER_LAG_POSTSTOP}>
    # Add user defined symbols
)
if(FOC_PHASE_CHAIN)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE PHASE_STREAM_CAPTURE=1)
endif()
if(FOC_RUNTIME_ONLY)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FOC_ENABLE_TRIGGER_PROBE=0)
endif()

if(MESC_HOLD_VOLTAGE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/mesc_hold_voltage.c)
endif()

# Remove wrong libob.a library dependency when using cpp files
if(MESC_CODE_STAGE MATCHES "^MESC_CONTROL_(BENCH|ADC|PWM)_DRY$")
    # 纯数学对象也由原可执行文件链接；在常规源选项之后统一启用LTO。
    foreach(source motor_current_pi motor_pwm_plan motor_pwm_execution motor_foc_observation foc_math motor_foc_frame_transfer foc_run foc_epoch motor_inductance_capture)
        set_property(SOURCE Core/Src/${source}.c APPEND PROPERTY COMPILE_OPTIONS -flto)
    endforeach()
    set_property(SOURCE Core/Src/motor_inductance_capture.c APPEND PROPERTY COMPILE_OPTIONS -O3)
    set_source_files_properties(Core/Src/mesc_bench_app.c PROPERTIES COMPILE_OPTIONS "-O2")
endif()
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
