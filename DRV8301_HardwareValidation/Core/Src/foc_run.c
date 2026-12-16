#include "foc_run.h"
#if MESC_HOLD_VOLTAGE
#include "mesc_hold_voltage.h"
#endif
#include "foc_epoch.h"
#include "foc_bus.h"
#include "motor_foc_shadow.h"
#include "motor_pwm_execution.h"
#include "motor_timing.h"
#include "motor_foc_run_shadow.h"
#include "motor_foc_memory.h"
#if FOC_INDUCTANCE_DRY || MESC_BRIDGE_PROBE
#include "motor_inductance_capture.h"
#include "motor_current_calibration.h"
#if MESC_CONTROL_PWM_DRY
#include "mesc_adc.h"
#endif
#endif
#if FOC_SAME_FRAME_DRY
#include "motor_foc_same_frame.h"
#if !FOC_RUNTIME_ONLY || !FOC_OBSERVER_LAG_CANDIDATE || !FOC_PHASE_CHAIN || FOC_PHASE_CAPTURE || FOC_PHASE_BENCH || FOC_TRANSFER_BENCH
#error 同帧ADC整合必须独立关桥，禁止与通电或分段计时构建混用
#endif
#endif
#if FOC_TRANSFER_BENCH
#include "motor_foc_transfer_probe.h"
#if FOC_TRANSFER_CHAIN_BENCH
#include "motor_foc_chain_probe.h"
#endif
#if !FOC_PHASE_BENCH || !FOC_OBSERVER_LAG_CANDIDATE || FOC_PHASE_CAPTURE
#error 衔接分段计时禁止与通电构建混用
#endif
#endif
#if FOC_RESISTANCE_PROBE
#include "motor_resistance_probe.h"
#include <string.h>
#endif
#if FOC_PHASE_TRACE
#include "motor_phase_trace.h"
#include <string.h>
#endif
#if FOC_OBSERVER_LAG_POSTSTOP
#include "motor_bemf_lag.h"
#endif
#include <adc.h>
#if MESC_BRIDGE_ROTATE
#include "foc_adc_rank1.h"
#endif
#include <tim.h>
#include <drv8301.h>
#include <usart.h>
#include <stdio.h>
#include <math.h>
#if FOC_TRANSFER_CHAIN_BENCH
uint32_t motor_foc_chain_probe_clock(void){return DWT->CYCCNT;}
#endif
#define RUN_END_PERIOD 4064U
#define RUN_CCER 0x555U
typedef struct {
  uint32_t period,math_cycles,body_cycles;
  float id,iq,vd,vq;
  float angle,speed,emf_alpha,emf_beta,filtered_magnitude,pll_speed;
  float pi_integral_d,pi_integral_q,pi_limit;
  bool pll_valid,pi_saturated;
  uint16_t duty[3],end_counter;
#if FOC_OBSERVER_LAG_POSTSTOP
  motor_bemf_pll_output_t lag_raw;
#endif
} run_record_t;
typedef struct {
  uint32_t period,begin_cycle,end_cycle;
  float bus_v,current[3],voltage_alpha,voltage_beta,emf_alpha,emf_beta;
  motor_pwm_voltage_source_t source;
} run_trace_t;

typedef struct {
  uint32_t period,previous_cycle,cycle;
  uint32_t applied_period,bus_mv;
  uint16_t compare[3];
  float raw_alpha,raw_beta,filtered_alpha,filtered_beta,current_alpha,current_beta,voltage_alpha,voltage_beta;
  uint8_t status,rejection,speed_rejection,source,flags,sign_mask;
} run_speed_trace_t;
typedef struct {
  uint32_t frames,candidates,streak,max_streak,low_emf,unknown;
  uint32_t rejected[MOTOR_BEMF_REJECT_COUNT];
  uint32_t speed_rejected[4];
} run_observer_quality_t;
typedef struct {
  motor_current_stream_t stream;
  motor_foc_shadow_t control;
  motor_pwm_execution_t execution;
  motor_foc_run_shadow_t rotation;
#if FOC_SAME_FRAME_DRY
  motor_foc_same_frame_t same;
  uint32_t same_frames,same_stages[5],same_changes;
  uint32_t same_fault_pre,same_fault_capture,same_fault_adapt,same_fault_math,same_fault_tail;
  uint32_t same_fault_submit,same_fault_archive;
  uint32_t same_fault_counter,same_fault_epoch,same_fault_status;
#endif
  motor_pwm_plan_t pending,applied;
  run_record_t records[128];
  run_trace_t trace[32];
  run_speed_trace_t speed_trace[32];
  run_observer_quality_t quality[3];
#if FOC_PHASE_CHAIN
  uint32_t phase_rejected[3][PHASE_REJECT_COUNT];
#endif
  uint32_t period,start_tick,arm_tick,frames,plans,updates,model_count,record_count,reason;
  uint32_t math_max,body_max,peak_raw,vdda_mv,bus_mv;
  uint32_t emf_frames,pll_frames;
#if FOC_RESISTANCE_PROBE
  uint32_t probe_record_max,probe_counter_max;
#endif
  uint32_t trace_count;
  uint32_t speed_trace_trigger;
  uint8_t speed_trace_head,speed_trace_count,speed_trace_remaining;
  uint32_t fault_stage,fault_period,fault_control_cycles,fault_observer_cycles,fault_valid;
  unsigned reference_ma,armed_reference_ma;
  unsigned voltage_limit_mv,armed_voltage_limit_mv;
  unsigned duration_ms,armed_duration_ms;
  volatile bool active;
  bool armed,armed_rotation,rotating,powered,bridge,watch_owned,done;
#if MESC_BRIDGE_PROBE
  bool bridge_sampled;
#endif
#if MESC_BRIDGE_ROTATE
  uint32_t tail_site,tail_actual,tail_expected,tail_period;
#endif
} run_state_t;
static run_state_t run_state;
static volatile uint32_t cancel_generation;
static volatile bool run_starting;
#if FOC_SAME_FRAME_DRY
static void run_observer_record(const motor_foc_run_observer_output_t *,uint32_t);
static void run_observer_speed_trace_values(const motor_foc_run_observer_output_t *,uint32_t,const motor_foc_observation_t *,
  const motor_pwm_voltage_output_t *,uint32_t,uint32_t,const uint16_t *,uint8_t);
static uint32_t run_hold_period(void);
#endif
#if FOC_PHASE_CAPTURE
volatile uint32_t phase_capture_dry_request;
#endif
static struct {
  motor_current_frame_t frame;
  motor_foc_observation_t current;
  motor_pwm_voltage_output_t voltage;
  float bus_v;
  uint32_t applied_period,bus_mv;
  uint16_t compare[3];
  uint8_t sign_mask;
  uint32_t control_cycles,record_index;
  volatile bool pending;
} observer_job;
static const motor_foc_shadow_config_t run_config={
  .pi={.kp_d=.0471239f,.kp_q=.0471239f,.ki_d=282.743f,.ki_q=282.743f,
    .core_hz=MOTOR_CORE_CLOCK_HZ,.period_cycles=MOTOR_FOC_PERIOD_CYCLES,.jitter_cycles=MOTOR_FOC_JITTER_CYCLES,
    .bus_max_age_cycles=MOTOR_FOC_PERIOD_CYCLES,.current_limit_a=2,.voltage_limit_v=.15f,.bus_min_v=4,.bus_max_v=14},
  .pwm={6000,420,180,180,2400},.frame_max_age_cycles=MOTOR_FOC_PERIOD_CYCLES};
static const motor_pwm_execution_config_t execution_config={6000,4,2790,3210,5820,180,60,
  MOTOR_FOC_JITTER_CYCLES,MOTOR_FOC_PERIOD_CYCLES,4,14,.02f};
extern volatile uint32_t adc3_vdda_mv;
#if !FOC_SAME_FRAME_DRY
static unsigned run_current_sign(float value)
{
  return value>execution_config.current_sign_threshold?1U:value<-execution_config.current_sign_threshold?2U:0U;
}
#endif
static bool run_pins(void)
{
  return (USER_KEY4_N_GPIO_Port->IDR&USER_KEY4_N_Pin)!=0U &&
    (DRV1_NFAULT_GPIO_Port->IDR&DRV1_NFAULT_Pin)!=0U;
}
static bool run_peer_off(void)
{
  return htim8.Instance->CCER==0U && (htim8.Instance->BDTR&TIM_BDTR_MOE)==0U &&
    (DRV2_EN_GATE_GPIO_Port->IDR&DRV2_EN_GATE_Pin)==0U;
}
static bool run_mode(void)
{
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
  if(SystemCoreClock!=MOTOR_CORE_CLOCK_HZ)return false;
  uint32_t changed=htim1.Instance->CR1&(TIM_CR1_CMS|TIM_CR1_DIR|TIM_CR1_UDIS|TIM_CR1_OPM);
  changed|=htim1.Instance->PSC;changed|=htim1.Instance->ARR^5999U;changed|=htim1.Instance->RCR;
  changed|=htim1.Instance->SMCR;changed|=htim1.Instance->CR2^(TIM_TRGO2_OC4REF|TIM_TRGO_UPDATE);
  changed|=(htim1.Instance->CCMR1&0x0101FFFFU)^0x6868U;
  changed|=(htim1.Instance->CCMR2&0x010173FFU)^0x7068U;
  changed|=(htim1.Instance->BDTR&(255U|TIM_BDTR_AOE))^60U;
  // 模式异常时不得读CCR4：输入捕获模式下读取会清除捕获标志。
  if(changed)return false;
  return htim1.Instance->CCR4==2790U;
#else
  return SystemCoreClock==MOTOR_CORE_CLOCK_HZ &&
    (htim1.Instance->CR1&(TIM_CR1_CMS|TIM_CR1_DIR|TIM_CR1_UDIS|TIM_CR1_OPM))==0U &&
    htim1.Instance->PSC==0U && htim1.Instance->ARR==5999U && htim1.Instance->RCR==0U &&
    htim1.Instance->SMCR==0U && htim1.Instance->CR2==(TIM_TRGO2_OC4REF|TIM_TRGO_UPDATE) &&
    (htim1.Instance->CCMR1&0x0101FFFFU)==0x6868U && (htim1.Instance->CCMR2&0x010173FFU)==0x7068U &&
    (htim1.Instance->BDTR&(255U|TIM_BDTR_AOE))==60U && htim1.Instance->CCR4==2790U;
#endif
}
static bool run_idle(void)
{
  return !run_state.active && !run_starting && run_peer_off() && run_pins() &&
    htim1.Instance->CCER==0U && (htim1.Instance->BDTR&TIM_BDTR_MOE)==0U &&
    (htim1.Instance->CR1&TIM_CR1_CEN)==0U &&
    (DRV1_EN_GATE_GPIO_Port->IDR&DRV1_EN_GATE_Pin)==0U;
}
void foc_run_emergency_off(void)
{
  CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);TIM1->CCER=0U;
  CLEAR_BIT(TIM8->BDTR,TIM_BDTR_MOE);TIM8->CCER=0U;
  CLEAR_BIT(TIM1->CR1,TIM_CR1_CEN);CLEAR_BIT(TIM1->DIER,TIM_DIER_UIE);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port,DRV1_EN_GATE_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DRV2_EN_GATE_GPIO_Port,DRV2_EN_GATE_Pin,GPIO_PIN_RESET);
}
#if MESC_ROTATE_TRACE
typedef struct {
  uint32_t valid,reason,stop_period,record_count,edge_before,edge_after;
} rotate_stop_marker_t;
_Static_assert(sizeof(rotate_stop_marker_t)==24,"停机标记布局变化");
static volatile rotate_stop_marker_t rotate_stop_marker;
#endif

static void run_finish(uint32_t reason)
{
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  foc_run_emergency_off();
#if MESC_ROTATE_TRACE
  const bool mark=run_state.active;
#endif
#if MESC_BRIDGE_PWM_DRY || MESC_BRIDGE_PROBE
  mesc_adc_finish(reason);
#endif
#if FOC_INDUCTANCE_DRY
  motor_inductance_capture_finish(reason);
#endif
  observer_job.pending=false;SCB->ICSR=SCB_ICSR_PENDSVCLR_Msk;
  run_starting=false;
  run_state.active=false;run_state.armed=false;run_state.bridge=false;run_state.done=true;
#if MESC_BRIDGE_PROBE
  run_state.bridge_sampled=false;
#endif
  if (!run_state.reason) run_state.reason=reason;
  run_state.pending.valid=false;run_state.control.pi.integral_d=run_state.control.pi.integral_q=0;
  motor_current_stream_end(&run_state.stream);
  foc_epoch_stop();foc_bus_release();
  if (run_state.watch_owned) {
    TIM5->DIER=TIM5->CR1=0U;HAL_NVIC_DisableIRQ(TIM5_IRQn);HAL_NVIC_ClearPendingIRQ(TIM5_IRQn);
    __HAL_RCC_TIM5_FORCE_RESET();__HAL_RCC_TIM5_RELEASE_RESET();__HAL_RCC_TIM5_CLK_DISABLE();
    run_state.watch_owned=false;
  }
  htim1.Instance->CCR1=htim1.Instance->CCR2=htim1.Instance->CCR3=0U;
#if MESC_ROTATE_TRACE
  /* 原关断完成且读回通过后才发标记。后续 STOP 保留这次记录。 */
  if(mark && !htim1.Instance->CCER && !htim8.Instance->CCER &&
     !((htim1.Instance->BDTR|htim8.Instance->BDTR)&TIM_BDTR_MOE) &&
     !(GPIOE->IDR&(DRV1_EN_GATE_Pin|DRV2_EN_GATE_Pin))){
    rotate_stop_marker.reason=run_state.reason;
    rotate_stop_marker.stop_period=run_state.period;
    rotate_stop_marker.record_count=mesc_adc_record_count();
    const uint32_t before=DWT->CYCCNT;
    MOTOR1_ENC_Z_GPIO_Port->BSRR=MOTOR1_ENC_Z_Pin;
    __DSB();
    const uint32_t after=DWT->CYCCNT;
    rotate_stop_marker.edge_before=before;
    rotate_stop_marker.edge_after=after;
    rotate_stop_marker.valid=(MOTOR1_ENC_Z_GPIO_Port->IDR&MOTOR1_ENC_Z_Pin)!=0U;
  }
#endif
  __set_PRIMASK(saved);
}
#if MESC_BRIDGE_ROTATE
static __attribute__((noinline,noclone)) void run_tail_finish(uint32_t site,uint32_t actual,uint32_t expected,uint32_t period)
{
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  /* 先硬件关桥，故障值来自原检查的局部读取；清理后才写冻结记录。 */
  foc_run_emergency_off();
  const bool first=run_state.active && !run_state.reason && !run_state.tail_site;
  run_finish(FOC_RUN_TIMING);
  if(first){run_state.tail_site=site;run_state.tail_actual=actual;run_state.tail_expected=expected;run_state.tail_period=period;}
  __set_PRIMASK(saved);
}
#endif
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
static inline __attribute__((always_inline)) bool run_watch_safe(void)
{
  if(!run_state.watch_owned || (RCC->APB1LENR&RCC_APB1LENR_TIM5EN)==0U)return false;
  uint32_t changed=(htim1.Instance->CR1&TIM_CR1_CEN)^TIM_CR1_CEN;
  changed|=htim1.Instance->DIER^TIM_DIER_UIE;
  changed|=TIM5->CR1^TIM_CR1_CEN;changed|=TIM5->DIER^TIM_DIER_UIE;
  changed|=TIM5->PSC;changed|=TIM5->ARR^17999U;changed|=TIM5->SMCR;
  return !changed;
}
static inline __attribute__((always_inline)) uint32_t run_gpio_reuse(const volatile uint32_t *port,
  const volatile uint32_t *previous,uint32_t captured)
{
  return port==previous?captured:*port;
}
#endif
static bool run_live_safe(void)
{
  uint32_t reason=0U;
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
  // 同一GPIO端口的三个门驱信号共用本次快照，异端口仍各自读取。
  const uint32_t peer_pins=DRV2_EN_GATE_GPIO_Port->IDR;
  const uint32_t gate_pins=run_gpio_reuse(&DRV1_EN_GATE_GPIO_Port->IDR,&DRV2_EN_GATE_GPIO_Port->IDR,peer_pins);
  const uint32_t fault_pins=run_gpio_reuse(&DRV1_NFAULT_GPIO_Port->IDR,&DRV1_EN_GATE_GPIO_Port->IDR,gate_pins);
#if MESC_BRIDGE_PROBE && !FOC_INDUCTANCE_DRY
  if((run_state.bridge && !run_state.powered) || !run_peer_off() || htim1.Instance->CCER!=(run_state.bridge?RUN_CCER:0U) ||
    ((htim1.Instance->BDTR&TIM_BDTR_MOE)!=0U)!=run_state.bridge)reason=FOC_RUN_OUTPUT;
#else
  if(run_state.powered || run_state.bridge)reason=FOC_RUN_OUTPUT;
  else if(htim8.Instance->CCER || (htim8.Instance->BDTR&TIM_BDTR_MOE) ||
    (peer_pins&DRV2_EN_GATE_Pin) || htim1.Instance->CCER || (htim1.Instance->BDTR&TIM_BDTR_MOE))reason=FOC_RUN_OUTPUT;
#endif
#else
  if (
#if FOC_INDUCTANCE_DRY
      run_state.powered || run_state.bridge ||
#endif
      !run_peer_off() || htim1.Instance->CCER!=(run_state.bridge?RUN_CCER:0U) ||
      ((htim1.Instance->BDTR&TIM_BDTR_MOE)!=0U)!=run_state.bridge) reason=FOC_RUN_OUTPUT;
#endif
  else if ((USER_KEY4_N_GPIO_Port->IDR&USER_KEY4_N_Pin)==0U) reason=FOC_RUN_CANCEL;
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
  else if (!(fault_pins&DRV1_NFAULT_Pin) || !(gate_pins&DRV1_EN_GATE_Pin))reason=FOC_RUN_DRIVER;
#else
  else if ((DRV1_NFAULT_GPIO_Port->IDR&DRV1_NFAULT_Pin)==0U ||
      (DRV1_EN_GATE_GPIO_Port->IDR&DRV1_EN_GATE_Pin)==0U) reason=FOC_RUN_DRIVER;
#endif
#if FOC_SAME_FRAME_DRY || MESC_ADC_DRY
  else if (!run_watch_safe()) reason=FOC_RUN_TIMING;
#else
  else if ((htim1.Instance->CR1&TIM_CR1_CEN)==0U || htim1.Instance->DIER!=TIM_DIER_UIE ||
      !run_state.watch_owned || (RCC->APB1LENR&RCC_APB1LENR_TIM5EN)==0U ||
      TIM5->CR1!=TIM_CR1_CEN || TIM5->DIER!=TIM_DIER_UIE || TIM5->PSC!=0U ||
      TIM5->ARR!=17999U || TIM5->SMCR!=0U) reason=FOC_RUN_TIMING;
#endif
  if (reason) run_finish(reason);
  return reason==0U;
}
static bool run_safe(void)
{
  if (!run_live_safe()) return false;
  if (!run_mode()) {run_finish(FOC_RUN_TIMING);return false;}
  return true;
}
static bool run_update(volatile uint32_t *event,volatile uint32_t *status)
{
  *status=0U;__DSB();*event=TIM_EGR_UG;
  for (unsigned i=0U;i<64U;++i) {__DSB();if ((*status&TIM_SR_UIF)!=0U) {*status=0U;__DSB();return (*status&TIM_SR_UIF)==0U;}}
  return false;
}
bool foc_run_active(void) {return run_state.active;}
bool foc_run_arm(void)
{
  if (!run_idle() || run_state.reason) return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=false;
  run_state.armed_reference_ma=100U;run_state.armed_voltage_limit_mv=150U;
  run_state.armed_duration_ms=200U;run_state.armed=true;return true;
}
#if MESC_BRIDGE_PROBE
bool foc_run_bridge_arm(void)
{
  if(!run_idle() || run_state.reason)return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=MESC_PROBE_ROTATING;
  run_state.armed_reference_ma=MESC_PROBE_CURRENT_MA;run_state.armed_voltage_limit_mv=400U;
  run_state.armed_duration_ms=MESC_PROBE_DURATION_MS;run_state.armed=true;return true;
}
#endif
#if FOC_RESISTANCE_PROBE
bool foc_run_arm_resistance_probe(void)
{
  if (!run_idle() || run_state.reason) return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=false;
  run_state.armed_reference_ma=400U;run_state.armed_voltage_limit_mv=400U;
  run_state.armed_duration_ms=6000U;run_state.armed=true;return true;
}
#endif
bool foc_run_arm_rotation(void)
{
  if (!foc_run_arm()) return false;
  run_state.armed_rotation=true;run_state.armed_duration_ms=1000U;return true;
}
#if FOC_RESISTANCE_PHASE_MAP
bool foc_run_arm_resistance_phase_map(void)
{
  if (!run_idle() || run_state.reason) return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=false;
  run_state.armed_reference_ma=400U;run_state.armed_voltage_limit_mv=400U;
  run_state.armed_duration_ms=9600U;run_state.armed=true;return true;
}
#endif
bool foc_run_arm_rotation_200(void)
{
  if (!foc_run_arm_rotation()) return false;
  run_state.armed_reference_ma=200U;return true;
}
bool foc_run_arm_rotation_200_250(void)
{
  if (!foc_run_arm_rotation_200()) return false;
  run_state.armed_voltage_limit_mv=250U;return true;
}
bool foc_run_arm_rotation_long(void)
{
  if (!foc_run_arm_rotation_200_250()) return false;
  run_state.armed_duration_ms=5000U;return true;
}
bool foc_run_arm_rotation_400(void)
{
  if (!foc_run_arm_rotation_long()) return false;
  run_state.armed_reference_ma=400U;return true;
}
bool foc_run_arm_rotation_faster(void)
{
  if (!foc_run_arm_rotation_400()) return false;
  run_state.armed_voltage_limit_mv=400U;run_state.armed_duration_ms=10000U;return true;
}
bool foc_run_clear(void)
{
  if (!run_idle()) return false;
  run_state.armed=false;run_state.reason=0U;return true;
}
#if FOC_SPEED20_DIAGNOSTIC
bool foc_run_arm_speed20(void)
{
  if(!run_idle() || run_state.reason)return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=true;
  run_state.armed_reference_ma=400U;run_state.armed_voltage_limit_mv=400U;
  run_state.armed_duration_ms=15000U;run_state.armed=true;return true;
}
#if FOC_SPEED30_DIAGNOSTIC
bool foc_run_arm_speed30(void)
{
  if(!run_idle() || run_state.reason)return false;
  run_state.arm_tick=HAL_GetTick();run_state.armed_rotation=true;
  run_state.armed_reference_ma=400U;run_state.armed_voltage_limit_mv=MOTOR_SPEED_DIAGNOSTIC_MV;
  run_state.armed_duration_ms=MOTOR_SPEED_DIAGNOSTIC_MS;run_state.armed=true;return true;
}
#endif
#endif
void foc_run_stop(void)
{
  ++cancel_generation;
  run_finish(run_state.active || run_starting?FOC_RUN_CANCEL:0U);
}
#if FOC_PHASE_BENCH
#if !FOC_OBSERVER_LAG_CANDIDATE
#error 分帧PLL计时必须使用关桥硬锁配置
#endif
extern void phase_reset(void);
extern unsigned phase_capture_stage(void);
extern int phase_step(uint32_t period,uint32_t cycle,float alpha,float beta,float output[4]);
static uint32_t phase_bench_max[6],phase_bench_count[6],phase_bench_reason;
volatile uint32_t phase_bench_request;
bool foc_run_phase_bench(uint32_t generation)
{
  if (SystemCoreClock!=MOTOR_CORE_CLOCK_HZ || generation!=cancel_generation || !run_idle() ||
      (RCC->APB1LENR&(RCC_APB1LENR_TIM2EN|RCC_APB1LENR_TIM5EN))) return false;
  foc_run_stop();generation=cancel_generation;
  for (unsigned i=0;i<6;i++) phase_bench_max[i]=phase_bench_count[i]=0;
  phase_bench_reason=0;
#if FOC_TRANSFER_BENCH
  for(unsigned mode=0;mode<3 && !phase_bench_reason;mode++){
    uint32_t maximum=0,count=0;
#if FOC_TRANSFER_CHAIN_BENCH
    uint32_t stage_max[7]={0},coverage[5]={0};
    if(!motor_foc_chain_probe_reset(mode)){phase_bench_reason=FOC_RUN_MODEL;break;}
#endif
    for(unsigned n=0;n<4096;n++){
#if FOC_TRANSFER_CHAIN_BENCH
      motor_foc_chain_probe_prepare(n);
#else
      motor_foc_transfer_probe_prepare(mode,n);
#endif
      const uint32_t saved=__get_PRIMASK();__disable_irq();
      if(generation!=cancel_generation || !run_idle()){__set_PRIMASK(saved);phase_bench_reason=FOC_RUN_CANCEL;break;}
      const uint32_t begin=DWT->CYCCNT;
      const bool valid=
#if FOC_TRANSFER_CHAIN_BENCH
        motor_foc_chain_probe_step();
#else
        motor_foc_transfer_probe_step();
#endif
      const uint32_t elapsed=DWT->CYCCNT-begin;
#if FOC_TRANSFER_CHAIN_BENCH
      if(FOC_TRANSFER_CHAIN_PROFILE && valid)for(unsigned i=0;i<7;i++){
        const uint32_t span=motor_foc_chain_probe_profile[i+1U]-motor_foc_chain_probe_profile[i];
        if(span>stage_max[i])stage_max[i]=span;
      }
      if(valid){const unsigned stage=motor_foc_chain_probe_stage();if(stage<5)coverage[stage]++;}
#endif
      __set_PRIMASK(saved);
      count++;if(elapsed>maximum)maximum=elapsed;
      if(!valid || !elapsed || elapsed>=6000U){phase_bench_reason=!valid?FOC_RUN_MODEL:!elapsed?FOC_RUN_TIMING:FOC_RUN_MATH;break;}
      if(generation!=cancel_generation){phase_bench_reason=FOC_RUN_CANCEL;break;}
    }
    char text[180];const int length=snprintf(text,sizeof(text),
#if FOC_TRANSFER_CHAIN_BENCH
      "CHAINBENCH mode=%u count=%lu max=%lu reason=%lu budget=6000 synthetic_math=1 isr_commit_included=0 powered=0 takeover=0\r\n",
#else
      "TRANSFERBENCH mode=%u count=%lu max=%lu reason=%lu budget=6000 component_only=1 powered=0 takeover=0\r\n",
#endif
      mode,(unsigned long)count,(unsigned long)maximum,(unsigned long)phase_bench_reason);
    if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t*)text,(uint16_t)length,100U);
#if FOC_TRANSFER_CHAIN_BENCH
    char stages[224];const int size=snprintf(stages,sizeof(stages),"CHAINSTAGES mode=%u current=%lu execution=%lu observer=%lu handover=%lu transfer=%lu control=%lu pwm=%lu profiling=1\r\n",mode,(unsigned long)stage_max[0],(unsigned long)stage_max[1],(unsigned long)stage_max[2],(unsigned long)stage_max[3],(unsigned long)stage_max[4],(unsigned long)stage_max[5],(unsigned long)stage_max[6]);
    if(FOC_TRANSFER_CHAIN_PROFILE && size>0 && (size_t)size<sizeof(stages))HAL_UART_Transmit(&huart3,(uint8_t*)stages,(uint16_t)size,100U);
    const int instrumentation=snprintf(stages,sizeof(stages),"CHAININSTR mode=%u internal_profile=%u outer_budget=6000\r\n",mode,FOC_TRANSFER_CHAIN_PROFILE);
    if(instrumentation>0 && (size_t)instrumentation<sizeof(stages))HAL_UART_Transmit(&huart3,(uint8_t*)stages,(uint16_t)instrumentation,100U);
    const int covered=snprintf(stages,sizeof(stages),"CHAINCOVER mode=%u open=%lu confirm=%lu blend=%lu estimate=%lu fault=%lu\r\n",mode,(unsigned long)coverage[0],(unsigned long)coverage[1],(unsigned long)coverage[2],(unsigned long)coverage[3],(unsigned long)coverage[4]);
    if(covered>0 && (size_t)covered<sizeof(stages))HAL_UART_Transmit(&huart3,(uint8_t*)stages,(uint16_t)covered,100U);
#endif
  }
  foc_run_stop();return !phase_bench_reason && run_idle();
#endif
  for (unsigned scenario=0;scenario<4 && !phase_bench_reason;scenario++) {
    phase_reset();
    for (unsigned n=0;n<4096;n++) {
      const bool fault=(scenario>=2U && (n==520U || n==1500U));
      const float theta=(scenario&1U?-1.f:1.f)*62.8318531f*((float)n+.5f)*.00005f;
      const float phase=theta+(scenario&1U?-1.57079633f:1.57079633f)+.18f*sinf(6*theta);
      const float alpha=fault?NAN:.1f*cosf(phase),beta=.1f*sinf(phase);
      const unsigned stage=n==3000U?5U:fault?4U:phase_capture_stage();
      float output[4];
      const uint32_t saved=__get_PRIMASK();__disable_irq();
      if (generation!=cancel_generation || !run_idle()) {
        __set_PRIMASK(saved);phase_bench_reason=FOC_RUN_CANCEL;break;
      }
      const uint32_t begin=DWT->CYCCNT;
      if (stage==5U) phase_reset();
      else (void)phase_step(n,0xffff0000U+n*24000U,alpha,beta,output);
      const uint32_t elapsed=DWT->CYCCNT-begin;
      __set_PRIMASK(saved);
      ++phase_bench_count[stage];
      if (elapsed>phase_bench_max[stage]) phase_bench_max[stage]=elapsed;
      if (!elapsed) {phase_bench_reason=FOC_RUN_TIMING;break;}
      if (elapsed>=6000U) {phase_bench_reason=FOC_RUN_MATH;break;}
      if (generation!=cancel_generation) {phase_bench_reason=FOC_RUN_CANCEL;break;}
    }
  }
  foc_run_stop();
  char text[160];
  for (unsigned i=0;i<6;i++) {
    const int length=snprintf(text,sizeof(text),"PHASEBENCH stage=%u count=%lu max=%lu reason=%lu budget=6000 standalone=1 powered=0 takeover=0\r\n",
      i,(unsigned long)phase_bench_count[i],(unsigned long)phase_bench_max[i],(unsigned long)phase_bench_reason);
    if (length>0 && (size_t)length<sizeof(text)) HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
  return !phase_bench_reason && run_idle();
}
#endif
static bool run_adc_mode(void)
{
#if MESC_BRIDGE_ROTATE
  /* 配置不跨帧缓存；本次各读一次，保留所有原位条件。 */
  const uint32_t common=ADC12_COMMON->CCR;
  const uint32_t u=hadc1.Instance->JSQR,v=hadc2.Instance->JSQR;
  return (common&(ADC_CCR_DUAL|ADC_CCR_PRESC))==(ADC_DUALMODE_INJECSIMULT|ADC_CLOCK_ASYNC_DIV2) &&
    ((u|v)&ADC_JSQR_JL)==0U &&
    (u&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
    (v&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
    (u&ADC_JSQR_JEXTEN)!=0U && (v&ADC_JSQR_JEXTEN)!=0U;
#else
  return (ADC12_COMMON->CCR&ADC_CCR_DUAL)==ADC_DUALMODE_INJECSIMULT &&
    (ADC12_COMMON->CCR&ADC_CCR_PRESC)==ADC_CLOCK_ASYNC_DIV2 &&
    ((hadc1.Instance->JSQR|hadc2.Instance->JSQR)&ADC_JSQR_JL)==0U &&
    (hadc1.Instance->JSQR&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
    (hadc2.Instance->JSQR&ADC_JSQR_JEXTSEL)==(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) &&
    (hadc1.Instance->JSQR&ADC_JSQR_JEXTEN)!=0U && (hadc2.Instance->JSQR&ADC_JSQR_JEXTEN)!=0U;
#endif
}
uint32_t foc_run_generation(void) {return cancel_generation;}
static bool run_start(bool powered,uint32_t generation,bool rotating,unsigned reference_ma,unsigned voltage_limit_mv,unsigned duration_ms)
{
  const uint32_t initial_mask=__get_PRIMASK();__disable_irq();
  const bool permit=run_state.armed && run_state.armed_rotation==rotating &&
    run_state.armed_reference_ma==reference_ma && run_state.armed_voltage_limit_mv==voltage_limit_mv &&
    run_state.armed_duration_ms==duration_ms &&
    HAL_GetTick()-run_state.arm_tick<3000U;
  run_state.armed=false;
#if FOC_INDUCTANCE_DRY
#if MESC_BRIDGE_PROBE
  if(powered || rotating!=MESC_PROBE_ROTATING || reference_ma!=MESC_PROBE_CURRENT_MA || voltage_limit_mv!=400U || duration_ms!=MESC_PROBE_DURATION_MS){
#else
  if(powered || rotating || reference_ma!=100U || voltage_limit_mv!=150U || duration_ms!=MOTOR_INDUCTANCE_MAX_MS){
#endif
    __set_PRIMASK(initial_mask);return false;
  }
#endif
#if FOC_SAME_FRAME_DRY
  if(powered || !rotating || reference_ma!=400U || voltage_limit_mv!=400U || duration_ms!=10000U){
    __set_PRIMASK(initial_mask);return false;
  }
#endif
#if FOC_SPEED20_DIAGNOSTIC
  if(!rotating || reference_ma!=400U || voltage_limit_mv!=MOTOR_SPEED_DIAGNOSTIC_MV || duration_ms!=MOTOR_SPEED_DIAGNOSTIC_MS) {
    __set_PRIMASK(initial_mask);return false;
  }
#elif FOC_PHASE_TRACE_LONG
  if(!rotating || reference_ma!=400U || voltage_limit_mv!=400U || duration_ms!=10000U) {
    __set_PRIMASK(initial_mask);return false;
  }
#endif
  const bool resistance_probe=
#if FOC_RESISTANCE_PROBE
    !rotating && reference_ma==400U && voltage_limit_mv==400U && duration_ms==MOTOR_RESISTANCE_PROBE_FRAMES/20U;
  if (!resistance_probe) {__set_PRIMASK(initial_mask);return false;}
#else
    false;
#endif
#if FOC_OBSERVER_LAG_CANDIDATE
  if (powered) {__set_PRIMASK(initial_mask);return false;}
#endif
#if FOC_PHASE_CAPTURE
#if FOC_SPEED20_DIAGNOSTIC
  if(powered && (!rotating || reference_ma!=400U || voltage_limit_mv!=MOTOR_SPEED_DIAGNOSTIC_MV || duration_ms!=MOTOR_SPEED_DIAGNOSTIC_MS)) {
#else
  if (powered && (!rotating || reference_ma!=400U || voltage_limit_mv!=400U || duration_ms!=10000U)) {
#endif
    __set_PRIMASK(initial_mask);return false;
  }
#endif
#if MESC_BRIDGE_PROBE
  const bool profile=rotating==MESC_PROBE_ROTATING && reference_ma==MESC_PROBE_CURRENT_MA && voltage_limit_mv==400U && duration_ms==MESC_PROBE_DURATION_MS;
#elif FOC_SPEED20_DIAGNOSTIC
  const bool profile=rotating && reference_ma==400U && voltage_limit_mv==MOTOR_SPEED_DIAGNOSTIC_MV && duration_ms==MOTOR_SPEED_DIAGNOSTIC_MS;
#else
  const bool profile=resistance_probe || (!rotating && reference_ma==100U && voltage_limit_mv==150U &&
    duration_ms==
#if DRV8301_INJECTION_WINDOW_DRY
    MOTOR_INDUCTANCE_MAX_MS
#else
    200U
#endif
    ) ||
    (rotating && duration_ms==1000U && ((reference_ma==100U && voltage_limit_mv==150U) ||
      (reference_ma==200U && (voltage_limit_mv==150U || voltage_limit_mv==250U)))) ||
    (rotating && (reference_ma==200U || reference_ma==400U) && voltage_limit_mv==250U && duration_ms==5000U) ||
    (rotating && reference_ma==400U && voltage_limit_mv==400U && duration_ms==10000U);
#endif
  if (!profile ||
#if !MESC_BRIDGE_PROBE
      (!rotating && reference_ma!=100U && !resistance_probe) ||
#endif
      generation!=cancel_generation || !run_idle() || run_state.reason || !run_mode() || !run_adc_mode() ||
      (RCC->APB1LENR&(RCC_APB1LENR_TIM2EN|RCC_APB1LENR_TIM5EN))!=0U || (powered && !permit)) {
    __set_PRIMASK(initial_mask);return false;
  }
  run_starting=true;
#if FOC_INDUCTANCE_DRY || MESC_BRIDGE_PROBE
  motor_inductance_capture_reset();
#endif
  observer_job.pending=false;SCB->ICSR=SCB_ICSR_PENDSVCLR_Msk;
  __set_PRIMASK(initial_mask);
  if (HAL_ADCEx_InjectedStop_IT(&hadc1)!=HAL_OK || HAL_ADCEx_InjectedStop(&hadc2)!=HAL_OK || !drv8301_init()) {
    run_finish(FOC_RUN_DRIVER);return false;
  }
  if (generation!=cancel_generation) {run_finish(FOC_RUN_CANCEL);return false;}
  run_state=(run_state_t){.powered=powered,.rotating=rotating,.reference_ma=reference_ma,
    .voltage_limit_mv=voltage_limit_mv,.duration_ms=duration_ms,.vdda_mv=adc3_vdda_mv};
#if FOC_RESISTANCE_PROBE
  motor_resistance_probe_reset();
#endif
#if FOC_PHASE_TRACE
  motor_phase_trace_reset();
#endif
  motor_foc_shadow_config_t control_config=run_config;
  control_config.pi.voltage_limit_v=voltage_limit_mv==600U?.6f:voltage_limit_mv==400U?.4f:voltage_limit_mv==250U?.25f:.15f;
  if (!motor_foc_shadow_init(&run_state.control,&control_config) || !motor_pwm_execution_init(&run_state.execution,&execution_config)) {
    run_finish(FOC_RUN_MATH);return false;
  }
  if (rotating && !motor_foc_run_shadow_init_duration(&run_state.rotation,1,duration_ms)) {run_finish(FOC_RUN_MODEL);return false;}
#if FOC_SAME_FRAME_DRY
  if(!motor_foc_same_frame_init(&run_state.same)){run_finish(FOC_RUN_MODEL);return false;}
#endif
  htim1.Instance->DIER=0U;htim1.Instance->CNT=0U;
  htim1.Instance->CCR1=htim1.Instance->CCR2=htim1.Instance->CCR3=0U;
  if (!run_update(&htim1.Instance->EGR,&htim1.Instance->SR)) {run_finish(FOC_RUN_TIMING);return false;}
  __HAL_ADC_CLEAR_FLAG(&hadc1,ADC_FLAG_JEOC|ADC_FLAG_JEOS|ADC_FLAG_JQOVF);
  __HAL_ADC_CLEAR_FLAG(&hadc2,ADC_FLAG_JEOC|ADC_FLAG_JEOS|ADC_FLAG_JQOVF);
#if MESC_HOLD_VOLTAGE
  if (!mesc_hold_voltage_start()) {run_finish(FOC_RUN_ADC);return false;}
#endif
  if (HAL_ADCEx_InjectedStart(&hadc2)!=HAL_OK || HAL_ADCEx_InjectedStart_IT(&hadc1)!=HAL_OK || !foc_epoch_start()) {
    run_finish(FOC_RUN_ADC);return false;
  }
  __HAL_RCC_TIM5_CLK_ENABLE();__HAL_RCC_TIM5_FORCE_RESET();__HAL_RCC_TIM5_RELEASE_RESET();run_state.watch_owned=true;
  TIM5->CR1=TIM5->CR2=TIM5->SMCR=TIM5->DIER=TIM5->CCER=0U;
  TIM5->PSC=0U;TIM5->ARR=17999U;
  if (!run_update(&TIM5->EGR,&TIM5->SR)) {run_finish(FOC_RUN_TIMING);return false;}
  TIM5->CNT=0U;
  foc_bus_acquire(0U);
  const motor_current_window_t window={6000,2790,3210,5820};
  if (!motor_current_stream_begin(&run_state.stream,&window,DWT->CYCCNT,72000U,64U)) {run_finish(FOC_RUN_ADC);return false;}
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  if (generation!=cancel_generation || !run_pins() || !run_peer_off()) {
    run_finish(FOC_RUN_CANCEL);__set_PRIMASK(saved);return false;
  }
#if MESC_ROTATE_TRACE
  HAL_NVIC_DisableIRQ(EXTI0_IRQn);
  MOTOR1_ENC_Z_GPIO_Port->BSRR=(uint32_t)MOTOR1_ENC_Z_Pin<<16U;
  const GPIO_InitTypeDef marker={.Pin=MOTOR1_ENC_Z_Pin,.Mode=GPIO_MODE_OUTPUT_PP,.Speed=GPIO_SPEED_FREQ_LOW};
  HAL_GPIO_Init(MOTOR1_ENC_Z_GPIO_Port,&marker);
  rotate_stop_marker=(rotate_stop_marker_t){0};
#endif
  run_state.start_tick=HAL_GetTick();run_state.active=true;run_starting=false;
  HAL_NVIC_SetPriority(PendSV_IRQn,2U,0U);
  HAL_NVIC_SetPriority(TIM5_IRQn,0U,0U);HAL_NVIC_ClearPendingIRQ(TIM5_IRQn);HAL_NVIC_EnableIRQ(TIM5_IRQn);
  HAL_NVIC_SetPriority(TIM1_UP_IRQn,1U,0U);HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
  TIM5->DIER=TIM_DIER_UIE;TIM5->CR1=TIM_CR1_CEN;
  htim1.Instance->DIER=TIM_DIER_UIE;SET_BIT(htim1.Instance->CR1,TIM_CR1_CEN);
  __set_PRIMASK(saved);
  if (!run_safe()) return false;
  return true;
}
bool foc_run_start(bool powered,uint32_t generation)
{
#if DRV8301_INJECTION_WINDOW_DRY
  return run_start(powered,generation,false,100U,150U,MOTOR_INDUCTANCE_MAX_MS);
#else
  return run_start(powered,generation,false,100U,150U,200U);
#endif
}
#if MESC_BRIDGE_PROBE
bool foc_run_bridge_start(bool powered,uint32_t generation){return run_start(powered,generation,MESC_PROBE_ROTATING,MESC_PROBE_CURRENT_MA,400U,MESC_PROBE_DURATION_MS);}
#endif
bool foc_run_rotate(bool powered,uint32_t generation) {return run_start(powered,generation,true,100U,150U,1000U);}
bool foc_run_rotate_200(bool powered,uint32_t generation) {return run_start(powered,generation,true,200U,150U,1000U);}
bool foc_run_rotate_200_250(bool powered,uint32_t generation) {return run_start(powered,generation,true,200U,250U,1000U);}
bool foc_run_rotate_long(bool powered,uint32_t generation) {return run_start(powered,generation,true,200U,250U,5000U);}
bool foc_run_rotate_400(bool powered,uint32_t generation) {return run_start(powered,generation,true,400U,250U,5000U);}
bool foc_run_rotate_faster(bool powered,uint32_t generation) {return run_start(powered,generation,true,400U,400U,10000U);}
#if FOC_SPEED20_DIAGNOSTIC
bool foc_run_speed20(bool powered,uint32_t generation) {return run_start(powered,generation,true,400U,400U,15000U);}
#if FOC_SPEED30_DIAGNOSTIC
bool foc_run_speed30(bool powered,uint32_t generation) {return run_start(powered,generation,true,400U,MOTOR_SPEED_DIAGNOSTIC_MV,MOTOR_SPEED_DIAGNOSTIC_MS);}
#endif
#endif
#if FOC_RESISTANCE_PROBE
bool foc_run_resistance_probe(bool powered,uint32_t generation) {return run_start(powered,generation,false,400U,400U,6000U);}
#endif
#if FOC_RESISTANCE_PHASE_MAP
bool foc_run_resistance_phase_map(bool powered,uint32_t generation) {return run_start(powered,generation,false,400U,400U,9600U);}
#endif
#if !MESC_CONTROL_ADC_DRY || MESC_CONTROL_PWM_DRY
static bool run_submit(const motor_pwm_plan_t *plan,const motor_current_frame_t *frame)
{
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  uint32_t before=0U,after=0U;
  const uint32_t begin=DWT->CYCCNT,first=htim1.Instance->CNT;
  bool valid=run_state.active && run_safe() && !run_state.pending.valid && plan->valid && plan->shadow_only &&
    plan->source_period==frame->period_id && plan->target_period-frame->period_id==1U && plan->cycle==frame->cycle &&
    foc_epoch_snapshot(&before) && before==run_state.period && before==frame->period_id &&
    first>=3210U && first<5820U && (htim1.Instance->SR&TIM_SR_UIF)==0U;
  for (unsigned i=0U;i<3U;++i) valid=valid && plan->duty[i]>=180U && (uint32_t)plan->duty[i]+180U<=2790U;
  if (valid) {
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,plan->duty[0]);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,plan->duty[1]);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,plan->duty[2]);__DSB();
    // 临界区只写CCR1..3；模式已在写前核对，写后重查动态安全条件和读回。
    valid=run_state.active && run_live_safe() && foc_epoch_snapshot(&after) && after==before &&
      htim1.Instance->CNT>=first && htim1.Instance->CNT<5820U && (htim1.Instance->SR&TIM_SR_UIF)==0U &&
      htim1.Instance->CCR1==plan->duty[0] && htim1.Instance->CCR2==plan->duty[1] && htim1.Instance->CCR3==plan->duty[2] &&
      DWT->CYCCNT-frame->cycle<MOTOR_FOC_PERIOD_CYCLES && DWT->CYCCNT-begin<MOTOR_FOC_PERIOD_CYCLES;
  }
  if (valid) {run_state.pending=*plan;++run_state.plans;} else run_finish(FOC_RUN_TIMING);
  __set_PRIMASK(saved);return valid;
}
#endif
static unsigned run_record_stride(void)
{
#if FOC_SPEED20_DIAGNOSTIC
  return FOC_SPEED30_DIAGNOSTIC?3750U:2813U;
#endif
#if FOC_RESISTANCE_PROBE
  return 1000U;
#endif
  return run_state.duration_ms==10000U?1875U:run_state.duration_ms==5000U?1000U:run_state.rotating?200U:40U;
}
#if FOC_INDUCTANCE_DRY || MESC_BRIDGE_PROBE
#if MESC_CONTROL_PWM_DRY
static __attribute__((noinline,noclone)) bool run_inductance_frame(const motor_current_frame_t *frame,const foc_bus_record_t *delivery,uint16_t counter,uint32_t entry)
{
  const uint32_t begin=DWT->CYCCNT;motor_foc_observation_t current;
  if(delivery->bus_mv<4000U || delivery->bus_mv>14000U){run_finish(FOC_RUN_BUS);return true;}
  if(!motor_foc_observe(frame,run_state.vdda_mv,NULL,&current)){run_finish(FOC_RUN_MATH);return true;}
  const float inner=run_config.pi.current_limit_a*.7f;
  if(!(fabsf(current.alpha)<=inner && fabsf(current.beta)<=inner) &&
     hypotf(current.alpha,current.beta)>run_config.pi.current_limit_a){run_finish(FOC_RUN_OVERCURRENT);return true;}
  const bool applied=run_state.applied.valid;
  if(run_state.pending.valid || (run_state.plans && !applied) ||
    (applied && (run_state.applied.target_period!=frame->period_id ||
      htim1.Instance->CCR1!=run_state.applied.duty[0] || htim1.Instance->CCR2!=run_state.applied.duty[1] || htim1.Instance->CCR3!=run_state.applied.duty[2])) ||
    (!applied && (htim1.Instance->CCR1 || htim1.Instance->CCR2 || htim1.Instance->CCR3))){run_finish(FOC_RUN_TIMING);return true;}
#if MESC_BRIDGE_PROBE
  const bool bridge_on=htim1.Instance->CCER==RUN_CCER && (htim1.Instance->BDTR&TIM_BDTR_MOE)!=0U;
  motor_pwm_execution_input_t execution;
  /* 普通RAM按字清零，避免指定初始化器生成逐字节Flash memset。 */
  motor_foc_clear(&execution,sizeof(execution));
  execution.period=frame->period_id;execution.cycle=frame->cycle;
  execution.command_period=applied?run_state.applied.target_period:0;
  execution.bus_begin=delivery->delivery_begin;execution.bus_end=delivery->delivery_end;
  execution.counter=counter;execution.bus_v=delivery->bus_mv*.001f;
  execution.source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL;execution.valid=execution.bus_valid=true;
  execution.submission_confirmed=execution.update_observed=applied;execution.bridge_enabled=bridge_on;
  execution.bridge_continuous=bridge_on && run_state.bridge_sampled;
  for(unsigned i=0;i<3;i++)execution.compare[i]=applied?run_state.applied.duty[i]:0;
#elif MESC_BRIDGE_PWM_DRY
  /* 桥实际关闭：首次无applied不声称提交确认，后续只读取原后端确认。 */
  motor_pwm_execution_input_t execution={.period=frame->period_id,.cycle=frame->cycle,
    .command_period=applied?run_state.applied.target_period:0,.bus_begin=delivery->delivery_begin,
    .bus_end=delivery->delivery_end,.counter=counter,.bus_v=delivery->bus_mv*.001f,
    .source=MOTOR_PWM_VOLTAGE_EXECUTION_MODEL,.valid=true,.bus_valid=true,
    .submission_confirmed=applied,.update_observed=applied,.bridge_enabled=false,.bridge_continuous=false};
  for(unsigned i=0;i<3;i++)execution.compare[i]=applied?run_state.applied.duty[i]:0;
#else
  /* 首帧1500仅预热种子，无已计算电压区间；随后读取原后端确认的比较值。
   * 关桥时source始终SYNTHETIC，不能据此声称实际施加了相电压。 */
  motor_pwm_execution_input_t execution={.period=frame->period_id,.cycle=frame->cycle,.command_period=frame->period_id,
    .bus_begin=delivery->delivery_begin,.bus_end=delivery->delivery_end,.counter=counter,.bus_v=delivery->bus_mv*.001f,
    .source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,
    .bridge_enabled=true,.bridge_continuous=true};
  for(unsigned i=0;i<3;i++)execution.compare[i]=applied?run_state.applied.duty[i]:1500U;
#endif
  const motor_current_pi_bus_t bus={execution.bus_v,execution.bus_begin,true};motor_pwm_plan_t plan;
  const bool valid=mesc_adc_plan(frame,run_state.vdda_mv,&execution,&bus,DWT->CYCCNT,&plan);
  const uint32_t math=DWT->CYCCNT-begin;
  if(math>run_state.math_max)run_state.math_max=math;
  if(!valid || !math || math>=MOTOR_FOC_BUDGET_CYCLES){run_finish(!math || math>=MOTOR_FOC_BUDGET_CYCLES?FOC_RUN_MATH:FOC_RUN_MODEL);return true;}
  if(!run_submit(&plan,frame))return true;
#if MESC_BRIDGE_PROBE
  if(run_state.active)run_state.bridge_sampled=bridge_on;
#endif
  run_state.model_count=mesc_adc_math_frames();
#if MESC_BRIDGE_ROTATE
  if(run_state.active){
    uint32_t value=TIM2->CNT;
    if(value!=frame->period_id)run_tail_finish(1,value,frame->period_id,frame->period_id);
    else if((value=htim1.Instance->CNT)>=5820U)run_tail_finish(2,value,5820U,frame->period_id);
    else if((value=htim1.Instance->SR&TIM_SR_UIF)!=0U)run_tail_finish(3,value,0U,frame->period_id);
    else if((value=DWT->CYCCNT-frame->cycle)>=MOTOR_FOC_PERIOD_CYCLES)run_tail_finish(4,value,MOTOR_FOC_PERIOD_CYCLES,frame->period_id);
  }
#else
  if(run_state.active && (TIM2->CNT!=frame->period_id || htim1.Instance->CNT>=5820U ||
     (htim1.Instance->SR&TIM_SR_UIF)!=0U || DWT->CYCCNT-frame->cycle>=MOTOR_FOC_PERIOD_CYCLES))run_finish(FOC_RUN_TIMING);
#endif
  const uint32_t body=DWT->CYCCNT-entry;if(body>run_state.body_max)run_state.body_max=body;
  return true;
}
#else
static __attribute__((noinline,noclone)) bool run_inductance_frame(const motor_current_frame_t *frame,const foc_bus_record_t *delivery,uint16_t counter,uint32_t entry)
{
  const uint32_t begin=DWT->CYCCNT;motor_foc_observation_t current;
  if(delivery->bus_mv<4000U || delivery->bus_mv>14000U){run_finish(FOC_RUN_BUS);return true;}
  if(!motor_foc_observe(frame,run_state.vdda_mv,NULL,&current)){run_finish(FOC_RUN_MATH);return true;}
#if MESC_CONTROL_ADC_DRY
  /* 0.7方框严格在2A圆内；其余输入仍走原hypot边界判定。 */
  const float inner=run_config.pi.current_limit_a*.7f;
  if(!(fabsf(current.alpha)<=inner && fabsf(current.beta)<=inner) &&
     hypotf(current.alpha,current.beta)>run_config.pi.current_limit_a){run_finish(FOC_RUN_OVERCURRENT);return true;}
#else
  if(hypotf(current.alpha,current.beta)>run_config.pi.current_limit_a){run_finish(FOC_RUN_OVERCURRENT);return true;}
#endif
  const uint32_t checked_cycles=DWT->CYCCNT-begin;
  if(checked_cycles>run_state.math_max)run_state.math_max=checked_cycles;
  if(checked_cycles>=MOTOR_FOC_BUDGET_CYCLES){run_finish(FOC_RUN_MATH);return true;}
  const motor_pwm_plan_t plan={.duty={1500,1500,1500},.sample={6000,2790,3210,5820},
    .source_period=frame->period_id,.target_period=frame->period_id+1U,.cycle=frame->cycle,.valid=true,.shadow_only=true};
#if MESC_CONTROL_ADC_DRY
  /* 新阶段不提交模拟占空；CCR1..3必须保持零，只有ADC触发定时器运行。 */
  (void)plan;
  if(htim1.Instance->CCR1 || htim1.Instance->CCR2 || htim1.Instance->CCR3 || run_state.pending.valid){run_finish(FOC_RUN_OUTPUT);return true;}
#else
  if(!run_submit(&plan,frame))return true;
#endif
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  if(!run_state.active){__set_PRIMASK(saved);return true;}
  motor_inductance_record_t captured={.period=frame->period_id,.frame_cycle=frame->cycle,
    .applied_period=run_state.applied.target_period,.bus_mv=delivery->bus_mv,
    .bus_begin=delivery->delivery_begin,.bus_end=delivery->delivery_end,
    .raw_u=frame->raw_u,.raw_v=frame->raw_v,.offset_u=run_state.stream.offset_u,.offset_v=run_state.stream.offset_v,
    .vdda_mv=(uint16_t)run_state.vdda_mv,.counter=counter,.source=1,
    .applied_valid=run_state.applied.valid,.submitted_valid=run_state.pending.valid,
    .sign_mask=(uint8_t)(run_current_sign(current.phase_a)|(run_current_sign(current.phase_b)<<2U)|(run_current_sign(current.phase_c)<<4U))};
  for(unsigned i=0;i<3;i++)captured.compare[i]=run_state.applied.duty[i];
#if MESC_CONTROL_ADC_DRY
  /* source=1明确为模拟值；不声称CCR装载、真实桥连续或实测电压。 */
  captured.applied_valid=run_state.plans!=0;captured.applied_period=run_state.plans?frame->period_id:0;
  captured.submitted_valid=1;
  for(unsigned i=0;i<3;i++)captured.compare[i]=run_state.plans?1500U:0U;
#endif
  if(!run_safe() || !run_state.active){__set_PRIMASK(saved);return true;}
#if DRV8301_INJECTION_WINDOW_DRY
  if((frame->period_id-64U)%MOTOR_INDUCTANCE_STRIDE==0U)
#endif
  if(!motor_inductance_capture_push(&captured))run_finish(FOC_RUN_MODEL);
#if MESC_CONTROL_ADC_DRY
  if(run_state.active)run_state.plans++;
  if(htim1.Instance->CCR1 || htim1.Instance->CCR2 || htim1.Instance->CCR3)run_finish(FOC_RUN_OUTPUT);
#endif
  const uint32_t total=DWT->CYCCNT-begin;
  if(total>run_state.math_max)run_state.math_max=total;
  if(run_state.active && total>=MOTOR_FOC_BUDGET_CYCLES)run_finish(FOC_RUN_MATH);
  if(run_state.active && (TIM2->CNT!=frame->period_id || htim1.Instance->CNT>=5820U ||
     (htim1.Instance->SR&TIM_SR_UIF)!=0U || DWT->CYCCNT-frame->cycle>=MOTOR_FOC_PERIOD_CYCLES))run_finish(FOC_RUN_TIMING);
  const uint32_t body=DWT->CYCCNT-entry;if(body>run_state.body_max)run_state.body_max=body;
  __set_PRIMASK(saved);return true;
}
#endif
#endif
bool foc_run_adc_irq(void)
{
  if (!run_state.active) return false;
  const uint32_t entry=DWT->CYCCNT;
  if (observer_job.pending) {run_finish(FOC_RUN_TIMING);return true;}
  const uint32_t flags1=hadc1.Instance->ISR,flags2=hadc2.Instance->ISR;
  uint32_t epoch=0U;
  if (!run_safe()) return true;
  if (!(flags1&ADC_FLAG_JEOS) || !(flags2&ADC_FLAG_JEOS) || ((flags1|flags2)&ADC_FLAG_JQOVF)!=0U ||
      (hadc1.Instance->IER&ADC_FLAG_JEOS)==0U ||
      ((flags1&hadc1.Instance->IER)&~(ADC_FLAG_JEOC|ADC_FLAG_JEOS))!=0U ||
      ((flags2&hadc2.Instance->IER)&~(ADC_FLAG_JEOC|ADC_FLAG_JEOS))!=0U ||
      ((hadc1.State|hadc2.State)&HAL_ADC_STATE_ERROR_INTERNAL)!=0U || !run_adc_mode() ||
      !foc_epoch_snapshot(&epoch) || epoch!=run_state.period || (htim1.Instance->SR&TIM_SR_UIF)!=0U) {
    run_finish(FOC_RUN_ADC);return true;
  }
#if MESC_BRIDGE_ROTATE
  const uint16_t u=foc_adc_read_rank1(&hadc1);
  const uint16_t v=foc_adc_read_rank1(&hadc2);
#else
  const uint16_t u=(uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1,ADC_INJECTED_RANK_1);
  const uint16_t v=(uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2,ADC_INJECTED_RANK_1);
#endif
  __HAL_ADC_CLEAR_FLAG(&hadc1,ADC_FLAG_JEOC|ADC_FLAG_JEOS);
  __HAL_ADC_CLEAR_FLAG(&hadc2,ADC_FLAG_JEOC|ADC_FLAG_JEOS);
  SET_BIT(hadc1.State,HAL_ADC_STATE_INJ_EOC);SET_BIT(hadc2.State,HAL_ADC_STATE_INJ_EOC);
  if (!u || !v || u==UINT16_MAX || v==UINT16_MAX) {run_finish(FOC_RUN_ADC);return true;}
  foc_bus_capture(run_state.period);
  for (unsigned i=0U;i<256U && htim1.Instance->CNT<3210U;++i) if (!run_safe()) return true;
  const uint32_t cycle=DWT->CYCCNT;
  const uint16_t counter=(uint16_t)htim1.Instance->CNT;
  if (counter<3210U || counter>=5820U || !motor_current_stream_push(&run_state.stream,run_state.period,cycle,counter,u,v,true)) {
    run_finish(FOC_RUN_TIMING);return true;
  }
  if ((TIM5->SR&TIM_SR_UIF)!=0U) {run_finish(FOC_RUN_TIMEOUT);return true;}
  TIM5->CNT=0U;
  ++run_state.frames;
  const motor_current_frame_t frame=run_state.stream.frame;
  if (!frame.valid) return true;
  const int32_t deltas[3]={frame.delta_u,frame.delta_v,frame.delta_w};
  for (unsigned i=0U;i<3U;++i) {
    const uint32_t magnitude=deltas[i]<0?(uint32_t)-deltas[i]:(uint32_t)deltas[i];
    if (magnitude>run_state.peak_raw) run_state.peak_raw=magnitude;
    if (magnitude>3500U) {run_finish(FOC_RUN_OVERCURRENT);return true;}
  }
  foc_bus_record_t delivery;
  if (!foc_bus_get(cycle,MOTOR_FOC_PERIOD_CYCLES,&delivery)) {run_finish(FOC_RUN_BUS);return true;}
  run_state.bus_mv=delivery.bus_mv;
#if FOC_INDUCTANCE_DRY || MESC_BRIDGE_PROBE
  return run_inductance_frame(&frame,&delivery,counter,entry);
#else
  const motor_current_pi_bus_t bus={(float)delivery.bus_mv/1000.0f,delivery.delivery_begin,true};
  motor_foc_angle_t angle={frame.period_id,frame.cycle,0,MOTOR_FOC_ANGLE_COMMAND,true};
  const uint32_t ramp=run_state.frames>64U?run_state.frames-64U:0U;
  const bool higher_reference=run_state.reference_ma==200U;
  const bool current400=run_state.reference_ma==400U;
  float reference=ramp<50U?(float)ramp*(current400?.008f:higher_reference?.004f:.002f):
    (current400?.40f:higher_reference?.20f:.10f);
#if FOC_RESISTANCE_PROBE
  reference=motor_resistance_probe_reference(frame.period_id-64U);
#if FOC_RESISTANCE_PHASE_MAP
  angle.radians=motor_resistance_probe_angle(frame.period_id-64U);
#endif
  const bool probe_due=motor_resistance_probe_sample_due(frame.period_id-64U);
#if FOC_RESISTANCE_PHASE_MAP
  motor_resistance_probe_input_t probe;probe.valid=false;
#else
  motor_resistance_probe_input_t probe={0};
#endif
#endif
#if FOC_SAME_FRAME_DRY
  motor_foc_same_frame_output_t same_output;
  motor_foc_shadow_output_t *output=&same_output.control;
  motor_pwm_voltage_output_t *voltage=&same_output.voltage;
#else
  motor_foc_shadow_output_t legacy_output;
  motor_pwm_voltage_output_t legacy_voltage;
  motor_foc_shadow_output_t *output=&legacy_output;
  motor_pwm_voltage_output_t *voltage=&legacy_voltage;
  motor_foc_clear(voltage,sizeof(*voltage));
#endif
  const uint32_t begin=DWT->CYCCNT;
#if FOC_SAME_FRAME_DRY
#if FOC_SAME_FRAME_STIMULUS
  motor_current_frame_t synthetic_frame=frame;
  synthetic_frame.delta_u=synthetic_frame.delta_v=synthetic_frame.delta_w=0;
  const motor_current_frame_t *math_frame=&synthetic_frame;
#else
  const motor_current_frame_t *math_frame=&frame;
#endif
  motor_pwm_execution_input_t model={.period=frame.period_id,.cycle=frame.cycle,.command_period=run_state.applied.target_period,
    .bus_begin=delivery.delivery_begin,.bus_end=delivery.delivery_end,.counter=counter,.bus_v=bus.volts,
    .source=MOTOR_PWM_VOLTAGE_SYNTHETIC,.valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,
    .bridge_enabled=true,.bridge_continuous=true};
  for(unsigned i=0;i<3;i++)model.compare[i]=run_state.applied.duty[i];
  const bool valid=motor_foc_same_frame_step(&run_state.same,&run_state.control,&run_state.rotation,&run_state.execution,
    math_frame,run_state.vdda_mv,&bus,run_state.applied.valid?&model:NULL,reference,begin,&same_output);
  angle=same_output.selection.angle;
  if(valid && voltage->valid)++run_state.model_count;
#else
  if (run_state.rotating && !motor_foc_run_angle(&run_state.rotation,&frame,&angle)) {run_finish(FOC_RUN_MODEL);return true;}
  bool valid=motor_foc_shadow_step_prepared(&run_state.control,&frame,run_state.vdda_mv,&angle,&bus,reference,0,begin,output);
  if (valid && run_state.applied.valid) {
    motor_pwm_execution_input_t model={.period=frame.period_id,.cycle=frame.cycle,.command_period=run_state.applied.target_period,
      .bus_begin=delivery.delivery_begin,.bus_end=delivery.delivery_end,.counter=counter,.bus_v=bus.volts,
      .source=run_state.powered?MOTOR_PWM_VOLTAGE_EXECUTION_MODEL:MOTOR_PWM_VOLTAGE_SYNTHETIC,
      .valid=true,.bus_valid=true,.submission_confirmed=true,.update_observed=true,
      .bridge_enabled=run_state.powered?run_state.bridge:true,.bridge_continuous=true};
    for (unsigned i=0U;i<3U;++i) model.compare[i]=run_state.applied.duty[i];
    model.current[0]=output->observation.phase_a;model.current[1]=output->observation.phase_b;model.current[2]=output->observation.phase_c;
#if FOC_RESISTANCE_PROBE
    if (probe_due) {
#if FOC_RESISTANCE_PHASE_MAP
      probe.period=frame.period_id;probe.applied_period=model.command_period;
      probe.begin_cycle=run_state.execution.previous.cycle;probe.end_cycle=frame.cycle;probe.bus_mv=delivery.bus_mv;
      probe.source=run_state.powered?3U:1U;probe.saturated=output->pi.saturated;
#else
      probe=(motor_resistance_probe_input_t){.period=frame.period_id,.applied_period=model.command_period,
        .begin_cycle=run_state.execution.previous.cycle,.end_cycle=frame.cycle,.bus_mv=delivery.bus_mv,
        .source=run_state.powered?3U:1U,.saturated=output->pi.saturated};
#endif
#if FOC_RESISTANCE_PHASE_MAP
      probe.command_angle=angle.radians;
      probe.sign_mask=(uint8_t)(run_current_sign(model.current[0])|
        (run_current_sign(model.current[1])<<2U)|(run_current_sign(model.current[2])<<4U));
#endif
      for (unsigned i=0U;i<3U;++i) {
        probe.compare[i]=model.compare[i];
        probe.current[i]=.5f*run_state.execution.previous.current[i]+.5f*model.current[i];
#if FOC_RESISTANCE_PHASE_MAP
        probe.current_start[i]=run_state.execution.previous.current[i];probe.current_end[i]=model.current[i];
#endif
      }
    }
#endif
    const motor_pwm_execution_result_t result=motor_pwm_execution_step_prepared(&run_state.execution,&model,voltage);
    if (result==MOTOR_PWM_EXECUTION_REJECTED) {run_finish(FOC_RUN_MODEL);return true;}
    if (result==MOTOR_PWM_EXECUTION_READY) ++run_state.model_count;
#if FOC_RESISTANCE_PROBE
    probe.valid=result==MOTOR_PWM_EXECUTION_READY;
#endif
  }
#endif
  const uint32_t elapsed=DWT->CYCCNT-begin;
  if (elapsed>run_state.math_max) run_state.math_max=elapsed;
  if (!valid || elapsed>=MOTOR_FOC_BUDGET_CYCLES || !run_state.active
#if FOC_SAME_FRAME_DRY
      || !elapsed
#endif
      ) {
    run_finish(FOC_RUN_MATH);
    if (!valid || elapsed>=MOTOR_FOC_BUDGET_CYCLES
#if FOC_SAME_FRAME_DRY
        || !elapsed
#endif
        ) {
      run_state.fault_stage=1U;run_state.fault_period=frame.period_id;
      run_state.fault_control_cycles=elapsed;run_state.fault_observer_cycles=0U;run_state.fault_valid=valid;
    }
    return true;
  }
#if !FOC_RESISTANCE_PHASE_MAP
  // 提交前保存同帧积分，避免恢复中断后STOP清零全局状态污染记录。
  const float integral_d=run_state.control.pi.integral_d,integral_q=run_state.control.pi.integral_q;
#endif
  if (!run_submit(&output->pwm,&frame)) return true;
#if FOC_SAME_FRAME_DRY
  const uint32_t submitted=DWT->CYCCNT;
#endif
#if FOC_RESISTANCE_PROBE
  if (probe_due) {
    const uint32_t record_begin=DWT->CYCCNT;
    const bool recorded=motor_resistance_probe_push(&probe);
    const uint32_t record_cycles=DWT->CYCCNT-record_begin,counter_after=htim1.Instance->CNT;
    if(record_cycles>run_state.probe_record_max)run_state.probe_record_max=record_cycles;
    if(counter_after>run_state.probe_counter_max)run_state.probe_counter_max=counter_after;
    if(!recorded) {run_finish(FOC_RUN_MODEL);return true;}
  }
#endif
  run_record_t *record=NULL;
#if !FOC_RESISTANCE_PHASE_MAP
  if ((run_state.frames-65U)%run_record_stride()==0U && run_state.record_count<128U) {
    record=&run_state.records[run_state.record_count++];
    // 同帧版每次启动已清空整个记录区，单调索引保证每个槽只写一次。
#if !FOC_SAME_FRAME_DRY
    motor_foc_clear(record,sizeof(*record));
#endif
    record->period=frame.period_id;record->math_cycles=elapsed;
    record->id=output->observation.d;record->iq=output->observation.q;record->vd=output->pi.vd;record->vq=output->pi.vq;
    record->pi_integral_d=integral_d;record->pi_integral_q=integral_q;
    record->pi_limit=output->pi.limit_v;record->pi_saturated=output->pi.saturated;
    record->angle=angle.radians;record->speed=run_state.rotating?run_state.rotation.startup.speed:0;
    for (unsigned i=0;i<3;i++) record->duty[i]=output->pwm.duty[i];
  }
#endif
  if (run_state.rotating) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    if (!run_state.active || frame.period_id!=run_state.period) {__set_PRIMASK(saved);return true;}
#if !FOC_SAME_FRAME_DRY
    observer_job.frame=frame;observer_job.current=output->observation;observer_job.voltage=*voltage;
    observer_job.bus_v=bus.volts;
    observer_job.bus_mv=delivery.bus_mv;observer_job.applied_period=run_state.applied.target_period;
    for (unsigned i=0U;i<3U;++i) observer_job.compare[i]=run_state.applied.duty[i];
    observer_job.sign_mask=(uint8_t)(run_current_sign(output->observation.phase_a)|
      (run_current_sign(output->observation.phase_b)<<2U)|(run_current_sign(output->observation.phase_c)<<4U));
    observer_job.control_cycles=elapsed;observer_job.record_index=record?run_state.record_count-1U:UINT32_MAX;
#endif
#if FOC_SAME_FRAME_DRY
    const motor_foc_run_observer_output_t *observed=&same_output.observer;
    ++run_state.same_frames;
    if(same_output.selection.stage<5)++run_state.same_stages[same_output.selection.stage];
    if(same_output.selection.source_changed)++run_state.same_changes;
    if(observed->raw.valid)++run_state.emf_frames;
    if(observed->pll.valid)++run_state.pll_frames;
    run_observer_record(observed,frame.period_id);
    // 实时资格版不采集逐帧速度历史；原质量统计和稀疏记录保留。
    if(record){record->emf_alpha=observed->raw.emf_alpha;record->emf_beta=observed->raw.emf_beta;
      record->filtered_magnitude=observed->filtered.magnitude;record->pll_speed=observed->pll.speed;record->pll_valid=observed->pll.valid;}
    observer_job.pending=false;
#else
    __DMB();observer_job.pending=true;
#endif
    __set_PRIMASK(saved);
  }
  const uint32_t body=DWT->CYCCNT-entry;
  if (body>run_state.body_max) run_state.body_max=body;
  if (record) {record->body_cycles=body;record->end_counter=(uint16_t)htim1.Instance->CNT;}
  // 后续只归档RAM，不改定时器；直接重查硬件周期号、UIF与截止，避免重复配置读取。
  if (run_state.active && (TIM2->CNT!=frame.period_id ||
      (htim1.Instance->SR&TIM_SR_UIF)!=0U || htim1.Instance->CNT>=5820U)) {
#if FOC_SAME_FRAME_DRY
    const uint32_t epoch_at_failure=TIM2->CNT;
#endif
    run_finish(FOC_RUN_TIMING);
#if FOC_SAME_FRAME_DRY
    run_state.fault_stage=3U;run_state.fault_period=frame.period_id;run_state.fault_control_cycles=elapsed;
    run_state.same_fault_pre=begin-entry;run_state.same_fault_capture=cycle-entry;run_state.same_fault_adapt=begin-cycle;
    run_state.same_fault_math=elapsed;run_state.same_fault_tail=body-(begin-entry)-elapsed;
    run_state.same_fault_submit=submitted-begin-elapsed;run_state.same_fault_archive=body-(submitted-entry);
    run_state.same_fault_counter=htim1.Instance->CNT;run_state.same_fault_epoch=epoch_at_failure;
    run_state.same_fault_status=htim1.Instance->SR;
#endif
  }
  return true;
#endif
}
void foc_run_period_irq(void)
{
  if (!run_state.active || !run_safe()) return;
  ++run_state.period;
  if (motor_current_stream_timed_out(&run_state.stream,DWT->CYCCNT) ||
      (run_state.stream.have_period && run_state.period-run_state.stream.last_period>=3U)) {run_finish(FOC_RUN_TIMEOUT);return;}
  if (run_state.period>=
#if MESC_BRIDGE_PROBE
      (run_state.powered?MESC_PROBE_FRAMES+64U:72U)
#elif FOC_INDUCTANCE_DRY
#if MESC_BRIDGE_PWM_DRY
      8U+64U
#else
      MOTOR_INDUCTANCE_RECORDS*MOTOR_INDUCTANCE_STRIDE+64U
#endif
#else
#if FOC_RESISTANCE_PROBE
      MOTOR_RESISTANCE_PROBE_FRAMES+64U
#else
      (run_state.rotating?run_state.duration_ms*20U+64U:RUN_END_PERIOD)
#endif
#endif
      ) {
#if MESC_BRIDGE_PROBE
    run_finish(mesc_adc_record_count()==(run_state.powered?MESC_PROBE_FRAMES:8U)?0U:FOC_RUN_MODEL);
#elif FOC_INDUCTANCE_DRY
#if MESC_CONTROL_PWM_DRY
#if MESC_BRIDGE_PWM_DRY
    run_finish(mesc_adc_record_count()==8U?0U:FOC_RUN_MODEL);
#else
    run_finish(mesc_adc_record_count()==MOTOR_INDUCTANCE_RECORDS?0U:FOC_RUN_MODEL);
#endif
#else
    run_finish(motor_inductance_capture_count()==MOTOR_INDUCTANCE_RECORDS && !motor_inductance_capture_fault()?0U:FOC_RUN_MODEL);
#endif
#else
    run_finish(0U);
#endif
    return;
  }
  if (run_state.pending.valid) {
    const uint32_t saved=__get_PRIMASK();__disable_irq();
    uint32_t epoch;
    bool valid=run_state.active && run_safe() && run_state.pending.target_period==run_state.period &&
      foc_epoch_snapshot(&epoch) && epoch==run_state.period && (htim1.Instance->SR&TIM_SR_UIF)==0U &&
      htim1.Instance->CCR1==run_state.pending.duty[0] && htim1.Instance->CCR2==run_state.pending.duty[1] &&
      htim1.Instance->CCR3==run_state.pending.duty[2];
#if !FOC_SAME_FRAME_DRY && !FOC_INDUCTANCE_DRY
    if (valid && run_state.powered && !run_state.bridge) {
#if MESC_BRIDGE_PROBE
      valid=!run_state.bridge_sampled && mesc_adc_can_open(run_state.period,run_state.pending.duty);
#endif
      uint16_t minimum=run_state.pending.duty[0];
      for (unsigned i=1;i<3;i++) if (run_state.pending.duty[i]<minimum) minimum=run_state.pending.duty[i];
      valid=valid && htim1.Instance->CNT+180U<minimum;
      if (valid) {htim1.Instance->CCER=RUN_CCER;SET_BIT(htim1.Instance->BDTR,TIM_BDTR_MOE);run_state.bridge=true;__DSB();
#if MESC_BRIDGE_PROBE
        valid=run_state.active && run_live_safe() && htim1.Instance->CCER==RUN_CCER && (htim1.Instance->BDTR&TIM_BDTR_MOE)!=0U;
#endif
      }
    }
#endif
    if (valid) {run_state.applied=run_state.pending;run_state.pending.valid=false;++run_state.updates;}
    else run_finish(FOC_RUN_TIMING);
    __set_PRIMASK(saved);
    if (!valid) return;
  }
  foc_bus_period_begin(run_state.period);
  if (run_state.rotating && observer_job.pending) {__DMB();SCB->ICSR=SCB_ICSR_PENDSVSET_Msk;}
}
static uint32_t run_hold_period(void)
{
#if FOC_SPEED20_DIAGNOSTIC
  return MOTOR_SPEED_DIAGNOSTIC_HOLD;
#endif
  return run_state.duration_ms==10000U?102064U:run_state.duration_ms==5000U?52064U:12064U;
}
static void run_observer_speed_trace_values(const motor_foc_run_observer_output_t *out,uint32_t period,
  const motor_foc_observation_t *current,const motor_pwm_voltage_output_t *voltage,uint32_t applied_period,
  uint32_t bus_mv,const uint16_t *compare,uint8_t sign_mask)
{
  const uint32_t hold=run_hold_period();
  if (
#if !FOC_SPEED20_DIAGNOSTIC
      (run_state.duration_ms!=5000U && run_state.duration_ms!=10000U) ||
#endif
      period<hold-16U ||
      (run_state.speed_trace_trigger && !run_state.speed_trace_remaining)) return;
  run_speed_trace_t *r=&run_state.speed_trace[run_state.speed_trace_head];
  r->period=period;r->previous_cycle=out->raw.previous_cycle;r->cycle=out->raw.cycle;
  r->applied_period=applied_period;r->bus_mv=bus_mv;
  for (unsigned i=0U;i<3U;++i) r->compare[i]=compare[i];
  r->sign_mask=sign_mask;
  r->raw_alpha=out->raw.emf_alpha;r->raw_beta=out->raw.emf_beta;
  r->filtered_alpha=out->filtered.emf_alpha;r->filtered_beta=out->filtered.emf_beta;
  r->current_alpha=current->alpha;r->current_beta=current->beta;
  r->voltage_alpha=voltage->alpha;r->voltage_beta=voltage->beta;
  r->status=out->pll.status;r->rejection=out->pll.rejection;r->speed_rejection=out->pll.speed_rejection;
  r->source=out->raw.source;r->flags=(out->raw.valid?1U:0U)|(out->filtered.observable?2U:0U)|(out->pll.valid?4U:0U);
  run_state.speed_trace_head=(uint8_t)((run_state.speed_trace_head+1U)%32U);
  if (run_state.speed_trace_count<32U) ++run_state.speed_trace_count;
  if (run_state.speed_trace_trigger) --run_state.speed_trace_remaining;
  else if (period>=hold && out->raw.valid && out->filtered.observable && !out->pll.valid &&
      out->pll.rejection==MOTOR_BEMF_REJECT_TRACK_SPEED && out->pll.speed_rejection==MOTOR_BEMF_SPEED_BELOW) {
    run_state.speed_trace_trigger=period;run_state.speed_trace_remaining=16U;
  }
}
static void run_observer_speed_trace(const motor_foc_run_observer_output_t *out,uint32_t period)
{
  run_observer_speed_trace_values(out,period,&observer_job.current,&observer_job.voltage,
    observer_job.applied_period,observer_job.bus_mv,observer_job.compare,observer_job.sign_mask);
}
static void run_observer_record(const motor_foc_run_observer_output_t *out,uint32_t period)
{
  const unsigned phase=period<2064U?0U:period<run_hold_period()?1U:2U;
  run_observer_quality_t *q=&run_state.quality[phase];
  if (!out->raw.valid) {q->streak=0U;return;}
  ++q->frames;
  if (!out->filtered.observable) ++q->low_emf;
  if (out->pll.valid) {
    ++q->candidates;++q->streak;
    if (q->streak>q->max_streak) q->max_streak=q->streak;
  } else {
    q->streak=0U;
#if FOC_PHASE_CHAIN
    if (out->phase_rejection>PHASE_REJECT_NONE && out->phase_rejection<PHASE_REJECT_COUNT)
      ++run_state.phase_rejected[phase][out->phase_rejection];
#endif
    if (out->pll.rejection==MOTOR_BEMF_REJECT_TRACK_SPEED) ++q->speed_rejected[out->pll.speed_rejection];
    if (out->pll.rejection<MOTOR_BEMF_REJECT_COUNT) ++q->rejected[out->pll.rejection];
    else ++q->unknown;
  }
}
void foc_run_observer_irq(void)
{
  if (!run_state.active || !observer_job.pending) return;
  const uint32_t begin=DWT->CYCCNT;
  if (run_state.period-observer_job.frame.period_id!=1U) {run_finish(FOC_RUN_TIMING);return;}
  motor_foc_run_observer_output_t observer;
  const bool valid=motor_foc_run_observe(&run_state.rotation,&observer_job.frame,&observer_job.current,&observer_job.voltage,&observer);
  const uint32_t combined=observer_job.control_cycles+DWT->CYCCNT-begin;
  const uint32_t saved=__get_PRIMASK();__disable_irq();
  if (!run_state.active || !observer_job.pending || run_state.period-observer_job.frame.period_id!=1U) {
    __set_PRIMASK(saved);return;
  }
  if (combined>run_state.math_max) run_state.math_max=combined;
  if (!valid || combined>=MOTOR_FOC_BUDGET_CYCLES) {
    run_finish(valid?FOC_RUN_MATH:FOC_RUN_MODEL);
    run_state.fault_stage=2U;run_state.fault_period=observer_job.frame.period_id;
    run_state.fault_control_cycles=observer_job.control_cycles;
    run_state.fault_observer_cycles=combined-observer_job.control_cycles;run_state.fault_valid=valid;
    __set_PRIMASK(saved);return;
  }
  if (observer.raw.valid) ++run_state.emf_frames;
#if FOC_PHASE_TRACE
  if (observer.raw.valid) {
    const motor_phase_trace_record_t trace={.period=observer_job.frame.period_id,.cycle=observer.pll.midpoint_cycle,
      .raw_alpha=observer.raw.emf_alpha,.raw_beta=observer.raw.emf_beta,
      .filtered_alpha=observer.filtered.emf_alpha,.filtered_beta=observer.filtered.emf_beta,.magnitude=observer.filtered.magnitude,
      .end_cycle=observer_job.frame.cycle,.current_alpha=observer_job.current.alpha,.current_beta=observer_job.current.beta,
      .voltage_alpha=observer_job.voltage.alpha,.voltage_beta=observer_job.voltage.beta,
      .applied_period=observer_job.applied_period,.bus_mv=observer_job.bus_mv,
      .compare={observer_job.compare[0],observer_job.compare[1],observer_job.compare[2]},.sign_mask=observer_job.sign_mask};
    motor_phase_trace_push(&trace,observer.phase_capture_begin_cycle,observer.filtered.source,
#if FOC_PHASE_TRACE_LONG
      motor_phase_trace_trigger_ready(trace.period,run_hold_period()) && observer.phase_rejection==PHASE_REJECT_PLL_PHASE);
#else
      trace.period>=run_hold_period() && observer.phase_rejection==PHASE_REJECT_PLL_PHASE);
#endif
  }
#endif
  if (observer.pll.valid) ++run_state.pll_frames;
  run_observer_record(&observer,observer_job.frame.period_id);
  run_observer_speed_trace(&observer,observer_job.frame.period_id);
  if (observer.raw.valid && observer_job.frame.period_id>=1064U && observer_job.frame.period_id<1096U && run_state.trace_count<32U) {
    run_trace_t *r=&run_state.trace[run_state.trace_count++];
    r->period=observer_job.frame.period_id;r->begin_cycle=observer_job.voltage.begin_cycle;r->end_cycle=observer_job.voltage.end_cycle;
    r->bus_v=observer_job.bus_v;
    r->current[0]=observer_job.current.phase_a;r->current[1]=observer_job.current.phase_b;r->current[2]=observer_job.current.phase_c;
    r->voltage_alpha=observer_job.voltage.alpha;r->voltage_beta=observer_job.voltage.beta;
    r->emf_alpha=observer.raw.emf_alpha;r->emf_beta=observer.raw.emf_beta;r->source=observer_job.voltage.source;
  }
  if (observer_job.record_index<run_state.record_count) {
    run_record_t *r=&run_state.records[observer_job.record_index];r->math_cycles=combined;
    r->emf_alpha=observer.raw.emf_alpha;r->emf_beta=observer.raw.emf_beta;
    r->filtered_magnitude=observer.filtered.magnitude;r->pll_speed=observer.pll.speed;r->pll_valid=observer.pll.valid;
#if FOC_OBSERVER_LAG_POSTSTOP
    r->lag_raw=observer.pll;
#endif
  }
  __DMB();observer_job.pending=false;
  __set_PRIMASK(saved);
}
void foc_run_watchdog_irq(void)
{
  if (run_state.active && run_state.watch_owned && (TIM5->SR&TIM_SR_UIF)!=0U && (TIM5->DIER&TIM_DIER_UIE)!=0U)
    run_finish(FOC_RUN_TIMEOUT);
}
void foc_run_poll(void)
{
  if (!run_pins()) {run_state.armed=false;if (run_state.active) run_finish(FOC_RUN_DRIVER);}
  if (run_state.active && (HAL_GetTick()-run_state.start_tick>=run_state.duration_ms+50U || !run_safe())) run_finish(FOC_RUN_TIMEOUT);
#if MESC_HOLD_VOLTAGE
  mesc_hold_voltage_poll(run_state.active);
#endif
}
static void run_dump_trace(void)
{
  char text[256];
  int length=snprintf(text,sizeof(text),"RUNTRACE_META1 count=%lu start_period=1064 response_interval=1 hardware_qualified=0 sparse=0 fields=p,begin,end,bus_mv,ia_ua,ib_ua,ic_ua,va_uv,vb_uv,ea_uv,eb_uv,source\r\n",(unsigned long)run_state.trace_count);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  for (uint32_t i=0;i<run_state.trace_count;i++) {
    const run_trace_t *r=&run_state.trace[i];
    length=snprintf(text,sizeof(text),"RUNTRACE1,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u\r\n",
      (unsigned long)r->period,(unsigned long)r->begin_cycle,(unsigned long)r->end_cycle,lroundf(r->bus_v*1000),
      lroundf(r->current[0]*1000000),lroundf(r->current[1]*1000000),lroundf(r->current[2]*1000000),
      lroundf(r->voltage_alpha*1000000),lroundf(r->voltage_beta*1000000),
      lroundf(r->emf_alpha*1000000),lroundf(r->emf_beta*1000000),(unsigned)r->source);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
}
static long run_trace_micro(float value)
{
  return isfinite(value) && fabsf(value)<=2000.0f?lroundf(value*1000000.0f):INT32_MIN;
}
static void run_dump_speed_trace(void)
{
  char text[320];
  int length=snprintf(text,sizeof(text),"RUNSPEEDTRACE_META1 count=%u trigger=%lu post_remaining=%u clock_hz=%lu window=8 units=micro invalid=-2147483648 hardware_qualified=0 sparse=0 input_version=1\r\n",
    run_state.speed_trace_count,(unsigned long)run_state.speed_trace_trigger,run_state.speed_trace_remaining,(unsigned long)MOTOR_CORE_CLOCK_HZ);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  const unsigned start=(run_state.speed_trace_head+32U-run_state.speed_trace_count)%32U;
  for (unsigned i=0;i<run_state.speed_trace_count;++i) {
    const run_speed_trace_t *r=&run_state.speed_trace[(start+i)%32U];
    length=snprintf(text,sizeof(text),"RUNSPEEDTRACE1,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%u\r\n",
      (unsigned long)r->period,(unsigned long)r->previous_cycle,(unsigned long)r->cycle,
      run_trace_micro(r->raw_alpha),run_trace_micro(r->raw_beta),run_trace_micro(r->filtered_alpha),run_trace_micro(r->filtered_beta),
      run_trace_micro(r->current_alpha),run_trace_micro(r->current_beta),run_trace_micro(r->voltage_alpha),run_trace_micro(r->voltage_beta),
      r->status,r->rejection,r->speed_rejection,r->source,r->flags);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    length=snprintf(text,sizeof(text),"RUNSPEEDINPUT1,%lu,%lu,%lu,%u,%u,%u,%u\r\n",
      (unsigned long)r->period,(unsigned long)r->applied_period,(unsigned long)r->bus_mv,
      r->compare[0],r->compare[1],r->compare[2],r->sign_mask);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
}
static void run_dump_quality(void)
{
  char text[384];
  for (unsigned phase=0U;phase<3U;++phase) {
    const run_observer_quality_t *q=&run_state.quality[phase];
    int length=snprintf(text,sizeof(text),"RUNQUAL1 phase=%u frames=%lu candidates=%lu max_streak=%lu low_emf=%lu unknown=%lu nominal_stage=1 hardware_qualified=0 takeover=0\r\n",
      phase,(unsigned long)q->frames,(unsigned long)q->candidates,(unsigned long)q->max_streak,
      (unsigned long)q->low_emf,(unsigned long)q->unknown);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_PHASE_CHAIN
    const uint32_t *r=run_state.phase_rejected[phase];
    uint32_t total=0;for(unsigned i=1;i<PHASE_REJECT_COUNT;i++)total+=r[i];
    length=snprintf(text,sizeof(text),"RUNPHASEREJ1 phase=%u input=%lu interval=%lu magnitude=%lu sequence=%lu capture_speed=%lu capture_residual=%lu motion_speed=%lu direction=%lu pll_phase=%lu pll_speed=%lu total=%lu\r\n",
      phase,(unsigned long)r[1],(unsigned long)r[2],(unsigned long)r[3],(unsigned long)r[4],
      (unsigned long)r[5],(unsigned long)r[6],(unsigned long)r[7],(unsigned long)r[8],
      (unsigned long)r[9],(unsigned long)r[10],(unsigned long)total);
    if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#endif
    length=snprintf(text,sizeof(text),"RUNREJECT1 phase=%u warmup=%lu input=%lu interval=%lu magnitude=%lu sequence=%lu track_speed=%lu direction=%lu pll_config=%lu pll_phase=%lu pll_speed=%lu\r\n",
      phase,(unsigned long)q->rejected[0],(unsigned long)q->rejected[1],(unsigned long)q->rejected[2],
      (unsigned long)q->rejected[3],(unsigned long)q->rejected[4],(unsigned long)q->rejected[5],
      (unsigned long)q->rejected[6],(unsigned long)q->rejected[7],(unsigned long)q->rejected[8],(unsigned long)q->rejected[9]);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    length=snprintf(text,sizeof(text),"RUNSPEEDREJ1 phase=%u unspecified=%lu below=%lu above=%lu nonfinite=%lu\r\n",
      phase,(unsigned long)q->speed_rejected[0],(unsigned long)q->speed_rejected[1],
      (unsigned long)q->speed_rejected[2],(unsigned long)q->speed_rejected[3]);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
}
#if FOC_PHASE_TRACE
static void run_dump_phase_trace(void)
{
  const motor_phase_trace_meta_t *meta=motor_phase_trace_meta();
  char text[384];
  const float config[]={run_state.rotation.model.config.resistance,run_state.rotation.model.config.inductance};
  uint32_t config_bits[2];memcpy(config_bits,config,sizeof(config_bits));
  const unsigned count=meta->frozen?meta->count:0U;
  int length=snprintf(text,sizeof(text),"RUNPHASETRACEMETA1 count=%u trigger=%lu anchor_cycle=%lu anchor_period=%lu complete=%u skipped=%lu source=%u version=2 clock_hz=480000000 midpoint=1 exact_f32_bits=1 hardware_qualified=0 model_r_bits=%08lX model_l_bits=%08lX\r\n",
    count,(unsigned long)meta->trigger_period,(unsigned long)meta->anchor_cycle,(unsigned long)meta->anchor_period,
    meta->complete,(unsigned long)meta->skipped,meta->source,(unsigned long)config_bits[0],(unsigned long)config_bits[1]);
#if FOC_PHASE_TRACE_LONG
  // 追加长窗口声明，不改变旧协议或记录布局。
  if(length>1 && (size_t)length<sizeof(text)) {
    const int extra=snprintf(text+length-2U,sizeof(text)-(size_t)length+2U,
      " depth_frames=8192 minimum_hold_frames=8192 steady_start_period=%lu"
#if FOC_SPEED30_DIAGNOSTIC
      " command_ehz=30"
#elif FOC_SPEED20_DIAGNOSTIC
      " command_ehz=20"
#endif
      "\r\n",(unsigned long)run_hold_period());
    length=extra>0?length-2+extra:-1;
  }
#endif
  if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  for(unsigned i=0;i<count;i++) {
    motor_phase_trace_record_t r;if(!motor_phase_trace_get(i,&r))break;
    const float values[]={r.raw_alpha,r.raw_beta,r.filtered_alpha,r.filtered_beta,r.magnitude,
      r.current_alpha,r.current_beta,r.voltage_alpha,r.voltage_beta};uint32_t bits[9];
    memcpy(bits,values,sizeof(bits));
    length=snprintf(text,sizeof(text),"RUNPHASETRACE1,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX\r\n",
      (unsigned long)r.period,(unsigned long)r.cycle,(unsigned long)r.end_cycle,(unsigned long)r.applied_period,(unsigned long)r.bus_mv,
      r.compare[0],r.compare[1],r.compare[2],r.sign_mask,(unsigned long)bits[0],(unsigned long)bits[1],
      (unsigned long)bits[2],(unsigned long)bits[3],(unsigned long)bits[4],(unsigned long)bits[5],
      (unsigned long)bits[6],(unsigned long)bits[7],(unsigned long)bits[8]);
    if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
}
#endif
#if FOC_OBSERVER_LAG_POSTSTOP
static bool run_poststop_lag(const run_record_t *record,motor_bemf_lag_output_t *out)
{
  if (!out) return false;
  motor_foc_clear(out,sizeof(*out));
  if (!record || !run_state.done || !run_idle()) return false;
  return motor_bemf_lag_nominal(&record->lag_raw,MOTOR_FOC_RUN_FILTER_HZ,
    MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES,out);
}
#endif
#if FOC_RESISTANCE_PROBE
static void run_dump_resistance_probe(void)
{
  const unsigned count=motor_resistance_probe_count();char text[384];
#if FOC_RESISTANCE_PHASE_MAP
  int length=snprintf(text,sizeof(text),"RUNRPROBEMETA1 count=%u expected=756 complete=%u source=%u version=2 angle_fixed=0 orientations=6 platform_angle_fixed=1 transition_ms=20 endpoint_currents=1 current_sign=1 output_ms=9600 calibration_eligible=0 hardware_qualified=0 takeover=0 exact_f32_bits=1\r\n",
    count,run_state.done && !run_state.reason && count==MOTOR_RESISTANCE_PROBE_RECORDS,run_state.powered?3U:1U);
#else
  int length=snprintf(text,sizeof(text),"RUNRPROBEMETA1 count=%u expected=378 complete=%u source=%u version=1 angle_fixed=1 output_ms=6000 calibration_eligible=0 hardware_qualified=0 takeover=0 exact_f32_bits=1\r\n",
    count,run_state.done && !run_state.reason && count==MOTOR_RESISTANCE_PROBE_RECORDS,run_state.powered?3U:1U);
#endif
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  length=snprintf(text,sizeof(text),"RUNRPROBETIMING1 record_max=%lu counter_after_max=%lu deadline=5820 math_budget=6000 diagnostic_timing=1\r\n",
    (unsigned long)run_state.probe_record_max,(unsigned long)run_state.probe_counter_max);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  for (unsigned i=0;i<count;i++) {
    motor_resistance_probe_record_t r;if(!motor_resistance_probe_get(i,&r))break;
    const float values[]={r.input.current[0],r.input.current[1],r.input.current[2],r.ideal_alpha,r.ideal_beta,r.reference
#if FOC_RESISTANCE_PHASE_MAP
      ,r.input.command_angle,r.input.current_start[0],r.input.current_start[1],r.input.current_start[2],
      r.input.current_end[0],r.input.current_end[1],r.input.current_end[2]
#endif
    };
    uint32_t bits[sizeof(values)/sizeof(values[0])];memcpy(bits,values,sizeof(bits));
    length=snprintf(text,sizeof(text),"RUNRPROBE1,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u"
#if FOC_RESISTANCE_PHASE_MAP
      ",%u"
#endif
      ",%08lX,%08lX,%08lX,%08lX,%08lX,%08lX"
#if FOC_RESISTANCE_PHASE_MAP
      ",%08lX,%08lX,%08lX,%08lX,%08lX,%08lX,%08lX"
#endif
      "\r\n",
      (unsigned long)r.input.period,(unsigned long)r.input.begin_cycle,(unsigned long)r.input.end_cycle,
      (unsigned long)r.input.applied_period,(unsigned long)r.input.bus_mv,r.input.compare[0],r.input.compare[1],r.input.compare[2],
      r.stage,r.input.source,r.input.saturated,
#if FOC_RESISTANCE_PHASE_MAP
      r.input.sign_mask,
#endif
      (unsigned long)bits[0],(unsigned long)bits[1],(unsigned long)bits[2],
      (unsigned long)bits[3],(unsigned long)bits[4],(unsigned long)bits[5]
#if FOC_RESISTANCE_PHASE_MAP
      ,(unsigned long)bits[6],(unsigned long)bits[7],(unsigned long)bits[8],(unsigned long)bits[9],
      (unsigned long)bits[10],(unsigned long)bits[11],(unsigned long)bits[12]
#endif
    );
    if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
}
#endif
#if FOC_INDUCTANCE_DRY
static void run_dump_inductance(void)
{
  const unsigned count=motor_inductance_capture_count();char text[320];
  int length=snprintf(text,sizeof(text),"INDMETA1 count=%u capacity=256 complete=%u reason=%lu fault=%u source=1 powered=0 excitation=0 hardware_qualified=0 frame_clock=480000000 frame_time=SOFTWARE trigger=2790 ready=3210 close=5820 timer_period=6000 gain=%u shunt_mohm=%u correction_num=%u correction_den=%u"
#if DRV8301_INJECTION_WINDOW_DRY
    " stride=%u"
#endif
    "\r\n",
    count,motor_inductance_capture_complete(),(unsigned long)motor_inductance_capture_reason(),motor_inductance_capture_fault(),
    MOTOR1_CURRENT_GAIN,MOTOR1_CURRENT_SHUNT_MILLIOHMS,MOTOR1_CURRENT_CORRECTION_NUMERATOR,MOTOR1_CURRENT_CORRECTION_DENOMINATOR
#if DRV8301_INJECTION_WINDOW_DRY
    ,MOTOR_INDUCTANCE_STRIDE
#endif
    );
  if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  for(unsigned i=0;i<count;i++){
    motor_inductance_record_t r;if(!motor_inductance_capture_get(i,&r))break;
    length=snprintf(text,sizeof(text),"INDRAW1,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
      (unsigned long)r.period,(unsigned long)r.frame_cycle,(unsigned long)r.applied_period,(unsigned long)r.bus_mv,
      (unsigned long)r.bus_begin,(unsigned long)r.bus_end,r.raw_u,r.raw_v,r.offset_u,r.offset_v,r.vdda_mv,r.counter,
      r.compare[0],r.compare[1],r.compare[2],r.source,r.applied_valid,r.submitted_valid,r.sign_mask);
    if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  }
  length=snprintf(text,sizeof(text),"INDEND1 count=%u\r\n",count);
  if(length>0 && (size_t)length<sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
}
#endif
bool foc_run_dump(void)
{
#if MESC_CONTROL_PWM_DRY
  {
    if(run_state.active || run_starting)return false;
#if MESC_HOLD_VOLTAGE
    mesc_hold_voltage_dump(run_state.vdda_mv);
#endif
    char text[300];const int length=snprintf(text,sizeof(text),
#if MESC_BRIDGE_PROBE
      MESC_PROBE_NAME "_RUN active=0 powered=%u reason=%lu done=%u frames=%lu plans=%lu updates=%lu math_max=%lu body_max=%lu budget=6000 irq_deadline=5820 raw_archive=0\r\n",
#elif MESC_BRIDGE_PWM_DRY
      "MESC_BRIDGE_RUN active=0 powered=%u reason=%lu done=%u frames=%lu plans=%lu updates=%lu math_max=%lu body_max=%lu budget=6000 irq_deadline=5820 bridge=OFF model=WAITING raw_archive=0\r\n",
#else
      "MESC_PWM_RUN active=0 powered=%u reason=%lu done=%u frames=%lu plans=%lu updates=%lu math_max=%lu body_max=%lu budget=6000 irq_deadline=5820 source=SYNTHETIC raw_archive=0\r\n",
#endif
      run_state.powered?1U:0U,(unsigned long)run_state.reason,run_state.done?1U:0U,(unsigned long)run_state.frames,
      (unsigned long)run_state.plans,(unsigned long)run_state.updates,(unsigned long)run_state.math_max,(unsigned long)run_state.body_max);
    if(length>0 && length<(int)sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if MESC_BRIDGE_ROTATE
    const int detail_length=snprintf(text,sizeof(text),MESC_PROBE_NAME "_TIMING detail=1 site=%lu actual=%lu expected=%lu period=%lu\r\n",
      (unsigned long)run_state.tail_site,(unsigned long)run_state.tail_actual,(unsigned long)run_state.tail_expected,(unsigned long)run_state.tail_period);
    if(detail_length>0 && detail_length<(int)sizeof(text))HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)detail_length,100U);
#endif
    return true;
  }
#endif
  if (run_state.active) return false;
  char text[256];
  int length=snprintf(text,sizeof(text),"RUN1 active=0 powered=%u reason=%lu done=%u frames=%lu plans=%lu updates=%lu model=%lu records=%lu math_max=%lu body_max=%lu peak_raw=%lu bus_mv=%lu\r\n",
    run_state.powered,(unsigned long)run_state.reason,run_state.done,(unsigned long)run_state.frames,
    (unsigned long)run_state.plans,(unsigned long)run_state.updates,(unsigned long)run_state.model_count,
    (unsigned long)run_state.record_count,(unsigned long)run_state.math_max,(unsigned long)run_state.body_max,
    (unsigned long)run_state.peak_raw,(unsigned long)run_state.bus_mv);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_OBSERVER_PROFILE
  extern uint32_t motor_foc_run_profile[6];
  length=snprintf(text,sizeof(text),
#if FOC_SAME_FRAME_DRY
    "RUNPROF1 stage=%lu joint_math_max=%lu validate=%lu model=%lu filter=%lu pll=%lu instrumentation=1\r\n",
    (unsigned long)motor_foc_run_profile[5],(unsigned long)run_state.math_max,
#else
    "RUNPROF1 stage=%lu control=%lu validate=%lu model=%lu filter=%lu pll=%lu instrumentation=1\r\n",
    (unsigned long)motor_foc_run_profile[5],(unsigned long)observer_job.control_cycles,
#endif
    (unsigned long)(motor_foc_run_profile[1]-motor_foc_run_profile[0]),
    (unsigned long)(motor_foc_run_profile[2]-motor_foc_run_profile[1]),
    (unsigned long)(motor_foc_run_profile[3]-motor_foc_run_profile[2]),
    (unsigned long)(motor_foc_run_profile[4]-motor_foc_run_profile[3]));
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  extern uint32_t motor_bemf_pll_profile[5];
  length=snprintf(text,sizeof(text),"RUNPLLPROF1 stage=%lu config=%lu track=%lu update=%lu\r\n",
    (unsigned long)motor_bemf_pll_profile[4],
    (unsigned long)(motor_bemf_pll_profile[1]-motor_bemf_pll_profile[0]),
    (unsigned long)(motor_bemf_pll_profile[2]-motor_bemf_pll_profile[1]),
    (unsigned long)(motor_bemf_pll_profile[4]==4U?motor_bemf_pll_profile[3]-motor_bemf_pll_profile[2]:0U));
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_OBSERVER_LAG_CANDIDATE
  extern uint32_t motor_foc_lag_profile[3];
  length=snprintf(text,sizeof(text),"RUNLAGPROF1 last_cycles=%lu max_cycles=%lu samples=%lu instrumentation=1\r\n",
    (unsigned long)motor_foc_lag_profile[0],(unsigned long)motor_foc_lag_profile[1],(unsigned long)motor_foc_lag_profile[2]);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#endif
#endif
  length=snprintf(text,sizeof(text),"RUNFAULT1 stage=%lu period=%lu control=%lu observer=%lu calculation_valid=%lu budget=6000\r\n",
    (unsigned long)run_state.fault_stage,(unsigned long)run_state.fault_period,
    (unsigned long)run_state.fault_control_cycles,(unsigned long)run_state.fault_observer_cycles,(unsigned long)run_state.fault_valid);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  length=snprintf(text,sizeof(text),"RUNMETA1 type=%s angle=%s id_max_ma=%u voltage_max_mv=%u output_ms=%u watchdog_us=150 budget_cycles=6000 model_not_measured=1 dry_bridge_simulated=%u no_sensorless_takeover=1\r\n",
#if FOC_INDUCTANCE_DRY
    "INDUCTANCE_NOISE_DRY",
#elif FOC_SAME_FRAME_STIMULUS
    "SAME_FRAME_STIMULUS_DRY",
#elif FOC_SAME_FRAME_DRY
    "SAME_FRAME_DRY",
#elif FOC_RESISTANCE_PROBE
#if FOC_RESISTANCE_PHASE_MAP
    "RESISTANCE_PHASE_MAP",
#else
    "RESISTANCE_PROBE",
#endif
#else
#if FOC_SPEED30_DIAGNOSTIC
    "ROTATION_30HZ_SHADOW",
#elif FOC_SPEED20_DIAGNOSTIC
    "ROTATION_20HZ_SHADOW",
#else
    run_state.rotating?(run_state.duration_ms==10000U?"ROTATION_10HZ_SHADOW":run_state.reference_ma==400U?"ROTATION_400_SHADOW":run_state.duration_ms==5000U?"ROTATION_LONG_SHADOW":run_state.voltage_limit_mv==250U?"ROTATION_200_250_SHADOW":run_state.reference_ma==200U?"ROTATION_200_SHADOW":"ROTATION_SHADOW"):"CURRENT_ONLY",
#endif
#endif
#if FOC_SAME_FRAME_DRY
    "SHADOW_SELECTION",
#else
    "COMMAND",
#endif
    run_state.reference_ma?run_state.reference_ma:100U,run_state.voltage_limit_mv?run_state.voltage_limit_mv:150U,
    run_state.duration_ms?run_state.duration_ms:200U,!run_state.powered);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_SAME_FRAME_DRY
  length=snprintf(text,sizeof(text),"RUNREF1 mode=ROTOR_DQ_AFTER_HANDOVER blend_frames=%u entry_gates_unchanged=1 estimate_openloop_comparison=0 hardware_qualified=0\r\n",MOTOR_FOC_REFERENCE_BLEND_FRAMES);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_SAME_FRAME_STIMULUS
  static const char stimulus_meta[]="RUNSTIM1 zero_current=1 synthetic_interval_voltage=1 real_adc_guards=1 physical_takeover=0\r\n";
  HAL_UART_Transmit(&huart3,(uint8_t *)stimulus_meta,sizeof(stimulus_meta)-1U,100U);
#endif
  length=snprintf(text,sizeof(text),"RUNSAME1 frames=%lu open=%lu confirm=%lu blend=%lu estimate=%lu fault=%lu changes=%lu pending=%u module_fault=%u inline=1 selected_lag_compensated=1 math_budget=6000 physical_takeover=0 math_lto=%u speed_history=0\r\n",
    (unsigned long)run_state.same_frames,(unsigned long)run_state.same_stages[0],(unsigned long)run_state.same_stages[1],
    (unsigned long)run_state.same_stages[2],(unsigned long)run_state.same_stages[3],(unsigned long)run_state.same_stages[4],
    (unsigned long)run_state.same_changes,(unsigned)observer_job.pending,run_state.same.fault,(unsigned)FOC_SAME_FRAME_LTO);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
  length=snprintf(text,sizeof(text),"RUNSAMECOST1 pre=%lu capture=%lu adapt=%lu math=%lu tail=%lu submit=%lu archive=%lu stopped_counter=%lu epoch=%lu timer_status=%lu failure_only=1 sampling_timestamp_unchanged=1\r\n",
    (unsigned long)run_state.same_fault_pre,(unsigned long)run_state.same_fault_capture,(unsigned long)run_state.same_fault_adapt,
    (unsigned long)run_state.same_fault_math,(unsigned long)run_state.same_fault_tail,
    (unsigned long)run_state.same_fault_submit,(unsigned long)run_state.same_fault_archive,(unsigned long)run_state.same_fault_counter,
    (unsigned long)run_state.same_fault_epoch,(unsigned long)run_state.same_fault_status);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#endif
  if (run_state.rotating) {
#if FOC_PHASE_CHAIN
    static const char phase_meta[]="RUNPHASE1 algorithm=STREAM_FIT512 "
#if MOTOR_PHASE_VALIDATION_POINTS==4U
      "validation_points=4 validation_frames=128 "
#else
      "validation_points=8 validation_frames=64 "
#endif
      "legacy_speed_window_not_used=1 reject_detail=RUNPHASEREJ1 "
#if FOC_PHASE_CAPTURE
#if FOC_SPEED30_DIAGNOSTIC
      "powered_profile=S30_ONLY "
#elif FOC_SPEED20_DIAGNOSTIC
      "powered_profile=S20_ONLY "
#else
      "powered_profile=ROT6_ONLY "
#endif
#else
      "powered_profile=DISABLED "
#endif
      "hardware_qualified=0 takeover=0\r\n";
    HAL_UART_Transmit(&huart3,(uint8_t *)phase_meta,sizeof(phase_meta)-1U,100U);
#endif
    length=snprintf(text,sizeof(text),"RUNOBS1 emf=%lu pll=%lu filter_hz=%u speed_window=%u lag_compensated=0 target_ehz=%u ramp_ehz_s=%u align_ms=100 source=%s hardware_qualified=0 takeover=0 "
#if FOC_SAME_FRAME_DRY
      "single_call_budget=6000 observer_deferred=0 "
#else
      "split_budget=6000 "
#endif
      "next_adc_deadline=1\r\n",
      (unsigned long)run_state.emf_frames,(unsigned long)run_state.pll_frames,MOTOR_FOC_RUN_FILTER_HZ,MOTOR_FOC_RUN_SPEED_WINDOW,
#if FOC_SPEED20_DIAGNOSTIC
      MOTOR_SPEED_DIAGNOSTIC_EHZ,
#else
      run_state.duration_ms==10000U?10U:5U,
#endif
      run_state.duration_ms>=5000U?2U:10U,
      run_state.powered?"EXECUTION_MODEL":"SYNTHETIC");
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    run_dump_quality();run_dump_trace();run_dump_speed_trace();
#if FOC_PHASE_TRACE
    run_dump_phase_trace();
#endif
  }
#if FOC_RESISTANCE_PROBE
  run_dump_resistance_probe();
#endif
#if FOC_INDUCTANCE_DRY
  run_dump_inductance();
#endif
  length=snprintf(text,sizeof(text),"RUNRECORDMETA1 count=%lu stride_frames=%u sparse=1 phase_truth=0\r\n",
    (unsigned long)run_state.record_count,run_record_stride());
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_OBSERVER_LAG_POSTSTOP
  static const char lag_meta[]="RUNLAGMETA1 mode=POSTSTOP realtime=0 nominal_only=1 raw_pll_unchanged=1 units=angle_urad_speed_urad_s hardware_qualified=0 takeover=0\r\n";
  HAL_UART_Transmit(&huart3,(uint8_t *)lag_meta,sizeof(lag_meta)-1U,100U);
#endif
  for (uint32_t i=0;i<run_state.record_count;i++) {
    const run_record_t *r=&run_state.records[i];
    length=snprintf(text,sizeof(text),"RUNREC1,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%u,%u,%u,%u\r\n",
      (unsigned long)r->period,(unsigned long)r->math_cycles,(unsigned long)r->body_cycles,
      lroundf(r->id*1000),lroundf(r->iq*1000),lroundf(r->vd*1000),lroundf(r->vq*1000),r->duty[0],r->duty[1],r->duty[2],r->end_counter);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    length=snprintf(text,sizeof(text),"RUNPI1,%lu,%ld,%ld,%ld,%u\r\n",(unsigned long)r->period,
      run_trace_micro(r->pi_integral_d),run_trace_micro(r->pi_integral_q),lroundf(r->pi_limit*1000),r->pi_saturated);
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
    if (run_state.rotating) {
      length=snprintf(text,sizeof(text),"RUNROT1,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%u\r\n",(unsigned long)r->period,
        lroundf(r->angle*1000),lroundf(r->speed*1000),lroundf(r->emf_alpha*1000000),lroundf(r->emf_beta*1000000),
        lroundf(r->filtered_magnitude*1000000),lroundf(r->pll_speed*1000),r->pll_valid);
      HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#if FOC_OBSERVER_LAG_POSTSTOP
      motor_bemf_lag_output_t lag;
      const bool valid=run_poststop_lag(r,&lag);
      length=snprintf(text,sizeof(text),"RUNLAG1,%lu,%lu,%u,%ld,%ld,%ld,%ld,%u,%u\r\n",
        (unsigned long)r->period,(unsigned long)r->lag_raw.midpoint_cycle,r->lag_raw.source,
        run_trace_micro(r->lag_raw.angle),run_trace_micro(r->lag_raw.speed),
        run_trace_micro(lag.angle),run_trace_micro(lag.lag),r->lag_raw.valid,valid);
      HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#endif
    }
  }
#if FOC_SPEED30_DIAGNOSTIC
  length=snprintf(text,sizeof(text),"RUNDUMPEND1 records=%lu\r\n",(unsigned long)run_state.record_count);
  HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)length,100U);
#endif
  return true;
}
