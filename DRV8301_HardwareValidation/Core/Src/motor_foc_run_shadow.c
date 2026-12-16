#include "motor_foc_run_shadow.h"
#include "motor_timing.h"
#include "motor_speed_diagnostic.h"
#include "motor_emf_norm.h"
#include "motor_foc_memory.h"
#if MOTOR_CORE_CLOCK_HZ==480000000U && MOTOR_FOC_RUN_FILTER_HZ==50U && MOTOR_FOC_PERIOD_CYCLES==24000U
#include "motor_bemf_filter_gain_50hz.h"
#endif
#if FOC_OBSERVER_LAG_CANDIDATE
#include "motor_bemf_lag_impl.h"
#endif
#include <math.h>
#include "motor_float_finite.h"
_Static_assert(MOTOR_FOC_RUN_FILTER_HZ>=20U && MOTOR_FOC_RUN_FILTER_HZ<=300U,"观测滤波带宽须在20至300Hz内");
_Static_assert(MOTOR_FOC_RUN_SPEED_WINDOW==1U || MOTOR_FOC_RUN_SPEED_WINDOW==8U,"速度窗口须为1或8帧");
_Static_assert(FOC_OBSERVER_LAG_CANDIDATE==0 || FOC_OBSERVER_LAG_CANDIDATE==1,"旁路补偿开关必须为0或1");
#if FOC_OBSERVER_LAG_CANDIDATE
_Static_assert((uint64_t)MOTOR_FOC_PERIOD_CYCLES*20000U==MOTOR_CORE_CLOCK_HZ,"内部补偿核心仅适用20kHz");
#endif
#if FOC_OBSERVER_PROFILE
#include "main.h"
uint32_t motor_foc_run_profile[6];
#if FOC_OBSERVER_LAG_CANDIDATE
uint32_t motor_foc_lag_profile[3];
#endif
#define PROFILE_STAGE(n) do {motor_foc_run_profile[n]=DWT->CYCCNT;motor_foc_run_profile[5]=(n)+1U;} while (0)
#else
#define PROFILE_STAGE(n) ((void)0)
#endif
/* 四线实测线间约0.4842Ω的等效每相R；L仍为待验证参考值。 */
static const motor_bemf_model_config_t model_config={.2421f,.0000075f,.02f,
  MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES,MOTOR_FOC_JITTER_CYCLES};
static const motor_bemf_pll_config_t pll_config={
  .track={MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES,MOTOR_FOC_JITTER_CYCLES,16,.02f,6,314.15927f},
  .kp=100,.ki=2500,.maximum_phase_error=.5f,.confirm_frames=32};
static inline float observer_filter_gain(uint32_t previous,uint32_t width)
{
#if MOTOR_CORE_CLOCK_HZ==480000000U && MOTOR_FOC_RUN_FILTER_HZ==50U && MOTOR_FOC_PERIOD_CYCLES==24000U
  if (previous-23800U<=400U && width-23800U<=400U)
    return motor_bemf_filter_gain_50hz_lookup(previous+width-47600U);
#endif
  const float omega_dt=(6.28318530718f*MOTOR_FOC_RUN_FILTER_HZ)*(.5f*(float)previous+.5f*(float)width)/(float)MOTOR_CORE_CLOCK_HZ;
  return omega_dt/(1+omega_dt);
}
static void reset_observer(motor_foc_run_shadow_t *s)
{
  motor_bemf_model_init(&s->model,&model_config);
  motor_bemf_pll_init(&s->pll,&pll_config);
#if FOC_PHASE_CHAIN
  phase_context_reset(&s->phase_context);
#endif
  s->filter_seeded=false;
}
bool motor_foc_run_shadow_init(motor_foc_run_shadow_t *s,int direction)
{
  return motor_foc_run_shadow_init_duration(s,direction,1000U);
}
bool motor_foc_run_shadow_init_duration(motor_foc_run_shadow_t *s,int direction,unsigned duration_ms)
{
  if (!s) return false;
  *s=(motor_foc_run_shadow_t){0};
#if FOC_OBSERVER_PROFILE && FOC_OBSERVER_LAG_CANDIDATE
  motor_foc_lag_profile[0]=motor_foc_lag_profile[1]=motor_foc_lag_profile[2]=0;
#endif
#if FOC_SPEED20_DIAGNOSTIC
  if((direction!=1 && direction!=-1) || duration_ms!=MOTOR_SPEED_DIAGNOSTIC_MS)return false;
#else
  if ((direction!=1 && direction!=-1) || (duration_ms!=1000U && duration_ms!=5000U && duration_ms!=10000U)) return false;
#endif
  const motor_foc_startup_config_t startup={
    .handover={MOTOR_CORE_CLOCK_HZ,MOTOR_FOC_PERIOD_CYCLES,MOTOR_FOC_JITTER_CYCLES,
      MOTOR_FOC_PERIOD_CYCLES,32,100,6,314.15927f,10,.4f,.02f},
    .align_frames=2000,.maximum_frames=duration_ms*20U+1U,.initial_angle=0,
    .target_speed=(float)direction*
#if FOC_SPEED20_DIAGNOSTIC
      MOTOR_SPEED_DIAGNOSTIC_RAD_S,
#else
      (duration_ms==10000U?62.8318531f:31.4159265f),
#endif
    .acceleration=duration_ms>=5000U?12.5663706f:62.8318531f};
  if (!motor_foc_startup_init(&s->startup,&startup)) return false;
  reset_observer(s);s->initialized=true;return true;
}
bool motor_foc_run_angle(motor_foc_run_shadow_t *s,const motor_current_frame_t *f,motor_foc_angle_t *angle)
{
  if (!s || !s->initialized || !f || !f->valid || !angle){
    if(angle)*angle=(motor_foc_angle_t){0};
    return false;
  }
  if (!motor_foc_startup_command_step(&s->startup,f->period_id,f->cycle,angle) ||
      angle->source!=MOTOR_FOC_ANGLE_COMMAND) return false;
  return true;
}
#if FOC_SAME_FRAME_DRY
__attribute__((noinline))
#endif
bool motor_foc_run_observe(motor_foc_run_shadow_t *s,const motor_current_frame_t *f,
  const motor_foc_observation_t *current,const motor_pwm_voltage_output_t *v,motor_foc_run_observer_output_t *out)
{
  PROFILE_STAGE(0);
  if (out) motor_foc_clear(out,sizeof(*out));
  if (!s || !s->initialized || !out) return false;
  if (!f || !f->valid || !current || !current->current_valid ||
      current->period_id!=f->period_id || current->cycle!=f->cycle ||
      !motor_float_finite(current->alpha) || !motor_float_finite(current->beta)) {reset_observer(s);return false;}
  if (!v || !v->valid) {
    if (s->model.have_previous || s->filter_seeded || s->pll.seeded || s->pll.track.have_previous) reset_observer(s);
    return true;
  }
  const uint32_t width=v->end_cycle-v->begin_cycle;
  motor_bemf_voltage_source_t source=MOTOR_BEMF_UNAVAILABLE;
  if (v->source==MOTOR_PWM_VOLTAGE_SYNTHETIC) source=MOTOR_BEMF_SYNTHETIC;
  if (v->source==MOTOR_PWM_VOLTAGE_EXECUTION_MODEL) source=MOTOR_BEMF_EXECUTION_MODEL;
  if (source==MOTOR_BEMF_UNAVAILABLE || v->measured || v->hardware_qualified ||
      v->to_period!=f->period_id || v->end_cycle!=f->cycle || v->to_period-v->from_period!=1U ||
      width!=v->duration_cycles || width<MOTOR_FOC_PERIOD_CYCLES-MOTOR_FOC_JITTER_CYCLES ||
      width>MOTOR_FOC_PERIOD_CYCLES+MOTOR_FOC_JITTER_CYCLES || !motor_float_finite(v->alpha) || !motor_float_finite(v->beta) ||
      (s->model.have_previous && (v->begin_cycle!=s->model.cycle || v->from_period!=s->model.period || source!=s->model.source))) {
    reset_observer(s);return false;
  }
  const motor_bemf_model_input_t input={.period=f->period_id,.cycle=f->cycle,
    .previous_period=v->from_period,.previous_cycle=v->begin_cycle,.current_alpha=current->alpha,
    .current_beta=current->beta,.voltage_alpha=v->alpha,.voltage_beta=v->beta,.voltage_source=source,.valid=true};
  const bool previous=s->model.have_previous;
  PROFILE_STAGE(1);
  if (!motor_bemf_model_step_prepared(&s->model,&input,&out->raw)) {
    if (previous) {reset_observer(s);return false;}
    return true;
  }
  PROFILE_STAGE(2);
  if (!s->filter_seeded) {
    s->filter_alpha=out->raw.emf_alpha;s->filter_beta=out->raw.emf_beta;s->filter_seeded=true;
  } else {
    const float gain=observer_filter_gain(s->filter_width,width);
    s->filter_alpha+=gain*(out->raw.emf_alpha-s->filter_alpha);
    s->filter_beta+=gain*(out->raw.emf_beta-s->filter_beta);
  }
  s->filter_width=width;
  out->filtered=out->raw;
  out->filtered.emf_alpha=s->filter_alpha;out->filtered.emf_beta=s->filter_beta;
  out->filtered.magnitude=motor_emf_norm(s->filter_alpha,s->filter_beta,model_config.minimum_emf);
  if (!motor_float_finite(out->filtered.magnitude)) {reset_observer(s);*out=(motor_foc_run_observer_output_t){0};return false;}
  out->filtered.observable=out->filtered.magnitude>=model_config.minimum_emf;
  PROFILE_STAGE(3);
#if FOC_PHASE_CHAIN
  float candidate[4];
#if FOC_PHASE_TRACE
  out->phase_capture_begin_cycle=s->phase_context.capture_count?s->phase_context.capture_first_cycle:out->filtered.cycle-width/2U;
#endif
  const bool ready=phase_context_step_magnitude(&s->phase_context,out->filtered.period,
    out->filtered.cycle-width/2U,out->filtered.emf_alpha,out->filtered.emf_beta,out->filtered.magnitude,candidate)!=0;
  out->phase_rejection=s->phase_context.rejection;
  out->pll=(motor_bemf_pll_output_t){.period=out->filtered.period,.midpoint_cycle=out->filtered.cycle-width/2U,
    .source=out->filtered.source,.status=ready?MOTOR_BEMF_TRACK_CANDIDATE:
      s->phase_context.have_previous?MOTOR_BEMF_TRACK_WARMUP:MOTOR_BEMF_TRACK_INVALID,
    .rejection=(!ready && !s->phase_context.have_previous)?UINT8_MAX:MOTOR_BEMF_REJECT_NONE,
    .valid=ready,.angle=candidate[0],.speed=candidate[1],.phase_error=candidate[2]};
#elif MOTOR_FOC_RUN_SPEED_WINDOW==8U
  (void)motor_bemf_pll_step_windowed_prepared(&s->pll,&out->filtered,&out->pll);
#else
  (void)motor_bemf_pll_step_prepared(&s->pll,&out->filtered,&out->pll);
#endif
#if FOC_OBSERVER_LAG_CANDIDATE && !FOC_PHASE_CHAIN
  if (out->pll.valid) {
#if FOC_OBSERVER_PROFILE
    const uint32_t lag_begin=DWT->CYCCNT;
#endif
    /* 上游已验证来源、配置、角度、速度及残差；复用资格，不修改原PLL输出。 */
#if MOTOR_FOC_RUN_FILTER_HZ==50U
    (void)motor_bemf_lag_50hz_validated_inline(&out->pll,&out->lag);
#else
    (void)motor_bemf_lag_validated_inline(&out->pll,MOTOR_FOC_RUN_FILTER_HZ,&out->lag);
#endif
#if FOC_OBSERVER_PROFILE
    const uint32_t lag_elapsed=DWT->CYCCNT-lag_begin;
    motor_foc_lag_profile[0]=lag_elapsed;
    if (lag_elapsed>motor_foc_lag_profile[1]) motor_foc_lag_profile[1]=lag_elapsed;
    ++motor_foc_lag_profile[2];
#endif
  }
#endif
  PROFILE_STAGE(4);
  return true;
}
