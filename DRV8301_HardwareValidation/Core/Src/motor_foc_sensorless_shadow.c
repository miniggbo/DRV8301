#include "motor_foc_sensorless_shadow.h"
#include <math.h>
bool motor_foc_sensorless_init(motor_foc_sensorless_t *s,const motor_foc_sensorless_config_t *c)
{
  if (!s) return false;
  const motor_foc_sensorless_config_t copy=c?*c:(motor_foc_sensorless_config_t){0};
  *s=(motor_foc_sensorless_t){.config=copy};
  if (!c || copy.model.clock_hz!=copy.pll.track.clock_hz ||
      copy.model.clock_hz!=copy.startup.handover.core_hz || copy.model.clock_hz!=copy.control.pi.core_hz ||
      copy.model.nominal_cycles!=copy.pll.track.nominal_cycles ||
      copy.model.nominal_cycles!=copy.startup.handover.period_cycles || copy.model.nominal_cycles!=copy.control.pi.period_cycles ||
      copy.model.jitter_cycles!=copy.pll.track.jitter_cycles ||
      copy.model.jitter_cycles!=copy.startup.handover.jitter_cycles || copy.model.jitter_cycles!=copy.control.pi.jitter_cycles ||
      !motor_bemf_model_init(&s->model,&copy.model) || !motor_bemf_pll_init(&s->pll,&copy.pll) ||
      !motor_foc_startup_init(&s->startup,&copy.startup) || !motor_foc_shadow_init(&s->controller,&copy.control)) return false;
  s->initialized=true;
  return true;
}
static bool fail(motor_foc_sensorless_t *s,motor_foc_sensorless_output_t *out)
{
  if (s) {
    s->fault=true;s->model.have_previous=false;s->pll.seeded=false;s->pll.track.have_previous=false;
    s->startup.fault=true;s->startup.handover.stage=MOTOR_FOC_HANDOVER_FAULT;
    s->controller.pi.integral_d=s->controller.pi.integral_q=0;s->controller.pi.have_frame=false;
    if (s->controller.fault==MOTOR_FOC_SHADOW_OK) s->controller.fault=MOTOR_FOC_SHADOW_FRAME;
  }
  if (out) *out=(motor_foc_sensorless_output_t){.trajectory={.selection={
    .stage=MOTOR_FOC_HANDOVER_FAULT,.stop_requested=true,.shadow_only=true}},.control={.shadow_only=true}};
  return false;
}
static void reset_observer(motor_foc_sensorless_t *s)
{
  motor_bemf_model_init(&s->model,&s->config.model);
  motor_bemf_pll_init(&s->pll,&s->config.pll);
}
bool motor_foc_sensorless_shadow_step(motor_foc_sensorless_t *s,const motor_current_frame_t *frame,
  uint32_t vdda_mv,const motor_pwm_voltage_output_t *voltage,const motor_current_pi_bus_t *bus,
  float reference_d,float reference_q,uint32_t now_cycle,motor_foc_sensorless_output_t *out)
{
  if (out) *out=(motor_foc_sensorless_output_t){0};
  if (!s || !out || !s->initialized || s->fault || !frame || !frame->valid ||
      now_cycle-frame->cycle>s->controller.config.frame_max_age_cycles) return fail(s,out);
  if (!voltage || !voltage->valid) reset_observer(s);
  else {
    const uint32_t width=voltage->end_cycle-voltage->begin_cycle;
    const motor_bemf_model_config_t *c=&s->config.model;
    motor_bemf_voltage_source_t source=MOTOR_BEMF_UNAVAILABLE;
    if (voltage->source==MOTOR_PWM_VOLTAGE_SYNTHETIC) source=MOTOR_BEMF_SYNTHETIC;
    if (voltage->source==MOTOR_PWM_VOLTAGE_EXECUTION_MODEL) source=MOTOR_BEMF_EXECUTION_MODEL;
    if (source==MOTOR_BEMF_UNAVAILABLE || voltage->measured || voltage->hardware_qualified ||
        voltage->to_period!=frame->period_id || voltage->end_cycle!=frame->cycle ||
        voltage->to_period-voltage->from_period!=1U || width!=voltage->duration_cycles ||
        width<c->nominal_cycles-c->jitter_cycles || width>c->nominal_cycles+c->jitter_cycles ||
        !isfinite(voltage->alpha) || !isfinite(voltage->beta)) return fail(s,out);
    if (s->model.have_previous && (voltage->begin_cycle!=s->model.cycle || voltage->from_period!=s->model.period))
      return fail(s,out);
    if (s->model.have_previous && source!=s->model.source) reset_observer(s);
    motor_foc_observation_t current;
    if (!motor_foc_observe(frame,vdda_mv,0,&current)) return fail(s,out);
    const motor_bemf_model_input_t input={.period=frame->period_id,.cycle=frame->cycle,
      .previous_period=voltage->from_period,.previous_cycle=voltage->begin_cycle,
      .current_alpha=current.alpha,.current_beta=current.beta,.voltage_alpha=voltage->alpha,
      .voltage_beta=voltage->beta,.voltage_source=source,.valid=true};
    const bool had_previous=s->model.have_previous;
    if (!motor_bemf_model_step(&s->model,&input,&out->emf) && had_previous) return fail(s,out);
    motor_bemf_pll_step(&s->pll,&out->emf,&out->pll);
  }
  if (!motor_foc_startup_shadow_step(&s->startup,&s->controller,frame,vdda_mv,out->pll.valid?&out->pll:0,
      bus,reference_d,reference_q,now_cycle,&out->trajectory,&out->control)) return fail(s,out);
  return true;
}
