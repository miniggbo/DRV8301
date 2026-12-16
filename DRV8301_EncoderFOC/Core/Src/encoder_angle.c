#include "encoder_angle.h"
#include <stddef.h>
static bool reject(encoder_angle_t *s){if(s)s->fault=true;return false;}
bool encoder_angle_init(encoder_angle_t *s,const encoder_angle_config_t *c)
{
 if(!s)return false;
 const encoder_angle_config_t copy=c?*c:(encoder_angle_config_t){0};*s=(encoder_angle_t){0};
 if(!c || !copy.pole_pairs || copy.pole_pairs>64 || (copy.direction!=1 && copy.direction!=-1) || copy.zero_raw>=16384 || !copy.max_step || copy.max_step>=8192 || !copy.max_interval_cycles || copy.max_interval_cycles>24000 || !copy.max_age_cycles || copy.max_age_cycles>24000)return reject(s);
 s->config=copy;s->initialized=true;return true;
}
bool encoder_angle_push(encoder_angle_t *s,const uint8_t bytes[3],uint32_t sequence,uint32_t cycle)
{
 if(!s || !s->initialized || s->fault || !bytes)return reject(s);
 Mt6701Frame frame;
 if(!Mt6701_ParseFrame(bytes,&frame) || frame.magneticStatus!=0 || frame.trackingLost)return reject(s);
 int32_t step=0;
 if(s->have_sample){
  uint32_t elapsed=cycle-s->cycle;
  if(sequence-s->sequence!=1U || !elapsed || elapsed>s->config.max_interval_cycles)return reject(s);
  step=(int32_t)frame.angleRaw-s->raw;if(step>8192)step-=16384;if(step< -8192)step+=16384;
  if(step>(int32_t)s->config.max_step || step< -(int32_t)s->config.max_step)return reject(s);
 }
 s->sequence=sequence;s->cycle=cycle;s->raw=frame.angleRaw;s->last_step=step;s->have_sample=true;return true;
}
bool encoder_angle_get(encoder_angle_t *s,uint32_t now,encoder_angle_output_t *out)
{
 if(out)*out=(encoder_angle_output_t){0};
 if(!out || !s || !s->initialized || s->fault)return false;
 if(!s->have_sample)return false;
 if(now-s->cycle>=s->config.max_age_cycles)return reject(s);
 int32_t electric=((int32_t)s->raw-s->config.zero_raw)*s->config.direction*s->config.pole_pairs;
 electric%=16384;if(electric<0)electric+=16384;
 out->mechanical_raw=s->raw;out->mechanical_radians=s->raw*(6.283185307179586f/16384.f);out->mechanical_valid=true;
 /* 未标定时只报告机械角；此层永不授予通桥资格。 */
 if(s->config.calibrated){out->electrical_ticks=(uint16_t)(electric*4);out->electrical_radians=electric*(6.283185307179586f/16384.f);out->electrical_valid=true;}
 return true;
}
