#include "motor_resistance_probe.h"
#if FOC_RESISTANCE_PHASE_MAP
#include "motor_foc_memory.h"
_Static_assert(sizeof(motor_resistance_probe_input_t)%sizeof(motor_foc_alias_word_t)==0U,"输入须按字归档");
#endif
#include <math.h>
#include <stddef.h>
#if !FOC_RESISTANCE_PHASE_MAP
static const unsigned levels[6]={400,200,100,400,200,100};
#endif
static motor_resistance_probe_record_t records[MOTOR_RESISTANCE_PROBE_RECORDS];
static unsigned count;
static uint8_t source;
void motor_resistance_probe_reset(void){count=0;source=0;}
float motor_resistance_probe_reference(uint32_t frame)
{
 if(frame>=MOTOR_RESISTANCE_PROBE_FRAMES)return 0;
 const unsigned stage=frame/MOTOR_RESISTANCE_PROBE_PLATFORM,offset=frame%MOTOR_RESISTANCE_PROBE_PLATFORM;
#if FOC_RESISTANCE_PHASE_MAP
 const float target=stage&1U?.2f:.4f;
 const float previous=stage?(stage&1U?.4f:.2f):0;
#else
 const float target=(float)levels[stage]/1000.0f;
 const float previous=stage?(float)levels[stage-1U]/1000.0f:0;
#endif
 return offset<400U?previous+(target-previous)*(float)offset/400.0f:target;
}
#if FOC_RESISTANCE_PHASE_MAP
float motor_resistance_probe_angle(uint32_t frame)
{
 if(frame>=MOTOR_RESISTANCE_PROBE_FRAMES)return 0;
 const unsigned stage=frame/MOTOR_RESISTANCE_PROBE_PLATFORM,offset=frame%MOTOR_RESISTANCE_PROBE_PLATFORM;
 const float target=(float)(stage/2U)*1.0471975512f;
 const float previous=stage?(float)((stage-1U)/2U)*1.0471975512f:0;
 return offset<400U?previous+(target-previous)*(float)offset/400.0f:target;
}
#endif
bool motor_resistance_probe_sample_due(uint32_t frame)
{
 return frame<MOTOR_RESISTANCE_PROBE_FRAMES && frame%MOTOR_RESISTANCE_PROBE_PLATFORM>=MOTOR_RESISTANCE_PROBE_SAMPLE_START &&
  (frame%MOTOR_RESISTANCE_PROBE_PLATFORM-MOTOR_RESISTANCE_PROBE_SAMPLE_START)%64U==0U;
}
bool motor_resistance_probe_push(const motor_resistance_probe_input_t *in)
{
 if(!in || !in->valid || count>=MOTOR_RESISTANCE_PROBE_RECORDS || in->applied_period!=in->period ||
    (in->source!=1U && in->source!=3U) || (source && in->source!=source) ||
    in->bus_mv<4000U || in->bus_mv>14000U)return false;
 const unsigned expected=64U+(count/63U)*MOTOR_RESISTANCE_PROBE_PLATFORM+MOTOR_RESISTANCE_PROBE_SAMPLE_START+(count%63U)*64U;
 const uint32_t width=in->end_cycle-in->begin_cycle;
 if(in->period!=expected || width<23800U || width>24200U)return false;
#if FOC_RESISTANCE_PHASE_MAP
 if(!isfinite(in->command_angle) || fabsf(in->command_angle-motor_resistance_probe_angle(in->period-64U))>1e-6f)return false;
 if(in->sign_mask>63U)return false;
 for(unsigned i=0;i<3;i++){
  const float begin=in->current_start[i],end=in->current_end[i];
  const unsigned sign=end>.02f?1U:end<-.02f?2U:0U;
  if(!isfinite(begin) || !isfinite(end) || fabsf(begin)>2 || fabsf(end)>2 ||
     fabsf(in->current[i]-(.5f*begin+.5f*end))>3e-7f || ((in->sign_mask>>(2U*i))&3U)!=sign)return false;
 }
#endif
#if !FOC_RESISTANCE_PHASE_MAP
 float poles[3];
#endif
 for(unsigned i=0;i<3;i++){
  if(!isfinite(in->current[i]) || fabsf(in->current[i])>2 || in->compare[i]<180U || in->compare[i]>2610U)return false;
#if !FOC_RESISTANCE_PHASE_MAP
  poles[i]=(float)in->compare[i]*4.0f/(float)width*((float)in->bus_mv/1000.0f);
#endif
 }
#if !FOC_RESISTANCE_PHASE_MAP
 const float mean=(poles[0]+poles[1]+poles[2])/3.0f;
#endif
#if FOC_RESISTANCE_PHASE_MAP
 motor_resistance_probe_record_t *record=&records[count];
 volatile motor_foc_alias_word_t *destination=(void *)&record->input;
 const motor_foc_alias_word_t *origin=(const void *)in;
 /* 有界字写入，避免较大结构体再次生成Flash通用拷贝。 */
 for(unsigned i=0;i<sizeof(*in)/sizeof(*origin);i++)destination[i]=origin[i];
 ++count;source=in->source;return true;
#else
 const motor_resistance_probe_record_t record={.input=*in,.ideal_alpha=poles[0]-mean,
  .ideal_beta=(poles[1]-poles[2])/1.7320508075688772f,
  .reference=motor_resistance_probe_reference(in->period-64U),.stage=(uint8_t)(count/63U)};
 records[count++]=record;source=in->source;return true;
#endif
}
unsigned motor_resistance_probe_count(void){return count;}
bool motor_resistance_probe_get(unsigned index,motor_resistance_probe_record_t *record)
{
 if(!record || index>=count)return false;
 *record=records[index];
#if FOC_RESISTANCE_PHASE_MAP
 // 只在停机导出时计算派生量，中断内保留原始同帧快照。
 const motor_resistance_probe_input_t *in=&record->input;
 const uint32_t width=in->end_cycle-in->begin_cycle;
 float poles[3];
 for(unsigned i=0;i<3;i++)poles[i]=(float)in->compare[i]*4.0f/(float)width*((float)in->bus_mv/1000.0f);
 const float mean=(poles[0]+poles[1]+poles[2])/3.0f;
 record->ideal_alpha=poles[0]-mean;record->ideal_beta=(poles[1]-poles[2])/1.7320508075688772f;
 record->reference=motor_resistance_probe_reference(in->period-64U);record->stage=(uint8_t)(index/63U);
#endif
 return true;
}
