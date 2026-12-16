#include "motor_inductance_capture.h"
#include <stddef.h>
static motor_inductance_record_t records[MOTOR_INDUCTANCE_RECORDS];
static unsigned count;
static bool fault,finished;
static uint32_t terminal_reason;
void motor_inductance_capture_reset(void){count=0;fault=finished=false;terminal_reason=UINT32_MAX;}
static bool valid(const motor_inductance_record_t *in)
{
 if(!in || count>=MOTOR_INDUCTANCE_RECORDS || in->source!=1U || in->submitted_valid!=1U || in->applied_valid>1U ||
    !in->raw_u || !in->raw_v || in->raw_u==UINT16_MAX || in->raw_v==UINT16_MAX ||
    in->vdda_mv<2700U || in->vdda_mv>3600U || in->bus_mv<4000U || in->bus_mv>14000U ||
    in->counter<3210U || in->counter>=5820U || in->sign_mask>63U)return false;
 const uint32_t begin=in->frame_cycle-in->bus_begin,end=in->frame_cycle-in->bus_end;
 if(!end || end>begin || begin>24000U)return false;
 const int32_t u=(int32_t)in->raw_u-in->offset_u,v=(int32_t)in->raw_v-in->offset_v;
 const int32_t delta[3]={u,v,-u-v};
 for(unsigned i=0;i<3;i++)if(delta[i]<-3500 || delta[i]>3500 || ((in->sign_mask>>(i*2U))&3U)==3U ||
    in->compare[i]!=(in->applied_valid?1500U:0U))return false;
 if(in->applied_valid && in->applied_period!=in->period)return false;
 if(count){
  const motor_inductance_record_t *previous=&records[count-1U];
  const uint32_t elapsed=in->frame_cycle-previous->frame_cycle;
  if(!in->applied_valid || in->period-previous->period!=MOTOR_INDUCTANCE_STRIDE ||
     elapsed<23800U*MOTOR_INDUCTANCE_STRIDE || elapsed>24200U*MOTOR_INDUCTANCE_STRIDE ||
     in->offset_u!=previous->offset_u || in->offset_v!=previous->offset_v || in->vdda_mv!=previous->vdda_mv)return false;
 }else if(in->applied_valid || in->applied_period)return false;
 return true;
}
bool motor_inductance_capture_push(const motor_inductance_record_t *in)
{
 if(fault || finished || !valid(in)){fault=true;return false;}
 records[count++]=*in;return true;
}
unsigned motor_inductance_capture_count(void){return count;}
bool motor_inductance_capture_fault(void){return fault;}
void motor_inductance_capture_finish(uint32_t reason){if(!finished){finished=true;terminal_reason=reason;}}
bool motor_inductance_capture_complete(void){return finished && !terminal_reason && !fault && count==MOTOR_INDUCTANCE_RECORDS;}
uint32_t motor_inductance_capture_reason(void){return terminal_reason;}
bool motor_inductance_capture_get(unsigned index,motor_inductance_record_t *record)
{
 if(!record || index>=count)return false;
 *record=records[index];return true;
}
