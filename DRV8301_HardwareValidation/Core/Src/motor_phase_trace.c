#include "motor_phase_trace.h"
_Static_assert((MOTOR_PHASE_TRACE_DEPTH&(MOTOR_PHASE_TRACE_DEPTH-1U))==0U,"窗口深度须为2的幂");
_Static_assert(sizeof(motor_phase_trace_record_t)==64U,"模型输入记录须保持固定布局");
static motor_phase_trace_record_t records[MOTOR_PHASE_TRACE_DEPTH] __attribute__((section(".phase_trace"),aligned(32)));
static motor_phase_trace_meta_t meta;
static uint32_t head,sequence,anchor_sequence,anchor_cycle,anchor_period;
static bool tracking,have_anchor;
#if FOC_PHASE_TRACE_LONG
bool motor_phase_trace_trigger_ready(uint32_t period,uint32_t hold_period)
{
 return period>=hold_period && period-hold_period>=MOTOR_PHASE_TRACE_DEPTH;
}
#endif
void motor_phase_trace_reset(void)
{
 meta=(motor_phase_trace_meta_t){0};head=sequence=anchor_sequence=anchor_cycle=anchor_period=0;
 tracking=have_anchor=false;
}
void motor_phase_trace_push(const motor_phase_trace_record_t *record,uint32_t capture_begin,uint8_t source,bool trigger)
{
 if(meta.frozen)return;
 if(!record || (source!=1U && source!=3U)){motor_phase_trace_reset();return;}
 if(meta.count && meta.source!=source)motor_phase_trace_reset();
 meta.source=source;
 if(!tracking || capture_begin!=anchor_cycle){
  tracking=true;anchor_cycle=capture_begin;anchor_period=record->period;
  anchor_sequence=sequence;have_anchor=capture_begin==record->cycle;
 }
 records[head]=*record;head=(head+1U)&(MOTOR_PHASE_TRACE_DEPTH-1U);++sequence;
 if(meta.count<MOTOR_PHASE_TRACE_DEPTH)++meta.count;
 if(!trigger)return;
 if(!have_anchor || sequence-anchor_sequence>meta.count){++meta.skipped;return;}
 meta.frozen=meta.complete=true;meta.trigger_period=record->period;
 meta.anchor_cycle=anchor_cycle;meta.anchor_period=anchor_period;
}
const motor_phase_trace_meta_t *motor_phase_trace_meta(void){return &meta;}
bool motor_phase_trace_get(unsigned index,motor_phase_trace_record_t *record)
{
 if(!record || !meta.frozen || !meta.complete || index>=meta.count)return false;
 *record=records[(head+MOTOR_PHASE_TRACE_DEPTH-meta.count+index)&(MOTOR_PHASE_TRACE_DEPTH-1U)];return true;
}
