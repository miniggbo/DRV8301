#include "encoder_stream.h"
#include "encoder_abz.h"
#include <stdio.h>
static volatile bool enabled;
static uint32_t last_tick;
void encoder_stream_stop(void){enabled=false;}
bool encoder_stream_start(uint32_t now)
{
 enabled=false;
 if(!encoder_abz_start_motor(0) || !encoder_abz_start_motor(1)){encoder_abz_stop_motor(0);encoder_abz_stop_motor(1);return false;}
 last_tick=now;enabled=true;return true;
}
void encoder_stream_poll(uint32_t now,bool control_active,void (*send)(const char *))
{
 if(control_active){enabled=false;return;}
 if(!enabled || !send || now-last_tick<100U)return;
 last_tick=now;
 encoder_abz_snapshot_t rows[2];
 if(!encoder_abz_read_motor(0,&rows[0]) || !encoder_abz_read_motor(1,&rows[1])){enabled=false;send("ENC STREAM INVALID STOPPED\r\n");return;}
 for(unsigned motor=0;motor<2 && enabled;motor++){
  const encoder_abz_snapshot_t *r=&rows[motor];char text[180];
  (void)snprintf(text,sizeof(text),"ENC%u CNT=%u A=%u B=%u Z=%u T_MS=%lu INPUT_ONLY=1 PPR_UNKNOWN=1 CALIBRATED=0 BRIDGE_OFF=1\r\n",motor+1,r->count,r->a,r->b,r->z,(unsigned long)now);send(text);
 }
}
