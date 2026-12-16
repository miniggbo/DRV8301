#include "encoder_stream.h"
#include "encoder_abz.h"
#include <assert.h>
#include <string.h>
static unsigned sent;static bool fail_start,fail_read;static char last[200];
bool encoder_abz_start_motor(unsigned motor){return motor<2 && !fail_start;}
void encoder_abz_stop_motor(unsigned motor){(void)motor;}
bool encoder_abz_read_motor(unsigned motor,encoder_abz_snapshot_t *r){if(fail_read)return false;*r=(encoder_abz_snapshot_t){.count=100+motor,.a=true,.z=1};return true;}
static void send(const char *text){sent++;strcpy(last,text);}
int main(void){assert(encoder_stream_start(0));encoder_stream_poll(99,false,send);assert(sent==0);encoder_stream_poll(100,false,send);assert(sent==2 && strstr(last,"ENC2 CNT=101") && strstr(last,"T_MS=100"));encoder_stream_poll(199,false,send);assert(sent==2);encoder_stream_stop();encoder_stream_poll(200,false,send);assert(sent==2);assert(encoder_stream_start(0xffffffcdU));encoder_stream_poll(49,false,send);assert(sent==4);encoder_stream_poll(149,true,send);encoder_stream_poll(249,false,send);assert(sent==4);fail_start=true;assert(!encoder_stream_start(0));fail_start=false;assert(encoder_stream_start(0));fail_read=true;encoder_stream_poll(100,false,send);assert(sent==5 && strstr(last,"INVALID"));encoder_stream_poll(200,false,send);assert(sent==5);return 0;}
