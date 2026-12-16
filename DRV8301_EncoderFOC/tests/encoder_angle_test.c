#include "encoder_angle.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void sample(encoder_angle_t *s,unsigned raw,unsigned status,uint32_t seq,uint32_t cycle){uint32_t data=(raw<<4)|status,word=(data<<6)|Mt6701_Crc6(data);uint8_t b[3]={word>>16,word>>8,word};assert(encoder_angle_push(s,b,seq,cycle));}
int main(void){
 encoder_angle_t s;encoder_angle_output_t out;encoder_angle_config_t c={.pole_pairs=7,.direction=1,.zero_raw=0,.max_step=1024,.max_interval_cycles=24000,.max_age_cycles=24000,.calibrated=true};
 assert(encoder_angle_init(&s,&c));assert(!encoder_angle_get(&s,0,&out));
 assert(encoder_angle_init(&s,&c));sample(&s,16380,0,UINT32_MAX,UINT32_MAX-10000);sample(&s,4,0,0,13999);assert(s.last_step==8);assert(encoder_angle_get(&s,14000,&out));assert(out.electrical_ticks==112 && out.electrical_valid && !out.drive_authorized);
 assert(!encoder_angle_get(&s,37999,&out) && s.fault && !out.electrical_valid);
 for(int direction=-1;direction<=1;direction+=2)for(unsigned zero=0;zero<16384;zero+=4096){c.direction=direction;c.zero_raw=zero;for(unsigned raw=0;raw<16384;raw++){assert(encoder_angle_init(&s,&c));sample(&s,raw,0,1,24000);assert(encoder_angle_get(&s,24000,&out));int expected=((int)raw-(int)zero)*direction*7;expected%=16384;if(expected<0)expected+=16384;assert(out.electrical_ticks==expected*4);}}
 c.direction=1;c.zero_raw=0;c.calibrated=false;assert(encoder_angle_init(&s,&c));sample(&s,100,0,1,24000);assert(encoder_angle_get(&s,24000,&out) && !out.electrical_valid);
 for(unsigned status=1;status<16;status++){if(status==4)continue;assert(encoder_angle_init(&s,&c));uint32_t d=(100<<4)|status,w=(d<<6)|Mt6701_Crc6(d);uint8_t b[3]={w>>16,w>>8,w};assert(!encoder_angle_push(&s,b,1,24000) && s.fault);}
 assert(encoder_angle_init(&s,&c));uint8_t corrupt[3]={0,0,1};assert(!encoder_angle_push(&s,corrupt,1,24000));assert(!encoder_angle_push(&s,corrupt,2,48000));
 assert(encoder_angle_init(&s,&c));sample(&s,0,0,1,24000);uint32_t d=(2000<<4),w=(d<<6)|Mt6701_Crc6(d);uint8_t jump[3]={w>>16,w>>8,w};assert(!encoder_angle_push(&s,jump,2,48000));

 c.calibrated=true;c.direction=1;c.zero_raw=0;c.pole_pairs=7;
 for(unsigned fault=0;fault<6;fault++){
  assert(encoder_angle_init(&s,&c));sample(&s,10,0,5,48000);
  uint32_t seq=fault==0?5:fault==1?7:fault==2?4:6;
  uint32_t cycle=fault==3?48000:fault==4?47999:fault==5?72001:72000;
  uint32_t d=11U<<4,w=(d<<6)|Mt6701_Crc6(d);uint8_t bytes[3]={w>>16,w>>8,w};
  assert(!encoder_angle_push(&s,bytes,seq,cycle) && s.fault);
  out=(encoder_angle_output_t){.electrical_valid=true,.drive_authorized=true};assert(!encoder_angle_get(&s,72000,&out) && !out.electrical_valid && !out.drive_authorized);
 }
 /* 新样本间隔可等于一个周期；读取旧样本达到截止即拒绝。 */
 assert(encoder_angle_init(&s,&c));sample(&s,100,0,1,24000);sample(&s,101,0,2,48000);assert(encoder_angle_get(&s,71999,&out));assert(!encoder_angle_get(&s,72000,&out));
 for(unsigned bit=0;bit<24;bit++){
  assert(encoder_angle_init(&s,&c));uint32_t d=1234U<<4,w=((d<<6)|Mt6701_Crc6(d))^(1U<<bit);uint8_t bytes[3]={w>>16,w>>8,w};assert(!encoder_angle_push(&s,bytes,1,24000));
 }
 for(unsigned fault=0;fault<9;fault++){
  encoder_angle_config_t bad=c;
  if(fault==0)bad.pole_pairs=65;
  if(fault==1)bad.direction=0;
  if(fault==2)bad.zero_raw=16384;
  if(fault==3)bad.max_step=0;
  if(fault==4)bad.max_step=8192;
  if(fault==5)bad.max_age_cycles=0;
  if(fault==6)bad.max_age_cycles=24001;
  if(fault==7)bad.max_interval_cycles=0;
  if(fault==8)bad.max_interval_cycles=24001;
  assert(!encoder_angle_init(&s,&bad));
 }
 c.pole_pairs=0;assert(!encoder_angle_init(&s,&c));puts("编码器方向/零偏/全角度/计数环绕/时效/磁场/CRC/跳变测试通过");return 0;
}
