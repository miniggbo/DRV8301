#ifndef MESC_CONFIG_EQUAL_H
#define MESC_CONFIG_EQUAL_H
#include <stdbool.h>
#include "motor_foc_memory.h"
/* 仅用于四字节对齐且整字长的配置快照，逐位比较包括填充字节。 */
static inline __attribute__((always_inline)) bool mesc_config_equal(const void *left,const void *right,size_t size)
{
 const motor_foc_alias_word_t *a=left,*b=right;uint32_t difference=0;
 const size_t words=size/sizeof(*a);size_t i=0;
 for(;i+4<=words;i+=4)
  difference|=(a[i]^b[i])|(a[i+1]^b[i+1])|(a[i+2]^b[i+2])|(a[i+3]^b[i+3]);
 for(;i<words;i++)difference|=a[i]^b[i];
 return difference==0;
}
#endif
