#ifndef MOTOR_FOC_MEMORY_H
#define MOTOR_FOC_MEMORY_H
#include <stddef.h>
#include <stdint.h>
typedef uint32_t motor_foc_alias_word_t __attribute__((__may_alias__));
/* 仅FOC普通RAM对象；按对齐字清零，不替换全局memset，不用于外设寄存器。 */
static inline __attribute__((always_inline)) void motor_foc_clear(void *object, size_t size)
{
  // 小型定长且对齐的对象直接展开；未对齐或变长对象仍走原路径。
  if (__builtin_constant_p(size) && size <= 256U && (size & 3U) == 0U && ((uintptr_t)object & 3U) == 0U) {
    volatile motor_foc_alias_word_t *fixed = (volatile motor_foc_alias_word_t *)object;
#pragma GCC unroll 64
    for (size_t i = 0U; i < size / sizeof(*fixed); ++i) fixed[i] = 0U;
    return;
  }
  volatile unsigned char *byte = (volatile unsigned char *)object;
  while (size != 0U && ((uintptr_t)byte & 3U) != 0U) { *byte++ = 0U; --size; }
  if (size == 0U) return;
  volatile motor_foc_alias_word_t *word = (volatile motor_foc_alias_word_t *)byte;
  // volatile避免编译器重新折叠成nano库的逐字节memset。
  while (size >= 4U * sizeof(*word)) {
    word[0] = 0U;
    word[1] = 0U;
    word[2] = 0U;
    word[3] = 0U;
    word += 4U;
    size -= 4U * sizeof(*word);
  }
  while (size >= sizeof(*word)) { *word++ = 0U; size -= sizeof(*word); }
  byte = (volatile unsigned char *)word;
  while (size != 0U) { *byte++ = 0U; --size; }
}
#endif
