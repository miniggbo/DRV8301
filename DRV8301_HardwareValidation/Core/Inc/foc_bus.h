#ifndef FOC_BUS_H
#define FOC_BUS_H
#include <stdbool.h>
#include <stdint.h>
enum {FOC_BUS_WARMUP=1,FOC_BUS_NO_NEW,FOC_BUS_CONFIG,FOC_BUS_ERROR,FOC_BUS_RANGE,FOC_BUS_WINDOW,FOC_BUS_READ_REJECTED,FOC_BUS_PERIOD};
typedef struct {
  uint32_t sequence,delivery_begin,delivery_end,vdda_mv,bus_mv;
  uint16_t raw;
  bool valid,sample_time_confirmed,hardware_qualified;
} foc_bus_record_t;
/* 普通前台写者；诊断独占期间立即返回。交付窗不等于ADC孔径。 */
void foc_bus_poll(void);
/* 仅停桥诊断生命周期调用；周期开始丢弃旧TC，捕获只接受本周期新交付。 */
void foc_bus_acquire(uint32_t period);
void foc_bus_period_begin(uint32_t period);
void foc_bus_capture(uint32_t period);
void foc_bus_release(void);
/* 一次版本检查，不自旋；年龄按交付窗口最早端计算。 */
bool foc_bus_get(uint32_t now,uint32_t maximum_delivery_age,foc_bus_record_t *output);
bool foc_bus_dump(void);
#endif
