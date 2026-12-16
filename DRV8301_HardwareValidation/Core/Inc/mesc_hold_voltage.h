#ifndef MESC_HOLD_VOLTAGE_H
#define MESC_HOLD_VOLTAGE_H
#include <stdbool.h>

bool mesc_hold_voltage_start(void);
void mesc_hold_voltage_poll(bool active);
void mesc_hold_voltage_dump(unsigned vdda_mv);
#endif
