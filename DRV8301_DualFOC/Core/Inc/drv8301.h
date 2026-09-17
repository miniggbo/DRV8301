#ifndef DRV8301_H
#define DRV8301_H

#include "main.h"
#include "motor_control_logic.h"
#include <stdbool.h>
#include <stdint.h>

#define DRV8301_STATUS2_DEVICE_ID_MASK 0x000FU
#define DRV8301_DEVICE_ID 0x0001U
#define DRV8301_CONTROL1_SAFE 0x0000U
#define DRV8301_CONTROL2_GAIN_10 0x0000U

bool drv8301_init(void);
bool drv8301_read(drv8301_register_t address, uint16_t *data);
bool drv8301_write(drv8301_register_t address, uint16_t data);
bool drv8301_read_status(uint16_t *status1, uint16_t *status2);

#endif
