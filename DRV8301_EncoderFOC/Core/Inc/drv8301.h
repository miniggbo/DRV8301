#ifndef DRV8301_H
#define DRV8301_H

#include "main.h"
#include "motor_control_logic.h"
#include <stdbool.h>
#include <stdint.h>

#define DRV8301_STATUS2_DEVICE_ID_MASK 0x000FU
#define DRV8301_DEVICE_ID 0x0001U
#define DRV8301_CONTROL1_SAFE 0x0000U
#define DRV8301_CONTROL1_PWM6 DRV8301_CONTROL1_SAFE
#define DRV8301_CONTROL1_PWM3 (DRV8301_CONTROL1_SAFE | 0x0008U)
#define DRV8301_CONTROL2_GAIN_10 0x0000U
#define DRV8301_CONTROL2_GAIN_20 0x0100U  // 增益 20
#define DRV8301_CONTROL2_GAIN_40 0x0200U  // 增益 40
#define DRV8301_CONTROL2_GAIN_80 0x0300U  // 增益 80

typedef enum {
  DRV8301_DEVICE_MOTOR1,
  DRV8301_DEVICE_MOTOR2
} drv8301_device_t;

extern volatile uint16_t drv8301_debug_status1;
extern volatile uint16_t drv8301_debug_status2;
extern volatile uint16_t drv8301_debug_last_rx;
extern volatile uint32_t drv8301_debug_stage;
extern volatile uint32_t drv8301_debug_fault_flags;
extern volatile uint32_t drv8301_debug_spi_error;
extern volatile uint32_t drv8301_debug_spi_sr;

bool drv8301_init(void);
bool drv8301_read(drv8301_register_t address, uint16_t *data);
bool drv8301_write(drv8301_register_t address, uint16_t data);
bool drv8301_read_status(uint16_t *status1, uint16_t *status2);
bool drv8301_capture_fault_status(void);
bool drv8301_init_device(drv8301_device_t device);
bool drv8301_read_device(drv8301_device_t device, drv8301_register_t address, uint16_t *data);

#endif
