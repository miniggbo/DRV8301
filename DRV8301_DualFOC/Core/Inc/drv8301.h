#ifndef DRV8301_H
#define DRV8301_H

#include "main.h"
#include <stdint.h>

// DRV8301 SPI 命令格式
#define DRV8301_READ_cmd    0x8000
#define DRV8301_WRITE_cmd   0x0000

// DRV8301 寄存器地址
#define DRV8301_ADDR_CONTROL1   0x00
#define DRV8301_ADDR_CONTROL2   0x01
#define DRV8301_ADDR_CONTROL3   0x02
#define DRV8301_ADDR_OCP        0x03
#define DRV8301_ADDR_CSA        0x04
#define DRV8301_ADDR_VENDOR     0x07

// DRV8301 引脚定义
#define DRV1_NCS_PIN    DRV1_NCS_Pin
#define DRV1_NCS_PORT   DRV1_NCS_GPIO_Port
#define DRV_SPI_SCLK    DRV_SPI_SCLK_Pin
#define DRV_SPI_MISO    DRV_SPI_MISO_Pin
#define DRV_SPI_MOSI    DRV_SPI_MOSI_Pin
#define DRV_SPI_PORT    GPIOD  // 片选端口

// 函数声明
void drv8301_init(void);
void drv8301_write_register(uint8_t addr, uint16_t data);
uint16_t drv8301_read_register(uint8_t addr);
void drv8301_enable(void);
void drv8301_disable(void);

#endif /* DRV8301_H */
