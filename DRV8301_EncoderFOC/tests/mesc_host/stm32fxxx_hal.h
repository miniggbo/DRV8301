#ifndef VALIDATION_HOST_HAL_TYPES_H
#define VALIDATION_HOST_HAL_TYPES_H
/* 仅供上游算法主机测试：保留其真实结构头，外设只提供不解引用的类型。 */
#include <stdint.h>
#include <math.h>
#define NUM_MOTORS 1
typedef struct TIM_HandleTypeDef TIM_HandleTypeDef;
typedef struct UART_HandleTypeDef UART_HandleTypeDef;
typedef struct DMA_HandleTypeDef DMA_HandleTypeDef;
#endif
