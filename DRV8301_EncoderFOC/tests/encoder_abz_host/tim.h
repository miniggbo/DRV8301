#include <stdint.h>
typedef struct {volatile uint32_t CR1,CCER,BDTR,SMCR,PSC,ARR,CNT;} TIM_TypeDef;
typedef struct {TIM_TypeDef *Instance;} TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1,htim8,htim3,htim4;
#define TIM_CHANNEL_ALL 0x3cU
#define TIM_ENCODERMODE_TI12 3U
#define TIM_SMCR_SMS 0x10007U
#define TIM_BDTR_MOE 0x8000U
#define HAL_OK 0
int HAL_TIM_Encoder_Start(TIM_HandleTypeDef*,unsigned);
int HAL_TIM_Encoder_Stop(TIM_HandleTypeDef*,unsigned);
