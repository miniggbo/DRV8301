#include <stdint.h>
typedef struct {volatile uint32_t IDR;} GPIO_TypeDef;
extern GPIO_TypeDef porta,portb,porte,portgate;
#define MOTOR1_ENC_A_GPIO_Port (&porta)
#define MOTOR1_ENC_B_GPIO_Port (&porta)
#define MOTOR1_ENC_Z_GPIO_Port (&porte)
#define MOTOR1_ENC_A_Pin 64U
#define MOTOR1_ENC_B_Pin 128U
#define MOTOR1_ENC_Z_Pin 1U
#define DRV1_EN_GATE_GPIO_Port (&portgate)
#define DRV2_EN_GATE_GPIO_Port (&portgate)
#define DRV1_EN_GATE_Pin 1U
#define DRV2_EN_GATE_Pin 2U

#define MOTOR2_ENC_A_GPIO_Port (&portb)
#define MOTOR2_ENC_B_GPIO_Port (&portb)
#define MOTOR2_ENC_Z_GPIO_Port (&porte)
#define MOTOR2_ENC_A_Pin 64U
#define MOTOR2_ENC_B_Pin 128U
#define MOTOR2_ENC_Z_Pin 2U
