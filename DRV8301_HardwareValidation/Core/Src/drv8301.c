#include "drv8301.h"
#include "spi.h"

extern SPI_HandleTypeDef hspi3;

typedef struct {
  GPIO_TypeDef *ncs_port;
  uint16_t ncs_pin;
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin;
  GPIO_TypeDef *nfault_port;
  uint16_t nfault_pin;
} drv8301_pins_t;

static const drv8301_pins_t drv8301_pins[] = {
  {DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, DRV1_NFAULT_GPIO_Port, DRV1_NFAULT_Pin},
  {DRV2_NCS_GPIO_Port, DRV2_NCS_Pin, DRV2_EN_GATE_GPIO_Port, DRV2_EN_GATE_Pin, DRV2_NFAULT_GPIO_Port, DRV2_NFAULT_Pin}
};

volatile uint16_t drv8301_debug_status1 __attribute__((section(".noinit")));
volatile uint16_t drv8301_debug_status2 __attribute__((section(".noinit")));
volatile uint16_t drv8301_debug_last_rx __attribute__((section(".noinit")));
volatile uint32_t drv8301_debug_stage __attribute__((section(".noinit")));
volatile uint32_t drv8301_debug_fault_flags __attribute__((section(".noinit")));
volatile uint32_t drv8301_debug_spi_error __attribute__((section(".noinit")));
volatile uint32_t drv8301_debug_spi_sr __attribute__((section(".noinit")));

static bool drv8301_transfer(uint16_t tx_word, uint16_t *rx_word)
{
  uint16_t received = 0U;
  HAL_GPIO_WritePin(DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_word,
                                                     (uint8_t *)&received, 1U, 10U);
  HAL_GPIO_WritePin(DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, GPIO_PIN_SET);
  drv8301_debug_last_rx = received;
  drv8301_debug_spi_error = HAL_SPI_GetError(&hspi3);
  drv8301_debug_spi_sr = hspi3.Instance->SR;
  if (rx_word != NULL) *rx_word = received;
  return status == HAL_OK;
}

static bool drv8301_transfer_device(drv8301_device_t device, uint16_t tx_word, uint16_t *rx_word)
{
  if (device > DRV8301_DEVICE_MOTOR2) return false;
  uint16_t received = 0U;
  const drv8301_pins_t *pins = &drv8301_pins[device];
  HAL_GPIO_WritePin(pins->ncs_port, pins->ncs_pin, GPIO_PIN_RESET);
  const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_word,
                                                            (uint8_t *)&received, 1U, 10U);
  HAL_GPIO_WritePin(pins->ncs_port, pins->ncs_pin, GPIO_PIN_SET);
  drv8301_debug_last_rx = received;
  drv8301_debug_spi_error = HAL_SPI_GetError(&hspi3);
  drv8301_debug_spi_sr = hspi3.Instance->SR;
  if (rx_word != NULL) *rx_word = received;
  return status == HAL_OK;
}

bool drv8301_read(drv8301_register_t address, uint16_t *data)
{
  if (data == NULL) return false;
  uint16_t response;
  const uint16_t command = drv8301_make_read_frame((uint8_t)address);
  if (!drv8301_transfer(command, NULL) || !drv8301_transfer(command, &response)) return false;
  if (!drv8301_response_valid((uint8_t)address, response)) return false;
  *data = response & 0x07FFU;
  return true;
}

bool drv8301_read_device(drv8301_device_t device, drv8301_register_t address, uint16_t *data)
{
  if (data == NULL) return false;
  uint16_t response;
  const uint16_t command = drv8301_make_read_frame((uint8_t)address);
  if (!drv8301_transfer_device(device, command, NULL) || !drv8301_transfer_device(device, command, &response)) return false;
  if (!drv8301_response_valid((uint8_t)address, response)) return false;
  *data = response & 0x07FFU;
  return true;
}

bool drv8301_write(drv8301_register_t address, uint16_t data)
{
  if (address != DRV8301_REG_CONTROL1 && address != DRV8301_REG_CONTROL2) return false;
  uint16_t response;
  return drv8301_transfer(drv8301_make_write_frame((uint8_t)address, data), NULL) &&
         drv8301_transfer(drv8301_make_read_frame(DRV8301_REG_STATUS1), &response) &&
         drv8301_response_valid(DRV8301_REG_STATUS1, response);
}

static bool drv8301_write_device(drv8301_device_t device, drv8301_register_t address, uint16_t data)
{
  if (address != DRV8301_REG_CONTROL1 && address != DRV8301_REG_CONTROL2) return false;
  uint16_t response;
  return drv8301_transfer_device(device, drv8301_make_write_frame((uint8_t)address, data), NULL) &&
         drv8301_transfer_device(device, drv8301_make_read_frame(DRV8301_REG_STATUS1), &response) &&
         drv8301_response_valid(DRV8301_REG_STATUS1, response);
}

bool drv8301_read_status(uint16_t *status1, uint16_t *status2)
{
  return drv8301_read(DRV8301_REG_STATUS1, status1) &&
         drv8301_read(DRV8301_REG_STATUS2, status2);
}

bool drv8301_capture_fault_status(void)
{
  uint16_t status1;
  uint16_t status2;
  const bool ok = drv8301_read_status(&status1, &status2);
  if (ok) {
    drv8301_debug_status1 = status1;
    drv8301_debug_status2 = status2;
  }
  return ok;
}

bool drv8301_init(void)
{
  return drv8301_init_device(DRV8301_DEVICE_MOTOR1);
}

bool drv8301_init_device(drv8301_device_t device)
{
  if (device > DRV8301_DEVICE_MOTOR2) return false;
  const drv8301_pins_t *pins = &drv8301_pins[device];
  drv8301_debug_stage = 1U;
  uint16_t status1;
  uint16_t status2;
  uint16_t control1;
  uint16_t control2;
  drv8301_debug_status1 = 0xFFFFU;
  drv8301_debug_status2 = 0xFFFFU;
  const uint32_t irq_enabled = NVIC_GetEnableIRQ(DRV1_NFAULT_EXTI_IRQn);
  HAL_NVIC_DisableIRQ(DRV1_NFAULT_EXTI_IRQn);
  HAL_GPIO_WritePin(pins->ncs_port, pins->ncs_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(pins->enable_port, pins->enable_pin, GPIO_PIN_SET);
  HAL_Delay(10U);
  drv8301_debug_stage = 2U;
  const bool status1_ok = drv8301_read_device(device, DRV8301_REG_STATUS1, &status1);
  drv8301_debug_stage = status1_ok ? 3U : 0xE1U;
  if (status1_ok) drv8301_debug_status1 = status1;
  const bool status2_ok = drv8301_read_device(device, DRV8301_REG_STATUS2, &status2);
  drv8301_debug_stage = status2_ok ? 4U : 0xE2U;
  if (status2_ok) drv8301_debug_status2 = status2;
  const bool ok = status1_ok && status2_ok &&
                  (status2 & DRV8301_STATUS2_DEVICE_ID_MASK) == DRV8301_DEVICE_ID &&
                  drv8301_write_device(device, DRV8301_REG_CONTROL1, DRV8301_CONTROL1_PWM6) &&
                  drv8301_write_device(device, DRV8301_REG_CONTROL2, DRV8301_CONTROL2_EXPECTED) &&
                  drv8301_read_device(device, DRV8301_REG_CONTROL1, &control1) &&
                  drv8301_read_device(device, DRV8301_REG_CONTROL2, &control2) &&
                  drv8301_registers_valid(status2, control1, control2) &&
                  HAL_GPIO_ReadPin(pins->nfault_port, pins->nfault_pin) == GPIO_PIN_SET;
  if (!ok) HAL_GPIO_WritePin(pins->enable_port, pins->enable_pin, GPIO_PIN_RESET);
  __HAL_GPIO_EXTI_CLEAR_IT(DRV1_NFAULT_Pin | DRV1_NOCTW_Pin | DRV2_NFAULT_Pin | DRV2_NOCTW_Pin);
  HAL_NVIC_ClearPendingIRQ(DRV1_NFAULT_EXTI_IRQn);
  if (irq_enabled != 0U) HAL_NVIC_EnableIRQ(DRV1_NFAULT_EXTI_IRQn);
  if (ok) drv8301_debug_stage = 5U;
  return ok;
}
