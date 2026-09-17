#include "drv8301.h"
#include "spi.h"

extern SPI_HandleTypeDef hspi3;

static bool drv8301_transfer(uint16_t tx_word, uint16_t *rx_word)
{
  uint16_t received = 0U;
  HAL_GPIO_WritePin(DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)&tx_word,
                                                     (uint8_t *)&received, 1U, 10U);
  HAL_GPIO_WritePin(DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, GPIO_PIN_SET);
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

bool drv8301_write(drv8301_register_t address, uint16_t data)
{
  if (address != DRV8301_REG_CONTROL1 && address != DRV8301_REG_CONTROL2) return false;
  uint16_t response;
  return drv8301_transfer(drv8301_make_write_frame((uint8_t)address, data), NULL) &&
         drv8301_transfer(drv8301_make_read_frame(DRV8301_REG_STATUS1), &response) &&
         drv8301_response_valid(DRV8301_REG_STATUS1, response);
}

bool drv8301_read_status(uint16_t *status1, uint16_t *status2)
{
  return drv8301_read(DRV8301_REG_STATUS1, status1) &&
         drv8301_read(DRV8301_REG_STATUS2, status2);
}

bool drv8301_init(void)
{
  uint16_t status2;
  uint16_t control1;
  uint16_t control2;
  HAL_GPIO_WritePin(DRV1_NCS_GPIO_Port, DRV1_NCS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_SET);
  HAL_Delay(10U);
  const bool ok = drv8301_read(DRV8301_REG_STATUS2, &status2) &&
                  (status2 & DRV8301_STATUS2_DEVICE_ID_MASK) == DRV8301_DEVICE_ID &&
                  drv8301_write(DRV8301_REG_CONTROL1, DRV8301_CONTROL1_SAFE) &&
                  drv8301_write(DRV8301_REG_CONTROL2, DRV8301_CONTROL2_GAIN_10) &&
                  drv8301_read(DRV8301_REG_CONTROL1, &control1) &&
                  drv8301_read(DRV8301_REG_CONTROL2, &control2) &&
                  control1 == DRV8301_CONTROL1_SAFE && control2 == DRV8301_CONTROL2_GAIN_10;
  if (!ok) HAL_GPIO_WritePin(DRV1_EN_GATE_GPIO_Port, DRV1_EN_GATE_Pin, GPIO_PIN_RESET);
  return ok;
}
