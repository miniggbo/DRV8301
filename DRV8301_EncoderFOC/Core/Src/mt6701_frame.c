#include "mt6701_frame.h"

uint8_t Mt6701_Crc6(uint32_t data18)
{
  uint8_t crc = 0U;

  data18 &= 0x3FFFFU;
  for (int8_t bit = 17; bit >= 0; --bit)
  {
    const uint8_t feedback = (uint8_t)(((crc >> 5U) ^ (data18 >> bit)) & 0x01U);
    crc = (uint8_t)((crc << 1U) & 0x3FU);
    if (feedback != 0U)
    {
      crc ^= 0x03U;
    }
  }
  return crc;
}

uint32_t Mt6701_ReconstructSsiFrame(uint32_t shiftedFrame, bool lastBit)
{
  return ((shiftedFrame & 0x7FFFFFU) << 1U) | (lastBit ? 1U : 0U);
}

bool Mt6701_ParseFrame(const uint8_t bytes[3], Mt6701Frame *frame)
{
  const uint32_t raw = ((uint32_t)bytes[0] << 16U) |
                       ((uint32_t)bytes[1] << 8U) |
                       bytes[2];
  const uint32_t data = raw >> 6U;
  const uint8_t status = (uint8_t)(data & 0x0FU);

  frame->rawFrame = raw;
  frame->angleRaw = (uint16_t)(data >> 4U);
  frame->magneticStatus = status & 0x03U;
  frame->pushDetected = (status & 0x04U) != 0U;
  frame->trackingLost = (status & 0x08U) != 0U;
  frame->receivedCrc = (uint8_t)(raw & 0x3FU);
  frame->calculatedCrc = Mt6701_Crc6(data);
  return frame->receivedCrc == frame->calculatedCrc;
}

uint32_t Mt6701_AngleMilliDegrees(uint16_t angleRaw)
{
  return (uint32_t)(((uint64_t)(angleRaw & 0x3FFFU) * 360000U + 8192U) / 16384U);
}
