#ifndef MT6701_FRAME_H
#define MT6701_FRAME_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t rawFrame;
  uint16_t angleRaw;
  uint8_t magneticStatus;
  bool pushDetected;
  bool trackingLost;
  uint8_t receivedCrc;
  uint8_t calculatedCrc;
} Mt6701Frame;

uint8_t Mt6701_Crc6(uint32_t data18);
uint32_t Mt6701_ReconstructSsiFrame(uint32_t shiftedFrame, bool lastBit);
bool Mt6701_ParseFrame(const uint8_t bytes[3], Mt6701Frame *frame);
uint32_t Mt6701_AngleMilliDegrees(uint16_t angleRaw);

#endif
