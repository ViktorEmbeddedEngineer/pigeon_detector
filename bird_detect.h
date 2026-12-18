#ifndef BIRD_DETECT_H
#define BIRD_DETECT_H

#include "tof_sensor.h"

struct SceneStatus {
  uint8_t birdCount;
  bool    hasLargeObject;
  bool    hasPendingTracks;
  bool    hasMissingConfirmed;
  bool    hasForeground;
};

void birdDetectReset();
void birdDetectOnWakeup(uint32_t nowMs);
void birdDetectUpdate(const TofFrame8x8 &frame,
                      const uint16_t baseBg8x8[64],
                      uint32_t nowMs,
                      SceneStatus &outStatus);

#endif