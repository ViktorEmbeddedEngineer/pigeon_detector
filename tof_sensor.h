#ifndef TOF_SENSOR_H
#define TOF_SENSOR_H

#include "config.h"

struct TofFrame8x8 {
  uint16_t distMm[64];
  uint16_t sigmaMm[64];
  float    signalPerSpad[64];
  bool     valid[64];
};

static inline bool tofIsZoneMeasurementValid(uint8_t targetStatus, int16_t distMm, uint16_t sigmaMm) {
  return (targetStatus == TOF_ACCEPT_STATUS) && (distMm > 0) && (sigmaMm <= TOF_MAX_SIGMA_MM);
}

bool tofInit();
bool tofLearnStartupBackground();
bool tofEnterAutonomous4x4();
bool tofEnterContinuous8x8();
bool tofStop();

bool tofPollFrame8x8(TofFrame8x8 &outFrame);
void tofClearPendingInterrupt();

const uint16_t* tofGetBaseBg8x8();

void tofUpdateWakeMask4x4(const TofFrame8x8 &frame);
void tofResetWakeMask4x4();
bool tofHasWakeMask4x4();
bool tofCheckWakeMaskCleared(const TofFrame8x8 &frame);

#endif