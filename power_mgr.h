#ifndef POWER_MGR_H
#define POWER_MGR_H

#include "config.h"

enum WakeReason : uint8_t {
  WAKE_TOF_INT = 0,
  WAKE_TIMER,
  WAKE_OTHER
};

void powerInit();
WakeReason powerEnterLightSleep(bool enableTimerWake, uint32_t timerMs);

#endif