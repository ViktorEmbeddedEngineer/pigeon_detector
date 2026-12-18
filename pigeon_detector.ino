#include "config.h"
#include "tof_sensor.h"
#include "bird_detect.h"
#include "power_mgr.h"
#include "lcd_display.h"

enum SystemState : uint8_t {
  STATE_BOOT_LEARN = 0,
  STATE_ARM_SLEEP,
  STATE_LIGHT_SLEEP,
  STATE_VERIFY_8X8,
  STATE_CHECK_OCCUPANCY,
  STATE_FAULT_RETRY
};

static SystemState g_state                  = STATE_BOOT_LEARN;
static uint32_t    g_stateEnterMs           = 0UL;
static uint32_t    g_nextOccupancyCheckMs   = 0UL;
static bool        g_occupancyTimerArmed    = false;

static uint8_t     g_reportedBirds          = 0U;
static bool        g_reportedLargeObject    = false;

static TofFrame8x8 g_lastFrame              = {};
static bool        g_hasLastFrame           = false;
static uint16_t    g_verifyTotalFrames      = 0U;
static uint16_t    g_verifyFgFrames         = 0U;
static uint8_t     g_emptyStreak            = 0U;
static uint8_t     g_settledStreak          = 0U;
static uint8_t     g_consecutiveStaticWakes = 0U;
static bool        g_changedInSession       = false;

static void enterState(SystemState next, uint32_t nowMs) {
  g_state        = next;
  g_stateEnterMs = nowMs;
}

static bool hasConfirmedObjects() {
  return (g_reportedBirds > 0U) || g_reportedLargeObject;
}

static void syncPeriodicTimer(uint32_t nowMs) {
  if (hasConfirmedObjects()) {
    g_occupancyTimerArmed  = true;
    g_nextOccupancyCheckMs = nowMs + OCCUPANCY_CHECK_INTERVAL_MS;
  } else if (tofHasWakeMask4x4()) {
    g_occupancyTimerArmed  = true;
    g_nextOccupancyCheckMs = nowMs + CLUTTER_CHECK_INTERVAL_MS;
  } else {
    g_occupancyTimerArmed  = false;
  }
}

static void applySceneReport(const SceneStatus &scene, uint32_t nowMs) {
  if (scene.birdCount != g_reportedBirds ||
      scene.hasLargeObject != g_reportedLargeObject) {
    g_reportedBirds       = scene.birdCount;
    g_reportedLargeObject = scene.hasLargeObject;
    lcdShowScene(g_reportedBirds, g_reportedLargeObject, nowMs);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  powerInit();
  lcdInit();
  lcdShowMessage("Starting...", "Please wait", millis());
  enterState(STATE_BOOT_LEARN, millis());
}

void loop() {
  uint32_t nowMs = millis();

  if (lcdIsAwake() && lcdRemainingHoldMs(nowMs) == 0UL &&
      g_state != STATE_BOOT_LEARN && g_state != STATE_FAULT_RETRY) {
    lcdSleep();
  }

  switch (g_state) {
    case STATE_BOOT_LEARN: {
      if (!tofInit() || !tofLearnStartupBackground()) {
        lcdShowMessage("Sensor error", "Retrying...", millis());
        enterState(STATE_FAULT_RETRY, millis());
        break;
      }
      birdDetectReset();
      g_reportedBirds       = 0U;
      g_reportedLargeObject = false;
      g_occupancyTimerArmed = false;
      lcdShowScene(0U, false, millis());
      enterState(STATE_ARM_SLEEP, millis());
      break;
    }

    case STATE_ARM_SLEEP: {
      if (!tofEnterAutonomous4x4()) {
        lcdShowMessage("Sensor error", "Retrying...", millis());
        enterState(STATE_FAULT_RETRY, millis());
        break;
      }
      enterState(STATE_LIGHT_SLEEP, millis());
      break;
    }

    case STATE_LIGHT_SLEEP: {
      uint32_t lcdWaitMs = lcdRemainingHoldMs(nowMs);
      bool useTimer      = false;
      uint32_t sleepMs   = 0UL;
      bool timerForLcd   = false;

      if (lcdIsAwake() && lcdWaitMs == 0UL) {
        lcdSleep();
      }

      if (lcdIsAwake() && lcdWaitMs > 0UL) {
        useTimer    = true;
        sleepMs     = lcdWaitMs;
        timerForLcd = true;
      }

      if (g_occupancyTimerArmed) {
        int32_t diffMs = (int32_t)(g_nextOccupancyCheckMs - nowMs);
        uint32_t occWaitMs = (diffMs > 0) ? (uint32_t)diffMs : 1UL;
        if (!useTimer || occWaitMs < sleepMs) {
          useTimer    = true;
          sleepMs     = occWaitMs;
          timerForLcd = false;
        }
      }

      WakeReason wake = powerEnterLightSleep(useTimer, sleepMs);
      uint32_t wakeMs = millis();

      if (lcdIsAwake() && (timerForLcd || lcdRemainingHoldMs(wakeMs) == 0UL) &&
          wake == WAKE_TIMER) {
        lcdSleep();
      }

      if (wake == WAKE_TOF_INT) {
        if (!tofEnterContinuous8x8()) {
          lcdShowMessage("Sensor error", "Retrying...", wakeMs);
          enterState(STATE_FAULT_RETRY, wakeMs);
          break;
        }
        birdDetectOnWakeup(wakeMs);
        g_hasLastFrame      = false;
        g_verifyTotalFrames = 0U;
        g_verifyFgFrames    = 0U;
        g_emptyStreak       = 0U;
        g_settledStreak     = 0U;
        g_changedInSession  = false;
        enterState(STATE_VERIFY_8X8, wakeMs);
      } else if (wake == WAKE_TIMER && g_occupancyTimerArmed &&
                 (int32_t)(wakeMs - g_nextOccupancyCheckMs) >= -20) {
        if (!tofEnterContinuous8x8()) {
          lcdShowMessage("Sensor error", "Retrying...", wakeMs);
          enterState(STATE_FAULT_RETRY, wakeMs);
          break;
        }
        birdDetectOnWakeup(wakeMs);
        g_hasLastFrame = false;
        enterState(STATE_CHECK_OCCUPANCY, wakeMs);
      } else {
        tofClearPendingInterrupt();
      }
      break;
    }

    case STATE_VERIFY_8X8: {
      TofFrame8x8 frame;

      if (tofPollFrame8x8(frame)) {
        g_lastFrame    = frame;
        g_hasLastFrame = true;
        g_verifyTotalFrames++;

        uint8_t prevBirds = g_reportedBirds;
        bool prevLarge    = g_reportedLargeObject;

        SceneStatus scene = {};
        birdDetectUpdate(frame, tofGetBaseBg8x8(), nowMs, scene);
        if (scene.hasForeground) {
          g_verifyFgFrames++;
          g_emptyStreak = 0U;
        } else {
          g_emptyStreak++;
        }

        applySceneReport(scene, nowMs);
        if (g_reportedBirds != prevBirds || g_reportedLargeObject != prevLarge) {
          g_changedInSession       = true;
          g_consecutiveStaticWakes = 0U;
          g_settledStreak          = 0U;
        }

        if (!scene.hasPendingTracks && !scene.hasMissingConfirmed) {
          if (!scene.hasForeground && g_emptyStreak >= VERIFY_EMPTY_EXIT_FRAMES) {
            if (hasConfirmedObjects()) {
              tofUpdateWakeMask4x4(g_lastFrame);
            } else {
              tofResetWakeMask4x4();
            }
            syncPeriodicTimer(nowMs);
            enterState(STATE_ARM_SLEEP, nowMs);
            break;
          }

          if (hasConfirmedObjects()) {
            g_settledStreak++;
            if (g_settledStreak >= VERIFY_SETTLE_FRAMES) {
              tofUpdateWakeMask4x4(g_lastFrame);
              syncPeriodicTimer(nowMs);
              enterState(STATE_ARM_SLEEP, nowMs);
              break;
            }
          }
        } else {
          g_settledStreak = 0U;
        }
      }

      if ((nowMs - g_stateEnterMs) >= VERIFY_TIMEOUT_MS) {
        if (g_hasLastFrame) {
          if (hasConfirmedObjects()) {
            tofUpdateWakeMask4x4(g_lastFrame);
            g_consecutiveStaticWakes = 0U;
          } else if (!g_changedInSession &&
                     g_verifyTotalFrames >= 5U &&
                     (g_verifyFgFrames * 10U >= g_verifyTotalFrames * 7U)) {
            g_consecutiveStaticWakes++;
            if (g_consecutiveStaticWakes >= TEMP_BG_REJECT_LIMIT) {
              tofUpdateWakeMask4x4(g_lastFrame);
              g_consecutiveStaticWakes = 0U;
            }
          } else {
            g_consecutiveStaticWakes = 0U;
          }
        }
        syncPeriodicTimer(nowMs);
        enterState(STATE_ARM_SLEEP, nowMs);
      }
      break;
    }

    case STATE_CHECK_OCCUPANCY: {
      TofFrame8x8 frame;
      if (tofPollFrame8x8(frame)) {
        g_lastFrame    = frame;
        g_hasLastFrame = true;

        SceneStatus scene = {};
        birdDetectUpdate(frame, tofGetBaseBg8x8(), nowMs, scene);
        applySceneReport(scene, nowMs);

        if (scene.hasPendingTracks) {
          g_verifyTotalFrames = 1U;
          g_verifyFgFrames    = scene.hasForeground ? 1U : 0U;
          g_emptyStreak       = 0U;
          g_settledStreak     = 0U;
          g_changedInSession  = false;
          enterState(STATE_VERIFY_8X8, nowMs);
          break;
        }

        if (!scene.hasMissingConfirmed) {
          if (hasConfirmedObjects()) {
            tofUpdateWakeMask4x4(frame);
          } else {
            tofCheckWakeMaskCleared(frame);
          }
          syncPeriodicTimer(nowMs);
          enterState(STATE_ARM_SLEEP, nowMs);
          break;
        }
      }

      if ((nowMs - g_stateEnterMs) >= CHECK_TIMEOUT_MS) {
        if (g_hasLastFrame) {
          if (hasConfirmedObjects()) {
            tofUpdateWakeMask4x4(g_lastFrame);
          } else {
            tofCheckWakeMaskCleared(g_lastFrame);
          }
        }
        syncPeriodicTimer(nowMs);
        enterState(STATE_ARM_SLEEP, nowMs);
      }
      break;
    }

    case STATE_FAULT_RETRY: {
      if ((nowMs - g_stateEnterMs) >= FAULT_RETRY_INTERVAL_MS) {
        if (tofInit() && tofLearnStartupBackground()) {
          birdDetectReset();
          g_reportedBirds       = 0U;
          g_reportedLargeObject = false;
          g_occupancyTimerArmed = false;
          lcdShowScene(0U, false, millis());
          enterState(STATE_ARM_SLEEP, millis());
        } else {
          g_stateEnterMs = nowMs;
        }
      }
      break;
    }
  }
}