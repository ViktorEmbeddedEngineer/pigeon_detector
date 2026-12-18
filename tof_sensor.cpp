#include "tof_sensor.h"
#include <SPI.h>
#include <VL53L8CX.h>
#include <type_traits>
#include <utility>

namespace tof_meta {
template <typename T, typename = void> struct has_5arg : std::false_type {};
template <typename T>
struct has_5arg<T, std::void_t<decltype(T{std::declval<SPIClass*>(), 0, -1, -1, 3000000000U})>> : std::true_type {};

template <typename T, typename = void> struct has_4arg_speed : std::false_type {};
template <typename T>
struct has_4arg_speed<T, std::void_t<decltype(T{std::declval<SPIClass*>(), 0, -1, 3000000000U})>> : std::true_type {};

template <typename T, typename = void> struct has_3arg_speed : std::false_type {};
template <typename T>
struct has_3arg_speed<T, std::void_t<decltype(T{std::declval<SPIClass*>(), 0, 3000000000U})>> : std::true_type {};

template <typename T, typename = void> struct has_range_sigma : std::false_type {};
template <typename T>
struct has_range_sigma<T, std::void_t<decltype(std::declval<T>().range_sigma_mm[0])>> : std::true_type {};

template <typename T, typename = void> struct has_signal_spad : std::false_type {};
template <typename T>
struct has_signal_spad<T, std::void_t<decltype(std::declval<T>().signal_per_spad[0])>> : std::true_type {};

template <typename SensorT = VL53L8CX>
static SensorT* createSensor() {
  if constexpr (has_5arg<SensorT>::value) {
    return new SensorT(&SPI, PIN_TOF_CS, PIN_TOF_LPN, -1, TOF_SPI_FREQ_HZ);
  } else if constexpr (has_4arg_speed<SensorT>::value) {
    return new SensorT(&SPI, PIN_TOF_CS, PIN_TOF_LPN, TOF_SPI_FREQ_HZ);
  } else if constexpr (has_3arg_speed<SensorT>::value) {
    return new SensorT(&SPI, PIN_TOF_CS, TOF_SPI_FREQ_HZ);
  } else if constexpr (std::is_constructible<SensorT, SPIClass*, int, int>::value) {
    return new SensorT(&SPI, PIN_TOF_CS, PIN_TOF_LPN);
  } else {
    return new SensorT(&SPI, PIN_TOF_CS);
  }
}

template <typename T>
static uint16_t readSigmaMm(const T &res, uint16_t idx) {
  if constexpr (has_range_sigma<T>::value) {
    return (uint16_t)res.range_sigma_mm[idx];
  }
  return 0U;
}

template <typename T>
static float readSignalPerSpad(const T &res, uint16_t idx) {
  if constexpr (has_signal_spad<T>::value) {
    return (float)res.signal_per_spad[idx];
  }
  return 0.0f;
}
}

static VL53L8CX *g_tof = nullptr;
static VL53L8CX_ResultsData g_rawResults;
static VL53L8CX_DetectionThresholds g_thresholds[VL53L8CX_NB_THRESHOLDS];

static uint16_t g_baseBg8x8[64];
static uint16_t g_baseBg4x4[16];
static uint16_t g_activeBg4x4[16];
static bool     g_maskedZones8x8[64];
static bool     g_hasWakeMask = false;
static bool     g_isRanging   = false;

static void spinWaitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while ((millis() - t0) < ms) {
    yield();
  }
}

static bool waitAndReadRaw(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while ((millis() - t0) < timeoutMs) {
    uint8_t ready = 0;
    if (g_tof->check_data_ready(&ready) == VL53L8CX_STATUS_OK && ready != 0) {
      return (g_tof->get_ranging_data(&g_rawResults) == VL53L8CX_STATUS_OK);
    }
    yield();
  }
  return false;
}

bool tofInit() {
  pinMode(PIN_TOF_CS, OUTPUT);
  digitalWrite(PIN_TOF_CS, HIGH);

  pinMode(PIN_TOF_LPN, OUTPUT);
  digitalWrite(PIN_TOF_LPN, LOW);
  spinWaitMs(10);
  digitalWrite(PIN_TOF_LPN, HIGH);
  spinWaitMs(20);

  pinMode(PIN_TOF_INT, INPUT_PULLUP);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);

  if (g_tof == nullptr) {
    g_tof = tof_meta::createSensor();
  }

  g_tof->begin();
  if (g_tof->init() != VL53L8CX_STATUS_OK) {
    return false;
  }

  g_isRanging = false;
  return true;
}

bool tofStop() {
  if (g_tof == nullptr) return false;
  if (g_isRanging) {
    g_tof->stop_ranging();
    g_isRanging = false;
  }
  return true;
}

bool tofLearnStartupBackground() {
  if (!tofEnterContinuous8x8()) return false;

  uint32_t sum8[64] = {0};
  uint8_t  cnt8[64] = {0};

  for (uint8_t warm = 0; warm < 2; ++warm) {
    waitAndReadRaw(300);
  }

  for (uint8_t f = 0; f < TOF_BG_LEARN_FRAMES_8X8; ++f) {
    if (!waitAndReadRaw(300)) continue;
    for (uint8_t i = 0; i < 64; ++i) {
      uint16_t idx   = VL53L8CX_NB_TARGET_PER_ZONE * i;
      uint8_t  st    = g_rawResults.target_status[idx];
      int16_t  d     = g_rawResults.distance_mm[idx];
      uint16_t sigma = tof_meta::readSigmaMm(g_rawResults, idx);
      if (tofIsZoneMeasurementValid(st, d, sigma) &&
          d >= TOF_MIN_VALID_BG_MM && d <= DETECT_MAX_DIST_MM) {
        sum8[i] += (uint16_t)d;
        cnt8[i]++;
      }
    }
  }
  tofStop();

  for (uint8_t i = 0; i < 64; ++i) {
    if (cnt8[i] >= (TOF_BG_LEARN_FRAMES_8X8 / 3)) {
      g_baseBg8x8[i] = (uint16_t)(sum8[i] / cnt8[i]);
    } else {
      g_baseBg8x8[i] = TOF_OPEN_SKY_BG_MM;
    }
    g_maskedZones8x8[i] = false;
  }

  if (g_tof->set_resolution(VL53L8CX_RESOLUTION_4X4) != VL53L8CX_STATUS_OK ||
      g_tof->set_ranging_mode(VL53L8CX_RANGING_MODE_CONTINUOUS) != VL53L8CX_STATUS_OK ||
      g_tof->set_ranging_frequency_hz(TOF_CONT_FREQ_HZ) != VL53L8CX_STATUS_OK ||
      g_tof->set_target_order(VL53L8CX_TARGET_ORDER_CLOSEST) != VL53L8CX_STATUS_OK ||
      g_tof->start_ranging() != VL53L8CX_STATUS_OK) {
    return false;
  }
  g_isRanging = true;

  uint32_t sum4[16] = {0};
  uint8_t  cnt4[16] = {0};
  waitAndReadRaw(300);

  for (uint8_t f = 0; f < TOF_BG_LEARN_FRAMES_4X4; ++f) {
    if (!waitAndReadRaw(300)) continue;
    for (uint8_t z = 0; z < 16; ++z) {
      uint16_t idx   = VL53L8CX_NB_TARGET_PER_ZONE * z;
      uint8_t  st    = g_rawResults.target_status[idx];
      int16_t  d     = g_rawResults.distance_mm[idx];
      uint16_t sigma = tof_meta::readSigmaMm(g_rawResults, idx);
      if (tofIsZoneMeasurementValid(st, d, sigma) &&
          d >= TOF_MIN_VALID_BG_MM && d <= DETECT_MAX_DIST_MM) {
        sum4[z] += (uint16_t)d;
        cnt4[z]++;
      }
    }
  }
  tofStop();

  for (uint8_t r4 = 0; r4 < 4; ++r4) {
    for (uint8_t c4 = 0; c4 < 4; ++c4) {
      uint8_t z4 = r4 * 4 + c4;
      uint16_t subMin = TOF_OPEN_SKY_BG_MM;
      for (uint8_t dr = 0; dr < 2; ++dr) {
        for (uint8_t dc = 0; dc < 2; ++dc) {
          uint16_t b8 = g_baseBg8x8[(r4 * 2 + dr) * 8 + (c4 * 2 + dc)];
          if (b8 < subMin) subMin = b8;
        }
      }
      if (cnt4[z4] >= 2) {
        uint16_t m4 = (uint16_t)(sum4[z4] / cnt4[z4]);
        g_baseBg4x4[z4] = (m4 < subMin) ? m4 : subMin;
      } else {
        g_baseBg4x4[z4] = subMin;
      }
      g_activeBg4x4[z4] = g_baseBg4x4[z4];
    }
  }

  g_hasWakeMask = false;
  return true;
}

bool tofEnterAutonomous4x4() {
  tofStop();

  uint8_t st = VL53L8CX_STATUS_OK;
  st |= g_tof->set_resolution(VL53L8CX_RESOLUTION_4X4);
  st |= g_tof->set_ranging_mode(VL53L8CX_RANGING_MODE_AUTONOMOUS);
  st |= g_tof->set_ranging_frequency_hz(TOF_AUTO_FREQ_HZ);
  st |= g_tof->set_integration_time_ms(TOF_AUTO_INTEG_MS);
  st |= g_tof->set_target_order(VL53L8CX_TARGET_ORDER_CLOSEST);

  memset(g_thresholds, 0, sizeof(g_thresholds));
  for (uint8_t z = 0; z < 16; ++z) {
    int32_t highMm = (int32_t)g_activeBg4x4[z] - TOF_WAKE_DELTA_MM;
    if (highMm > DETECT_MAX_DIST_MM) {
      highMm = DETECT_MAX_DIST_MM;
    }
    if (highMm < (TOF_THRESH_FLOOR_MM + 20)) {
      highMm = TOF_THRESH_FLOOR_MM + 20;
    }
    g_thresholds[z].zone_num             = z;
    g_thresholds[z].measurement          = VL53L8CX_DISTANCE_MM;
    g_thresholds[z].type                 = VL53L8CX_IN_WINDOW;
    g_thresholds[z].mathematic_operation = VL53L8CX_OPERATION_NONE;
    g_thresholds[z].param_low_thresh     = TOF_THRESH_FLOOR_MM;
    g_thresholds[z].param_high_thresh    = highMm;
  }
  g_thresholds[15].zone_num |= VL53L8CX_LAST_THRESHOLD;

  st |= g_tof->set_detection_thresholds(g_thresholds);
  st |= g_tof->set_detection_thresholds_enable(1);
  st |= g_tof->start_ranging();

  if (st != VL53L8CX_STATUS_OK) {
    return false;
  }

  g_isRanging = true;
  tofClearPendingInterrupt();
  return true;
}

bool tofEnterContinuous8x8() {
  tofStop();

  uint8_t st = VL53L8CX_STATUS_OK;
  st |= g_tof->set_detection_thresholds_enable(0);
  st |= g_tof->set_resolution(VL53L8CX_RESOLUTION_8X8);
  st |= g_tof->set_ranging_mode(VL53L8CX_RANGING_MODE_CONTINUOUS);
  st |= g_tof->set_ranging_frequency_hz(TOF_CONT_FREQ_HZ);
  st |= g_tof->set_target_order(VL53L8CX_TARGET_ORDER_CLOSEST);
  st |= g_tof->start_ranging();

  if (st != VL53L8CX_STATUS_OK) {
    return false;
  }

  g_isRanging = true;
  return true;
}

bool tofPollFrame8x8(TofFrame8x8 &outFrame) {
  if (!g_isRanging) return false;

  uint8_t ready = 0;
  if (g_tof->check_data_ready(&ready) != VL53L8CX_STATUS_OK || ready == 0) {
    return false;
  }
  if (g_tof->get_ranging_data(&g_rawResults) != VL53L8CX_STATUS_OK) {
    return false;
  }

  for (uint8_t i = 0; i < 64; ++i) {
    uint16_t idx   = VL53L8CX_NB_TARGET_PER_ZONE * i;
    uint8_t  st    = g_rawResults.target_status[idx];
    int16_t  d     = g_rawResults.distance_mm[idx];
    uint16_t sigma = tof_meta::readSigmaMm(g_rawResults, idx);
    float    sps   = tof_meta::readSignalPerSpad(g_rawResults, idx);

    outFrame.sigmaMm[i]       = sigma;
    outFrame.signalPerSpad[i] = sps;

    if (tofIsZoneMeasurementValid(st, d, sigma)) {
      outFrame.distMm[i] = (uint16_t)d;
      outFrame.valid[i]  = true;
    } else {
      outFrame.distMm[i] = TOF_OPEN_SKY_BG_MM;
      outFrame.valid[i]  = false;
    }
  }
  return true;
}

void tofClearPendingInterrupt() {
  for (uint8_t attempt = 0; attempt < 3 && digitalRead(PIN_TOF_INT) == LOW; ++attempt) {
    uint8_t ready = 0;
    if (g_tof->check_data_ready(&ready) == VL53L8CX_STATUS_OK && ready != 0) {
      g_tof->get_ranging_data(&g_rawResults);
    }
    spinWaitMs(5);
  }
}

const uint16_t* tofGetBaseBg8x8() {
  return g_baseBg8x8;
}

void tofUpdateWakeMask4x4(const TofFrame8x8 &frame) {
  memcpy(g_activeBg4x4, g_baseBg4x4, sizeof(g_activeBg4x4));
  memset(g_maskedZones8x8, 0, sizeof(g_maskedZones8x8));
  uint8_t maskedCount = 0;

  for (uint8_t r4 = 0; r4 < 4; ++r4) {
    for (uint8_t c4 = 0; c4 < 4; ++c4) {
      uint8_t z4 = r4 * 4 + c4;
      uint16_t minSub = g_baseBg4x4[z4];
      for (uint8_t dr = 0; dr < 2; ++dr) {
        for (uint8_t dc = 0; dc < 2; ++dc) {
          uint8_t z8 = (r4 * 2 + dr) * 8 + (c4 * 2 + dc);
          if (frame.valid[z8] &&
              frame.distMm[z8] >= TOF_MIN_VALID_BG_MM &&
              frame.distMm[z8] <= DETECT_MAX_DIST_MM &&
              (frame.distMm[z8] + DETECT_FG_DELTA_MM) <= g_baseBg8x8[z8]) {
            g_maskedZones8x8[z8] = true;
            maskedCount++;
            if (frame.distMm[z8] < minSub) {
              minSub = frame.distMm[z8];
            }
          }
        }
      }
      g_activeBg4x4[z4] = minSub;
    }
  }

  g_hasWakeMask = (maskedCount > 0);
}

void tofResetWakeMask4x4() {
  memcpy(g_activeBg4x4, g_baseBg4x4, sizeof(g_activeBg4x4));
  memset(g_maskedZones8x8, 0, sizeof(g_maskedZones8x8));
  g_hasWakeMask = false;
}

bool tofHasWakeMask4x4() {
  return g_hasWakeMask;
}

bool tofCheckWakeMaskCleared(const TofFrame8x8 &frame) {
  if (!g_hasWakeMask) return true;

  for (uint8_t i = 0; i < 64; ++i) {
    if (!g_maskedZones8x8[i]) continue;
    if (frame.valid[i] &&
        frame.distMm[i] <= DETECT_MAX_DIST_MM &&
        (frame.distMm[i] + TEMP_BG_CLEAR_TOL_MM) <= g_baseBg8x8[i]) {
      return false;
    }
  }

  tofResetWakeMask4x4();
  return true;
}