#ifndef ARDUINO

#include "bird_detect.h"
#include <assert.h>
#include <stdio.h>

static void initSkyScene(uint16_t bg[64], TofFrame8x8 &f) {
  for (int i = 0; i < 64; ++i) {
    bg[i]              = TOF_OPEN_SKY_BG_MM;
    f.distMm[i]        = TOF_OPEN_SKY_BG_MM;
    f.sigmaMm[i]       = 5U;
    f.signalPerSpad[i] = 0.0f;
    f.valid[i]         = false;
  }
}

static void setZone(TofFrame8x8 &f, int r, int c, uint16_t distMm, float sps, uint16_t sigma = 10U) {
  int idx              = r * 8 + c;
  f.distMm[idx]        = distMm;
  f.sigmaMm[idx]       = sigma;
  f.signalPerSpad[idx] = sps;
  f.valid[idx]         = true;
}

static void test_single_bird_near_and_far() {
  uint16_t bg[64];
  TofFrame8x8 fNear;
  initSkyScene(bg, fNear);
  for (int r = 2; r <= 4; ++r) {
    for (int c = 2; c <= 5; ++c) {
      setZone(fNear, r, c, 520U, 550.0f, 8U);
    }
  }

  birdDetectReset();
  SceneStatus st = {};
  for (uint32_t t = 0; t <= 1000; t += 100) {
    birdDetectUpdate(fNear, bg, t, st);
  }
  assert(st.birdCount == 1U);
  assert(!st.hasLargeObject);

  TofFrame8x8 fFar;
  initSkyScene(bg, fFar);
  setZone(fFar, 3, 4, 1490U, 75.0f, 18U);

  birdDetectReset();
  for (uint32_t t = 0; t <= 1000; t += 100) {
    birdDetectUpdate(fFar, bg, t, st);
  }
  assert(st.birdCount == 1U);
  assert(!st.hasLargeObject);
  printf("[PASS] Test 1: Single bird near (0.52m) and far (1.49m)\n");
}

static void test_multi_bird_staggered_increase_and_decrease() {
  uint16_t bg[64];
  TofFrame8x8 fOne, fTwo, fEmpty;
  initSkyScene(bg, fOne);
  initSkyScene(bg, fTwo);
  initSkyScene(bg, fEmpty);

  for (int r = 3; r <= 4; ++r) {
    for (int c = 1; c <= 2; ++c) {
      setZone(fOne, r, c, 950U, 150.0f, 10U);
      setZone(fTwo, r, c, 950U, 150.0f, 10U);
    }
  }
  for (int r = 3; r <= 4; ++r) {
    for (int c = 5; c <= 6; ++c) {
      setZone(fTwo, r, c, 1020U, 140.0f, 10U);
    }
  }

  birdDetectReset();
  SceneStatus st = {};

  for (uint32_t t = 0; t <= 300; t += 100) {
    birdDetectUpdate(fOne, bg, t, st);
    assert(st.birdCount == 0U);
  }

  for (uint32_t t = 400; t <= 900; t += 100) {
    birdDetectUpdate(fTwo, bg, t, st);
    assert(st.birdCount == 0U);
  }

  birdDetectUpdate(fTwo, bg, 1000U, st);
  assert(st.birdCount == 1U);
  assert(st.hasPendingTracks);

  for (uint32_t t = 1100; t <= 1300; t += 100) {
    birdDetectUpdate(fTwo, bg, t, st);
    assert(st.birdCount == 1U);
  }

  birdDetectUpdate(fTwo, bg, 1400U, st);
  assert(st.birdCount == 2U);
  assert(!st.hasPendingTracks);

  birdDetectOnWakeup(12000U);
  for (uint32_t t = 12000U; t <= 12200U; t += 100U) {
    birdDetectUpdate(fOne, bg, t, st);
  }
  assert(st.birdCount == 1U);

  birdDetectOnWakeup(22000U);
  for (uint32_t t = 22000U; t <= 22200U; t += 100U) {
    birdDetectUpdate(fEmpty, bg, t, st);
  }
  assert(st.birdCount == 0U);
  assert(!st.hasLargeObject);
  printf("[PASS] Test 2: Staggered multi-bird count 0 -> 1 -> 2 -> 1 -> 0 across sleep\n");
}

static void test_noise_rain_and_small_bird_ignored() {
  assert(!tofIsZoneMeasurementValid(9U, 900, 12U));
  assert(!tofIsZoneMeasurementValid(5U, 900, 60U));
  assert(tofIsZoneMeasurementValid(5U, 900, 20U));

  uint16_t bg[64];
  TofFrame8x8 fSmall;
  initSkyScene(bg, fSmall);
  setZone(fSmall, 3, 3, 1400U, 16.0f, 15U);
  setZone(fSmall, 3, 4, 1400U, 16.0f, 15U);

  birdDetectReset();
  SceneStatus st = {};
  for (uint32_t t = 0; t <= 1500; t += 100) {
    birdDetectUpdate(fSmall, bg, t, st);
    assert(st.birdCount == 0U);
    assert(!st.hasLargeObject);
  }

  TofFrame8x8 fLeaf;
  initSkyScene(bg, fLeaf);
  birdDetectReset();
  const uint16_t seqMm[12] = {1010, 920, 1100, 920, 1100, 920, 1100, 920, 1100, 920, 1100, 920};
  for (int k = 0; k < 12; ++k) {
    for (int r = 3; r <= 4; ++r) {
      for (int c = 3; c <= 4; ++c) {
        setZone(fLeaf, r, c, seqMm[k], 150.0f, 12U);
      }
    }
    birdDetectUpdate(fLeaf, bg, (uint32_t)k * 100U, st);
    assert(st.birdCount == 0U);
    assert(!st.hasLargeObject);
  }
  printf("[PASS] Test 3: Small bird, rain, and fluttering leaf silently ignored\n");
}

static void test_large_object_only_and_combined() {
  uint16_t bg[64];
  TofFrame8x8 fLarge;
  initSkyScene(bg, fLarge);
  for (int r = 1; r <= 5; ++r) {
    for (int c = 1; c <= 2; ++c) {
      setZone(fLarge, r, c, 750U, 220.0f, 10U);
    }
  }

  birdDetectReset();
  SceneStatus st = {};
  for (uint32_t t = 0; t <= 600; t += 100) {
    birdDetectUpdate(fLarge, bg, t, st);
    assert(!st.hasLargeObject);
    assert(st.birdCount == 0U);
  }
  for (uint32_t t = 700; t <= 1000; t += 100) {
    birdDetectUpdate(fLarge, bg, t, st);
  }
  assert(st.hasLargeObject);
  assert(st.birdCount == 0U);

  for (int r = 3; r <= 4; ++r) {
    for (int c = 5; c <= 6; ++c) {
      setZone(fLarge, r, c, 950U, 150.0f, 10U);
    }
  }
  for (uint32_t t = 1100; t <= 2100; t += 100) {
    birdDetectUpdate(fLarge, bg, t, st);
  }
  assert(st.hasLargeObject);
  assert(st.birdCount == 1U);
  printf("[PASS] Test 4: Large object 1s filter and combined Bird + LargeObj\n");
}

int main() {
  test_single_bird_near_and_far();
  test_multi_bird_staggered_increase_and_decrease();
  test_noise_rain_and_small_bird_ignored();
  test_large_object_only_and_combined();
  printf("ALL 4/4 TEST SUITES PASSED\n");
  return 0;
}

#endif