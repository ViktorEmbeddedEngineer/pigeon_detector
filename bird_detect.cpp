#include "bird_detect.h"

static constexpr float TAN_HALF_FOV      = 0.41421356f;
static constexpr float ZONE_PITCH_PER_CM = 0.10355339f;
static constexpr float ZONE_AREA_PER_CM2 = ZONE_PITCH_PER_CM * ZONE_PITCH_PER_CM;

enum ClusterKind : uint8_t {
  CLUSTER_NOISE = 0,
  CLUSTER_BIRD,
  CLUSTER_LARGE
};

struct ClusterCandidate {
  ClusterKind kind;
  float       row;
  float       col;
  float       distCm;
  float       areaCm2;
  float       widthCm;
  float       heightCm;
  uint8_t     zoneCount;
};

struct TrackSlot {
  bool        active;
  bool        confirmed;
  ClusterKind kind;
  uint32_t    startMs;
  uint32_t    lastValidMs;
  uint16_t    validFrames;
  uint8_t     missingFrames;
  float       anchorRow;
  float       anchorCol;
  float       anchorDistCm;
  float       lastRow;
  float       lastCol;
  float       lastDistCm;
  float       meanDistCm;
  float       m2DistCm;
};

static TrackSlot g_tracks[DETECT_MAX_TRACKS] = {};
static float     g_cosTheta[64];
static bool      g_lutReady = false;

static void ensureGeometryLut() {
  if (g_lutReady) return;
  for (uint8_t r = 0; r < 8; ++r) {
    for (uint8_t c = 0; c < 8; ++c) {
      float tx = ((float)c - 3.5f) * 0.25f * TAN_HALF_FOV;
      float ty = (3.5f - (float)r) * 0.25f * TAN_HALF_FOV;
      g_cosTheta[r * 8 + c] = 1.0f / sqrtf(1.0f + tx * tx + ty * ty);
    }
  }
  g_lutReady = true;
}

static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint8_t countTouchedBorders(uint8_t edgeMask) {
  uint8_t cnt = 0;
  while (edgeMask) {
    cnt += (edgeMask & 1U);
    edgeMask >>= 1U;
  }
  return cnt;
}

static void initTrackSlot(TrackSlot &slot, const ClusterCandidate &cand, uint32_t nowMs) {
  slot.active        = true;
  slot.confirmed     = false;
  slot.kind          = cand.kind;
  slot.startMs       = nowMs;
  slot.lastValidMs   = nowMs;
  slot.validFrames   = 1U;
  slot.missingFrames = 0U;
  slot.anchorRow     = cand.row;
  slot.anchorCol     = cand.col;
  slot.anchorDistCm  = cand.distCm;
  slot.lastRow       = cand.row;
  slot.lastCol       = cand.col;
  slot.lastDistCm    = cand.distCm;
  slot.meanDistCm    = cand.distCm;
  slot.m2DistCm      = 0.0f;
}

void birdDetectReset() {
  memset(g_tracks, 0, sizeof(g_tracks));
}

void birdDetectOnWakeup(uint32_t nowMs) {
  for (uint8_t t = 0; t < DETECT_MAX_TRACKS; ++t) {
    if (!g_tracks[t].active) continue;
    if (!g_tracks[t].confirmed) {
      g_tracks[t].active = false;
    } else {
      g_tracks[t].lastValidMs   = nowMs;
      g_tracks[t].missingFrames = 0U;
    }
  }
}

static ClusterKind classifyCluster(uint8_t zoneCnt,
                                   uint16_t avgSlantMm,
                                   int minR,
                                   int maxR,
                                   int minC,
                                   int maxC,
                                   uint8_t edgeMask,
                                   float areaCm2,
                                   float wCm,
                                   float hCm) {
  uint8_t touchedEdges = countTouchedBorders(edgeMask);
  bool spansLeftRight  = ((edgeMask & 0x04U) != 0U) && ((edgeMask & 0x08U) != 0U);
  bool outsideRoi      = (minR < ROI_ROW_MIN) || (maxR > ROI_ROW_MAX) ||
                         (minC < ROI_COL_MIN) || (maxC > ROI_COL_MAX);
  uint8_t rowSpan      = (uint8_t)(maxR - minR + 1);

  if (zoneCnt > DETECT_MAX_ZONES_HALF) {
    return CLUSTER_LARGE;
  }
  if (areaCm2 > DETECT_AREA_MAX_CM2) {
    return CLUSTER_LARGE;
  }
  if (zoneCnt >= DETECT_LARGE_MIN_ZONES &&
      (wCm > DETECT_SIDE_MAX_CM || hCm > DETECT_SIDE_MAX_CM)) {
    return CLUSTER_LARGE;
  }
  if ((touchedEdges >= DETECT_MAX_EDGES || spansLeftRight) &&
      areaCm2 >= DETECT_AREA_MIN_CM2) {
    return CLUSTER_LARGE;
  }
  if (outsideRoi &&
      zoneCnt >= DETECT_LARGE_MIN_ZONES &&
      rowSpan >= DETECT_LARGE_ROI_SPAN_ROWS &&
      areaCm2 >= DETECT_AREA_MIN_CM2) {
    return CLUSTER_LARGE;
  }

  if (outsideRoi) {
    return CLUSTER_NOISE;
  }
  if (touchedEdges >= DETECT_MAX_EDGES || spansLeftRight) {
    return CLUSTER_NOISE;
  }

  uint8_t minZonesReq = (avgSlantMm >= DETECT_FAR_SINGLE_ZONE_MM) ? 1U : DETECT_MIN_ZONES;
  if (zoneCnt < minZonesReq) {
    return CLUSTER_NOISE;
  }
  if (areaCm2 < DETECT_AREA_MIN_CM2 || areaCm2 > DETECT_AREA_MAX_CM2) {
    return CLUSTER_NOISE;
  }
  if (wCm < DETECT_SIDE_MIN_CM || wCm > DETECT_SIDE_MAX_CM) {
    return CLUSTER_NOISE;
  }
  if (hCm < DETECT_SIDE_MIN_CM || hCm > DETECT_SIDE_MAX_CM) {
    return CLUSTER_NOISE;
  }

  float longSide  = (wCm > hCm) ? wCm : hCm;
  float shortSide = (wCm > hCm) ? hCm : wCm;
  if (shortSide <= 0.1f || (longSide / shortSide) > DETECT_MAX_ASPECT_RATIO) {
    return CLUSTER_NOISE;
  }

  return CLUSTER_BIRD;
}

void birdDetectUpdate(const TofFrame8x8 &frame,
                      const uint16_t baseBg8x8[64],
                      uint32_t nowMs,
                      SceneStatus &outStatus) {
  ensureGeometryLut();

  bool fg[64] = {false};
  uint8_t totalFg = 0U;

  for (uint8_t i = 0; i < 64; ++i) {
    if (frame.valid[i] &&
        frame.sigmaMm[i] <= TOF_MAX_SIGMA_MM &&
        frame.distMm[i] >= DETECT_MIN_DIST_MM &&
        frame.distMm[i] <= DETECT_MAX_DIST_MM &&
        (frame.distMm[i] + DETECT_FG_DELTA_MM) <= baseBg8x8[i]) {
      fg[i] = true;
      totalFg++;
    }
  }

  ClusterCandidate candidates[DETECT_MAX_CLUSTERS];
  uint8_t candCount = 0U;

  if (totalFg >= 1U) {
    bool visited[64] = {false};
    uint8_t queue[64];

    for (uint8_t startIdx = 0; startIdx < 64; ++startIdx) {
      if (!fg[startIdx] || visited[startIdx]) continue;

      uint8_t qHead = 0U, qTail = 0U;
      bool inCluster[64] = {false};

      queue[qTail++]      = startIdx;
      visited[startIdx]   = true;
      inCluster[startIdx] = true;

      uint8_t minR = 7U, maxR = 0U, minC = 7U, maxC = 0U;
      uint8_t edgeMask = 0U;
      uint32_t sumSlantMm = 0U;

      while (qHead < qTail) {
        uint8_t u = queue[qHead++];
        uint8_t r = u / 8U;
        uint8_t c = u % 8U;

        if (r < minR) minR = r;
        if (r > maxR) maxR = r;
        if (c < minC) minC = c;
        if (c > maxC) maxC = c;

        if (r == 0U) edgeMask |= 0x01U;
        if (r == 7U) edgeMask |= 0x02U;
        if (c == 0U) edgeMask |= 0x04U;
        if (c == 7U) edgeMask |= 0x08U;

        sumSlantMm += frame.distMm[u];

        for (int8_t dr = -1; dr <= 1; ++dr) {
          for (int8_t dc = -1; dc <= 1; ++dc) {
            if (dr == 0 && dc == 0) continue;
            int8_t nr = (int8_t)r + dr;
            int8_t nc = (int8_t)c + dc;
            if (nr < 0 || nr > 7 || nc < 0 || nc > 7) continue;

            uint8_t v = (uint8_t)(nr * 8 + nc);
            if (!fg[v] || visited[v]) continue;

            int32_t diffMm = (int32_t)frame.distMm[u] - (int32_t)frame.distMm[v];
            if (diffMm < 0) diffMm = -diffMm;
            if (diffMm <= DETECT_CLUSTER_DEPTH_TOL_MM) {
              visited[v]    = true;
              inCluster[v]  = true;
              queue[qTail++] = v;
            }
          }
        }
      }

      uint8_t zoneCnt = qTail;
      uint16_t avgSlantMm = (uint16_t)(sumSlantMm / zoneCnt);

      float normSig[64]       = {0.0f};
      uint8_t cardinalNbr[64] = {0U};
      float maxNormSig        = 0.0f;
      float maxInteriorSig    = 0.0f;
      uint8_t maxCardinal     = 0U;

      for (uint8_t k = 0; k < zoneCnt; ++k) {
        uint8_t u = queue[k];
        uint8_t r = u / 8U;
        uint8_t c = u % 8U;

        float dMeters = frame.distMm[u] * 0.001f;
        normSig[k]    = frame.signalPerSpad[u] * (dMeters * dMeters);
        if (normSig[k] > maxNormSig) maxNormSig = normSig[k];

        uint8_t cNbr = 0U;
        if (r > 0U && inCluster[u - 8U]) cNbr++;
        if (r < 7U && inCluster[u + 8U]) cNbr++;
        if (c > 0U && inCluster[u - 1U]) cNbr++;
        if (c < 7U && inCluster[u + 1U]) cNbr++;
        cardinalNbr[k] = cNbr;

        if (cNbr > maxCardinal) maxCardinal = cNbr;
        if (cNbr >= 3U && normSig[k] > maxInteriorSig) {
          maxInteriorSig = normSig[k];
        }
      }

      float refSig = SIGNAL_REF_FULL_AT_1M;
      if (maxCardinal >= 3U && maxInteriorSig > 10.0f) {
        refSig = maxInteriorSig;
      } else if (maxNormSig > SIGNAL_REF_FULL_AT_1M) {
        refSig = maxNormSig;
      }

      float colPeakW[8] = {0.0f};
      float rowPeakW[8] = {0.0f};
      float sumAreaCm2  = 0.0f;
      float sumWeight   = 0.0f;
      float sumWZCm     = 0.0f;
      float sumWRow     = 0.0f;
      float sumWCol     = 0.0f;

      for (uint8_t k = 0; k < zoneCnt; ++k) {
        uint8_t u = queue[k];
        uint8_t r = u / 8U;
        uint8_t c = u % 8U;

        float w = 1.0f;
        if (maxNormSig > 0.0f) {
          if (cardinalNbr[k] == 4U) {
            w = 1.0f;
          } else {
            w = clampf(normSig[k] / refSig, 0.25f, 1.0f);
          }
        } else if (cardinalNbr[k] < 4U && zoneCnt > 1U) {
          w = 0.85f;
        }

        float zCm = (frame.distMm[u] * 0.1f) * g_cosTheta[u];
        sumAreaCm2 += w * ZONE_AREA_PER_CM2 * zCm * zCm;
        sumWZCm    += w * zCm;
        sumWRow    += w * (float)r;
        sumWCol    += w * (float)c;
        sumWeight  += w;

        if (w > colPeakW[c]) colPeakW[c] = w;
        if (w > rowPeakW[r]) rowPeakW[r] = w;
      }

      if (sumWeight <= 0.0f) continue;

      float avgZCm  = sumWZCm / sumWeight;
      float pitchCm = ZONE_PITCH_PER_CM * avgZCm;

      float effCols = 0.0f;
      if (maxC == minC) {
        effCols = sqrtf(colPeakW[minC]);
      } else {
        for (uint8_t c = minC; c <= maxC; ++c) effCols += colPeakW[c];
      }

      float effRows = 0.0f;
      if (maxR == minR) {
        effRows = sqrtf(rowPeakW[minR]);
      } else {
        for (uint8_t r = minR; r <= maxR; ++r) effRows += rowPeakW[r];
      }

      float wCm = effCols * pitchCm;
      float hCm = effRows * pitchCm;

      ClusterKind kind = classifyCluster(
          zoneCnt, avgSlantMm, minR, maxR, minC, maxC, edgeMask, sumAreaCm2, wCm, hCm);

      if (kind != CLUSTER_NOISE && candCount < DETECT_MAX_CLUSTERS) {
        ClusterCandidate &cand = candidates[candCount++];
        cand.kind      = kind;
        cand.row       = sumWRow / sumWeight;
        cand.col       = sumWCol / sumWeight;
        cand.distCm    = avgZCm;
        cand.areaCm2   = sumAreaCm2;
        cand.widthCm   = wCm;
        cand.heightCm  = hCm;
        cand.zoneCount = zoneCnt;
      }
    }
  }

  bool trackMatched[DETECT_MAX_TRACKS]  = {false};
  bool candMatched[DETECT_MAX_CLUSTERS] = {false};

  while (true) {
    float bestScore = 1e9f;
    int8_t bestT = -1;
    int8_t bestC = -1;

    for (uint8_t t = 0; t < DETECT_MAX_TRACKS; ++t) {
      if (!g_tracks[t].active || trackMatched[t]) continue;
      const TrackSlot &tr = g_tracks[t];

      for (uint8_t c = 0; c < candCount; ++c) {
        if (candMatched[c] || candidates[c].kind != tr.kind) continue;

        float refRow  = tr.confirmed ? tr.lastRow    : tr.anchorRow;
        float refCol  = tr.confirmed ? tr.lastCol    : tr.anchorCol;
        float refDist = tr.confirmed ? tr.lastDistCm : tr.anchorDistCm;
        float maxZ    = tr.confirmed ? DETECT_CONFIRMED_MATCH_Z  : DETECT_MAX_ANCHOR_SHIFT_Z;
        float maxCm   = tr.confirmed ? DETECT_CONFIRMED_MATCH_CM : DETECT_MAX_ANCHOR_SHIFT_CM;

        float dRow  = fabsf(candidates[c].row - refRow);
        float dCol  = fabsf(candidates[c].col - refCol);
        float dDist = fabsf(candidates[c].distCm - refDist);

        if (dRow > maxZ || dCol > maxZ || dDist > maxCm) continue;

        float normDist = dDist * 0.1f;
        float score = dRow * dRow + dCol * dCol + normDist * normDist;
        if (tr.confirmed) {
          score *= 0.5f;
        }
        if (score < bestScore) {
          bestScore = score;
          bestT     = (int8_t)t;
          bestC     = (int8_t)c;
        }
      }
    }

    if (bestT < 0) break;
    trackMatched[bestT] = true;
    candMatched[bestC]  = true;

    TrackSlot &tr = g_tracks[bestT];
    const ClusterCandidate &cand = candidates[bestC];

    tr.lastValidMs   = nowMs;
    tr.missingFrames = 0U;
    tr.lastRow       = cand.row;
    tr.lastCol       = cand.col;
    tr.lastDistCm    = cand.distCm;
    tr.validFrames++;

    float delta = cand.distCm - tr.meanDistCm;
    tr.meanDistCm += delta / (float)tr.validFrames;
    float delta2 = cand.distCm - tr.meanDistCm;
    tr.m2DistCm += delta * delta2;

    if (!tr.confirmed) {
      if ((nowMs - tr.startMs) >= DETECT_HOLD_MS &&
          tr.validFrames >= DETECT_MIN_VALID_FRAMES) {
        float stdDistCm = (tr.validFrames > 1U)
                              ? sqrtf(tr.m2DistCm / (float)(tr.validFrames - 1U))
                              : 0.0f;
        if (stdDistCm <= DETECT_MAX_DEPTH_STD_CM) {
          tr.confirmed = true;
        } else {
          initTrackSlot(tr, cand, nowMs);
        }
      }
    }
  }

  for (uint8_t t = 0; t < DETECT_MAX_TRACKS; ++t) {
    if (!g_tracks[t].active || trackMatched[t]) continue;
    TrackSlot &tr = g_tracks[t];
    tr.missingFrames++;

    if (tr.confirmed) {
      if (tr.missingFrames >= DETECT_CONFIRM_DROP_FRAMES) {
        tr.active = false;
      }
    } else {
      if ((nowMs - tr.lastValidMs) > DETECT_MAX_GAP_MS ||
          tr.missingFrames >= DETECT_CONFIRM_DROP_FRAMES) {
        tr.active = false;
      }
    }
  }

  for (uint8_t c = 0; c < candCount; ++c) {
    if (candMatched[c]) continue;
    for (uint8_t t = 0; t < DETECT_MAX_TRACKS; ++t) {
      if (!g_tracks[t].active) {
        initTrackSlot(g_tracks[t], candidates[c], nowMs);
        break;
      }
    }
  }

  outStatus.birdCount           = 0U;
  outStatus.hasLargeObject      = false;
  outStatus.hasPendingTracks    = false;
  outStatus.hasMissingConfirmed = false;
  outStatus.hasForeground       = (totalFg > 0U);

  for (uint8_t t = 0; t < DETECT_MAX_TRACKS; ++t) {
    if (!g_tracks[t].active) continue;
    if (g_tracks[t].confirmed) {
      if (g_tracks[t].kind == CLUSTER_BIRD) {
        outStatus.birdCount++;
      } else if (g_tracks[t].kind == CLUSTER_LARGE) {
        outStatus.hasLargeObject = true;
      }
      if (g_tracks[t].missingFrames > 0U) {
        outStatus.hasMissingConfirmed = true;
      }
    } else {
      outStatus.hasPendingTracks = true;
    }
  }
}