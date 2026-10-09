/*
 * tire_track.c
 * See tire_track.h for the full explanation of what/why.
 * ---------------------------------------------------------------
 */

#include "tire_track.h"
#include <math.h>

/* Internal cap on tire-region size this file can handle - matches
 * the largest possible input (a full 32-column row). */
#define TIRE_TRACK_MAX_REGION 32

/* Finds the hottest pixel, then expands left/right while pixels stay
 * within TIRE_HOT_THRESHOLD_C of that peak. Always finds at least the
 * one peak pixel itself, so the region is never empty. */
static void findTireRegion(const float *row, int rowLen, int *outStart, int *outEnd) {
  int peakIdx = 0;
  float peakVal = row[0];

  for (int i = 1; i < rowLen; i++) {
    if (row[i] > peakVal) {
      peakVal = row[i];
      peakIdx = i;
    }
  }

  float cutoff = peakVal - TIRE_HOT_THRESHOLD_C;

  int start = peakIdx;
  while (start > 0 && row[start - 1] >= cutoff) {
    start--;
  }

  int end = peakIdx;
  while (end < rowLen - 1 && row[end + 1] >= cutoff) {
    end++;
  }

  *outStart = start;
  *outEnd = end;
}

/* Region smaller than resultLen: duplicate some pixels, concentrated
 * toward the center, so every original pixel appears >= 1 time and
 * none are discarded. Handles any n (including very small regions
 * needing a pixel duplicated more than twice) by cycling through the
 * center-outward priority order as many times as needed. */
static void resampleGrow(const float *region, int n, float *out, int outLen) {
  int repeat[TIRE_TRACK_MAX_REGION];
  int order[TIRE_TRACK_MAX_REGION];

  for (int i = 0; i < n; i++) {
    repeat[i] = 1;
    order[i] = i;
  }

  /* Sort 'order' by distance from the region's center, closest first
   * (insertion sort - n is small, max 32, this is plenty fast). Ties
   * (equal distance on both sides of center) prefer the lower index
   * first, for a deterministic, roughly-symmetric result. */
  float center = (n - 1) / 2.0f;
  for (int i = 1; i < n; i++) {
    int key = order[i];
    float keyDist = fabsf((float)key - center);
    int j = i - 1;
    while (j >= 0) {
      float jDist = fabsf((float)order[j] - center);
      if (jDist > keyDist || (jDist == keyDist && order[j] > key)) {
        order[j + 1] = order[j];
        j--;
      } else {
        break;
      }
    }
    order[j + 1] = key;
  }

  int extra = outLen - n; /* how many duplicate slots we need to add */
  int idx = 0;
  while (extra > 0) {
    repeat[order[idx % n]]++; /* cycles through center-outward order again
                                * if we need more duplicates than n */
    idx++;
    extra--;
  }

  int outPos = 0;
  for (int i = 0; i < n; i++) {
    for (int r = 0; r < repeat[i]; r++) {
      out[outPos++] = region[i];
    }
  }
}

/* Region larger than resultLen: average adjacent pairs together,
 * concentrated toward the center, leaving the two edges at full
 * resolution (single, unaveraged pixels). */
static void resampleShrink(const float *region, int n, float *out, int outLen) {
  int pairsNeeded = n - outLen;           /* how many adjacent pairs to average */
  int centralCount = 2 * pairsNeeded;     /* original pixels absorbed into pairs */
  int edgeCount = n - centralCount;       /* pixels left as single, unaveraged */
  int leftSingles = edgeCount / 2;
  int rightSingles = edgeCount - leftSingles;

  int outPos = 0;
  int i = 0;

  for (int k = 0; k < leftSingles; k++) {
    out[outPos++] = region[i++];
  }

  for (int k = 0; k < pairsNeeded; k++) {
    out[outPos++] = (region[i] + region[i + 1]) / 2.0f;
    i += 2;
  }

  for (int k = 0; k < rightSingles; k++) {
    out[outPos++] = region[i++];
  }
}

void MLX90640_TireTrack(const float *rowBuffer, int rowLen,
                         float *result, int resultLen) {
  int start, end;
  findTireRegion(rowBuffer, rowLen, &start, &end);
  int n = end - start + 1;

  if (n == resultLen) {
    for (int i = 0; i < resultLen; i++) {
      result[i] = rowBuffer[start + i];
    }
  } else if (n < resultLen) {
    resampleGrow(&rowBuffer[start], n, result, resultLen);
  } else {
    resampleShrink(&rowBuffer[start], n, result, resultLen);
  }
}
