/*
 * tire_track.h
 * ---------------------------------------------------------------
 * Finds the "tire" (the contiguous hot region) within a full 32-
 * column sensor row, then resamples it to exactly 16 output values,
 * preserving left-to-right order:
 *   - region == 16 pixels  -> passed through unchanged
 *   - region <  16 pixels  -> some pixels duplicated, concentrated
 *                             toward the center of the region; the
 *                             two edges stay single/unduplicated.
 *                             Every original reading still appears
 *                             at least once - nothing is discarded.
 *   - region >  16 pixels  -> adjacent pairs averaged together,
 *                             concentrated toward the center; the
 *                             two edges stay unmerged/full-resolution.
 *
 * WHY THIS EXISTS: the sensor is mounted so the tire only fills half
 * the field of view at zero steering angle, and slides off to one
 * side as the wheel turns - so "which columns are tire" moves around
 * frame to frame, while "how many CAN payload slots we send" needs
 * to stay fixed at 16. This tracks the tire and keeps the output
 * size constant regardless of where in the row it currently sits or
 * how wide it currently is.
 * ---------------------------------------------------------------
 */

#ifndef TIRE_TRACK_H
#define TIRE_TRACK_H

#ifdef __cplusplus
extern "C" {
#endif

/* How far below the row's peak temperature a pixel can be and still
 * count as "tire" (deg C). Background (road, sky, etc.) needs to sit
 * further than this below the tire's peak to be excluded correctly -
 * this will very likely need tuning once you have real data: bright
 * sun-heated pavement could narrow this margin uncomfortably, while
 * a cool night-time background would make almost any threshold work
 * fine. Start here, adjust after real-world testing. */
#define TIRE_HOT_THRESHOLD_C 5.0f

/* rowBuffer must have rowLen elements (full sensor row, e.g. 32).
 * result must have resultLen elements (the fixed output size, e.g.
 * the 16 your CAN payload grouping already assumes). */
void MLX90640_TireTrack(const float *rowBuffer, int rowLen,
                         float *result, int resultLen);

#ifdef __cplusplus
}
#endif

#endif /* TIRE_TRACK_H */
