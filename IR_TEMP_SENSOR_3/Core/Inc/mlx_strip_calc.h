/*
 * mlx_strip_calc.h
 * ---------------------------------------------------------------
 * Computes one full row (all 32 columns) of the MLX90640, using the
 * same per-pixel math as Melexis's stock MLX90640_CalculateTo() -
 * just restricted to one row's worth of pixels instead of all 768.
 *
 * This replaces the old center-crop-16-columns approach. The actual
 * reduction from 32 columns down to 16 output values (via max-pooling
 * adjacent pairs) now happens one level up, in mlx_app.c, AFTER both
 * subpages have been read - see the big comment there for why that
 * has to happen after, not during, each subpage's compensation pass.
 * ---------------------------------------------------------------
 */

#ifndef MLX_STRIP_CALC_H
#define MLX_STRIP_CALC_H

#include <stdint.h>
#include "MLX90640_API.h"

/* Row 12 (as in datasheet section 10.1 numbering: rows 1-24) -> zero-indexed 11 */
#define STRIP_ROW_INDEX 11

/* Full row width - matches MLX90640_COLUMN_NUM in MLX90640_API.h */
#define ROW_NUM_PIXELS 32

/* Final output size after max-pooling pairs of columns together */
#define STRIP_NUM_PIXELS 16

#ifdef __cplusplus
extern "C" {
#endif

/* rowBuffer must be at least ROW_NUM_PIXELS (32) floats.
 * Call once per subpage, exactly like the stock CalculateTo - each
 * call only fills in the columns belonging to that subpage's chess
 * pattern; the other half keep whatever was in rowBuffer from the
 * previous call (which is fine, since you read both subpages before
 * using the result - see mlx_app.c). */
void MLX90640_CalculateTo_Row(uint16_t *frameData, const paramsMLX90640 *params,
                               float emissivity, float tr, float *rowBuffer);

#ifdef __cplusplus
}
#endif

#endif /* MLX_STRIP_CALC_H */
