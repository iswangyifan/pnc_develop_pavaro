/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_XY_SL_PROJECTION_H_
#define COMMON_MATH_XY_SL_PROJECTION_H_

#include <algorithm>
#include <limits>
#include <vector>

#include "common/math/math_utils.h"
#include "common/math/vec2d.h"

namespace deepway {
namespace pnc {

double xy2sla(const Vec2d &point, const Vec2d &begin, const Vec2d &end,
              double *s, double *l, double *angle);

void sl2xy(double s, double l, const Vec2d &begin, const Vec2d &end,
           Vec2d *point);

void s2xyr(double s, const Vec2d &begin, const Vec2d &end, Vec2d *point,
           double *ratio);

// linear time
double s2i(double s, const std::vector<Vec2d> &polyline, int32_t *index);

// search in range [lower_i, upper_i]
// logarithmic time, with a constant optimization
void s2i(double s, int32_t lower_i, int32_t upper_i,
         const std::vector<Vec2d> &polyline,
         const std::vector<double> &accumulated_s, int32_t *index);

// logarithmic time
void s2i(double s, const std::vector<Vec2d> &polyline,
         const std::vector<double> &accumulated_s, int32_t *index);

// return relative s
// search in range [lower_i, upper_i]
// linear time
void xyi2sli(const Vec2d &point, int32_t lower_i, int32_t upper_i,
             const std::vector<Vec2d> &polyline, double *s, double *l,
             int32_t *index = nullptr);

// linear time
void xy2sli(const Vec2d &point, const std::vector<Vec2d> &polyline, double *s,
            double *l, int32_t *index = nullptr);

// linear time
void xy2slir(const Vec2d &point, const std::vector<Vec2d> &polyline, double *s,
             double *l, int32_t *index, double *ratio);

// return relative s
// search in range [lower_i, upper_i]
// linear time
void xyi2slir(const Vec2d &point, int32_t lower_i, int32_t upper_i,
              const std::vector<Vec2d> &polyline, double *s, double *l,
              int32_t *index, double *ratio);

// constant time
void sli2xy(double s, double l, int32_t i, const std::vector<Vec2d> &polyline,
            Vec2d *point);

// linear time
void s2xyir(double s, const std::vector<Vec2d> &polyline, Vec2d *point,
            int32_t *index, double *ratio);

// search in range [lower_i, upper_i]
// logarithmic time, with a constant optimization
void si2xyir(double s, int32_t lower_i, int32_t upper_i,
             const std::vector<Vec2d> &polyline,
             const std::vector<double> &accumulated_s, Vec2d *point,
             int32_t *index, double *ratio);

// logarithmic time
void s2xyir(double s, const std::vector<Vec2d> &polyline,
            const std::vector<double> &accumulated_s, Vec2d *point,
            int32_t *index, double *ratio);

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_XY_SL_PROJECTION_H_