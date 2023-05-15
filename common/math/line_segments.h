/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_LINE_SEGMENTS_H_
#define COMMON_MATH_LINE_SEGMENTS_H_

#include <vector>

#include "common/math/line_segment2d.h"

namespace deepway {
namespace pnc {

class LineSegments : public std::vector<LineSegment2d> {
 public:

  // reference to apollo/modules/map/pnc_map/path.h
  // Path::GetProjection
  bool GetProjection(const Vec2d& point, double* accumulate_s,
                     double* lateral) const;

  bool GetProjection(const Vec2d& point, double* accumulate_s,
                     double* lateral, double* min_distance) const;
 private:
};

} // namespace pnc
} // namespace deepway

#endif // COMMON_MATH_LINE_SEGMENTS_H_