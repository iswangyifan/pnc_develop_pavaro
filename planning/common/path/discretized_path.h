/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PATH_DISCRETIZED_PATH_H_
#define PLANNING_COMMON_PATH_DISCRETIZED_PATH_H_

#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class DiscretizedPath : public std::vector<pnc::PathPoint> {
 public:
  DiscretizedPath() = default;
  ~DiscretizedPath() = default;

  explicit DiscretizedPath(std::vector<pnc::PathPoint> path_points);

  double Length() const;

  bool Evaluate(const double s, pnc::PathPoint* const pt) const;

 protected:
  std::vector<pnc::PathPoint>::const_iterator QueryLowerBound(const double s) const;
  std::vector<pnc::PathPoint>::const_iterator QueryUpperBound(const double s) const;
};

} // namespace planning 
} // namespace deepway

#endif // PLANNING_COMMON_PATH_DISCRETIZED_PATH_H_