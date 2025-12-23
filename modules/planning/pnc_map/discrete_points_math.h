/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PNC_MAP_DISCRETE_POINTS_MATH_H_
#define PNC_MAP_DISCRETE_POINTS_MATH_H_

#include <utility>
#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class DiscretePointsMath {
 public:
  DiscretePointsMath() = delete;

  static bool ComputePathProfile(
      const std::vector<std::pair<double, double>>& xy_points,
      std::vector<pnc::PathPoint>* const path_points);
};

}  // namespace planning
}  // namespace deepway

#endif // PNC_MAP_DISCRETE_POINTS_MATH_H_