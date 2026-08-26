/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <cmath>

namespace deepway {
namespace safety_guardian {

bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m) {
  if (obstacle.is_static) {
    return true;
  }
  double max_prediction_displacement_m = 0.0;
  for (const auto& trajectory : obstacle.prediction_trajectories) {
    for (const auto& point : trajectory.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      max_prediction_displacement_m = std::max(
          max_prediction_displacement_m,
          std::hypot(point.x - obstacle.x, point.y - obstacle.y));
    }
  }
  return std::hypot(obstacle.vx, obstacle.vy) <=
             std::max(0.0, static_speed_threshold_mps) &&
         max_prediction_displacement_m <=
             std::max(0.0, static_displacement_threshold_m);
}

}  // namespace safety_guardian
}  // namespace deepway
