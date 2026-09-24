/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_TARGET_LATERAL_BUFFER_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_TARGET_LATERAL_BUFFER_H_

#include <cmath>

#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Vehicle-frame y: Planning +left / -right. 0 disables.
inline bool ShouldApplyTargetLateralBuffer(double dy_m) {
  return std::isfinite(dy_m) && std::fabs(dy_m) > 1.0e-12;
}

inline void ShiftTargetY(double dy_m, double* y) {
  if (y == nullptr || !std::isfinite(*y) ||
      !ShouldApplyTargetLateralBuffer(dy_m)) {
    return;
  }
  *y += dy_m;
}

inline void ApplyTargetLateralBuffer(double dy_m, WorldModelObstacle* obstacle) {
  if (obstacle == nullptr || !ShouldApplyTargetLateralBuffer(dy_m)) {
    return;
  }
  ShiftTargetY(dy_m, &obstacle->y);
  for (auto& trajectory : obstacle->prediction_trajectories) {
    for (auto& point : trajectory.points) {
      ShiftTargetY(dy_m, &point.y);
    }
  }
}

inline void ApplyTargetLateralBuffer(double dy_m,
                                     WorldModelOccPolygon* polygon) {
  if (polygon == nullptr || !ShouldApplyTargetLateralBuffer(dy_m)) {
    return;
  }
  for (auto& point : polygon->points) {
    ShiftTargetY(dy_m, &point.y);
  }
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_TARGET_LATERAL_BUFFER_H_
