/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_

#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// True when the obstacle is labeled static, or both current speed and predicted
// displacement stay within the given thresholds.
bool IsStaticPredictionObstacle(const WorldModelObstacle& obstacle,
                                double static_speed_threshold_mps,
                                double static_displacement_threshold_m);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_PREDICTION_OBSTACLE_UTILS_H_
