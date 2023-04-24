/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/obstacle/obstacle.h"

namespace deepway {
namespace planning {

std::list<std::unique_ptr<Obstacle>> Obstacle::CreateObstacles(
    const pnc::PredictionObstacles& prediction_obstacles) {
  // for debug
  std::list<std::unique_ptr<Obstacle>> res;
  res.emplace_back(new Obstacle());
  return res;
  // for debug
}

} // namespace planning
} // namespace deepway