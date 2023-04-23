/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/obstacle/obstacle.h"

namespace deepway {
namespace planning {

std::list<std::unique_ptr<Obstacle>> Obstacle::CreateObstacles(
    const pnc::PredictionObstacles& prediction_obstacles) {}

} // namespace planning
} // namespace deepway