/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_OBSTACLE_FRENET_CONVERTER_H_
#define SAFETY_COMMON_OBSTACLE_FRENET_CONVERTER_H_

#include "common/local_view.h"

namespace deepway {
namespace safety {

// Populates obstacle Frenet position and time-derivative velocity fields using
// adc_trajectory.path_point as the reference path.
void PopulateObstacleFrenetState(LocalView* local_view);

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_OBSTACLE_FRENET_CONVERTER_H_
