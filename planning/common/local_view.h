/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_LOCAL_VIEW_H_
#define PLANNING_COMMON_LOCAL_VIEW_H_

#include <memory>

#include "prediction_obstacle.pb.h"
#include "chassis.pb.h"
#include "localization.pb.h"
#include "trailer_detection.pb.h"
#include "em_lane.pb.h"
#include "routing.pb.h"

namespace deepway {
namespace planning {

struct LocalView {
  std::shared_ptr<pnc::PredictionObstacles> prediction_obstacles;
  std::shared_ptr<pnc::ChassisInfo> chassis_info;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<pnc::Localization> global_localization;
  std::shared_ptr<pnc::TrailerDetection> trailer_detection;
  std::shared_ptr<pnc::EmLanes> em_lanes;
  std::shared_ptr<pnc::Routing> routing;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_LOCAL_VIEW_H_