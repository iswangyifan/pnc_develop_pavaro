/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_LOCAL_VIEW_H_
#define PLANNING_COMMON_LOCAL_VIEW_H_

#include <memory>

#include "prediction_obstacle.pb.h"
#include "chassis.pb.h"
#include "pnc_map.pb.h"
#include "localization.pb.h"
#include "pad.pb.h"

namespace deepway {
namespace planning {

struct LocalView {
  std::shared_ptr<pnc::PredictionObstacles> prediction_obstacles;
  std::shared_ptr<pnc::Chassis> chassis;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<pnc::PadMessage> pad_msg;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_LOCAL_VIEW_H_