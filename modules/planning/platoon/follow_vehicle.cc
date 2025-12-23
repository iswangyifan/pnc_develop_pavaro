/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/follow_vehicle.h"

namespace deepway {
namespace planning {

std::list<std::unique_ptr<FollowVehicle>>
FollowVehicle::CreateFollowVehicle(
    const pnc::FollowVehicle& follow_vehicle) {
  (void)follow_vehicle;
  std::list<std::unique_ptr<FollowVehicle>> res;
  return res;
}

} // namespace planning
} // namespace deepway