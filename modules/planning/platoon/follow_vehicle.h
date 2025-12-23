/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_FOLLOW_VEHICLE_H_
#define PLANNING_PLATOON_FOLLOW_VEHICLE_H_

#include <vector>
#include <string>
#include <memory>
#include <list>

#include "follow_vehicle.pb.h"
#include "common/indexed_list.h"

namespace deepway {
namespace planning {

class FollowVehicle {
 public:
  FollowVehicle() = default;

  ~FollowVehicle() = default;
  
  std::string id() const {
    return id_;
  }

  static std::list<std::unique_ptr<FollowVehicle>>
  CreateFollowVehicle(const pnc::FollowVehicle& follow_vehicle);

 private:
  std::string id_;
};

typedef IndexedList<std::string, FollowVehicle> IndexedFollowVehicles;

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_FOLLOW_VEHICLE_H_