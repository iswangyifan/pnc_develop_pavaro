/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {

bool LeadVehicle::UpdateInfo(const pnc::LeadVehicle& lead_vehicle) {
  info_ = lead_vehicle;
  return true;
}

std::string LeadVehicle::lane_id() const {
  return lane_id_;
}

pnc::PathPoint LeadVehicle::current_path_point() const {
  return current_path_point_;
}

void LeadVehicle::reset() {

}

} // namespace planning
} // namespace deepway