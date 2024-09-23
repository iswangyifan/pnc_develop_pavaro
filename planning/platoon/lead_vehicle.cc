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

} // namespace planning
} // namespace deepway