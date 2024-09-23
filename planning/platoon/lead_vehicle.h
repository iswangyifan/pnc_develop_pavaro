/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_PLATOON_LEAD_VEHICLE_H_
#define PLANNING_PLATOON_LEAD_VEHICLE_H_

#include "platoon.pb.h"
#include "lead_vehicle.pb.h"

namespace deepway {
namespace planning {

class LeadVehicle {
 public:
  LeadVehicle() = default;
  
  ~LeadVehicle() = default;

  bool UpdateInfo(const pnc::LeadVehicle& lead_vehicle);

 private:
  

 private:
  pnc::LeadVehicle info_;

};

} // namespace planning
} // namespace deepway

#endif // PLANNING_PLATOON_LEAD_VEHICLE_H_