#pragma once

#include <memory>

#include "object.h"
#include "truck_config.pb.h"

namespace deepway {
namespace simulator {

// calculate in utm coordinate
class LeadVehicleSim {
 public:
  LeadVehicleSim() = default;
  
  // ego truck state, need to calculate lead vehicle state
  void Init(
      const pnc::TruckConfig& truck_config,
      const double x, const double y,
      const double theta);

  std::shared_ptr<Object> object() {
    return lead_vehicle_ptr_;
  }

 private:
  void SetLeadVehilceInitState(
      const double x, const double y,
      const double theta);

 private:
  std::shared_ptr<Object> lead_vehicle_ptr_;
  
  pnc::TruckConfig truck_config_;
  
};

}  // namespace simulator
}  // namespace deepway