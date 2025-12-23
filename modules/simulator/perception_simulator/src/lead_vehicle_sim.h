#pragma once

#include <memory>

#include "object.h"
#include "truck_config.pb.h"

#include "common_msgs/msg/localize_state.hpp"
#include "chassis_msgs/msg/chassis_info.hpp"
#include "control_msgs/msg/control.hpp"
#include "localization_msgs/msg/localize_output.hpp"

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
      const double theta,
      const double lead_vehicle_cruise_speed);

  std::shared_ptr<Object> object() {
    return lead_vehicle_ptr_;
  }

  void Update();

  void set_acc(const double acc) {
    acc_ = acc;
  }

  common_msgs::msg::LocalizeState global_localize_state() {
    return global_localize_state_;
  }

  chassis_msgs::msg::ChassisInfo chassis_info() {
    return chassis_info_;
  }

  control_msgs::msg::Control control() {
    return control_;
  }

  localization_msgs::msg::LocalizeOutput localize() {
    return localize_;
  }

 private:
  void SetLeadVehilceInitState(
      const double x, const double y,
      const double theta,
      const double lead_vehicle_cruise_speed);

 private:
  std::shared_ptr<Object> lead_vehicle_ptr_;
  
  pnc::TruckConfig truck_config_;

  double acc_;

  common_msgs::msg::LocalizeState global_localize_state_;
  chassis_msgs::msg::ChassisInfo chassis_info_;
  control_msgs::msg::Control control_;

  localization_msgs::msg::LocalizeOutput localize_;
};

}  // namespace simulator
}  // namespace deepway