/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_DEPENDENCY_INJECTOR_H_
#define CONTROL_COMMON_DEPENDENCY_INJECTOR_H_

#include "common/logger.h"
#include "common/planning_estop_type.h"

namespace deepway {
namespace control {

class DependencyInjector {
 public:
  DependencyInjector() = default;
  ~DependencyInjector() = default;

  void set_estop(const bool estop) { estop_ = estop; }
  const bool estop() { return estop_; }

  void set_estop_reason(const std::string reason) { estop_reason_ = reason; }
  std::string estop_reason() { return estop_reason_; }

  void set_planning_estop_type(const PlanningEstopType planning_estop_type) {
    planning_estop_type_ = planning_estop_type;
  }
  PlanningEstopType planning_estop_type() { return planning_estop_type_; }

  void set_s_matched(const double s_matched) { s_matched_ = s_matched; }
  const double s_matched() { return s_matched_; }

  void set_s_dot_matched(const double s_dot_matched) {
    s_dot_matched_ = s_dot_matched;
  }
  const double s_dot_matched() { return s_dot_matched_; }

  void set_station_error(const double station_error) {
    station_error_ = station_error;
  }
  const double station_error() { return station_error_; }

  void set_vehicle_mass(const double vehicle_mass) {
    vehicle_mass_ = vehicle_mass;
  }
  const double vehicle_mass() { return vehicle_mass_; }

  void set_acceleration(const double acceleration) {
    acceleration_ = acceleration;
  }
  const double acceleration() { return acceleration_; }

  void set_steering(const double steering) { steering_ = steering; }
  const double steering() { return steering_; }

  void set_jerk(const double jerk) { jerk_ = jerk; }
  const double jerk() { return jerk_; }

  void set_matched_point_index(const size_t matched_point_index) {
    matched_point_index_ = matched_point_index;
  }
  const size_t matched_point_index() { return matched_point_index_; }

 private:
  // control status, internal state;
  bool estop_ = false;
  std::string estop_reason_;
  PlanningEstopType planning_estop_type_ = PlanningEstopType::kNone;
  double s_matched_;
  double s_dot_matched_;
  double station_error_ = 0.0;
  double vehicle_mass_ = 17946.0;

  // raw acceleration from mpc solver
  double acceleration_;
  // raw steering from mpc solver
  double steering_;
  double jerk_;

  size_t matched_point_index_;
};
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_DEPENDENCY_INJECTOR_H_