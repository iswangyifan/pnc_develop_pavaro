/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_DEPENDENCY_INJECTOR_H_
#define CONTROL_COMMON_DEPENDENCY_INJECTOR_H_

#include "common/logger/logger.h"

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

  void set_s_matched(const double s_matched) { s_matched_ = s_matched; }
  const double s_matched() { return s_matched_; }

  void set_s_dot_matched(const double s_dot_matched) {
    s_dot_matched_ = s_dot_matched;
  }
  const double s_dot_matched() { return s_dot_matched_; }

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

  void set_steer_angle_rate(const double steer_angle_rate) {
    steer_angle_rate_ = steer_angle_rate;
  }
  const double steer_angle_rate() { return steer_angle_rate_; }

  void set_matched_point_index(const int32_t matched_point_index) {
    matched_point_index_ = matched_point_index;
  }
  const int32_t matched_point_index() { return matched_point_index_; }

 private:
  // control status, internal state;
  bool estop_ = false;
  std::string estop_reason_;
  double s_matched_;
  double s_dot_matched_;
  double vehicle_mass_;

  // raw acceleration from mpc solver
  double acceleration_;
  // raw steering from mpc solver
  double steering_;
  double jerk_;
  double steer_angle_rate_;

  int32_t matched_point_index_;
};
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_DEPENDENCY_INJECTOR_H_