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

  void set_estop(const bool& estop) { estop_ = estop; }
  const bool estop() { return estop_; }
  void set_estop_reason(const std::string& reason) { estop_reason_ = reason; }
  std::string estop_reason() { return estop_reason_; }
  void set_path_remain(const double& path_remain) {
    path_remain_ = path_remain;
  }
  const double path_remain() { return path_remain_; }

  void set_s_matched(const double& s_matched) { s_matched_ = s_matched; }
  const double s_matched() { return s_matched_; }

  void set_speed_reference(const double& speed_reference) {
    speed_reference_ = speed_reference;
  }
  const double speed_reference() { return speed_reference_; }

  void set_preview_speed_reference(const double& preview_speed_reference) {
    preview_speed_reference_ = preview_speed_reference;
  }
  const double preview_speed_reference() { return preview_speed_reference_; }

  void set_preview_acceleration_reference(
      const double& preview_acceleration_reference) {
    preview_acceleration_reference_ = preview_acceleration_reference;
  }
  const double preview_acceleration_reference() {
    return preview_acceleration_reference_;
  }

 private:
  // control status, internal state;
  bool estop_ = false;
  std::string estop_reason_;
  double path_remain_;
  double s_matched_;
  double speed_reference_;
  double preview_speed_reference_;
  double preview_acceleration_reference_;
};
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_DEPENDENCY_INJECTOR_H_