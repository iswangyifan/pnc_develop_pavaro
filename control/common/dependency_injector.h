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
  void set_path_remain(const double& path_remain) { path_remain_ = path_remain; }
  const double path_remain() { return path_remain_; }

  void set_s_matched(const double& s_matched) { s_matched_ = s_matched; }
  const double s_matched() { return s_matched_; }

 private:
  // control status, internal state;
  bool estop_ = false;
  std::string estop_reason_;
  double path_remain_;
  double s_matched_;

};
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_DEPENDENCY_INJECTOR_H_