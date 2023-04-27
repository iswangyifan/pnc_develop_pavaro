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
  void set_estop_reason(const std::string& reason) { estop_reason_ = reason; }
  bool estop() { return estop_; }
  std::string estop_reason() { return estop_reason_; }

 private:
  // control status, internal state;
  bool estop_ = false;
  std::string estop_reason_;
};
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_DEPENDENCY_INJECTOR_H_