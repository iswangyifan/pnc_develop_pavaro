/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_FOUNDATION_DEPENDENCY_INJECTOR_H_
#define SAFETY_GUARDIAN_FOUNDATION_DEPENDENCY_INJECTOR_H_

#include <memory>

#include "common/foundation/safety_internal.h"

namespace deepway {
namespace safety_guardian {

class DependencyInjector {
 public:
  DependencyInjector() : internal_(std::make_shared<SafetyInternal>()) {}
  ~DependencyInjector() = default;

  std::shared_ptr<SafetyInternal> internal() const { return internal_; }

 private:
  std::shared_ptr<SafetyInternal> internal_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_FOUNDATION_DEPENDENCY_INJECTOR_H_
