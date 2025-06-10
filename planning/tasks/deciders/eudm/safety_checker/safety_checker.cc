/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/safety_checker/safety_checker.h"

namespace deepway {
namespace planning{

SafetyChecker::SafetyChecker(
    const SafetyCheckerConfig& config, Frame* const frame)
    : config_(config), frame_(frame) {}

void SafetyChecker::Check(bool* const is_safe) {

  *is_safe = StrictSafetyCheck();

}

bool SafetyChecker::StrictSafetyCheck() {

  return true;

}

} // namespace planning
} // namespace deepway