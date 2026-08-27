/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACES_INPUT_HEALTH_H_
#define SAFETY_GUARDIAN_INTERFACES_INPUT_HEALTH_H_

#include <string>
#include <vector>

#include "common/permission/control_permission.h"
#include "common/model/model_issue.h"

namespace deepway {
namespace safety_guardian {

struct InputHealth {
  bool required_inputs_ready = true;
  bool allow_control_release = true;
  bool observation_ready = false;
  bool longitudinal_ready = false;
  bool lateral_ready = false;
  std::string reason;
  std::vector<ControlPermissionBlocker> observation_blockers;
  std::vector<ControlPermissionBlocker> longitudinal_blockers;
  std::vector<ControlPermissionBlocker> lateral_blockers;
  std::vector<ModelIssue> issues;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACES_INPUT_HEALTH_H_
