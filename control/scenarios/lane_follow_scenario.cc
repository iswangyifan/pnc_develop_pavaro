/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/scenarios/lane_follow_scenario.h"

namespace deepway {
namespace control {

bool LaneFollowScenario::Process(const LocalView& local_view,
                                 ControlCommand* cmd) {
  if (current_task_ == nullptr) {
    AERROR << "[LaneFollowScenario] Current task is a null pointer.";
    return false;
  }

  for (auto* task : task_list_) {
    AINFO << "[LaneFollowScenario] current task: " << task->Name();
    auto ret = task->Execute(local_view, cmd);
    if (!ret) {
      AERROR << "[LaneFollowScenario] Failed to run task: " << task->Name();
      return false;
      break;
    }
  }
  AINFO << "[LaneFollowScenario] LaneFollowScenario::Process Success.";
  return true;
}
}  // namespace control
}  // namespace deepway