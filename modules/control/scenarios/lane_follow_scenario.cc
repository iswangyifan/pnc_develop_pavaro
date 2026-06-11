/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/lane_follow_scenario.h"

#include "common/time/time.h"

namespace deepway {
namespace control {

bool LaneFollowScenario::Process(const LocalView& local_view,
                                 ControlCommand* cmd) {
  if (current_task_ == nullptr) {
    AERROR << "Current task is a null pointer.";
    return false;
  }

  for (auto* task : task_list_) {
    ADEBUG << "==================" << task->name() << "==================";
    // const auto start_time = pnc::Time::NowInMilliSeconds();
    auto ret = task->Execute(local_view, cmd);
    // ADEBUG << "current task: " << task->name() << ", Execute cost time: "
    //        << pnc::Time::NowInMilliSeconds() - start_time << " ms.";
    if (!ret) {
      AERROR << "Failed to run task: " << task->name();
      return false;
      break;
    }
  }
  // ADEBUG << "[LaneFollowScenario] LaneFollowScenario::Process Success.";
  return true;
}

bool LaneFollowScenario::Reset() {
  if (current_task_ == nullptr) {
    AERROR << "Current task is a null pointer.";
    return false;
  }

  for (auto* task : task_list_) {
    if (task) {
      task->Reset();
    } else {
      AERROR << "task is nullptr!!!";
      return false;
    }
    // ADEBUG << "current task: " << task->name() << "reset. ";
  }
  return true;
}

}  // namespace control
}  // namespace deepway