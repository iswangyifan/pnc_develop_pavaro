/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_ACTION_ACTION_WORKSPACE_H_
#define SAFETY_GUARDIAN_COMMON_ACTION_ACTION_WORKSPACE_H_

#include "common/action/trajectory_response.h"

namespace deepway {
namespace safety_guardian {

class ActionWorkspace {
 public:
  void Clear() {
    search_space_ = TrajectorySearchSpace{};
    selected_trajectory_ = SelectedTrajectory{};
  }

  TrajectorySearchSpace* mutable_search_space() { return &search_space_; }
  const TrajectorySearchSpace& search_space() const { return search_space_; }

  SelectedTrajectory* mutable_selected_trajectory() {
    return &selected_trajectory_;
  }
  const SelectedTrajectory& selected_trajectory() const {
    return selected_trajectory_;
  }

 private:
  TrajectorySearchSpace search_space_;
  SelectedTrajectory selected_trajectory_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_ACTION_ACTION_WORKSPACE_H_
