/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_
#define PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_

#include "planning_status.pb.h"
#include "debug.pb.h"
#include "planning/common/trajectory/publishable_trajectory.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

class PlanningInternal {
 public:
  PlanningInternal() = default;
  ~PlanningInternal() = default;

  void Init() {
    Clear();
  }

  void Clear() {
    clear_planning_status();
    clear_publishable_trajectory();
  }

  const PlanningStatus& planning_status() const {
    return planning_status_;
  }

  const PublishableTrajectory& publishable_trajectory() const {
    return publishable_trajectory_;
  }

  const pnc::Debug debug_info() const {
    return debug_info_;
  }

  PlanningStatus* mutable_planning_status() {
    return &planning_status_;
  }

  PublishableTrajectory* mutable_publishable_trajectory() {
    return &publishable_trajectory_;
  }

  pnc::Debug* mutable_debug_info() {
    return &debug_info_;
  }

  void clear_planning_status() {
    planning_status_.Clear();
  }

  void clear_publishable_trajectory() {
    publishable_trajectory_.Clear();
  }

  void clear_debug_info() {
    debug_info_.Clear();
  }

  void set_publishable_trajectory(const PublishableTrajectory& trajectory) {
    publishable_trajectory_ = trajectory;
  }

 private:
  PlanningStatus planning_status_;
  PublishableTrajectory publishable_trajectory_;
  pnc::Debug debug_info_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_PLANNING_INTERNAL_PLANNING_INTERNAL_H_