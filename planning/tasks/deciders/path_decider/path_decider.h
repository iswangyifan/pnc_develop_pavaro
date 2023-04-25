/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_
#define PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_

#include "planning/tasks/task.h"

namespace deepway {
namespace planning {

class PathDecider : public Task {
 public:
  PathDecider(const pnc::TaskConfig& config, 
               const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* const frame) override;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_PATH_DECIDER_PATH_DECIDER_H_
