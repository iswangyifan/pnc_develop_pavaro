/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_
#define PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class SafetyChecker {
 public:
  SafetyChecker(
    const SafetyCheckerConfig& config, 
    Frame* const frame);
  ~SafetyChecker() = default;

  void Check(bool* const is_safe);

  bool StrictSafetyCheck(const int start_index, const int end_index,
                         EudmScenario* const scenario,
                         const std::string& gap_rear_id = "",
                         std::vector<std::string>* front_continue_skip_ids = nullptr);

  bool CollisionCheckUsingState();

  bool RssCheckUsingState();

 private:
  SafetyCheckerConfig config_;
  Frame* frame_;

};
  
} // namespace planning  
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_