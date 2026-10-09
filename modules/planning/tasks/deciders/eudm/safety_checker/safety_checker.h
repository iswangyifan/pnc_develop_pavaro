/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_
#define PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_

#include "common/frame/frame.h"
#include "common/planning_internal/planning_internal.h"
#include "eudm.pb.h"
#include "planning_task_config.pb.h"

#include <string>
#include <vector>

namespace deepway {
namespace planning {

// Description of a collision detected by StrictSafetyCheck.  Used to record
// the colliding social vehicle while forward-simulating a platoon-moderate
// action sequence, so that a virtual obstacle can be built for the platoon
// conservative forward simulation.
struct SafetyCollisionHit {
  int obst_index = -1;           // index into scenario->key_obstacles()
  int first_overlap_index = -1;  // first trajectory index where boxes overlap
  bool ego_hits_obs = false;     // true if the obstacle is ahead of the ego
};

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
                         std::vector<std::string>* front_continue_skip_ids = nullptr,
                         std::vector<SafetyCollisionHit>* collision_hits = nullptr,
                         bool skip_last_half_second = false);

  bool CollisionCheckUsingState();

  bool RssCheckUsingState();

 private:
  SafetyCheckerConfig config_;
  Frame* frame_;

};
  
} // namespace planning  
} // namespace deepway

#endif // PLANNING_TASKS_DECIDERS_EUDM_SAFETY_CHECKER_SAFETY_CHECKER_H_