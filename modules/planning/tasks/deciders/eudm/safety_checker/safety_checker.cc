/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/safety_checker/safety_checker.h"
#include "common/util/truck_helper.h"

namespace deepway {
namespace planning{

SafetyChecker::SafetyChecker(
    const SafetyCheckerConfig& config, Frame* const frame)
    : config_(config), frame_(frame) {}

void SafetyChecker::Check(bool* const is_safe) {
  
  *is_safe = true; 

}

bool SafetyChecker::StrictSafetyCheck(const int start_index,
                                      const int end_index,
                                      EudmScenario* const scenario) {
  const auto& ego_traj = scenario->ego_trajectory();
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    const auto& obst_traj = scenario->key_obstacles(i).trajectory();
    if (ego_traj.size() != obst_traj.size()) {
      ADEBUG << "unsafe due to unequal trajectory size";
      return false;
    }
    if (start_index < 0 || end_index > obst_traj.size() - 1) {
      ADEBUG << "index out of bounds";
      return false;
    }
    for (int j = start_index; j <= end_index; ++j) {
      const CandidateTrajectoryPoint& ego_pt = ego_traj[j];
      const CandidateTrajectoryPoint& obst_pt = obst_traj[j];
      pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
              : pnc::TruckHelper::TractorBox(ego_pt.path_point());
      pnc::Box2d obst_box(obst_pt.path_point().x(), obst_pt.path_point().y(),
                          obst_pt.path_point().theta(),
                          scenario->key_obstacles(i).obstacle().length(),
                          scenario->key_obstacles(i).obstacle().width());
      if (ego_box.IsOverlap(obst_box)) {
        ADEBUG << "ego collides with obstacle[" << i << "] at index [" << j << "]";
        return false;
      }      
    }
  }
  return true;
}

} // namespace planning
} // namespace deepway