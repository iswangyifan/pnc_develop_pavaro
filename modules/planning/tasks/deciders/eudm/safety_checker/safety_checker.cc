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
  if (ego_traj.empty()) {
    return false;
  }
  int i = 0;
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    const auto& obst_traj = scenario->key_obstacles(i).trajectory();
    ADEBUG << "StrictSafetyCheck: obstacle[" << i << "] id="
           << scenario->key_obstacles(i).id()
           << " traj_size=" << obst_traj.size();
    if (obst_traj.empty()) {
      continue;
    }
    // Use the intersection of valid index ranges for ego and obstacle
    int check_start = std::max(0, start_index);
    int check_end = std::min({end_index,
                              static_cast<int>(ego_traj.size()) - 1,
                              static_cast<int>(obst_traj.size()) - 1});
    if (check_start > check_end) {
      continue;  // No overlapping trajectory range
    }
    // Pre-compute the maximum |delta| across the entire trajectory range
    // for the false-positive check (large steer angle at low speed).
    double max_delta_abs = 0.0;
    int num = 0;
    for (int j = check_start; j <= check_end; ++j) {
      const CandidateTrajectoryPoint& ego_pt = ego_traj[j];
      const CandidateTrajectoryPoint& obst_pt = obst_traj[j];
      max_delta_abs = std::max(max_delta_abs,
                               std::fabs(ego_traj[j].delta()));
      pnc::Box2d ego_box =
          pnc::TruckStateProvider::is_trailer_jointed()
              ? pnc::TruckHelper::TractorTrailerBox(ego_pt.path_point())
              : pnc::TruckHelper::TractorBox(ego_pt.path_point());    
      pnc::Box2d obst_box(obst_pt.path_point().x(), obst_pt.path_point().y(),
                          obst_pt.path_point().theta(),
                          scenario->key_obstacles(i).obstacle().length(),
                          scenario->key_obstacles(i).obstacle().width());
      if (ego_box.IsOverlap(obst_box)) {
        // 大转角(>0.25 rad)低速(<4.5 m/s)时挂车包络与牵引车差异大，
        // TractorTrailerBox 可能导致误判碰撞。
        // 若用 TractorBox 无重叠，则认为是误判，不计入碰撞计数。
        if (pnc::TruckStateProvider::is_trailer_jointed() &&
            max_delta_abs > 0.22 && ego_pt.v() < 4.5) {
          pnc::Box2d tractor_box =
              pnc::TruckHelper::TractorBox(ego_pt.path_point());
          if (!tractor_box.IsOverlap(obst_box)) {
            ADEBUG << "false positive: obstacle[" << i << "] at index ["
                   << j << "] (large steer/low speed)";
            continue;
          }
        }
        ADEBUG << "ego collides with obstacle[" << i << "] at index [" << j
               << "]";
        num++;
        if (num >= 2) {
          return false;
        }
      }
    }
  }
  return true;
}

} // namespace planning
} // namespace deepway