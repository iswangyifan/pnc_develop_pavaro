/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/eudm/safety_checker/safety_checker.h"
#include "tasks/deciders/eudm/forward_simulation/forward_simulation.h"
#include "common/util/truck_helper.h"
#include "platoon/lead_vehicle.h"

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
                                      EudmScenario* const scenario,
                                      const std::string& gap_rear_id) {
  const auto& ego_traj = scenario->ego_trajectory();
  if (ego_traj.empty()) {
    return false;
  }
  int i = 0;
  for (int i = 0; i < scenario->key_obstacles_size(); ++i) {
    const auto& obst_traj = scenario->key_obstacles(i).trajectory();
    // ADEBUG << "StrictSafetyCheck: obstacle[" << i << "] id="
           // << scenario->key_obstacles(i).id()
           // << " traj_size=" << obst_traj.size();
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

    // 若障碍物与自车起点 TractorTrailerBox 碰撞但 TractorBox 无碰撞，
    // 说明障碍物在挂车包络范围内但实际不影响牵引车，跳过该障碍物。
    if (!obst_traj.empty()) {
      const auto& first_ego_pt = scenario->ego_trajectory(0);
      pnc::Box2d first_ego_tt_box =
          pnc::TruckHelper::TractorTrailerBox(first_ego_pt.path_point());
      pnc::Box2d first_ego_t_box =
          pnc::TruckHelper::TractorBox(first_ego_pt.path_point());
      const auto& first_obst_pt = obst_traj[0];
      pnc::Box2d first_obst_box(
          first_obst_pt.path_point().x(),
          first_obst_pt.path_point().y(),
          first_obst_pt.path_point().theta(),
          scenario->key_obstacles(i).obstacle().length(),
          scenario->key_obstacles(i).obstacle().width());
      if (first_ego_tt_box.IsOverlap(first_obst_box) &&
          !first_ego_t_box.IsOverlap(first_obst_box)) {
        // ADEBUG << "skip obstacle[" << i
               // << "]: overlaps TractorTrailerBox but not TractorBox at start";
        continue;
      }
    }
    
    // Pre-compute the maximum |delta| across the entire trajectory range
    // for the false-positive check (large steer angle at low speed).
    double max_delta_abs = 0.0;
    int num = 0;
    bool continue_flag = false;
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
      // ADEBUG << "StrictSafetyCheck notIsOverlap"<<"continue_flag" <<continue_flag;
      if (ego_box.IsOverlap(obst_box)) {
        // ADEBUG << "StrictSafetyCheck IsOverlap";
        if (ego_pt.v() <= 0.1) continue;
        // If at all previous trajectory points the ego was in front of
        // this obstacle (ego is the obstacle's leading vehicle), skip
        // the collision as it is not a real collision.
        {
          bool ego_always_in_front = true;
          for (int k = 1; k < j; ++k) {
            const auto& prev_ego_pt = ego_traj[k];
            const auto& prev_obst_pt = obst_traj[k];
            pnc::Box2d prev_ego_box =
                pnc::TruckStateProvider::is_trailer_jointed()
                    ? pnc::TruckHelper::TractorTrailerBox(
                          prev_ego_pt.path_point())
                    : pnc::TruckHelper::TractorBox(
                          prev_ego_pt.path_point());
            pnc::Box2d prev_obst_box(
                prev_obst_pt.path_point().x(),
                prev_obst_pt.path_point().y(),
                prev_obst_pt.path_point().theta(),
                scenario->key_obstacles(i).obstacle().length(),
                scenario->key_obstacles(i).obstacle().width());
            pnc::Box2d prev_ego_tractor_box =
                pnc::TruckHelper::TractorBox(prev_ego_pt.path_point());
            pnc::TurnSignal lc_dir = LeadVehicle::Instance()->lane_change_direction();
            if (!IsObstacleAhead(prev_obst_box, prev_ego_tractor_box) || lc_dir != pnc::TurnSignal::TURN_NONE || scenario->key_obstacles(i).id() == gap_rear_id) {
              // ADEBUG << "IsObstacleAhead";
              ego_always_in_front = false;
              break;             
            } 
            // if (!IsObstacleInFront(prev_obst_box, prev_ego_box, 0.1) && (lc_dir != pnc::TurnSignal::TURN_NONE)) {
            //   ADEBUG << "IsObstacleInFront";
            //   ego_always_in_front = false;
            //   break;
            // }
          }
          if (ego_always_in_front) {
            // ADEBUG << "skip obstacle[" << i << "] at index [" << j
                   // << "]: ego always in front of obstacle";
            continue_flag = true;
            continue;
          }
        }
        // 大转角(>0.22 rad)或领航车与自车航向角差>40°时，低速场景下
        // TractorTrailerBox 包络可能与实际挂车位置差异大，导致误判碰撞。
        // 若用 TractorBox 无重叠，则认为是误判，不计入碰撞计数。
        const double kHeadingDiffThresh = 40.0 * M_PI / 180.0;
        double heading_diff = 0.0;
        if (LeadVehicle::Instance()->is_valided()) {
          heading_diff = std::fabs(pnc::NormalizeAngle(
              LeadVehicle::Instance()->current_path_point().theta() -
              scenario->ego_trajectory(0).path_point().theta()));
        }
        const bool false_positive_conditions =
            ((max_delta_abs > 0.22 || heading_diff > kHeadingDiffThresh) &&
            ego_pt.v() < 4.5 )|| ego_pt.v() < 1.5 || continue_flag;
        if (pnc::TruckStateProvider::is_trailer_jointed() &&
            false_positive_conditions) {
          pnc::Box2d tractor_box =
              pnc::TruckHelper::TractorBox(ego_pt.path_point());
          if (!tractor_box.IsOverlap(obst_box)) {
            // ADEBUG << "false positive: obstacle[" << i << "] at index ["
                   // << j << "] (max_delta=" << max_delta_abs
                   // << " heading_diff=" << heading_diff * 180.0 / M_PI
                   // << "deg)";
            continue_flag = true;
            continue;
          } else {
            continue_flag = false;
          }
        }

        if (check_start == 11) {
          pnc::Box2d obst_box_min(obst_pt.path_point().x(),
                                  obst_pt.path_point().y(),
                                  obst_pt.path_point().theta(),
                                  scenario->key_obstacles(i).obstacle().length(),
                                  scenario->key_obstacles(i).obstacle().width() -0.1);
          if (!ego_box.IsOverlap(obst_box_min)) {
            // ADEBUG << "IsOverlap release 0.08";
            continue;
          }
        } else if (check_start == 21) {
          pnc::Box2d obst_box_min(obst_pt.path_point().x(),
                                  obst_pt.path_point().y(),
                                  obst_pt.path_point().theta(),
                                  scenario->key_obstacles(i).obstacle().length() - 0.05,
                                  scenario->key_obstacles(i).obstacle().width() - 0.2);
          if (!ego_box.IsOverlap(obst_box_min)) {
            // ADEBUG << "IsOverlap release 0.15";
            continue;
          }
        }
        // ADEBUG << "ego collides with obstacle[" << i << "] at index [" << j
               // << "]";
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