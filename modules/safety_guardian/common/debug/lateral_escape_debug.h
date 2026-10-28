/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_LATERAL_ESCAPE_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_LATERAL_ESCAPE_DEBUG_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/action/trajectory_response.h"
#include "common/geometry/path_collision_target.h"

namespace deepway {
namespace safety_guardian {

using LateralEscapePathPoint = ResponseTrajectoryPoint;

struct LateralAdmissionDebug {
  bool evaluated = false;
  bool allowed = false;
  bool brake_check_valid = false;
  bool brake_has_collision = false;
  double brake_deceleration_mps2 = 0.0;
  double brake_response_time_sec = 0.0;
  double brake_horizon_sec = 0.0;
  std::string reason;
  std::vector<PathCollisionTarget> remaining_targets;
};

struct LateralEscapeSideDebug {
  std::string candidate_id;
  std::string direction;
  bool selected = false;
  bool evaluated = false;
  bool drivable = false;
  bool valid = false;
  bool dynamics_valid = false;
  bool trailer_trajectory_valid = false;
  double max_abs_curvature = 0.0;
  double max_lateral_acceleration_mps2 = 0.0;
  double max_abs_steering_feedforward_deg = 0.0;
  double max_abs_steering_rate_degps = 0.0;
  double max_abs_articulation_angle_deg = 0.0;
  double max_abs_articulation_rate_degps = 0.0;
  double trailer_obstacle_clearance_m = 1.0e9;
  double trailer_restricted_line_clearance_m = 1.0e9;
  double lateral_shift_m = 0.0;
  double obstacle_clearance_m = 1.0e9;
  double restricted_line_clearance_m = 1.0e9;
  uint64_t evaluation_count = 0;
  uint64_t swept_polygon_count = 0;
  uint64_t lane_segment_count = 0;
  uint64_t lane_precise_distance_count = 0;
  uint64_t obstacle_precise_distance_count = 0;
  double swept_polygon_build_ms = 0.0;
  double lane_check_ms = 0.0;
  double obstacle_clearance_ms = 0.0;
  double avoidance_path_build_ms = 0.0;
  std::string blocked_reason;
  std::vector<LateralEscapePathPoint> avoidance_path;
};

struct LateralEscapeDebug {
  LateralAdmissionDebug admission;
  std::string avoidance_state;
  std::string avoidance_mode;
  std::string avoidance_reason;
  uint32_t planning_clear_exit_count = 0;
  // Consecutive-frame entry confirmation for a NEW ELKA episode
  // (elka.min_confirm_frames). 0 means no live departure this frame.
  uint32_t elka_confirm_count = 0;
  bool enabled = false;
  bool evaluated = false;
  std::string selected_direction;
  std::string selected_candidate_id;
  bool current_target_valid = false;
  double sticky_target_l_m = 0.0;
  double current_target_l_m = 0.0;
  double current_target_dl_m = 0.0;
  uint64_t trajectory_point_count = 0;
  uint64_t search_trajectory_point_count = 0;
  uint64_t obstacle_polygon_count = 0;
  uint64_t filtered_obstacle_polygon_count = 0;
  uint64_t lane_line_count = 0;
  double collect_trajectory_ms = 0.0;
  double build_search_trajectory_ms = 0.0;
  double collect_obstacles_ms = 0.0;
  double filter_obstacles_ms = 0.0;
  double left_search_ms = 0.0;
  double right_search_ms = 0.0;
  LateralEscapeSideDebug left;
  LateralEscapeSideDebug right;
  std::vector<LateralEscapeSideDebug> candidates;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_LATERAL_ESCAPE_DEBUG_H_
