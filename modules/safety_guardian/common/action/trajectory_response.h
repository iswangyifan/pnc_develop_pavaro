/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_
#define SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "common/risk/risk_common.h"

namespace deepway {
namespace safety_guardian {

enum class ResponseTrajectoryType {
  NONE = 0,
  WARNING = 1,
  BRAKE = 2,
  LATERAL_LEFT = 3,
  LATERAL_RIGHT = 4,
  EMERGENCY_BRAKE = 5,
};

struct ResponseTrajectoryPoint {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double s = 0.0;
  double v = 0.0;
  double relative_time = 0.0;
  bool dynamics_valid = false;
  double acceleration = 0.0;
  double curvature = 0.0;
  double steering_feedforward = 0.0;
  bool trailer_state_valid = false;
  double trailer_x = 0.0;
  double trailer_y = 0.0;
  double trailer_heading = 0.0;
  double articulation_angle = 0.0;
};

struct TrajectorySearchSpace {
  bool valid = false;
  bool search_required = false;
  bool warning_only = false;
  bool allow_brake = false;
  bool allow_left = false;
  bool allow_right = false;
  std::string primary_evidence_id;
  RiskSeverity severity = RiskSeverity::NONE;
  RiskSource source = RiskSource::NONE;
  std::string target_id;
  double lateral_shift_min_m = 0.2;
  double lateral_shift_max_m = 0.0;
  double lateral_shift_step_m = 0.2;
  double deceleration_min_mps2 = 0.5;
  double deceleration_max_mps2 = 0.0;
  double deceleration_step_mps2 = 0.5;
  double action_start_time_sec = 0.0;
  double action_complete_time_sec = 0.0;
  double horizon_sec = 0.0;
  double required_clearance_m = 0.0;
  double search_time_budget_ms = 40.0;
  std::string left_deny_code;
  std::string right_deny_code;
  std::string freespace_status;
  std::string reason;
};

struct TrajectoryCheckResult {
  bool valid = false;
  bool collision_free = false;
  bool road_boundary_valid = false;
  bool dynamics_valid = false;
  bool trailer_valid = false;
  bool control_reachable = false;
  double min_distance_m = std::numeric_limits<double>::infinity();
  std::string rejection_reason;
};

struct SelectedTrajectory {
  bool valid = false;
  bool collision_avoidable = false;
  bool dynamics_valid = false;
  bool trailer_jointed = false;
  bool trailer_trajectory_valid = false;
  ResponseTrajectoryType type = ResponseTrajectoryType::NONE;
  uint64_t trajectory_id = 0;
  std::vector<std::string> evidence_ids;
  double create_time_sec = 0.0;
  double valid_until_sec = 0.0;
  double horizon_sec = 0.0;
  RiskSeverity severity = RiskSeverity::NONE;
  RiskSource source = RiskSource::NONE;
  std::string target_id;
  int direction = 0;
  double lateral_shift_m = 0.0;
  double deceleration_mps2 = 0.0;
  std::vector<ResponseTrajectoryPoint> points;
  TrajectoryCheckResult check;
  std::string reason;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_ACTION_TRAJECTORY_RESPONSE_H_
