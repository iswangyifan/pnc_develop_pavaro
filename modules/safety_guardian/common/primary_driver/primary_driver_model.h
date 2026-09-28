/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_PRIMARY_DRIVER_PRIMARY_DRIVER_MODEL_H_
#define SAFETY_GUARDIAN_COMMON_PRIMARY_DRIVER_PRIMARY_DRIVER_MODEL_H_

#include <cstdint>
#include <string>
#include <vector>

#include "common/model/model_issue.h"
#include "common/planning/planning_trajectory_summary.h"
#include "common/types/trajectory_point.h"

namespace deepway {
namespace safety_guardian {

struct PrimaryPlanningBehavior {
  bool valid = false;
  double timestamp_sec = 0.0;
  double total_path_length = 0.0;
  double total_path_time = 0.0;
  uint32_t trajectory_type = 0;
  uint32_t platooning_mode = 0;
  uint32_t scenario_type = 0;
  uint32_t stage_type = 0;
  uint32_t ipts_function_mode = 0;
  int32_t lane_id = 0;
  int32_t target_lane_id = 0;
  uint64_t error_code = 0;
  double target_speed_mps = 0.0;
  bool is_replan = false;
  std::string replan_reason;
  std::string follow_vehicle_id;
  bool estop = false;
  bool collision_risk = false;
  // LaneChangeStatus.status: 0=LANE_FOLLOW, 2=LANE_CHANGE_PREPARE, 3=LANE_CHANGE.
  uint32_t lane_change_status = 0;
  // 0=TURN_NONE, 1=TURN_LEFT, 2=TURN_RIGHT.
  uint32_t turn_signal = 0;
  PlanningTrajectorySummary trajectory_summary;
  // Geometry + timed samples from planning.trajectory_point only.
  // planning.path_point is no longer consumed.
  std::vector<WorldModelTrajectoryPoint> trajectory;
};

struct PrimaryControlBehavior {
  bool valid = false;
  double timestamp_sec = 0.0;
  double decelerate = 0.0;
  double steering = 0.0;
  double steering_rate = 0.0;
  double acceleration = 0.0;
  double speed_mps = 0.0;
  bool decelerate_isvalid = false;
  bool steering_isvalid = false;
  bool emergency_brake = false;
  bool standstill_brake = false;
  bool parking_brake = false;
  uint32_t error_code = 0;
  double control_cycle_time_ms = 0.0;
  double control_node_cost_time_ms = 0.0;
  double mpc_acceleration = 0.0;
  double mpc_steering = 0.0;
  double mpc_lateral_error_m = 0.0;
  double mpc_longitudinal_error_m = 0.0;
  double mpc_solve_status = 0.0;
  double mpc_iteration_number = 0.0;
};

struct PrimaryPlatoonBehavior {
  bool valid = false;
  double timestamp_sec = 0.0;
  uint32_t platooning_mode = 0;
  uint32_t scenario_type = 0;
  uint32_t stage_type = 0;
  uint32_t ipts_function_mode = 0;
  std::string follow_vehicle_id;
  double time_headway_sec = 0.0;
  double speed_difference_kph = 0.0;
  double front_bumper_distance_m = 0.0;
  double distance_to_leader_m = 0.0;
  bool find_valid_leading_vehicle = false;
  bool is_in_same_lane = false;
  bool has_blocking_obstacles = false;
  uint64_t lead_vehicle_count = 0;
};

struct PrimaryDriverModel {
  bool HasPlanningBehavior() const { return has_planning_behavior; }
  bool HasControlBehavior() const { return has_control_behavior; }
  bool HasPlatoonBehavior() const { return has_platoon_behavior; }

  bool HasControlAdjustedPlanningTrajectory() const {
    return has_control_adjusted_planning_trajectory &&
           !control_adjusted_planning_trajectory.empty();
  }

  bool HasTrackingError() const { return has_tracking_error; }

  bool HasPlanningTrajectory() const {
    if (HasControlAdjustedPlanningTrajectory()) {
      return true;
    }
    return has_planning_behavior && !planning.trajectory.empty();
  }

  const std::vector<WorldModelTrajectoryPoint>& QueryPlanningTrajectory()
      const {
    if (HasControlAdjustedPlanningTrajectory()) {
      return control_adjusted_planning_trajectory;
    }
    return planning.trajectory;
  }

  const PrimaryPlanningBehavior& Planning() const { return planning; }
  const PrimaryControlBehavior& Control() const { return control; }
  const PrimaryPlatoonBehavior& Platoon() const { return platoon; }

  bool has_planning_behavior = false;
  bool has_control_behavior = false;
  bool has_platoon_behavior = false;
  bool has_control_adjusted_planning_trajectory = false;
  bool has_tracking_error = false;
  bool planning_input_received = false;
  double planning_last_receive_time_sec = 0.0;
  bool planning_message_available = false;
  // Self-computed tracking errors vs planning (not upstream MPC debug).
  double tracking_lateral_error_m = 0.0;
  double tracking_heading_error_rad = 0.0;
  std::vector<ModelIssue> issues;

  PrimaryPlanningBehavior planning;
  PrimaryControlBehavior control;
  PrimaryPlatoonBehavior platoon;
  std::vector<WorldModelTrajectoryPoint> control_adjusted_planning_trajectory;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_PRIMARY_DRIVER_PRIMARY_DRIVER_MODEL_H_
