/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/primary_driver_model_task.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/ego/ego_frame.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

constexpr double kMaxAbsLateralErrorM = 20.0;
constexpr double kMaxAbsHeadingErrorRad = 1.5;  // ~86 deg

bool IsFresh(const TopicState& topic_state, double now_sec,
             double timeout_sec) {
  return topic_state.received &&
         now_sec - topic_state.last_receive_time_sec <= timeout_sec;
}

bool IsUsableTrajectoryPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta) && geom::IsFinite(point.relative_time);
}

bool IsUsablePathPoint(const WorldModelTrajectoryPoint& point) {
  return geom::IsFinite(point.x) && geom::IsFinite(point.y) &&
         geom::IsFinite(point.theta) && geom::IsFinite(point.kappa);
}

bool IsReasonableControlError(double value, double max_abs_value) {
  return geom::IsFinite(value) && std::fabs(value) <= max_abs_value;
}

bool ResolveEgoPoseForTrajectory(
    const EgoModel& ego_model,
    const WorldModelTrajectoryPoint& reference, double* ego_x, double* ego_y,
    double* ego_heading) {
  if (ego_x == nullptr || ego_y == nullptr || ego_heading == nullptr) {
    return false;
  }
  if (ego_model.HasPlanningFrameState()) {
    const auto& ego = ego_model.PlanningFrameState();
    if (!geom::IsFinite(ego.x) || !geom::IsFinite(ego.y) ||
        !geom::IsFinite(ego.heading)) {
      return false;
    }
    *ego_x = ego.x;
    *ego_y = ego.y;
    *ego_heading = ego.heading;
    return true;
  }
  *ego_x = 0.0;
  *ego_y = 0.0;
  *ego_heading = 0.0;
  if (!ShouldUseVehicleFrameOrigin(ego_model.State(), true, reference.x,
                                   reference.y) &&
      ego_model.HasState()) {
    const auto& ego = ego_model.State();
    if (!geom::IsFinite(ego.x) || !geom::IsFinite(ego.y) ||
        !geom::IsFinite(ego.heading)) {
      return false;
    }
    *ego_x = ego.x;
    *ego_y = ego.y;
    *ego_heading = ego.heading;
  }
  return true;
}

bool FindClosestTrajectoryPose(
    const std::vector<WorldModelTrajectoryPoint>& trajectory, double ego_x,
    double ego_y, WorldModelTrajectoryPoint* matched) {
  if (matched == nullptr || trajectory.empty()) {
    return false;
  }

  double best_dist_sq = std::numeric_limits<double>::infinity();
  bool found = false;
  auto consider = [&](const WorldModelTrajectoryPoint& candidate) {
    if (!IsUsablePathPoint(candidate)) {
      return;
    }
    const double dist_sq =
        geom::SquaredDistance({ego_x, ego_y}, {candidate.x, candidate.y});
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      *matched = candidate;
      found = true;
    }
  };

  consider(trajectory.front());
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    const auto& start = trajectory[i - 1];
    const auto& end = trajectory[i];
    if (!IsUsablePathPoint(start) || !IsUsablePathPoint(end)) {
      continue;
    }
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_sq = dx * dx + dy * dy;
    WorldModelTrajectoryPoint sample = start;
    if (length_sq > geom::kEpsilon) {
      const double t = geom::Clamp(
          ((ego_x - start.x) * dx + (ego_y - start.y) * dy) / length_sq, 0.0,
          1.0);
      sample.x = start.x + t * dx;
      sample.y = start.y + t * dy;
      sample.theta =
          geom::NormalizeAngle(start.theta + t * geom::NormalizeAngle(
                                                     end.theta - start.theta));
      sample.s = start.s + t * (end.s - start.s);
    }
    consider(sample);
  }
  return found;
}

// Self-compute lateral / heading tracking error vs planning. Do not trust
// upstream MPC debug values for geometry adjustment.
bool ComputePlanningTrackingError(
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& trajectory,
    double* lateral_error_m, double* heading_error_rad) {
  if (lateral_error_m == nullptr || heading_error_rad == nullptr ||
      trajectory.empty()) {
    return false;
  }
  *lateral_error_m = 0.0;
  *heading_error_rad = 0.0;

  const WorldModelTrajectoryPoint& frame_ref = trajectory.front();
  if (!IsUsablePathPoint(frame_ref)) {
    return false;
  }

  double ego_x = 0.0;
  double ego_y = 0.0;
  double ego_heading = 0.0;
  if (!ResolveEgoPoseForTrajectory(ego_model, frame_ref, &ego_x, &ego_y,
                                   &ego_heading)) {
    return false;
  }

  WorldModelTrajectoryPoint matched;
  if (!FindClosestTrajectoryPose(trajectory, ego_x, ego_y, &matched)) {
    return false;
  }

  const double dx = ego_x - matched.x;
  const double dy = ego_y - matched.y;
  // Same left-normal convention as control lat_controller:
  // lateral = cosθ * dy - sinθ * dx.
  const double lateral_error =
      std::cos(matched.theta) * dy - std::sin(matched.theta) * dx;
  const double heading_error =
      geom::NormalizeAngle(ego_heading - matched.theta);
  if (!IsReasonableControlError(lateral_error, kMaxAbsLateralErrorM) ||
      !IsReasonableControlError(heading_error, kMaxAbsHeadingErrorRad)) {
    return false;
  }
  *lateral_error_m = lateral_error;
  *heading_error_rad = heading_error;
  return true;
}

void ApplyTrackingErrorToTrajectory(
    double lateral_error_m, double heading_error_rad,
    std::vector<WorldModelTrajectoryPoint>* trajectory) {
  if (trajectory == nullptr || !geom::IsFinite(lateral_error_m) ||
      !geom::IsFinite(heading_error_rad)) {
    return;
  }
  for (auto& point : *trajectory) {
    if (!IsUsableTrajectoryPoint(point)) {
      continue;
    }
    const double normal_x = -std::sin(point.theta);
    const double normal_y = std::cos(point.theta);
    point.x += lateral_error_m * normal_x;
    point.y += lateral_error_m * normal_y;
    point.theta = geom::NormalizeAngle(point.theta + heading_error_rad);
    // Do not propagate planning theta_sub; trailer heading is annotated from
    // TrailerDetection after the tractor path is finalized.
    point.theta_sub_valid = false;
    point.articulation_angle_valid = false;
  }
}

std::vector<WorldModelTrajectoryPoint> BuildTrackingAdjustedPlanningPath(
    const PrimaryDriverModel& primary_driver) {
  std::vector<WorldModelTrajectoryPoint> path;
  path.reserve(primary_driver.Planning().reference_path.size());
  for (const auto& point : primary_driver.Planning().reference_path) {
    if (!IsUsablePathPoint(point)) {
      continue;
    }
    WorldModelTrajectoryPoint geometry;
    geometry.x = point.x;
    geometry.y = point.y;
    geometry.theta = point.theta;
    geometry.kappa = point.kappa;
    geometry.s = point.s;
    path.emplace_back(geometry);
  }
  if (!primary_driver.HasTrackingError()) {
    return path;
  }
  const double lateral_error_m = primary_driver.tracking_lateral_error_m;
  const double heading_error_rad = primary_driver.tracking_heading_error_rad;
  if (!geom::IsFinite(lateral_error_m) ||
      !geom::IsFinite(heading_error_rad)) {
    return path;
  }
  for (auto& point : path) {
    const double normal_x = -std::sin(point.theta);
    const double normal_y = std::cos(point.theta);
    point.x += lateral_error_m * normal_x;
    point.y += lateral_error_m * normal_y;
    point.theta = geom::NormalizeAngle(point.theta + heading_error_rad);
  }
  return path;
}

void FillControlAdjustedPlanningTrajectory(
    const EgoModel& ego_model, PrimaryDriverModel* primary_driver) {
  if (primary_driver == nullptr) {
    return;
  }
  primary_driver->control_adjusted_planning_trajectory.clear();
  primary_driver->has_control_adjusted_planning_trajectory = false;
  primary_driver->has_tracking_error = false;
  primary_driver->tracking_lateral_error_m = 0.0;
  primary_driver->tracking_heading_error_rad = 0.0;

  std::vector<WorldModelTrajectoryPoint> trajectory;
  trajectory.reserve(primary_driver->planning.trajectory.size());
  for (const auto& point : primary_driver->planning.trajectory) {
    if (IsUsableTrajectoryPoint(point)) {
      trajectory.emplace_back(point);
    }
  }
  double lateral_error_m = 0.0;
  double heading_error_rad = 0.0;
  const auto& tracking_geometry =
      primary_driver->planning.reference_path.empty()
          ? trajectory
          : primary_driver->planning.reference_path;
  if (!ComputePlanningTrackingError(ego_model, tracking_geometry,
                                    &lateral_error_m, &heading_error_rad)) {
    return;
  }
  primary_driver->tracking_lateral_error_m = lateral_error_m;
  primary_driver->tracking_heading_error_rad = heading_error_rad;
  primary_driver->has_tracking_error = true;

  if (trajectory.empty()) {
    return;
  }
  ApplyTrackingErrorToTrajectory(lateral_error_m, heading_error_rad,
                                 &trajectory);
  primary_driver->control_adjusted_planning_trajectory = std::move(trajectory);
  primary_driver->has_control_adjusted_planning_trajectory =
      !primary_driver->control_adjusted_planning_trajectory.empty();
}

WorldModelTrajectoryPoint ToTrajectoryPoint(
    const PlanningTrajectoryPointSnapshot& point) {
  WorldModelTrajectoryPoint output;
  output.x = point.x;
  output.y = point.y;
  output.theta = point.theta;
  output.theta_sub = point.theta_sub;
  output.theta_sub_valid = point.theta_sub_valid;
  if (point.theta_sub_valid) {
    output.articulation_angle_rad =
        std::atan2(std::sin(point.theta - point.theta_sub),
                   std::cos(point.theta - point.theta_sub));
    output.articulation_angle_valid = true;
  }
  output.kappa = point.kappa;
  output.s = point.s;
  output.v = point.v;
  output.a = point.a;
  output.relative_time = point.relative_time;
  return output;
}

std::vector<WorldModelTrajectoryPoint> ToTrajectory(
    const std::vector<PlanningTrajectoryPointSnapshot>& points) {
  std::vector<WorldModelTrajectoryPoint> output;
  output.reserve(points.size());
  for (const auto& point : points) {
    output.emplace_back(ToTrajectoryPoint(point));
  }
  return output;
}

void FillPlanningBehavior(const PlanningSnapshot& snapshot,
                          PrimaryPlanningBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = snapshot.timestamp_sec;
  behavior->total_path_length = snapshot.total_path_length;
  behavior->total_path_time = snapshot.total_path_time;
  behavior->trajectory_type = snapshot.trajectory_type;
  behavior->platooning_mode = snapshot.platooning_mode;
  behavior->scenario_type = snapshot.scenario_type;
  behavior->stage_type = snapshot.stage_type;
  behavior->ipts_function_mode = snapshot.ipts_function_mode;
  behavior->lane_id = snapshot.lane_id;
  behavior->target_lane_id = snapshot.target_lane_id;
  behavior->error_code = snapshot.error_code;
  behavior->target_speed_mps = snapshot.target_speed_mps;
  behavior->is_replan = snapshot.is_replan;
  behavior->replan_reason = snapshot.replan_reason;
  behavior->follow_vehicle_id = snapshot.follow_vehicle_id;
  behavior->estop = snapshot.estop;
  behavior->collision_risk = snapshot.collision_risk;
  behavior->trajectory = ToTrajectory(snapshot.trajectory_points);
  behavior->reference_path = ToTrajectory(snapshot.reference_path_points);
}

void FillControlBehavior(const ControlSnapshot& snapshot,
                         PrimaryControlBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = snapshot.timestamp_sec;
  behavior->decelerate = snapshot.decelerate;
  behavior->steering = snapshot.steering;
  behavior->steering_rate = snapshot.steering_rate;
  behavior->acceleration = snapshot.acceleration;
  behavior->speed_mps = snapshot.speed_mps;
  behavior->decelerate_isvalid = snapshot.decelerate_isvalid;
  behavior->steering_isvalid = snapshot.steering_isvalid;
  behavior->emergency_brake = snapshot.emergency_brake;
  behavior->standstill_brake = snapshot.standstill_brake;
  behavior->parking_brake = snapshot.parking_brake;
  behavior->error_code = snapshot.error_code;
  behavior->control_cycle_time_ms = snapshot.control_cycle_time_ms;
  behavior->control_node_cost_time_ms = snapshot.control_node_cost_time_ms;
  behavior->mpc_acceleration = snapshot.mpc_acceleration;
  behavior->mpc_steering = snapshot.mpc_steering;
  behavior->mpc_lateral_error_m = snapshot.mpc_lateral_error_m;
  behavior->mpc_longitudinal_error_m = snapshot.mpc_longitudinal_error_m;
  behavior->mpc_solve_status = snapshot.mpc_solve_status;
  behavior->mpc_iteration_number = snapshot.mpc_iteration_number;
}

void FillPlatoonBehavior(const PlanningSnapshot& planning,
                         const pnc::LeadVehicles* lead_vehicles,
                         PrimaryPlatoonBehavior* behavior) {
  if (behavior == nullptr) {
    return;
  }
  behavior->valid = true;
  behavior->timestamp_sec = planning.timestamp_sec;
  behavior->platooning_mode = planning.platooning_mode;
  behavior->scenario_type = planning.scenario_type;
  behavior->stage_type = planning.stage_type;
  behavior->ipts_function_mode = planning.ipts_function_mode;
  behavior->follow_vehicle_id = planning.follow_vehicle_id;
  behavior->time_headway_sec = planning.time_headway_sec;
  behavior->speed_difference_kph = planning.speed_difference_kph;
  behavior->front_bumper_distance_m = planning.front_bumper_distance_m;
  behavior->distance_to_leader_m = planning.distance_to_leader_m;
  behavior->find_valid_leading_vehicle = planning.find_valid_leading_vehicle;
  behavior->is_in_same_lane = planning.is_in_same_lane;
  behavior->has_blocking_obstacles = planning.has_blocking_obstacles;
  behavior->lead_vehicle_count =
      lead_vehicles == nullptr ? 0U : lead_vehicles->lead_vehicles_size();
}

}  // namespace

PrimaryDriverModelTask::PrimaryDriverModelTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PrimaryDriverModelTask";
}

bool PrimaryDriverModelTask::Init() { return true; }

void PrimaryDriverModelTask::Reset() { motion_estimator_.Reset(); }

bool PrimaryDriverModelTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& input = frame->input_snapshot();
  const auto& config = injector_->internal()->config().world_model;
  auto* primary_driver = frame->mutable_primary_driver_model();
  *primary_driver = PrimaryDriverModel{};

  primary_driver->planning_input_received = input.planning.received;
  primary_driver->planning_last_receive_time_sec =
      input.planning.last_receive_time_sec;
  primary_driver->planning_message_available =
      input.planning_snapshot.has_message;
  if (input.planning_snapshot.has_message) {
    FillPlanningBehavior(input.planning_snapshot, &primary_driver->planning);
    primary_driver->has_planning_behavior = primary_driver->planning.valid;
  }

  const bool control_fresh =
      IsFresh(input.control, frame->timestamp_sec(), config.topic_timeout_sec);
  if (control_fresh && input.control_snapshot.has_message) {
    FillControlBehavior(input.control_snapshot, &primary_driver->control);
    primary_driver->has_control_behavior = primary_driver->control.valid;
  }

  const bool lead_vehicles_fresh = IsFresh(input.lead_vehicles,
                                           frame->timestamp_sec(),
                                           config.topic_timeout_sec);
  if (input.planning_snapshot.has_message) {
    const pnc::LeadVehicles* lead_vehicles =
        lead_vehicles_fresh ? &input.lead_vehicles_snapshot : nullptr;
    FillPlatoonBehavior(input.planning_snapshot, lead_vehicles,
                        &primary_driver->platoon);
    primary_driver->has_platoon_behavior = primary_driver->platoon.valid;
  }

  auto* ego_model = frame->mutable_ego_model();
  if (ego_model->HasState()) {
    bool has_ref = false;
    double ref_x = 0.0;
    double ref_y = 0.0;
    const auto& tracking_geometry =
        primary_driver->planning.reference_path.empty()
            ? primary_driver->planning.trajectory
            : primary_driver->planning.reference_path;
    for (const auto& point : tracking_geometry) {
      if (!IsUsablePathPoint(point)) {
        continue;
      }
      has_ref = true;
      ref_x = point.x;
      ref_y = point.y;
      break;
    }
    ego_model->planning_frame_state =
        MakePlanningFrameEgoState(ego_model->state, has_ref, ref_x, ref_y);
    ego_model->has_planning_frame_state = true;
  }
  FillControlAdjustedPlanningTrajectory(*ego_model, primary_driver);

  const auto& guardian_config = injector_->internal()->config();
  EgoLongitudinalMotionEstimate motion;
  const bool localization_fresh =
      IsFresh(input.localization, frame->timestamp_sec(),
              guardian_config.world_model.topic_timeout_sec);
  if (localization_fresh && ego_model->HasState()) {
    motion = motion_estimator_.Update(
        input.localization_snapshot.header().timestamp_sec(),
        input.localization_snapshot.linear_velocity().x(),
        guardian_config.ego_predicted_trajectory);
  }
  const auto adjusted_planning_path =
      BuildTrackingAdjustedPlanningPath(*primary_driver);
  BuildEgoPredictedTrajectory(
      *ego_model, adjusted_planning_path, motion,
      guardian_config.ego_predicted_trajectory,
      guardian_config.prediction_obstacle_collision,
      guardian_config.trailer_collision, &ego_model->ego_predicted_trajectory);

  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
