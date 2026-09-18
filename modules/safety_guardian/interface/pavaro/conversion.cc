/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "interface/pavaro/conversion.h"

#include <cmath>
#include <string>
#include <utility>
#include <variant>

#include "common/ego/ego_predicted_trajectory.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_evidence.h"

namespace deepway {
namespace safety_guardian {
namespace {

std::string ReferenceLineTypeToString(uint32_t type) {
  switch (type) {
    case 0:
      return "REFERENCE_LINE_LANE";
    case 1:
      return "REFERENCE_LINE_LEAD_VEHICLE";
    case 2:
      return "REFERENCE_LINE_SOCIAL_VEHICLE";
    default:
      return "REFERENCE_LINE_UNKNOWN";
  }
}

template <typename PointT>
void AppendPoint(const PointT& msg_point, LaneLineSnapshot* line) {
  if (line == nullptr || !std::isfinite(msg_point.x()) ||
      !std::isfinite(msg_point.y())) {
    return;
  }
  LanePointSnapshot point;
  point.x = msg_point.x();
  point.y = msg_point.y();
  line->points.emplace_back(point);
}

template <typename PointListMsgT>
void AppendPointLineProto(
    const std::string& id, const std::string& type, const std::string& source,
    const google::protobuf::RepeatedPtrField<PointListMsgT>& msg_points,
    std::vector<LaneLineSnapshot>* lane_lines) {
  if (lane_lines == nullptr) {
    return;
  }
  LaneLineSnapshot line;
  line.id = id;
  line.type = type;
  line.source = source;
  line.points.reserve(msg_points.size());
  for (const auto& msg_point : msg_points) {
    AppendPoint(msg_point, &line);
  }
  if (line.points.size() >= 2) {
    lane_lines->emplace_back(std::move(line));
  }
}

}  // namespace

void PlanningConversion(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg,
    PlanningSnapshot* snapshot) {
  if (msg == nullptr || snapshot == nullptr) {
    return;
  }
  *snapshot = PlanningSnapshot{};
  snapshot->has_message = true;
  snapshot->timestamp_sec = msg->common_header().timestamp_sec();
  snapshot->total_path_length = msg->total_path_length();
  snapshot->total_path_time = msg->total_path_time();
  snapshot->trajectory_type = msg->trajectory_type();
  snapshot->platooning_mode = msg->platooning_mode();
  snapshot->scenario_type = msg->scenario_type();
  snapshot->stage_type = msg->stage_type();
  snapshot->ipts_function_mode = msg->ipts_function_mode();
  snapshot->lane_id = msg->lane_id();
  snapshot->target_lane_id = msg->target_lane_id();
  snapshot->error_code = msg->error_code();
  snapshot->target_speed_mps = msg->target_speed();
  snapshot->is_replan = msg->is_replan();
  snapshot->replan_reason = msg->replan_reason();
  snapshot->follow_vehicle_id = msg->follow_vehicle_id();
  snapshot->time_headway_sec = msg->join_platoon_status().time_headway();
  snapshot->speed_difference_kph =
      msg->join_platoon_status().speed_difference();
  snapshot->heading_difference_deg =
      msg->join_platoon_status().heading_difference();
  snapshot->front_bumper_distance_m =
      msg->join_platoon_status().front_bumper_distance();
  snapshot->is_in_same_lane =
      msg->join_platoon_status().is_in_same_lane();
  snapshot->has_blocking_obstacles =
      msg->join_platoon_status().has_blocking_obstacles();
  snapshot->distance_to_leader_m =
      msg->join_platoon_status().distance_to_leader();
  snapshot->leading_vehicle_x =
      msg->join_platoon_status().leading_vehicle_x();
  snapshot->leading_vehicle_y =
      msg->join_platoon_status().leading_vehicle_y();
  snapshot->find_valid_leading_vehicle =
      msg->join_platoon_status().find_valid_leading_vehicle();
  snapshot->estop = msg->estop().is_estop();
  snapshot->collision_risk = msg->collision_risk();
  if (msg->has_lane_change_status()) {
    snapshot->lane_change_status = msg->lane_change_status().status();
    if (msg->lane_change_status().has_turn_signal()) {
      snapshot->turn_signal = msg->lane_change_status().turn_signal();
    }
  }
  if (snapshot->turn_signal == 0 && msg->has_turn_signal()) {
    snapshot->turn_signal = msg->turn_signal();
  }

  snapshot->reference_path_points.reserve(msg->path_point_size());
  for (const auto& path_point : msg->path_point()) {
    PlanningTrajectoryPointSnapshot point;
    point.x = path_point.x();
    point.y = path_point.y();
    point.theta = path_point.theta();
    point.theta_sub = path_point.theta_sub();
    point.theta_sub_valid = std::isfinite(path_point.theta_sub());
    point.kappa = path_point.kappa();
    point.s = path_point.s();
    snapshot->reference_path_points.emplace_back(point);
  }
  snapshot->trajectory_points.reserve(msg->trajectory_point_size());
  for (const auto& trajectory_point : msg->trajectory_point()) {
    PlanningTrajectoryPointSnapshot point;
    point.x = trajectory_point.path_point().x();
    point.y = trajectory_point.path_point().y();
    point.theta = trajectory_point.path_point().theta();
    point.theta_sub = trajectory_point.path_point().theta_sub();
    point.theta_sub_valid =
        std::isfinite(trajectory_point.path_point().theta_sub());
    point.kappa = trajectory_point.path_point().kappa();
    point.s = trajectory_point.path_point().s();
    point.v = trajectory_point.v();
    point.a = trajectory_point.a();
    point.relative_time = trajectory_point.relative_time();
    snapshot->trajectory_points.emplace_back(point);
  }
}

void ReferenceLinesConversion(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg,
    LaneSnapshot* snapshot) {
  if (msg == nullptr || snapshot == nullptr) {
    return;
  }
  *snapshot = LaneSnapshot{};
  snapshot->has_message = true;
  snapshot->timestamp_sec = msg->common_header().timestamp_sec();
  for (const auto& reference_line : msg->reference_lines()) {
    const std::string id =
        "reference_line_" + std::to_string(reference_line.id());
    AppendPointLineProto(id, ReferenceLineTypeToString(reference_line.type()),
                         "pnc_ref_lines.reference_points",
                         reference_line.reference_points(), &snapshot->lines);
    AppendPointLineProto(id + "_overlap", "REFERENCE_LINE_OVERLAP",
                         "pnc_ref_lines.overlape_points",
                         reference_line.overlape_points(), &snapshot->lines);
  }
}

void ControlConversion(const std::shared_ptr<control_msgs::msg::Control>& msg,
                       ControlSnapshot* snapshot) {
  if (msg == nullptr || snapshot == nullptr) {
    return;
  }
  *snapshot = ControlSnapshot{};
  snapshot->has_message = true;
  snapshot->timestamp_sec = msg->common_header().timestamp_sec();
  snapshot->wheel_torque = msg->wheel_torque();
  snapshot->decelerate = msg->decelerate();
  snapshot->steering = msg->steering();
  snapshot->steering_rate = msg->steering_rate();
  snapshot->acceleration = msg->acceleration();
  snapshot->speed_mps = msg->speed();
  snapshot->wheel_torque_isvalid = msg->wheel_torque_isvalid();
  snapshot->decelerate_isvalid = msg->decelerate_isvalid();
  snapshot->steering_isvalid = msg->steering_isvalid();
  snapshot->standstill_brake = msg->standstill_brake();
  snapshot->emergency_brake = msg->emergency_brake_flag();
  snapshot->parking_brake = msg->parking_brake() != 0;
  snapshot->vehicle_mass_kg = msg->vehicle_mass();
  snapshot->error_code = msg->error_code();
  snapshot->control_cycle_time_ms = msg->debug().control_cycle_time();
  snapshot->control_node_cost_time_ms = msg->debug().control_node_cost_time();
  snapshot->mpc_acceleration = msg->debug().mpc_debug().acceleration();
  snapshot->mpc_steering = msg->debug().mpc_debug().steering();
  // LatController / MPC-SL write tracking error into mpc_sl_debug; legacy MPC
  // uses mpc_debug. Prefer the field that is actually populated.
  if (msg->debug().has_mpc_sl_debug() &&
      msg->debug().mpc_sl_debug().has_mpc_l_error()) {
    snapshot->mpc_lateral_error_m = msg->debug().mpc_sl_debug().mpc_l_error();
    snapshot->has_mpc_lateral_error = true;
  } else if (msg->debug().has_mpc_debug() &&
             msg->debug().mpc_debug().has_mpc_l_error()) {
    snapshot->mpc_lateral_error_m = msg->debug().mpc_debug().mpc_l_error();
    snapshot->has_mpc_lateral_error = true;
  }
  if (msg->debug().has_mpc_sl_debug() &&
      msg->debug().mpc_sl_debug().has_mpc_s_error()) {
    snapshot->mpc_longitudinal_error_m =
        msg->debug().mpc_sl_debug().mpc_s_error();
  } else {
    snapshot->mpc_longitudinal_error_m = msg->debug().mpc_debug().mpc_s_error();
  }
  snapshot->mpc_solve_status = msg->debug().mpc_debug().solve_status();
  snapshot->mpc_iteration_number =
      msg->debug().mpc_debug().iteration_number();
  if (msg->debug().has_mpc_sl_debug()) {
    if (msg->debug().mpc_sl_debug().has_solve_status()) {
      snapshot->mpc_solve_status = msg->debug().mpc_sl_debug().solve_status();
    }
    if (msg->debug().mpc_sl_debug().has_iteration_number()) {
      snapshot->mpc_iteration_number =
          msg->debug().mpc_sl_debug().iteration_number();
    }
    if (msg->debug().mpc_sl_debug().has_acceleration()) {
      snapshot->mpc_acceleration = msg->debug().mpc_sl_debug().acceleration();
    }
    if (msg->debug().mpc_sl_debug().has_steering()) {
      snapshot->mpc_steering = msg->debug().mpc_sl_debug().steering();
    }
  }
  snapshot->lateral_real_steer_wheel_angle =
      msg->debug().lateral_debug().real_steer_wheel_angle();
  snapshot->lateral_steering_offset =
      msg->debug().lateral_debug().steering_offset();
}

void MapMarkInfoConversion(
    const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg,
    MapMarkSnapshot* snapshot) {
  if (msg == nullptr || snapshot == nullptr) {
    return;
  }
  *snapshot = MapMarkSnapshot{};
  snapshot->has_message = true;
  snapshot->timestamp_sec = msg->common_header().timestamp_sec();
  snapshot->toll = {true, msg->toll_warning_state(), msg->toll_distance()};
  snapshot->intersection = {true, msg->intersection_warning_state(),
                            msg->intersection_distance()};
  snapshot->ramp = {true, msg->ramp_warning_state(), msg->ramp_distance()};
  snapshot->tunnel = {true, msg->tunnel_warning_state(),
                      msg->tunnel_distance()};
}

bool SafetyGuardianConversion(
    const Frame& frame, const GuardianOutput& guardian_output,
    safety_guardian_msgs::msg::SafetyGuardian* msg) {
  if (msg == nullptr) {
    return false;
  }
  *msg = safety_guardian_msgs::msg::SafetyGuardian{};

  auto* header = msg->mutable_common_header();
  header->set_timestamp_sec(frame.timestamp_sec());
  header->set_module_name("safety_guardian");
  header->set_sequence_num(frame.sequence_num());
#ifdef VERSION
  header->set_version(VERSION);
#endif

  const auto& ego_predicted =
      frame.ego_model().ego_predicted_trajectory;
  if (ego_predicted.HasPathGeometry()) {
    auto* ego_path = msg->mutable_ego_predicted_path();
    switch (ego_predicted.source) {
      case EgoPredictedTrajectorySource::PLANNING:
        ego_path->set_source(
            safety_guardian_msgs::msg::EGO_PREDICTED_PATH_SOURCE_PLANNING);
        break;
      case EgoPredictedTrajectorySource::SAFETY_GUARDIAN:
        ego_path->set_source(safety_guardian_msgs::msg::
                                 EGO_PREDICTED_PATH_SOURCE_SAFETY_GUARDIAN);
        break;
      case EgoPredictedTrajectorySource::UNKNOWN:
      default:
        ego_path->set_source(
            safety_guardian_msgs::msg::EGO_PREDICTED_PATH_SOURCE_UNKNOWN);
        break;
    }
    auto* path = ego_path->mutable_path();
    path->set_name("ego_predicted_path");
    for (const auto& point : ego_predicted.path_points) {
      auto* path_point = path->add_path_point();
      path_point->set_x(point.x);
      path_point->set_y(point.y);
      path_point->set_theta(point.theta);
      path_point->set_kappa(point.kappa);
      path_point->set_s(point.s);
      if (point.theta_sub_valid) {
        path_point->set_theta_sub(point.theta_sub);
      }
    }
  }

  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  const auto& permission = frame.safety_codriver_model().control_permission;
  const bool suppress_control =
      permission.configured_level == ControlPermissionLevel::MONITOR_ONLY;
  const bool suppress_alarms =
      suppress_control ||
      permission.released_level == ControlPermissionLevel::MONITOR_ONLY ||
      !AllowsAlarmEmission(permission.released_level);
  if (!suppress_alarms && selected.valid && !selected.points.empty()) {
    auto* trajectory = msg->mutable_safety_trajectory();
    trajectory->set_name("safety_trajectory");
    for (const auto& point : selected.points) {
      auto* trajectory_point = trajectory->add_trajectory_point();
      auto* path_point = trajectory_point->mutable_path_point();
      path_point->set_x(point.x);
      path_point->set_y(point.y);
      path_point->set_theta(point.theta);
      path_point->set_s(point.s);
      path_point->set_kappa(point.curvature);
      trajectory_point->set_v(point.v);
      trajectory_point->set_a(point.acceleration);
      trajectory_point->set_relative_time(point.relative_time);
    }
  }

  auto* control = msg->mutable_control();
  if (suppress_control) {
    control->set_emergency_brake_required(false);
    control->set_emergency_steering_required(false);
    control->set_decelerate(0.0);
    control->set_decelerate_isvalid(false);
    control->set_steering(0.0);
    control->set_steering_rate(0.0);
    control->set_steering_isvalid(false);
  } else {
    control->set_emergency_brake_required(
        guardian_output.emergency_brake_required);
    control->set_emergency_steering_required(
        guardian_output.emergency_steering_required);
    control->set_decelerate(guardian_output.decelerate);
    control->set_decelerate_isvalid(guardian_output.decelerate_isvalid);
    control->set_steering(guardian_output.steering);
    control->set_steering_rate(guardian_output.steering_rate);
    control->set_steering_isvalid(guardian_output.steering_isvalid);
  }

  const auto& alarms = frame.safety_codriver_model().alarms;
  auto* alarm_msg = msg->mutable_alarms();
  const bool emit_alarms = !suppress_alarms;
  alarm_msg->set_front_veh_collision_warn(
      emit_alarms && alarms.front_veh_collision_warn.active);
  alarm_msg->set_front_vru_collision_warn(
      emit_alarms && alarms.front_vru_collision_warn.active);
  alarm_msg->set_front_blind_zone_warn(
      emit_alarms && alarms.front_blind_zone_warn.active);
  alarm_msg->set_side_squeeze_warn(
      emit_alarms && alarms.side_squeeze_warn.active);
  alarm_msg->set_side_merging_warn(
      emit_alarms && alarms.side_merging_warn.active);
  alarm_msg->set_side_vru_warn(emit_alarms && alarms.side_vru_warn.active);
  alarm_msg->set_rear_fast_approach_veh_warn(
      emit_alarms && alarms.rear_fast_approach_veh_warn.active);
  alarm_msg->set_multiple_vru_warn(emit_alarms &&
                                  alarms.multiple_vru_warn.active);
  alarm_msg->set_vru_abnormal_behavior_warn(
      emit_alarms && alarms.vru_abnormal_behavior_warn.active);
  alarm_msg->set_potential_cut_in_warn(
      emit_alarms && alarms.potential_cut_in_warn.active);
  alarm_msg->set_wrong_way_veh_warn(emit_alarms &&
                                   alarms.wrong_way_veh_warn.active);
  alarm_msg->set_road_departure_warn(emit_alarms &&
                                    alarms.road_departure_warn.active);
  alarm_msg->set_ego_rollover_warn(emit_alarms &&
                                  alarms.ego_rollover_warn.active);
  alarm_msg->set_front_warn(emit_alarms && alarms.front_warn.active);
  alarm_msg->set_left_warn(emit_alarms && alarms.left_warn.active);
  alarm_msg->set_right_warn(emit_alarms && alarms.right_warn.active);
  alarm_msg->set_rear_warn(emit_alarms && alarms.rear_warn.active);
  alarm_msg->set_reserved_1(emit_alarms && alarms.reserved_1.active);
  alarm_msg->set_reserved_2(emit_alarms && alarms.reserved_2.active);
  alarm_msg->set_reserved_3(emit_alarms && alarms.reserved_3.active);
  alarm_msg->set_reserved_4(emit_alarms && alarms.reserved_4.active);
  alarm_msg->set_reserved_5(emit_alarms && alarms.reserved_5.active);

  auto* debug = msg->mutable_debug();
  auto* latency = debug->mutable_latency_stats();
  double total_time_ms = 0.0;
  for (const auto& trace : frame.task_trace_debug()) {
    total_time_ms += trace.duration_ms;
    if (trace.name == "ContextBuildTask") {
      latency->set_build_context_time_ms(trace.duration_ms);
    } else if (trace.name == "RiskAssessmentTask") {
      latency->set_risk_assessment_time_ms(trace.duration_ms);
    } else if (trace.name == "ResponseActionTask") {
      latency->set_response_action_time_ms(trace.duration_ms);
    }
  }
  latency->set_total_time_ms(total_time_ms);

  auto* risk_assessment = debug->mutable_risk_assessment();
  const auto& ledger = frame.safety_codriver_model().risk_ledger;
  risk_assessment->set_total_evidence_count(
      static_cast<uint32_t>(ledger.evidences().size()));
  const auto* primary = ledger.HighestSeverityEvidence();
  if (primary != nullptr) {
    auto* evidence = risk_assessment->mutable_primary_evidence();
    evidence->set_evidence_id(primary->evidence_id);
    evidence->set_evidence_key(primary->evidence_key);
    evidence->set_source(static_cast<uint32_t>(primary->type));
    evidence->set_severity(static_cast<uint32_t>(primary->severity));
    evidence->set_direction(static_cast<uint32_t>(EvidenceDirection(*primary)));
    evidence->set_target_id(EvidenceTargetId(*primary));
    evidence->set_ttc_sec(EvidenceTtcSec(*primary));
    evidence->set_center_distance_m(EvidenceCenterDistanceM(*primary));
    evidence->set_contour_distance_m(1.0e9);
    evidence->set_longitudinal_distance_m(
        EvidenceLongitudinalDistanceM(*primary));
    evidence->set_lateral_distance_m(EvidenceLateralDistanceM(*primary));
    evidence->set_time_to_overlap_sec(1.0e9);
    if (const auto* collision =
            std::get_if<ObstacleCollisionDetails>(&primary->details)) {
      evidence->set_time_to_overlap_sec(collision->time_to_overlap_sec);
    }
    evidence->set_stop_margin_m(1.0e9);
    evidence->set_confidence(EvidenceConfidence(*primary));
    evidence->set_reason(primary->reason);
  }

  auto* response_action = debug->mutable_response_action();
  const auto& search_space =
      frame.safety_codriver_model().action_workspace.search_space();
  auto* search = response_action->mutable_search();
  search->set_search_required(search_space.search_required);
  search->set_allow_brake(search_space.allow_brake);
  search->set_allow_left(search_space.allow_left);
  search->set_allow_right(search_space.allow_right);
  search->set_evaluated_candidate_count(static_cast<uint32_t>(
      frame.safety_codriver_model().lateral_escape_debug.candidates.size()));
  search->set_selected_lateral_shift_m(selected.lateral_shift_m);
  search->set_selection_reason(search_space.reason);
  auto* validation = response_action->mutable_validation();
  validation->set_collision_free(selected.check.collision_free);
  validation->set_road_boundary_valid(selected.check.road_boundary_valid);
  validation->set_dynamics_valid(selected.check.dynamics_valid);
  validation->set_trailer_valid(selected.check.trailer_valid);

  auto* output_guard = debug->mutable_output_guard();
  output_guard->set_released_permission(
      static_cast<uint32_t>(permission.released_level));
  output_guard->set_output_guard_applied(
      frame.safety_codriver_model().output_guard_applied);
  output_guard->set_reason(frame.safety_codriver_model().reason);

  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
