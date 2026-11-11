/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"
namespace deepway {
namespace pnc {

void PlanningConversion(const planning::ADCTrajectory& proto,
                        planning_msgs::msg::Planning* const msg_ptr) {
  HeaderConversion(proto.header(), msg_ptr->mutable_common_header());
  msg_ptr->set_total_path_length(proto.total_path_length());
  msg_ptr->set_total_path_time(proto.total_path_time());
  msg_ptr->mutable_estop()->set_is_estop(proto.estop().is_estop());
  msg_ptr->mutable_estop()->set_reason(proto.estop().reason());
  msg_ptr->set_is_replan(proto.is_replan());
  msg_ptr->set_replan_reason(proto.replan_reason());
  msg_ptr->set_min_stop_distance(proto.min_stop_distance());
  msg_ptr->set_pull_over_hold_req(proto.pull_over_hold_req());
  msg_ptr->set_hnp_exit_req(proto.hnp_exit_req());
  msg_ptr->set_reach_destination_stop(proto.reach_destination_stop());

  common_msgs::msg::TrajectoryPoint* point_temp;
  msg_ptr->clear_trajectory_point();
  for (const auto& trajectory_point : proto.trajectory_point()) {
    point_temp = msg_ptr->add_trajectory_point();
    TrajectoryPointConversion(trajectory_point, point_temp);
    //msg_ptr->trajectory_point.emplace_back(point_temp);
  }

  if (proto.trajectory_type() == planning::ADCTrajectory::NORMAL) {
    msg_ptr->set_trajectory_type(planning_msgs::msg::Planning::NORMAL);
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::PATH_FALLBACK) {
    msg_ptr->set_trajectory_type(planning_msgs::msg::Planning::PATH_FALLBACK);
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::SPEED_FALLBACK) {
    msg_ptr->set_trajectory_type(planning_msgs::msg::Planning::SPEED_FALLBACK);
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::TRAJECTORY_FALLBACK) {
    msg_ptr->set_trajectory_type(
        planning_msgs::msg::Planning::TRAJECTORY_FALLBACK);
  }

  msg_ptr->set_lane_id(proto.lane_id());
  msg_ptr->set_target_lane_id(proto.target_lane_id());

  if (proto.platooning_status().pattern_type() ==
      planning::PatternType::AUTONOMY) {
    msg_ptr->set_pattern_type(planning_msgs::msg::Planning::AUTONOMY);
  } else if (proto.platooning_status().pattern_type() ==
             planning::PatternType::PLATOON) {
    msg_ptr->set_pattern_type(planning_msgs::msg::Planning::PLATOONING);
  }

  if (proto.platooning_status().platoon_mode() ==
      planning::PlatoonMode::FOLLOW_MODE) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::FOLLOW_MODE);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::AUTONOMY_MODE) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::AUTONOMY_MODE);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::EMERGENCY_MODE) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::EMERGENCY_MODE);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::TAIL_JOINING) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::TAIL_JOINING);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::MID_JOINING) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::MID_JOINING);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::EXTERNAL_JOINING) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::EXTERNAL_JOINING);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::TAIL_DEPARTURE) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::TAIL_DEPARTURE);
  } else if (proto.platooning_status().platoon_mode() ==
             planning::PlatoonMode::MID_DEPARTURE) {
    msg_ptr->set_platooning_mode(planning_msgs::msg::Planning::MID_DEPARTURE);
  }

  if (proto.ipts_function_mode() ==
      planning::IptsFunctionMode::IPTS_NULL_MODE) {
    msg_ptr->set_ipts_function_mode(planning_msgs::msg::Planning::IPTS_NULL_MODE);
  } else if (proto.ipts_function_mode() ==
             planning::IptsFunctionMode::IPTS_LANE_CRUISE_MODE) {
    msg_ptr->set_ipts_function_mode(
        planning_msgs::msg::Planning::IPTS_LANE_CRUISE_MODE);
  } else if (proto.ipts_function_mode() ==
             planning::IptsFunctionMode::IPTS_PLATOON_FOLLOW_MODE) {
    msg_ptr->set_ipts_function_mode(
        planning_msgs::msg::Planning::IPTS_PLATOON_FOLLOW_MODE);
  } else if (proto.ipts_function_mode() ==
             planning::IptsFunctionMode::IPTS_VEHICLE_FOLLOW_MODE) {
    msg_ptr->set_ipts_function_mode(
        planning_msgs::msg::Planning::IPTS_VEHICLE_FOLLOW_MODE);
  } else if (proto.ipts_function_mode() ==
             planning::IptsFunctionMode::IPTS_MRC_MODE) {
    msg_ptr->set_ipts_function_mode(planning_msgs::msg::Planning::IPTS_MRC_MODE);
  }

  if (proto.platooning_status().has_join_platoon_status()) {
    msg_ptr->mutable_join_platoon_status()->set_time_headway(
        proto.platooning_status().join_platoon_status().time_headway());
    msg_ptr->mutable_join_platoon_status()->set_speed_difference(
        proto.platooning_status().join_platoon_status().speed_difference());
    msg_ptr->mutable_join_platoon_status()->set_heading_difference(
        proto.platooning_status().join_platoon_status().heading_difference());
    msg_ptr->mutable_join_platoon_status()->set_front_bumper_distance(
        proto.platooning_status().join_platoon_status().front_bumper_distance());
    msg_ptr->mutable_join_platoon_status()->set_is_in_same_lane(
        proto.platooning_status().join_platoon_status().is_in_same_lane());
    msg_ptr->mutable_join_platoon_status()->set_has_blocking_obstacles(
        proto.platooning_status()
            .join_platoon_status()
            .has_blocking_obstacles());
    msg_ptr->mutable_join_platoon_status()->set_distance_to_leader(
        proto.platooning_status().join_platoon_status().distance_to_leader());
    msg_ptr->mutable_join_platoon_status()->set_find_valid_leading_vehicle(
        proto.platooning_status().join_platoon_status().find_valid_leading_vehicle());
    msg_ptr->mutable_join_platoon_status()->set_leading_vehicle_x(
        proto.platooning_status().join_platoon_status().leading_vehicle_x());
    msg_ptr->mutable_join_platoon_status()->set_leading_vehicle_y(
        proto.platooning_status().join_platoon_status().leading_vehicle_y());
  } else {
    msg_ptr->mutable_join_platoon_status()->set_time_headway(0.0);
    msg_ptr->mutable_join_platoon_status()->set_speed_difference(0.0);
    msg_ptr->mutable_join_platoon_status()->set_heading_difference(0.0);
    msg_ptr->mutable_join_platoon_status()->set_front_bumper_distance(0.0);
    msg_ptr->mutable_join_platoon_status()->set_is_in_same_lane(true);
    msg_ptr->mutable_join_platoon_status()->set_has_blocking_obstacles(false);
    msg_ptr->mutable_join_platoon_status()->set_distance_to_leader(0.0);
    msg_ptr->mutable_join_platoon_status()->set_find_valid_leading_vehicle(false);
    msg_ptr->mutable_join_platoon_status()->set_leading_vehicle_x(0.0);
    msg_ptr->mutable_join_platoon_status()->set_leading_vehicle_y(0.0);
  }

  if (proto.scenario_status().scenario_type() == ScenarioType::LANE_FOLLOW) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::LANE_FOLLOW);
  } else if (proto.scenario_status().scenario_type() == ScenarioType::RAMP) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::RAMP);
  } else if (proto.scenario_status().scenario_type() == ScenarioType::PLATOON) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::PLATOON);
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::EMERGENCY_STOP) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::EMERGENCY_STOP);
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::EMERGENCY_PULL_OVER) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::EMERGENCY_PULL_OVER);
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::VEHICLE_FOLLOW) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::VEHICLE_FOLLOW);
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::CONTROL_LANE_FOLLOW) {
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::CONTROL_ALIGN) {
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::PLATOON_TOLL_GATE) {
    msg_ptr->set_scenario_type(planning_msgs::msg::Planning::PLATOON_TOLL_GATE);
  }

  if (proto.scenario_status().stage_type() == StageType::NO_STAGE) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::NO_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::LANE_FOLLOW_DEFAULT_STAGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_STOP_RECENTER) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::EMERGENCY_STOP_RECENTER);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_STOP_APPROACH) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::EMERGENCY_STOP_APPROACH);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_STOP_STANDBY) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::EMERGENCY_STOP_STANDBY);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_PULL_OVER_LANE_CHANGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_LANE_CHANGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_PULL_OVER_SLOW_DOWN) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_SLOW_DOWN);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_PULL_OVER_APPROACH) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_APPROACH);
  } else if (proto.scenario_status().stage_type() ==
             StageType::EMERGENCY_PULL_OVER_STANDBY) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_STANDBY);
  } else if (proto.scenario_status().stage_type() ==
             StageType::RAMP_DEFAULT_STAGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::RAMP_DEFAULT_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::PLATOON_FOLLOW_STAGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::PLATOON_FOLLOW_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::VEHICLE_FOLLOW_STAGE) {
    msg_ptr->set_stage_type(
        planning_msgs::msg::Planning::VEHICLE_FOLLOW_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::TOLL_GATE_STOP_STAGE) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::TOLL_GATE_STOP_STAGE);
  } else if (proto.scenario_status().stage_type() ==
             StageType::TOLL_GATE_CREEP_STAGE) {
    msg_ptr->set_stage_type(planning_msgs::msg::Planning::TOLL_GATE_CREEP_STAGE);
  }

  planning_msgs::msg::ObstacleDecision* obstacle_decision_temp;
  msg_ptr->clear_obstalce_decision();
  for (const auto& obstacle : proto.object_decision()) {
    // TODO:skip the id conversion from proto and wait for assurance about it
    // later.
    obstacle_decision_temp = msg_ptr->add_obstalce_decision();
    if (obstacle.decision().has_ignore()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::IGNORE);
      if (obstacle.decision().ignore().has_fence_point() &&
          obstacle.decision().ignore().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().ignore().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().ignore().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().ignore().fence_heading());
      }
    } else if (obstacle.decision().has_stop()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::STOP);
      if (obstacle.decision().stop().has_fence_point() &&
          obstacle.decision().stop().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().stop().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().stop().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().stop().fence_heading());
      }
    } else if (obstacle.decision().has_follow()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::FOLLOW);
      if (obstacle.decision().follow().has_fence_point() &&
          obstacle.decision().follow().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().follow().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().follow().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().follow().fence_heading());
      }
    } else if (obstacle.decision().has_yield()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::YIELD);
      if (obstacle.decision().yield().has_fence_point() &&
          obstacle.decision().yield().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().yield().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().yield().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().yield().fence_heading());
      }
    } else if (obstacle.decision().has_overtake()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::OVERTAKE);
      if (obstacle.decision().overtake().has_fence_point() &&
          obstacle.decision().overtake().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().overtake().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().overtake().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().overtake().fence_heading());
      }
    } else if (obstacle.decision().has_nudge()) {
      obstacle_decision_temp->set_decision_type(
          planning_msgs::msg::ObstacleDecision::NUDGE);
      if (obstacle.decision().nudge().has_fence_point() &&
          obstacle.decision().nudge().has_fence_heading()) {
        obstacle_decision_temp->mutable_fence_point()->set_x(
            obstacle.decision().nudge().fence_point().x());
        obstacle_decision_temp->mutable_fence_point()->set_y(
            obstacle.decision().nudge().fence_point().y());
        obstacle_decision_temp->set_fence_heading(
            obstacle.decision().nudge().fence_heading());
      }
    }
    if (obstacle.id().empty()) {
      continue;
    }
    obstacle_decision_temp->set_id(obstacle.id());
    obstacle_decision_temp->set_obstacle_id(obstacle.obstacle_id());
    //msg_ptr->obstalce_decision.emplace_back(obstacle_decision_temp);
  }

  msg_ptr->mutable_lateral_shift_obstacle()->set_id(
      proto.lateral_shift_status().obstacle_id());
  msg_ptr->mutable_lateral_shift_obstacle()->set_direction(
      static_cast<uint8_t>(proto.lateral_shift_status().type()));
  msg_ptr->mutable_lateral_shift_obstacle()->set_distance(
      proto.lateral_shift_status().distance_m());

  msg_ptr->set_error_code(static_cast<uint64_t>(proto.error_code()));

  msg_ptr->set_target_speed(proto.target_speed());

  if (proto.has_lane_change_status()) {
    if (proto.lane_change_status().status() ==
        planning::LaneChangeStatus::LANE_FOLLOW) {
      ADEBUG << "lane_follow_status in";
      ADEBUG << "LaneChangeStatus = "
             << static_cast<int>(
                    planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW);
      msg_ptr->mutable_lane_change_status()->set_status(
          planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW);
    } else if (proto.lane_change_status().status() ==
               planning::LaneChangeStatus::LANE_CHANGE_PREPARE) {
      msg_ptr->mutable_lane_change_status()->set_status(
          planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE);
    } else if (proto.lane_change_status().status() ==
               planning::LaneChangeStatus::LANE_CHANGE) {
      msg_ptr->mutable_lane_change_status()->set_status(
          planning_msgs::msg::LaneChangeStatus::LANE_CHANGE);
    } else {
    }
    if (!proto.lane_change_status().path_id().empty()) {
      msg_ptr->mutable_lane_change_status()->set_path_id(
        std::stoi(proto.lane_change_status().path_id()));
    }
    msg_ptr->mutable_lane_change_status()->set_timestamp(
        proto.lane_change_status().timestamp());


    // msg_ptr->lane_change_status.turn_signal =
    //     static_cast<uint8_t>(proto.lane_change_status().turn_signal());
  } else {
  }

  if (proto.has_lane_borrow_status()) {
    if (proto.lane_borrow_status().is_in_lane_borrow_scenario()) {
      msg_ptr->mutable_lane_borrow_status()->set_is_in_lane_borrow_scenario(true);
    } else {
      msg_ptr->mutable_lane_borrow_status()->set_is_in_lane_borrow_scenario(false);
    }

    if (proto.lane_borrow_status().side_pass_direction() == planning::LaneBorrowStatus::NONE) {
      msg_ptr->mutable_lane_borrow_status()->set_side_pass_direction(planning_msgs::msg::LaneBorrowStatus::NONE);
    } else if (proto.lane_borrow_status().side_pass_direction() == planning::LaneBorrowStatus::LEFT_BORROW) {
      msg_ptr->mutable_lane_borrow_status()->set_side_pass_direction(planning_msgs::msg::LaneBorrowStatus::LEFT_BORROW);
    } else if (proto.lane_borrow_status().side_pass_direction() == planning::LaneBorrowStatus::RIGHT_BORROW) {
      msg_ptr->mutable_lane_borrow_status()->set_side_pass_direction(planning_msgs::msg::LaneBorrowStatus::RIGHT_BORROW);
    }
    if (proto.lane_borrow_status().front_static_obstacle_id() != "") {
      msg_ptr->mutable_lane_borrow_status()->set_front_static_obstacle_id(
        std::stoi(proto.lane_borrow_status().front_static_obstacle_id()));
    }
  }

  if (proto.has_debug()) {
    DebugConversion(proto.debug(), (msg_ptr->mutable_debug()));
  }

  if (proto.has_latency_stats()) {
    msg_ptr->mutable_latency_stats()->set_total_time_ms(
        proto.latency_stats().total_time_ms());
    msg_ptr->mutable_latency_stats()->set_refline_info_build(
        proto.latency_stats().refline_info_build());
    for (const auto& task_stats : proto.latency_stats().task_stats()) {
      if (task_stats.name() == "pnc_map") {
        msg_ptr->mutable_latency_stats()->set_pnc_map(task_stats.time_ms());
      } else if (task_stats.name() == "LATERAL_SHIFT_DECIDER") {
        msg_ptr->mutable_latency_stats()->set_lateral_shift_decider(task_stats.time_ms());
      } else if (task_stats.name() == "PATH_BOUND_DECIDER") {
        msg_ptr->mutable_latency_stats()->set_path_bound_decider(task_stats.time_ms());
      } else if (task_stats.name() == "PATH_OPTIMIZER") {
        msg_ptr->mutable_latency_stats()->set_path_optimizer(task_stats.time_ms());
      } else if (task_stats.name() == "PATH_DECIDER") {
        msg_ptr->mutable_latency_stats()->set_path_decider(task_stats.time_ms());
      } else if (task_stats.name() == "ST_GRAPH_DECIDER") {
        msg_ptr->mutable_latency_stats()->set_st_graph_decider(task_stats.time_ms());
      } else if (task_stats.name() == "SPEED_DECIDER") {
        msg_ptr->mutable_latency_stats()->set_speed_decider(task_stats.time_ms());
      } else if (task_stats.name() == "SPEED_OPTIMIZER") {
        msg_ptr->mutable_latency_stats()->set_speed_optimizer(task_stats.time_ms());
      }
    }
  }

  if (proto.has_localize_pose()) {
    msg_ptr->mutable_localize_state()->set_x(proto.localize_pose().x());
    msg_ptr->mutable_localize_state()->set_y(proto.localize_pose().y());
    msg_ptr->mutable_localize_state()->set_theta(proto.localize_pose().theta());
  }

  if (proto.has_estop()) {
    msg_ptr->mutable_estop()->set_is_estop(proto.estop().is_estop());
    msg_ptr->mutable_estop()->set_reason(proto.estop().reason());
  } else {
    msg_ptr->mutable_estop()->set_is_estop(false);
    msg_ptr->mutable_estop()->set_reason("");
  }

  if(proto.has_vehicle_body_control()) {
    if(proto.vehicle_body_control().turn_signal() == TurnSignal::TURN_LEFT) {
      msg_ptr->set_turn_signal(1);
    } else if(proto.vehicle_body_control().turn_signal() == TurnSignal::TURN_RIGHT) {
      msg_ptr->set_turn_signal(2);
    } else {
      msg_ptr->set_turn_signal(0);
    }
    if(proto.vehicle_body_control().turn_signal() == TurnSignal::TURN_LEFT) {
      msg_ptr->set_turn_signal(1);
    } else if(proto.vehicle_body_control().turn_signal() == TurnSignal::TURN_RIGHT) {
      msg_ptr->set_turn_signal(2);
    } else {
      msg_ptr->set_turn_signal(0);
    }

    msg_ptr->set_temporary_stop_request(proto.vehicle_body_control().temporary_stop_request());

    if (proto.vehicle_body_control().epb_request() == pnc::EpbRequest::APPLY) {
      msg_ptr->set_epb_request(1);
    } else if (proto.vehicle_body_control().epb_request() == pnc::EpbRequest::RELEASE) {
      msg_ptr->set_epb_request(2);
    } else {
      msg_ptr->set_epb_request(0);
    }

    msg_ptr->set_emergency_light(proto.vehicle_body_control().emergency_light());
    msg_ptr->set_low_light(proto.vehicle_body_control().low_beam());
    msg_ptr->set_high_light(proto.vehicle_body_control().high_beam());
    msg_ptr->set_overtake_light(proto.vehicle_body_control().overtake_light());
    msg_ptr->set_front_fog_light(proto.vehicle_body_control().front_fog_light());
    
    if (proto.vehicle_body_control().wiper() == WiperType::WIPER_OFF) {
      msg_ptr->set_wiper(0);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_AUTO_OFF) {
      msg_ptr->set_wiper(1);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_OFF_MOVING) {
      msg_ptr->set_wiper(2);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_MANUAL_OFF) {
      msg_ptr->set_wiper(3);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_MANUAL_ON) {
      msg_ptr->set_wiper(4);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_MANUAL_LOW) {
      msg_ptr->set_wiper(5);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_MANUAL_HIGH) {
      msg_ptr->set_wiper(6);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_MIST_FLICK) {
      msg_ptr->set_wiper(7);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_WASH) {
      msg_ptr->set_wiper(8);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_AUTO_LOW) {
      msg_ptr->set_wiper(9);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_AUTO_HIGH) {
      msg_ptr->set_wiper(10);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_COURTESY_WIPE) {
      msg_ptr->set_wiper(11);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_AUTO_ADJUST) {
      msg_ptr->set_wiper(12);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_RESERVED) {
      msg_ptr->set_wiper(13);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_STALLED) {
      msg_ptr->set_wiper(14);
    } else if (proto.vehicle_body_control().wiper() == WiperType::WIPER_NO_DATA) {
      msg_ptr->set_wiper(15);
    } else {
      msg_ptr->set_wiper(0);
    }

    if (proto.vehicle_body_control().horn() == HornType::HORN_OFF) {
      msg_ptr->set_horn_request(0);
    } else if (proto.vehicle_body_control().horn() == HornType::HORN_ELECTRIC) {
      msg_ptr->set_horn_request(1);
    } else if (proto.vehicle_body_control().horn() == HornType::HORN_AIR) {
      msg_ptr->set_horn_request(2);
    } else if (proto.vehicle_body_control().horn() == HornType::HORN_BOTH) {
      msg_ptr->set_horn_request(3);
    } else {
      msg_ptr->set_horn_request(0);
    }
    //TODO(liuzhenhuan):need fill for collision_risk
    msg_ptr->set_collision_risk(false);
  }

  if (proto.has_parking_space()) {
    msg_ptr->mutable_parking_space()->set_id(proto.parking_space().id());
    common_msgs::msg::Point3D* point_msg;
    for (const auto& point_proto : proto.parking_space().polygon()) {
      point_msg = msg_ptr->mutable_parking_space()->add_polygon();
      Point3DConversion(point_proto, point_msg);
      //msg_ptr->parking_space.polygon.emplace_back(point_msg);
    }
  }

  if (proto.has_stitcher_info()) {
    if (proto.stitcher_info().has_stitcher_point()) {
      TrajectoryPointConversion(
        proto.stitcher_info().stitcher_point(),
        msg_ptr->mutable_stitcher_info()->mutable_stitcher_point());
    }
    if (proto.stitcher_info().has_index()) {
      msg_ptr->mutable_stitcher_info()->set_index(proto.stitcher_info().index());
    }
    if (proto.stitcher_info().has_velocity()) {
      Point2DConversion(
        proto.stitcher_info().velocity(),
        msg_ptr->mutable_stitcher_info()->mutable_velocity());
    }
    if (proto.stitcher_info().has_acceleration()) {
      Point2DConversion(
        proto.stitcher_info().acceleration(),
        msg_ptr->mutable_stitcher_info()->mutable_acceleration());
    }
    if (proto.stitcher_info().has_angular_velocity()) {
      Point2DConversion(
        proto.stitcher_info().angular_velocity(),
        msg_ptr->mutable_stitcher_info()->mutable_angular_velocity());
    }
    if (proto.stitcher_info().has_angular_acceleration()) {
      Point2DConversion(
        proto.stitcher_info().angular_acceleration(),
        msg_ptr->mutable_stitcher_info()->mutable_angular_acceleration());
    }
    if (proto.stitcher_info().has_throttle()) {
      msg_ptr->mutable_stitcher_info()->set_throttle(proto.stitcher_info().throttle());
    }
    if (proto.stitcher_info().has_brake()) {
      msg_ptr->mutable_stitcher_info()->set_brake(proto.stitcher_info().brake());
    }
  }

  msg_ptr->clear_path_point();
  for (const auto& pt : proto.path_point()) {
    auto pt_temp = msg_ptr->add_path_point();
    PathPointConversion(pt, pt_temp);
  }
  
  if (proto.has_follow_vehicle_id()) {
    msg_ptr->set_follow_vehicle_id(proto.follow_vehicle_id());
  } else {
    msg_ptr->set_follow_vehicle_id(std::to_string(-1));
  }

  msg_ptr->set_min_stop_distance(proto.min_stop_distance());
  msg_ptr->set_vehicle_weight_learn_request(proto.vehicle_weight_learn_request());
  msg_ptr->set_brake_prefill_req(proto.brake_prefill_req());
  msg_ptr->set_brake_prefill_reason(proto.brake_prefill_reason());
  if (proto.gear_request() == pnc::GearPosition::GEAR_UNKNOWN) {
    msg_ptr->set_gear_request(planning_msgs::msg::Planning::GEAR_UNKNOWN);
  } else if (proto.gear_request() == pnc::GearPosition::GEAR_P) {
    msg_ptr->set_gear_request(planning_msgs::msg::Planning::GEAR_P);
  } else if (proto.gear_request() == pnc::GearPosition::GEAR_R) {
    msg_ptr->set_gear_request(planning_msgs::msg::Planning::GEAR_R);
  } else if (proto.gear_request() == pnc::GearPosition::GEAR_N) {
    msg_ptr->set_gear_request(planning_msgs::msg::Planning::GEAR_N);
  } else if (proto.gear_request() == pnc::GearPosition::GEAR_D) {
    msg_ptr->set_gear_request(planning_msgs::msg::Planning::GEAR_D);
  }

  // 两边枚举值一一对应，直接转
  using LonAction = planning_msgs::msg::DcpAction::EudmLonAction;
  using LatAction = planning_msgs::msg::DcpAction::EudmLatAction;
  msg_ptr->clear_candidate_trajectory();
  for (const auto& candidate : proto.candidate_trajectory()) {
    auto* candidate_msg = msg_ptr->add_candidate_trajectory();
    for (const auto& pt : candidate.trajectory_point()) {
      TrajectoryPointConversion(pt, candidate_msg->add_trajectory_point());
    }
    const auto& seq = candidate.action_sequence();
    auto* seq_msg = candidate_msg->mutable_action_sequence();
    seq_msg->set_target_lane_id(seq.target_lane_id());
    seq_msg->set_main_lon_action(static_cast<LonAction>(seq.main_lon_action()));
    seq_msg->set_main_lat_action(static_cast<LatAction>(seq.main_lat_action()));
    for (const auto& act : seq.dcp_actions()) {
      auto* act_msg = seq_msg->add_dcp_actions();
      act_msg->set_lon_action(static_cast<LonAction>(act.lon_action()));
      act_msg->set_lat_action(static_cast<LatAction>(act.lat_action()));
      act_msg->set_during_time(act.during_time());
    }
    candidate_msg->set_cost(candidate.cost());
  }
}

// msg to proto
void PlanningConversion(const std::shared_ptr<planning_msgs::msg::Planning>& msg_ptr,
                        planning::ADCTrajectory* const proto) {
  HeaderConversion(msg_ptr->common_header(), proto->mutable_header());

  proto->set_total_path_length(msg_ptr->total_path_length());
  proto->set_total_path_time(msg_ptr->total_path_time());
  proto->mutable_estop()->set_is_estop(msg_ptr->estop().is_estop());
  proto->mutable_estop()->set_reason(msg_ptr->estop().reason());
  proto->set_is_replan(msg_ptr->is_replan());
  proto->set_replan_reason(msg_ptr->replan_reason());
  proto->set_min_stop_distance(msg_ptr->min_stop_distance());
  proto->set_pull_over_hold_req(msg_ptr->pull_over_hold_req());
  proto->set_hnp_exit_req(msg_ptr->hnp_exit_req());
  proto->set_reach_destination_stop(msg_ptr->reach_destination_stop());

  pnc::TrajectoryPoint point_temp;
  std::vector<pnc::TrajectoryPoint> point_temp_vec;
  for (const auto& trajectory_point : msg_ptr->trajectory_point()) {
    TrajectoryPointConversion(trajectory_point, &point_temp);
    point_temp_vec.emplace_back(point_temp);
  }
  proto->mutable_trajectory_point()->CopyFrom(
      {point_temp_vec.begin(), point_temp_vec.end()});

  if (msg_ptr->trajectory_type() == planning_msgs::msg::Planning::NORMAL) {
    proto->set_trajectory_type(planning::ADCTrajectory::NORMAL);
  } else if (msg_ptr->trajectory_type() ==
             planning_msgs::msg::Planning::PATH_FALLBACK) {
    proto->set_trajectory_type(planning::ADCTrajectory::PATH_FALLBACK);
  } else if (msg_ptr->trajectory_type() ==
             planning::ADCTrajectory::SPEED_FALLBACK) {
    proto->set_trajectory_type(planning::ADCTrajectory::SPEED_FALLBACK);
  } else if (msg_ptr->trajectory_type() ==
             planning_msgs::msg::Planning::TRAJECTORY_FALLBACK) {
    proto->set_trajectory_type(planning::ADCTrajectory::TRAJECTORY_FALLBACK);
  }

  proto->set_lane_id(msg_ptr->lane_id());
  proto->set_target_lane_id(msg_ptr->target_lane_id());

  if (msg_ptr->scenario_type() == planning_msgs::msg::Planning::LANE_FOLLOW) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::LANE_FOLLOW);
  } else if (msg_ptr->scenario_type() ==
             planning_msgs::msg::Planning::EMERGENCY_STOP) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::EMERGENCY_STOP);
  } else if (msg_ptr->scenario_type() ==
             planning_msgs::msg::Planning::EMERGENCY_PULL_OVER) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::EMERGENCY_PULL_OVER);
  } else if (msg_ptr->scenario_type() == planning_msgs::msg::Planning::RAMP) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::RAMP);
  } else if (msg_ptr->scenario_type() == planning_msgs::msg::Planning::PLATOON) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::PLATOON);
  } else if (msg_ptr->scenario_type() == planning_msgs::msg::Planning::VEHICLE_FOLLOW) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::VEHICLE_FOLLOW);
  } else if (msg_ptr->scenario_type() ==
             planning_msgs::msg::Planning::PLATOON_TOLL_GATE) {
    proto->mutable_scenario_status()->set_scenario_type(
        ScenarioType::PLATOON_TOLL_GATE);
  }

  if (msg_ptr->stage_type() == planning_msgs::msg::Planning::NO_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(StageType::NO_STAGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::LANE_FOLLOW_DEFAULT_STAGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::RAMP_DEFAULT_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::RAMP_DEFAULT_STAGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_STOP_RECENTER) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_STOP_RECENTER);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_STOP_APPROACH) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_STOP_APPROACH);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_STOP_STANDBY) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_STOP_STANDBY);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_LANE_CHANGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_SLOW_DOWN) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_APPROACH) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_PULL_OVER_APPROACH);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_STANDBY) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::EMERGENCY_PULL_OVER_STANDBY);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::PLATOON_FOLLOW_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::PLATOON_FOLLOW_STAGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::PLATOON_AUTONOMOUS_FOLLOW_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
  } else if (msg_ptr->stage_type() ==
             planning_msgs::msg::Planning::VEHICLE_FOLLOW_STAGE) {
    proto->mutable_scenario_status()->set_stage_type(
        StageType::VEHICLE_FOLLOW_STAGE);
  }

  if (msg_ptr->ipts_function_mode() ==
      planning_msgs::msg::Planning::IPTS_NULL_MODE) {
    proto->set_ipts_function_mode(planning::IptsFunctionMode::IPTS_NULL_MODE);
  } else if (msg_ptr->ipts_function_mode() ==
             planning_msgs::msg::Planning::IPTS_LANE_CRUISE_MODE) {
    proto->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_LANE_CRUISE_MODE);
  } else if (msg_ptr->ipts_function_mode() ==
             planning_msgs::msg::Planning::IPTS_PLATOON_FOLLOW_MODE) {
    proto->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_PLATOON_FOLLOW_MODE);
  } else if (msg_ptr->ipts_function_mode() ==
             planning_msgs::msg::Planning::IPTS_VEHICLE_FOLLOW_MODE) {
    proto->set_ipts_function_mode(
        planning::IptsFunctionMode::IPTS_VEHICLE_FOLLOW_MODE);
  } else if (msg_ptr->ipts_function_mode() ==
             planning_msgs::msg::Planning::IPTS_MRC_MODE) {
    proto->set_ipts_function_mode(planning::IptsFunctionMode::IPTS_MRC_MODE);
  }

  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_time_headway(msg_ptr->join_platoon_status().time_headway());
  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_has_blocking_obstacles(
          msg_ptr->join_platoon_status().has_blocking_obstacles());
  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_front_bumper_distance(
          msg_ptr->join_platoon_status().front_bumper_distance());
  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_heading_difference(msg_ptr->join_platoon_status().heading_difference());
  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_speed_difference(msg_ptr->join_platoon_status().speed_difference());
  proto->mutable_platooning_status()
      ->mutable_join_platoon_status()
      ->set_distance_to_leader(msg_ptr->join_platoon_status().distance_to_leader());

  switch (msg_ptr->turn_signal()) {
    case 1:
      proto->mutable_vehicle_body_control()->set_turn_signal(TurnSignal::TURN_LEFT);
      break;
    case 2:
      proto->mutable_vehicle_body_control()->set_turn_signal(TurnSignal::TURN_RIGHT);
      break;
    default:
      proto->mutable_vehicle_body_control()->set_turn_signal(TurnSignal::TURN_NONE);
      break;
  }

  proto->set_error_code(static_cast<uint64_t>(msg_ptr->error_code()));

  proto->set_target_speed(msg_ptr->target_speed());

  if (msg_ptr->lane_change_status().status() ==
      planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW) {
    proto->mutable_lane_change_status()->set_status(
        planning::LaneChangeStatus::LANE_FOLLOW);
  } else if (msg_ptr->lane_change_status().status() ==
             planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE) {
    proto->mutable_lane_change_status()->set_status(
        planning::LaneChangeStatus::LANE_CHANGE_PREPARE);
  } else if (msg_ptr->lane_change_status().status() ==
                 planning_msgs::msg::LaneChangeStatus::LANE_CHANGE) {
    proto->mutable_lane_change_status()->set_status(
        planning::LaneChangeStatus::LANE_CHANGE);
  } else {
  }
  std::string path_id = std::to_string(msg_ptr->lane_change_status().path_id());
  proto->mutable_lane_change_status()->set_path_id(path_id);

  proto->mutable_lane_change_status()->set_timestamp(
      msg_ptr->lane_change_status().timestamp());

  switch (msg_ptr->lane_change_status().turn_signal()) {
    case 1:
      proto->mutable_lane_change_status()->set_turn_signal(
          TurnSignal::TURN_LEFT);
      break;
    case 2:
      proto->mutable_lane_change_status()->set_turn_signal(
          TurnSignal::TURN_RIGHT);
      break;
    default:
      proto->mutable_lane_change_status()->set_turn_signal(
          TurnSignal::TURN_NONE);
      break;
  }

  auto* localize_pose = proto->mutable_localize_pose();
  localize_pose->set_x(msg_ptr->localize_state().x());
  localize_pose->set_y(msg_ptr->localize_state().y());
  localize_pose->set_theta(msg_ptr->localize_state().theta());

  proto->mutable_latency_stats()->set_total_time_ms(
      msg_ptr->latency_stats().total_time_ms());
  proto->mutable_latency_stats()->set_refline_info_build(
      msg_ptr->latency_stats().refline_info_build());
  // if (proto.has_debug()) {
  //   DebugConversion(proto.debug(), &(msg_ptr->debug));
  // }
  proto->mutable_estop()->set_is_estop(msg_ptr->estop().is_estop());
  proto->mutable_estop()->set_reason(msg_ptr->estop().reason());

  //vehicle_body_control
  proto->mutable_vehicle_body_control()->set_temporary_stop_request(msg_ptr->temporary_stop_request());

  switch (msg_ptr->epb_request()) {
    case 1:
      proto->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::APPLY);
      break;
    case 2:
      proto->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::RELEASE);
      break;
    default:
      proto->mutable_vehicle_body_control()->set_epb_request(
          pnc::EpbRequest::INVALID);
      break;
  }

  proto->mutable_vehicle_body_control()->set_emergency_light(msg_ptr->emergency_light());
  proto->mutable_vehicle_body_control()->set_low_beam(msg_ptr->low_light());
  proto->mutable_vehicle_body_control()->set_high_beam(msg_ptr->high_light());
  proto->mutable_vehicle_body_control()->set_overtake_light(msg_ptr->overtake_light());
  proto->mutable_vehicle_body_control()->set_front_fog_light(msg_ptr->front_fog_light());

  switch (msg_ptr->wiper()) {
    case 0:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_OFF);
      break;
    case 1:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_AUTO_OFF);
      break;
    case 2:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_OFF_MOVING);
      break;
    case 3:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_MANUAL_OFF);
      break;
    case 4:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_MANUAL_ON);
      break;
    case 5:   
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_MANUAL_LOW);
      break;
    case 6:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_MANUAL_HIGH);
      break;
    case 7:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_MIST_FLICK);
      break;
    case 8:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_WASH);
      break;
    case 9:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_AUTO_LOW);
      break;
    case 10:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_AUTO_HIGH);
      break;
    case 11:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_COURTESY_WIPE);
      break;
    case 12:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_AUTO_ADJUST);
      break;
    case 13:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_RESERVED);
      break;
    case 14:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_STALLED);
      break;
    case 15:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_NO_DATA);
      break;
    default:
      proto->mutable_vehicle_body_control()->set_wiper(WiperType::WIPER_NO_DATA);
      break;
  }

  switch (msg_ptr->horn_request()) {
    case 0:
      proto->mutable_vehicle_body_control()->set_horn(HornType::HORN_OFF);
      break;
    case 1:
      proto->mutable_vehicle_body_control()->set_horn(HornType::HORN_ELECTRIC);
      break;
    case 2:
      proto->mutable_vehicle_body_control()->set_horn(HornType::HORN_AIR);
      break;
    case 3:
      proto->mutable_vehicle_body_control()->set_horn(HornType::HORN_BOTH);
      break;
    default:
      proto->mutable_vehicle_body_control()->set_horn(HornType::HORN_OFF);
      break;
  }

  proto->set_follow_vehicle_id(msg_ptr->follow_vehicle_id());
  proto->set_min_stop_distance(msg_ptr->min_stop_distance());
  proto->set_vehicle_weight_learn_request(msg_ptr->vehicle_weight_learn_request());
  proto->set_brake_prefill_req(msg_ptr->brake_prefill_req());
  proto->set_brake_prefill_reason(msg_ptr->brake_prefill_reason());

  if (msg_ptr->gear_request() == planning_msgs::msg::Planning::GEAR_UNKNOWN) {
    proto->set_gear_request(pnc::GearPosition::GEAR_UNKNOWN);
  } else if (msg_ptr->gear_request() == planning_msgs::msg::Planning::GEAR_P) {
    proto->set_gear_request(pnc::GearPosition::GEAR_P);
  } else if (msg_ptr->gear_request() == planning_msgs::msg::Planning::GEAR_R) {
    proto->set_gear_request(pnc::GearPosition::GEAR_R);
  } else if (msg_ptr->gear_request() == planning_msgs::msg::Planning::GEAR_N) {
    proto->set_gear_request(pnc::GearPosition::GEAR_N);
  } else if (msg_ptr->gear_request() == planning_msgs::msg::Planning::GEAR_D) {
    proto->set_gear_request(pnc::GearPosition::GEAR_D);
  }
}

}  // namespace pnc
}  // namespace deepway
