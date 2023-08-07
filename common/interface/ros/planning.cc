/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"
namespace deepway {
namespace pnc {

void PlanningConversion(
    const planning::ADCTrajectory& proto,
    planning_msgs::msg::Planning* const msg_ptr) {
  HeaderConversion(proto.header(), &msg_ptr->header);
  msg_ptr->total_path_length = proto.total_path_length();
  msg_ptr->total_path_time = proto.total_path_time();
  msg_ptr->estop.is_estop = proto.estop().is_estop();
  msg_ptr->estop.reason = proto.estop().reason();
  msg_ptr->is_replan = proto.is_replan();
  msg_ptr->replan_reason = proto.replan_reason();

  common_msgs::msg::TrajectoryPoint point_temp;
  msg_ptr->trajectory_point.clear();
  for (const auto& trajectory_point : proto.trajectory_point()) {
    TrajectoryPointConversion(trajectory_point, &point_temp);
    msg_ptr->trajectory_point.emplace_back(point_temp);
  }

  if (proto.trajectory_type() == planning::ADCTrajectory::NORMAL) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::NORMAL;
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::PATH_FALLBACK) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::PATH_FALLBACK;
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::SPEED_FALLBACK) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::SPEED_FALLBACK;
  } else if (proto.trajectory_type() ==
             planning::ADCTrajectory::TRAJECTORY_FALLBACK) {
    msg_ptr->trajectory_type =
        planning_msgs::msg::Planning::TRAJECTORY_FALLBACK;
  }

  msg_ptr->lane_id = proto.lane_id();
  msg_ptr->target_lane_id = proto.target_lane_id();

  if (proto.scenario_status().scenario_type() == ScenarioType::LANE_FOLLOW) {
    msg_ptr->scenario_type = planning_msgs::msg::Planning::LANE_FOLLOW;
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::CONTROL_LANE_FOLLOW) {
  } else if (proto.scenario_status().scenario_type() ==
             ScenarioType::CONTROL_ALIGN) {
  }

  if (proto.scenario_status().stage_type() == StageType::NO_STAGE) {
    msg_ptr->stage_type = planning_msgs::msg::Planning::NO_STAGE;
  } else if (proto.scenario_status().stage_type() ==
             StageType::LANE_FOLLOW_DEFAULT_STAGE) {
    msg_ptr->stage_type =
        planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE;
  }

  planning_msgs::msg::ObstacleDecision obstacle_decision_temp;
  msg_ptr->obstalce_decision.clear();
  for (const auto& obstacle : proto.object_decision()) {
    // TODO:skip the id conversion from proto and wait for assurance about it
    // later.
    obstacle_decision_temp.id = 0;
    if (obstacle.decision().has_ignore()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::IGNORE;
    } else if (obstacle.decision().has_stop()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::STOP;
    } else if (obstacle.decision().has_follow()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::FOLLOW;
    } else if (obstacle.decision().has_yield()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::YIELD;
    } else if (obstacle.decision().has_overtake()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::OVERTAKE;
    } else if (obstacle.decision().has_nudge()) {
      obstacle_decision_temp.decision =
          planning_msgs::msg::ObstacleDecision::NUDGE;
    }
    msg_ptr->obstalce_decision.emplace_back(obstacle_decision_temp);
  }

  msg_ptr->lateral_shift_obstacle.id = proto.lateral_shift_status().obstacle_id();
  msg_ptr->lateral_shift_obstacle.direction =
      static_cast<uint8_t>(proto.lateral_shift_status().type());
  msg_ptr->lateral_shift_obstacle.distance =
      proto.lateral_shift_status().distance_m();
  msg_ptr->turn_signal = proto.turn_signal();
  msg_ptr->error_code = static_cast<uint16_t>(proto.error_code());

  msg_ptr->target_speed = proto.target_speed();

  if (proto.has_lane_change_status()) {
    if (proto.lane_change_status().status() ==
        planning::LaneChangeStatus::LANE_FOLLOW) {
      ADEBUG << "lane_follow_status in";
      ADEBUG << "LaneChangeStatus = " << static_cast<int>(planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW);
      msg_ptr->lane_change_status.status =
          planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW;
    } else if (proto.lane_change_status().status() ==
               planning::LaneChangeStatus::LANE_CHANGE_PREPARE) {
      msg_ptr->lane_change_status.status =
          planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE;
    } else if (proto.lane_change_status().status() ==
               planning::LaneChangeStatus::LANE_CHANGE) {
      msg_ptr->lane_change_status.status =
          planning_msgs::msg::LaneChangeStatus::LANE_CHANGE;
    } else {
    }
    msg_ptr->lane_change_status.path_id = 
        std::stoi(proto.lane_change_status().path_id());
    msg_ptr->lane_change_status.timestamp = 
        proto.lane_change_status().timestamp();
    msg_ptr->lane_change_status.turn_signal = 
        static_cast<uint8_t>(proto.lane_change_status().turn_signal());
  } else {
  }

  if (proto.has_debug()) {
    DebugConversion(proto.debug(), &(msg_ptr->debug));
  }

  if (proto.has_latency_stats()) {
    msg_ptr->latency_stats.total_time_ms = proto.latency_stats().total_time_ms();
    for (const auto& task_stats : proto.latency_stats().task_stats()) {
      if (task_stats.name() == "pnc_map") {
        msg_ptr->latency_stats.pnc_map = task_stats.time_ms();
      } else if (task_stats.name() == "LATERAL_SHIFT_DECIDER") {
        msg_ptr->latency_stats.lateral_shift_decider = task_stats.time_ms();
      } else if (task_stats.name() == "PATH_BOUND_DECIDER") {
        msg_ptr->latency_stats.path_bound_decider = task_stats.time_ms();
      } else if (task_stats.name() == "PATH_OPTIMIZER") {
        msg_ptr->latency_stats.path_optimizer = task_stats.time_ms();
      } else if (task_stats.name() == "PATH_DECIDER") {
        msg_ptr->latency_stats.path_decider = task_stats.time_ms();
      } else if (task_stats.name() == "ST_GRAPH_DECIDER") {
        msg_ptr->latency_stats.st_graph_decider = task_stats.time_ms();
      } else if (task_stats.name() == "SPEED_DECIDER") {
        msg_ptr->latency_stats.speed_decider = task_stats.time_ms();
      } else if (task_stats.name() == "SPEED_OPTIMIZER") {
        msg_ptr->latency_stats.speed_optimizer = task_stats.time_ms();
      }
    }
  }

}

}  // namespace pnc
}  // namespace deepway
