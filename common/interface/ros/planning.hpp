/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_PLANNING_H_
#define COMMON_INTERFACE_ROS_PLANNING_H_

#include "common/interface/ros/common.hpp"
#include "planning.pb.h"
#include "planning_msgs/msg/planning.hpp"

namespace deepway {
namespace pnc {

void PlanningConversion(const deepway::planning::ADCTrajectory& proto,
                        planning_msgs::msg::Planning* const msg_ptr) {
  HeaderConversion(proto.header(), &msg_ptr->header);
  msg_ptr->total_path_length = proto.total_path_length();
  msg_ptr->total_path_time = proto.total_path_time();
  msg_ptr->estop.is_estop = proto.estop().is_estop();
  msg_ptr->estop.reason = proto.estop().reason();
  msg_ptr->is_replan = proto.is_replan();
  msg_ptr->replan_reason = proto.replan_reason();

  common_msgs::msg::TrajectoryPoint point_temp;
  for (const auto& trajectory_point : proto.trajectory_point()) {
    TrajectoryPointConversion(trajectory_point, &point_temp);
    msg_ptr->trajectory_point.emplace_back(point_temp);
  }

  if (proto.trajectory_type() == deepway::planning::ADCTrajectory::NORMAL) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::NORMAL;
  } else if (proto.trajectory_type() ==
             deepway::planning::ADCTrajectory::PATH_FALLBACK) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::PATH_FALLBACK;
  } else if (proto.trajectory_type() ==
             deepway::planning::ADCTrajectory::SPEED_FALLBACK) {
    msg_ptr->trajectory_type = planning_msgs::msg::Planning::SPEED_FALLBACK;
  } else if (proto.trajectory_type() ==
             deepway::planning::ADCTrajectory::TRAJECTORY_FALLBACK) {
    msg_ptr->trajectory_type =
        planning_msgs::msg::Planning::TRAJECTORY_FALLBACK;
  }

  msg_ptr->lane_id = proto.lane_id();
  msg_ptr->target_lane_id = proto.target_lane_id();

  planning_msgs::msg::TaskStatus task_status_temp;
  for (const auto& task_status : proto.task_status()) {
    task_status_temp.name = task_status.name();
    task_status_temp.cost_time_ms = task_status.cost_time_ms();
    msg_ptr->task_status.emplace_back(task_status_temp);
  }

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

  msg_ptr->lateral_shift_obstacle.id = proto.lateral_shift_obstacle().id();
  msg_ptr->lateral_shift_obstacle.direction =
      static_cast<uint8_t>(proto.lateral_shift_obstacle().direction());
  msg_ptr->lateral_shift_obstacle.distance =
      proto.lateral_shift_obstacle().distance();
  msg_ptr->turn_signal = proto.turn_signal();
  msg_ptr->error_code = static_cast<uint16_t>(proto.error_code());
}

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_PLANNING_H_