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

  int i = 0;
  for (const auto& trajectory_point : proto.trajectory_point()) {
    TrajectoryPointConversion(trajectory_point,
                              &msg_ptr->trajectory_point[i++]);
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

  i = 0;
  for (const auto& task_status : proto.task_status()) {
    msg_ptr->task_status[i].name = task_status.name();
    msg_ptr->task_status[i++].cost_time_ms = task_status.cost_time_ms();
  }

  if (proto.scenario_status().scenario_type() == deepway::pnc::LANE_FOLLOW) {
    msg_ptr->scenario_type = planning_msgs::msg::Planning::LANE_FOLLOW;
  } else if (proto.scenario_status().scenario_type() ==
             deepway::pnc::CONTROL_LANE_FOLLOW) {
  } else if (proto.scenario_status().scenario_type() ==
             deepway::pnc::CONTROL_ALIGN) {
  }

  if (proto.scenario_status().stage_type() == deepway::pnc::NO_STAGE) {
    msg_ptr->stage_type = planning_msgs::msg::Planning::NO_STAGE;
  } else if (proto.scenario_status().stage_type() ==
             deepway::pnc::LANE_FOLLOW_DEFAULT_STAGE) {
    msg_ptr->stage_type =
        planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE;
  }

  msg_ptr->stage_type =
      static_cast<int8_t>(proto.scenario_status().stage_type());

  i = 0;
  for (const auto& obstacle : proto.object_decision()) {
    // TODO:skip the id conversion from proto and wait for assurance about it
    // later.
    msg_ptr->obstalce_decision[i].id = 0;
    if (obstacle.decision().has_ignore()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::IGNORE;
    } else if (obstacle.decision().has_stop()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::STOP;
    } else if (obstacle.decision().has_follow()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::FOLLOW;
    } else if (obstacle.decision().has_yield()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::YIELD;
    } else if (obstacle.decision().has_overtake()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::OVERTAKE;
    } else if (obstacle.decision().has_nudge()) {
      msg_ptr->obstalce_decision[i++].decision =
          planning_msgs::msg::ObstacleDecision::NUDGE;
    }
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