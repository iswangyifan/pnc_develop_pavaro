/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
#define PLANNING_INTERFACE_ROS_PLANNING_NODE_H_

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "planning/planning.h"
#include "planning/common/local_view.h"
// ros msgs
#include "std_msgs/msg/string.hpp"


class PlanningNode : public rclcpp::Node {
 public:
  PlanningNode(const std::string& name);
  ~PlanningNode() = default;

 private:
  void topic1_callback(const std_msgs::msg::String::SharedPtr topic1);
  void LoadYamlConfig();
  int Run();

 private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_topic1_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  deepway::planning::Planning planning_;
  deepway::planning::LocalView local_view_;
  deepway::planning::ADCTrajectory ptr_trajectory_pb_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
};

#endif // PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
