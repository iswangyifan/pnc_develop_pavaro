/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACE_ROS_CONTROL_NODE_H_
#define CONTROL_INTERFACE_ROS_CONTROL_NODE_H_

#include <string>

#include "control/control.h"
#include "rclcpp/rclcpp.hpp"
// ros msgs
#include "std_msgs/msg/string.hpp"

class ControlNode : public rclcpp::Node {
 public:
  ControlNode(const std::string name);
  void LoadYamlConfig();
  bool Init();
  int Run();

 private:
  void GetTrajectory(const std_msgs::msg::String::SharedPtr trajectory_reader_);
  void GetLocalization(
      const std_msgs::msg::String::SharedPtr localization_reader_);
  void GetChassis(const std_msgs::msg::String::SharedPtr chassis_reader_);
  void GetPad(const std_msgs::msg::String::SharedPtr pad_reader_);

 private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trajectory_reader_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_reader_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr chassis_reader_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pad_reader_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_writer_;

  deepway::control::Control control_;
  deepway::control::LocalView local_view_;
  deepway::control::ControlCommand control_command_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  uint32_t num_ = 0;
  // for debug
  deepway::planning::ADCTrajectory trajectory_;
  deepway::pnc::Localization localization_;
  deepway::pnc::Chassis chassis_;
};

#endif  // CONTROL_INTERFACE_ROS_CONTROL_NODE_H_