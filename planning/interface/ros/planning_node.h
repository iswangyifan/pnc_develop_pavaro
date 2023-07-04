/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
#define PLANNING_INTERFACE_ROS_PLANNING_NODE_H_

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "planning/planning.h"
#include "planning/common/local_view.h"
// ros interface msgs
#include "planning_msgs/msg/planning.hpp"
#include "perception_msgs/msg/prediction_obstacles.hpp"
#include "perception_msgs/msg/trailer_detection.hpp"
#include "localization_msgs/msg/localization.hpp"
#include "chassis_msgs/msg/chassis.hpp"
#include "pad_msgs/msg/pad.hpp"

class PlanningNode : public rclcpp::Node {
 public:
  PlanningNode(const std::string& name);
  ~PlanningNode() = default;

 private:
  void LoadYamlConfig();
  int Run();
  void InitLocalView();

 private:
  void prediction_callback(
      const perception_msgs::msg::PredictionObstacles::SharedPtr msg);
  void trailer_detection_callback(
      const perception_msgs::msg::TrailerDetection::SharedPtr msg);
  void localization_callback(
      const localization_msgs::msg::Localization::SharedPtr msg);
  void chassis_callback(
      const chassis_msgs::msg::Chassis::SharedPtr msg);
  void pad_callback(const pad_msgs::msg::Pad::SharedPtr msg);

 private:
  // Subscription
  rclcpp::Subscription<perception_msgs::msg::PredictionObstacles>::SharedPtr 
      sub_prediciton_;
  rclcpp::Subscription<perception_msgs::msg::TrailerDetection>::SharedPtr 
      sub_trailer_detection_;
  rclcpp::Subscription<localization_msgs::msg::Localization>::SharedPtr 
      sub_localization_;
  rclcpp::Subscription<chassis_msgs::msg::Chassis>::SharedPtr sub_chassis_;
  rclcpp::Subscription<pad_msgs::msg::Pad>::SharedPtr sub_pad_;
  
  // Publisher
  rclcpp::Publisher<planning_msgs::msg::Planning>::SharedPtr pub_planning_;

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;

  deepway::planning::Planning planning_;
  deepway::planning::LocalView local_view_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
};

#endif // PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
