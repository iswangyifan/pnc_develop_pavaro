/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACE_ROS_CONTROL_NODE_H_
#define CONTROL_INTERFACE_ROS_CONTROL_NODE_H_

#include <atomic>
#include <string>

#include "control.h"
#include "interface/ros/trajectory_generator.h"
#include "rclcpp/rclcpp.hpp"

// ros msgs
#include "chassis_msgs/msg/chassis_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "control_msgs/msg/control.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_em_msgs/msg/trailer_detection.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class ControlNode : public rclcpp::Node {
 public:
  ControlNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  void DeclareParameter();
  void LoadYamlConfig();
  void ResetFilePath();
  bool Init();
  void Run();

 private:
  void GetTrajectory(const planning_msgs::msg::Planning::SharedPtr msg);
  void GetLocalization(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);
  // trailer angle info
//   void GetTrailerDetectionInfo(
//       const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);

  // chassis info
  void GetChassisInfo(const chassis_msgs::msg::ChassisInfo::SharedPtr msg);
  void GetVehicleBodyInfo(
      const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg);

  void ControlTrajectoriesVisualization(
      const deepway::control::ControlCommand& control_command);
  void PlanningTrajectoriesVisualization(
      const deepway::control::LocalView& local_view);

  void CreateReaders();

 private:
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      trajectory_reader_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_reader_;
  rclcpp::Subscription<chassis_msgs::msg::ChassisInfo>::SharedPtr
      chassis_reader_;
  rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      vehicle_body_reader_;
//   rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr
//       trailer_angle_reader_;

  // marker for predicted trajectory debug
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_writer_;

  rclcpp::Publisher<control_msgs::msg::Control>::SharedPtr control_writer_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  deepway::control::Control control_;
  deepway::control::LocalView local_view_;
  //   deepway::control::ControlCommand control_command_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  std::string scenario_lane_follow_config_file_;
  std::string truck_config_file_;
  std::string log_dir_;

  uint32_t num_ = 0;

  std::shared_ptr<deepway::planning::ADCTrajectory> trajectory_ptr_;
  std::shared_ptr<deepway::pnc::Localization> localization_;
  std::shared_ptr<deepway::pnc::ChassisInfo> chassis_info_;

  visualization_msgs::msg::MarkerArray marker_array_;

  bool fist_time_cal_ = true;
  double data_recorder_time_ = 0.0;
  double control_node_start_time_ = 0.0;
  double pre_data_recorder_time_ = 0.0;
  double control_node_cost_time_ = 0.0;

  // for control test
  deepway::control::TrajectoryGenerator trajectory_generator_;
};

#endif  // CONTROL_INTERFACE_ROS_CONTROL_NODE_H_