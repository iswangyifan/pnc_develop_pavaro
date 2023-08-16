/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACE_ROS_CONTROL_NODE_H_
#define CONTROL_INTERFACE_ROS_CONTROL_NODE_H_

#include <atomic>
#include <string>

#include "control/control.h"
#include "control/interface/ros/trajectory_generator.h"
#include "rclcpp/rclcpp.hpp"
// ros msgs
#include "chassis_msgs/msg/brake_info.hpp"
#include "chassis_msgs/msg/gear_box_info.hpp"
#include "chassis_msgs/msg/steer_info.hpp"
#include "chassis_msgs/msg/throttle_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "chassis_msgs/msg/vehicle_speed_info.hpp"
#include "chassis_msgs/msg/wheel_speed_info.hpp"
#include "control_msgs/msg/control.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_msgs/msg/trailer_detection.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class ControlNode : public rclcpp::Node {
 public:
  ControlNode(const std::string name);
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
  void GetTrailerDetectionInfo(
      const perception_msgs::msg::TrailerDetection::SharedPtr msg);

  // chassis info
  void GetBrakeInfo(const chassis_msgs::msg::BrakeInfo::SharedPtr msg);
  void GetGearBoxInfo(const chassis_msgs::msg::GearBoxInfo::SharedPtr msg);
  void GetThrottleInfo(const chassis_msgs::msg::ThrottleInfo::SharedPtr msg);
  void GetSteerInfo(const chassis_msgs::msg::SteerInfo::SharedPtr msg);
  void GetVehicleSpeedInfo(
      const chassis_msgs::msg::VehicleSpeedInfo::SharedPtr msg);
  void GetWheelSpeedInfo(
      const chassis_msgs::msg::WheelSpeedInfo::SharedPtr msg);
  void GetVehicleBodyInfo(
      const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg);

  void GetPad(const std_msgs::msg::String::SharedPtr msg);

  void ControlTrajectoriesVisualization(
      const deepway::control::ControlCommand& control_command_);
  void PlanningTrajectoriesVisualization(
      const deepway::control::LocalView& local_view);

  void Loop();
  void CreateReaders();
  void ControlVisualization(deepway::control::ControlCommand* const  control_command);

 private:
  rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
      trajectory_reader_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      localization_reader_;
  rclcpp::Subscription<chassis_msgs::msg::BrakeInfo>::SharedPtr brake_reader_;
  rclcpp::Subscription<chassis_msgs::msg::GearBoxInfo>::SharedPtr
      gear_box_reader_;
  rclcpp::Subscription<chassis_msgs::msg::ThrottleInfo>::SharedPtr
      throttle_reader_;
  rclcpp::Subscription<chassis_msgs::msg::SteerInfo>::SharedPtr steer_reader_;
  rclcpp::Subscription<chassis_msgs::msg::VehicleSpeedInfo>::SharedPtr
      vehicle_speed_reader_;
  rclcpp::Subscription<chassis_msgs::msg::WheelSpeedInfo>::SharedPtr
      wheel_speed_reader_;
  rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      vehicle_body_reader_;
  rclcpp::Subscription<perception_msgs::msg::TrailerDetection>::SharedPtr
      trailer_angle_reader_;

  rclcpp::CallbackGroup::SharedPtr callback_group_traj_;
  rclcpp::CallbackGroup::SharedPtr callback_group_loc_;
  rclcpp::CallbackGroup::SharedPtr callback_group_brake_;
  rclcpp::CallbackGroup::SharedPtr callback_group_gear_;
  rclcpp::CallbackGroup::SharedPtr callback_group_throttle__;
  rclcpp::CallbackGroup::SharedPtr callback_group_steer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_vehicle_speed_;
  rclcpp::CallbackGroup::SharedPtr callback_group_wheel_speed_;
  rclcpp::CallbackGroup::SharedPtr callback_group_vehicle_body_;
  rclcpp::CallbackGroup::SharedPtr callback_group_trailer_angle_;

  rclcpp::CallbackGroup::SharedPtr callback_group_control_;

  // rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pad_reader_;

  // marker for predicted trajectory debug
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_writer_;

  rclcpp::Publisher<control_msgs::msg::Control>::SharedPtr control_writer_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // for data recorder
  std::unique_ptr<rosbag2_cpp::Writer> data_writer_;
  double data_recorder_time_ = 0.0;

  deepway::control::Control control_;
  deepway::control::LocalView local_view_;
  deepway::control::ControlCommand control_command_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  std::string scenario_lane_follow_config_file_;
  std::string truck_config_file_;
  std::string log_dir_;

  uint32_t num_ = 0;
  // for debug
  deepway::planning::ADCTrajectory trajectory_;
  deepway::pnc::Localization localization_;
  deepway::pnc::ChassisInfo chassis_info_;

  deepway::control::TrajectoryGenerator trajectory_generator_;
  visualization_msgs::msg::MarkerArray marker_array_;

  bool fist_time_cal_ = true;
  std::atomic<bool> planning_received_ = false;
  double control_node_start_time_ = 0.0;
  double pre_data_recorder_time_ = 0.0;

  std::shared_ptr<std::thread> th_loop_;
  std::shared_ptr<std::thread> th_reader_;

  std::mutex loc_mutex_;
  std::mutex chassis_info_mutex_;
};

#endif  // CONTROL_INTERFACE_ROS_CONTROL_NODE_H_