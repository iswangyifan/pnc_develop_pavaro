/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_INTERFACE_ROS_CONTROL_NODE_H_
#define CONTROL_INTERFACE_ROS_CONTROL_NODE_H_

#include <atomic>
#include <string>

#include "control.h"
#include "interface/ros/trajectory_generator.h"
//#include "rclcpp/rclcpp.hpp"

// ros msgs
#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "control_msgs/proto/Control.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
//#include "rosbag2_cpp/writer.hpp"
#include "std_msgs/proto/String.pb.h"
#include "std_msgs/proto/Bool.pb.h"
//#include "tf2_ros/transform_broadcaster.h"
#include "control_msgs/proto/ControlDebug.pb.h"
#include "pavaro/component/component.h"

// zjc@20260814: Add safety control topic
#include "safety_msgs/proto/SafetyOutput.pb.h"
// zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"

class ControlNode : public apollo::os::computing::Component<> {
 public:
  ControlNode();
  void DeclareParameter();
  void LoadYamlConfig();
  void ResetFilePath();
  bool Init(const std::string& mode) override;
  void Run();
  ~ControlNode();
 private:
  void GetTrajectory(const std::shared_ptr<planning_msgs::msg::Planning>& msg);
  void GetLocalization(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);
  // trailer angle info
//   void GetTrailerDetectionInfo(
//       const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);

  // chassis info
  void GetChassisInfo(const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg);
  void GetVehicleBodyInfo(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);

  // zjc@20260814: Add safety control topic
  void GetSafetyControl(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  void GetSafetyGuardian(
      const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg);

  void PublishControlDebug(
      const deepway::control::LocalView& local_view,
      const deepway::control::ControlCommand& control_command);

  void CreateReaders();
  std::string SubTopic(const std::string& master_topic) const;
  std::string PubTopic(const std::string& master_topic) const;

 private:
  //rclcpp::Subscription<planning_msgs::msg::Planning>::SharedPtr
  //    trajectory_reader_;
  std::shared_ptr<::apollo::os::computing::Subscriber<planning_msgs::msg::Planning>> trajectory_reader_;
  //rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
  //    localization_reader_;
  std::shared_ptr<::apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> localization_reader_;
  //rclcpp::Subscription<chassis_msgs::msg::ChassisInfo>::SharedPtr
  //    chassis_reader_;
  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>> chassis_reader_;
  //rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
  //    vehicle_body_reader_;
  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>> vehicle_body_reader_;
//   rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr
//       trailer_angle_reader_;

  // zjc@20260814: Add safety control topic
  // safety_control_reader_
  std::shared_ptr<::apollo::os::computing::Subscriber<safety_msgs::msg::SafetyOutput>> safety_control_reader_;

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  std::shared_ptr<::apollo::os::computing::Subscriber<
      safety_guardian_msgs::msg::SafetyGuardian>> safety_guardian_reader_;

  //rclcpp::Publisher<control_msgs::msg::ControlDebug>::SharedPtr control_debug_pub_;
  std::shared_ptr<::apollo::os::computing::Publisher<control_msgs::msg::ControlDebug>> control_debug_pub_;
  //rclcpp::Publisher<control_msgs::msg::Control>::SharedPtr control_writer_;
  std::shared_ptr<::apollo::os::computing::Publisher<control_msgs::msg::Control>> control_writer_;
  //rclcpp::TimerBase::SharedPtr control_timer_;  //rclcpp::TimerBase::SharedPtr timer_;
  //rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr output_triger_publisher_;
  std::shared_ptr<::apollo::os::computing::Publisher<std_msgs::msg::Bool>> output_triger_publisher_;
  
  deepway::control::Control control_;
  deepway::control::LocalView local_view_;
  //   deepway::control::ControlCommand control_command_;

  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  std::string scenario_lane_follow_config_file_;
  std::string truck_config_file_;
  std::string log_dir_;

  uint32_t num_ = 0;
  uint64_t run_timer_id_{0};
  uint64_t last_run_sim_time_ns_{0};
  std::shared_ptr<deepway::planning::ADCTrajectory> trajectory_ptr_;
  std::shared_ptr<deepway::pnc::Localization> localization_;
  std::shared_ptr<deepway::pnc::ChassisInfo> chassis_info_;
  // zjc@20260814: Add safety control topic
  std::shared_ptr<deepway::pnc::SafetyOutput> safety_control_;

  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian> safety_guardian_;

  bool fist_time_cal_ = true;
  double data_recorder_time_ = 0.0;
  double control_node_start_time_ = 0.0;
  double pre_data_recorder_time_ = 0.0;
  double control_node_cost_time_ = 0.0;

  // for control test
  deepway::control::TrajectoryGenerator trajectory_generator_;

  double planning_time_ = 0.0;

  std::mutex mutex_;
};

#endif  // CONTROL_INTERFACE_ROS_CONTROL_NODE_H_
