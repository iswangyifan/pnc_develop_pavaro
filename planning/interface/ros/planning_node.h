/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
#define PLANNING_INTERFACE_ROS_PLANNING_NODE_H_

#include <string>

#include "common/local_view.h"
#include "planning.h"
#include "rclcpp/rclcpp.hpp"
// ros interface msgs
#include "chassis_msgs/msg/chassis_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "perception_em_msgs/msg/em_lanes.hpp"
#include "perception_em_msgs/msg/prediction_obstacles.hpp"
#include "perception_em_msgs/msg/prediction_lead_vehicles.hpp"
#include "perception_em_msgs/msg/trailer_detection.hpp"
#include "routing_msgs/msg/routing_info.hpp"
#include "planning_msgs/msg/planning.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "perception_nn_msgs/msg/objects.hpp"
#include "perception_nn_msgs/msg/toll_access.hpp"
#include "platoon_control_msgs/msg/platoon_state.hpp"
#include "planning_msgs/msg/reference_lines.hpp"
#include "common_msgs/msg/vehicle_signal.hpp"

class PlanningNode : public rclcpp::Node {
 public:
  PlanningNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PlanningNode() = default;

 private:
  void DeclareParameter();
  void LoadYamlConfig();
  void ResetFilePath();
  int Run();
  void InitLocalView();

 private:
  void prediction_callback(
      const perception_em_msgs::msg::PredictionObstacles::SharedPtr msg);
  void trailer_detection_callback(
      const perception_em_msgs::msg::TrailerDetection::SharedPtr msg);
  void emlanes_callback(const perception_em_msgs::msg::EmLanes::SharedPtr msg);

  void localization_callback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  void chassis_info_callback(
      const chassis_msgs::msg::ChassisInfo::SharedPtr msg);
  void vehicle_body_callback(
      const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg);

  void panel_cmd_callback(const geometry_msgs::msg::PoseStamped msg);

  void routing_callback(const routing_msgs::msg::RoutingInfo::SharedPtr msg);

  void traffic_lights_callback(
      const perception_nn_msgs::msg::Objects::SharedPtr msg);

  void toll_access_callback(
      const perception_nn_msgs::msg::TollAccess::SharedPtr msg);

  void lead_vehilces_callback(
      const perception_em_msgs::msg::PredictionLeadVehicles::SharedPtr msg);

  //   void follow_vehicle_callback();

  void platoon_state_callback(
      const platoon_control_msgs::msg::PlatoonState::SharedPtr msg);

  void control_callback(
      const control_msgs::msg::Control::SharedPtr msg);

  void PublishReferenceLins();

  void GetDestinationFromConfigs();

  void CalculateOverlapPoints(
      const deepway::planning::ReferenceLine& reference_line,
      planning_msgs::msg::ReferenceLine* const ref_line);

 private:
  // Subscription
  rclcpp::Subscription<perception_em_msgs::msg::PredictionObstacles>::SharedPtr
      sub_prediction_;
  rclcpp::Subscription<perception_em_msgs::msg::TrailerDetection>::SharedPtr
      sub_trailer_detection_;
  rclcpp::Subscription<perception_em_msgs::msg::EmLanes>::SharedPtr
      sub_emlanes_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      sub_localization_;
  // chassis info
  rclcpp::Subscription<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
      sub_vehicle_body_;
  rclcpp::Subscription<chassis_msgs::msg::ChassisInfo>::SharedPtr
      sub_chassis_info_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      sub_panel_cmd_;
  rclcpp::Subscription<routing_msgs::msg::RoutingInfo>::SharedPtr sub_routing_;

  rclcpp::Subscription<perception_nn_msgs::msg::Objects>::SharedPtr
      sub_traffic_lights_;

  rclcpp::Subscription<perception_nn_msgs::msg::TollAccess>::SharedPtr
      sub_toll_access_;

  rclcpp::Subscription<perception_em_msgs::msg::PredictionLeadVehicles>::SharedPtr
      sub_lead_vehicles_;

  rclcpp::Subscription<platoon_control_msgs::msg::PlatoonState>::SharedPtr
      sub_platoon_state_;
  
  rclcpp::Subscription<control_msgs::msg::Control>::SharedPtr
      sub_control_;

  // Publisher
  rclcpp::Publisher<planning_msgs::msg::Planning>::SharedPtr pub_planning_;
  rclcpp::Publisher<planning_msgs::msg::ReferenceLines>::SharedPtr pub_ref_lines_;

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;

  deepway::planning::Planning planning_;
  deepway::planning::LocalView local_view_;
  bool lane_change_by_paddle_flag_ = false;
  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  std::string scenario_lane_follow_config_file_;
  std::string scenario_ramp_config_file_;
  std::string scenario_platoon_config_file_;
  std::string scenario_emergency_pull_over_config_file_;
  std::string scenario_emergency_stop_config_file_;
  std::string scenario_vehicle_follow_config_file_;
  std::string scenario_adaptive_cruise_config_file_;
  std::string scenario_integrated_cruise_config_file_;
  std::string scenario_platoon_toll_gate_config_file_;
  std::string scenario_interactive_config_file_;
  std::string lane_decider_default_config_file_;
  std::string truck_config_file_;
  std::string log_dir_;

  std::string pattern_autonomy_config_file_;
  std::string pattern_platoon_config_file_;
  std::string pattern_level_two_plus_config_file_;
  std::string pattern_fsm_config_file_;
};

#endif  // PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
