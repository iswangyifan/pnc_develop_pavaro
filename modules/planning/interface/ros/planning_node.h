/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
#define PLANNING_INTERFACE_ROS_PLANNING_NODE_H_

#include <string>

#include "common/local_view.h"
#include "planning.h"
//#include "rclcpp/rclcpp.hpp"
// ros interface msgs
#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "geometry_msgs/proto/PoseStamped.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicle.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "visualization_msgs/proto/MarkerArray.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "perception_nn_msgs/proto/TollAccess.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "common_msgs/proto/VehicleSignal.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/OccPolygons.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"
// #include "planning_msgs/proto/OccCluster.pb.h"

#include "pavaro/component/component.h"

class PlanningNode : public apollo::os::computing::Component<> {
 public:
  PlanningNode();
  ~PlanningNode();
  bool Init(const std::string& mode);
 private:
  void DeclareParameter();
  void LoadYamlConfig();
  void ResetFilePath();
  int Run();
  void InitLocalView();
  std::string SubTopic(const std::string& master_topic) const;
  std::string PubTopic(const std::string& master_topic) const;

 private:
  void prediction_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg);
  void trailer_detection_callback(
      const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);
  void emlanes_callback(const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg);

  void localization_callback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);
  
  void v2v_localization_callback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);

  void chassis_info_callback(
      const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg);
  void vehicle_body_callback(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);

  void panel_cmd_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped>& msg);

  void routing_callback(const std::shared_ptr<routing_msgs::msg::RoutingInfo>& msg);

  void traffic_lights_callback(
      const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg);

  void toll_access_callback(
      const std::shared_ptr<perception_nn_msgs::msg::TollAccess>& msg);

  void lead_vehilces_callback(
        const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg);
  
  void lead_vehilce_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg);

  //   void follow_vehicle_callback();

  void platoon_state_callback(
      const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg);

  void control_callback(
      const std::shared_ptr<control_msgs::msg::Control>& msg);

  void master_control_callback(
      const std::shared_ptr<control_msgs::msg::Control>& msg);

  void safety_control_callback(
      const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);

  void safety_guardian_callback(
      const std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian>& msg);

  void occ_callback(
      const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg);

  void PublishReferenceLins();

//   void PublishOccCluster();

  void GetDestinationFromConfigs();

  void CalculateOverlapPoints(
      const deepway::planning::ReferenceLine& reference_line,
      planning_msgs::msg::ReferenceLine* const ref_line);

 private:
  // Subscription
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionObstacles>> sub_prediction_;
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>> sub_trailer_detection_;
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::EmLanes>> sub_emlanes_;
  std::shared_ptr<::apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> sub_localization_;
  std::shared_ptr<::apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> sub_v2v_localization_;
  // chassis info
  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>> sub_vehicle_body_;
  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>> sub_chassis_info_;
  std::shared_ptr<::apollo::os::computing::Subscriber<geometry_msgs::msg::PoseStamped>> sub_panel_cmd_;

  std::shared_ptr<::apollo::os::computing::Subscriber<routing_msgs::msg::RoutingInfo>> sub_routing_;
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_nn_msgs::msg::Objects>> sub_traffic_lights_;
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_nn_msgs::msg::TollAccess>> sub_toll_access_;
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionLeadVehicle>> sub_lead_vehicle_;
  std::shared_ptr<::apollo::os::computing::Subscriber<platoon_control_msgs::msg::PlatoonState>> sub_platoon_state_;


  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionLeadVehicles>>
      sub_lead_vehicles_;

  
  std::shared_ptr<::apollo::os::computing::Subscriber<control_msgs::msg::Control>>
      sub_control_;

  std::shared_ptr<::apollo::os::computing::Subscriber<control_msgs::msg::Control>>
      sub_master_control_;

  std::shared_ptr<::apollo::os::computing::Subscriber<safety_msgs::msg::SafetyOutput>>
      sub_safety_control_;

  std::shared_ptr<::apollo::os::computing::Subscriber<
      safety_guardian_msgs::msg::SafetyGuardian>> sub_safety_guardian_;

  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::OccObstacles>>
      sub_occ_;

  // Publisher
  std::shared_ptr<::apollo::os::computing::Publisher<planning_msgs::msg::Planning>> pub_planning_;
  std::shared_ptr<::apollo::os::computing::Publisher<planning_msgs::msg::ReferenceLines>> pub_ref_lines_;
  // std::shared_ptr<::apollo::os::computing::Publisher<planning_msgs::msg::OccCluster>> pub_occ_cluster_;

  // Timer
  //rclcpp::TimerBase::SharedPtr timer_;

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
  std::string scenario_interactive_config_file_;
  std::string lane_decider_default_config_file_;
  std::string truck_config_file_;
  std::string log_dir_;

  std::string pattern_autonomy_config_file_;
  std::string pattern_platoon_config_file_;
  std::string pattern_level_two_plus_config_file_;
  std::string pattern_fsm_config_file_;
  uint64_t planning_timer_id{0};
  uint64_t last_run_sim_time_ns_{0};
};

#endif  // PLANNING_INTERFACE_ROS_PLANNING_NODE_H_
