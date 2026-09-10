/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_INTERFACE_ROS_SAFETY_NODE_H_
#define SAFETY_INTERFACE_ROS_SAFETY_NODE_H_

#include <string>

#include "safety_monitor.h"

#include "pavaro/component/component.h"

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "common_msgs/proto/Header.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "map_info_msgs/proto/MapMarkInfo.pb.h"
#include "mapmark_info.pb.h"

class SafetyMonitorNode : public apollo::os::computing::Component<> {
 public:
  SafetyMonitorNode();

  ~SafetyMonitorNode();

  bool Init(const std::string& mode);

 private:
  void LoadConfig();

  void InitLocalView();

  int Run();
  std::string SubTopic(const std::string& master_topic) const;
  std::string PubTopic(const std::string& master_topic) const;

 private:
  void prediction_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg);

  void trailer_detection_callback(
      const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);

  void emlanes_callback(
      const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg);

  void localization_callback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);

  void chassis_info_callback(
      const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg);

  void vehicle_body_callback(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);

  void lead_vehilces_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg);

  void platoon_state_callback(
      const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg);

  void control_callback(
      const std::shared_ptr<control_msgs::msg::Control>& msg);

  void planning_callback(
      const std::shared_ptr<planning_msgs::msg::Planning>& msg);

  void reference_lines_callback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg);

  void occ_obstacles_callback(
      const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg);

  void map_mark_info_callback(
      const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg);

 private:
  // Subscription
  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionObstacles>>
      sub_prediction_;

  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>>
      sub_trailer_detection_;

  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::EmLanes>>
      sub_emlanes_;

  std::shared_ptr<::apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>>
      sub_localization_;

  // chassis info
  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>>
      sub_vehicle_body_;

  std::shared_ptr<::apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>>
      sub_chassis_info_;

  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionLeadVehicles>>
      sub_lead_vehicles_;

  std::shared_ptr<::apollo::os::computing::Subscriber<platoon_control_msgs::msg::PlatoonState>>
      sub_platoon_state_;

  std::shared_ptr<::apollo::os::computing::Subscriber<control_msgs::msg::Control>>
      sub_control_;

  std::shared_ptr<::apollo::os::computing::Subscriber<planning_msgs::msg::Planning>>
      sub_planning_;

  std::shared_ptr<::apollo::os::computing::Subscriber<planning_msgs::msg::ReferenceLines>>
      sub_reference_lines_;

  std::shared_ptr<::apollo::os::computing::Subscriber<perception_em_msgs::msg::OccObstacles>>
      sub_occ_obstacles_;

  std::shared_ptr<::apollo::os::computing::Subscriber<map_info_msgs::msg::MapMarkInfo>>
      sub_map_mark_info_;   

  // Publisher
  std::shared_ptr<::apollo::os::computing::Publisher<safety_msgs::msg::SafetyOutput>>
      pub_safety_monitor_;

 private:
  uint64_t safety_timer_id_{0};
  uint64_t last_run_sim_time_ns_{0};
  std::string proto_config_file_path_;
  std::string gflag_config_file_path_;
  std::string truck_config_file_;

 private:
  deepway::safety::LocalView local_view_;
  deepway::safety::SafetyMonitor safety_monitor_;
};

#endif  // SAFETY_INTERFACE_ROS_SAFETY_NODE_H_
