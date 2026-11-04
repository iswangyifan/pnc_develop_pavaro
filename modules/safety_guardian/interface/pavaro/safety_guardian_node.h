/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACE_PAVARO_SAFETY_GUARDIAN_NODE_H_
#define SAFETY_GUARDIAN_INTERFACE_PAVARO_SAFETY_GUARDIAN_NODE_H_

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
#include <fstream>
#endif
#include <mutex>
#include <string>

#include "pavaro/component/component.h"

// Pavaro message types (protobuf-based)
#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "control_msgs/proto/Control.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "map_info_msgs/proto/MapMarkInfo.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "hmi_msgs/proto/HmiVehicleConfig.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"

#include "common/input/input_snapshot.h"
#include "interface/pavaro/conversion.h"
#include "safety_guardian.h"
#include "virtual_scene/virtual_scene_engine.h"

class SafetyGuardianNode : public apollo::os::computing::Component<> {
 public:
  SafetyGuardianNode();
  ~SafetyGuardianNode();

  bool Init(const std::string& mode);

 private:
  void LoadConfig();
#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  void EnsureDebugFrameJsonlOpen();
#endif
  int Run();
  std::string SubTopic(const std::string& master_topic) const;
  std::string PubTopic(const std::string& master_topic) const;

  void MarkReceived(deepway::safety_guardian::TopicState* topic,
                    double message_time_sec = 0.0);

  // Subscriber callbacks
  void prediction_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg);
  void lead_vehicles_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg);
  void trailer_detection_callback(
      const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);
  void localization_callback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);
  void chassis_callback(
      const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg);
  void vehicle_body_callback(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);
  void v2v_vehicle_body_callback(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);
  void planning_callback(
      const std::shared_ptr<planning_msgs::msg::Planning>& msg);
  void em_lanes_callback(
      const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg);
  void reference_lines_callback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg);
  void control_callback(
      const std::shared_ptr<control_msgs::msg::Control>& msg);
  void occ_obstacles_callback(
      const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg);
  void map_mark_info_callback(
      const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg);
  void hmi_vehicle_config_callback(
      const std::shared_ptr<hmi_msgs::msg::HmiVehicleConfig>& msg);
  void virtual_prediction_callback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg);
  void TickVirtualScene(deepway::safety_guardian::InputSnapshot* snapshot,
                        const deepway::pnc::LeadVehicle* debug_lead);

 private:
  // Subscribers (12 topics)
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionObstacles>> sub_prediction_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionLeadVehicles>> sub_lead_vehicles_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::TrailerDetection>> sub_trailer_detection_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      localization_msgs::msg::LocalizeOutput>> sub_localization_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      chassis_msgs::msg::ChassisInfo>> sub_chassis_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      chassis_msgs::msg::VehicleBodyInfo>> sub_vehicle_body_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      chassis_msgs::msg::VehicleBodyInfo>> sub_v2v_vehicle_body_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      planning_msgs::msg::Planning>> sub_planning_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::EmLanes>> sub_em_lanes_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      planning_msgs::msg::ReferenceLines>> sub_reference_lines_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      control_msgs::msg::Control>> sub_control_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::OccObstacles>> sub_occ_obstacles_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      map_info_msgs::msg::MapMarkInfo>> sub_map_mark_info_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      hmi_msgs::msg::HmiVehicleConfig>> sub_hmi_vehicle_config_;
  std::shared_ptr<::apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionObstacles>> sub_virtual_prediction_;

  // Publisher
  std::shared_ptr<::apollo::os::computing::Publisher<
      safety_guardian_msgs::msg::SafetyGuardian>> pub_safety_guardian_;
  std::shared_ptr<::apollo::os::computing::Publisher<
      perception_em_msgs::msg::PredictionObstacles>> pub_virtual_prediction_;

  // Timer
  uint64_t timer_id_{0};
  uint64_t last_run_sim_time_ns_{0};
  bool has_last_run_sim_time_{false};
  uint64_t injection_epoch_ns_{0};
  uint64_t last_injection_sim_time_ns_{0};
  uint64_t last_injection_log_ns_{0};
  bool inject_guardian_brake_{false};
  bool inject_guardian_steer_{false};
  double injection_start_sec_{5.0};
  double injection_end_sec_{10.0};
  double injected_decelerate_{0.0};
  double injected_steering_deg_{0.0};
  bool injection_was_active_{false};

  // Config paths
  std::string config_file_path_;
#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  std::string debug_frame_jsonl_path_;
#endif

  // Core algorithm
  deepway::safety_guardian::SafetyGuardian guardian_;
  deepway::safety_guardian::VirtualSceneEngine virtual_scene_engine_;
  bool virtual_scene_enabled_ = false;
  bool virtual_scene_spawn_enabled_ = false;
  bool virtual_scene_offset_enabled_ = false;
  bool debug_lead_offset_enabled_ = false;
  uint32_t virtual_scene_seq_ = 0;
  // Header module_name on our virtual-scene output, unique per process, so
  // the virtual-scene subscriber drops our own messages.
  std::string virtual_scene_publisher_tag_;

  // Thread-safe input snapshot
  deepway::safety_guardian::InputSnapshot input_snapshot_;
  std::mutex input_mutex_;

#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL
  // Debug output
  std::ofstream debug_frame_jsonl_;
#endif
};

#endif  // SAFETY_GUARDIAN_INTERFACE_PAVARO_SAFETY_GUARDIAN_NODE_H_
