/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_PERCEPTION_NODE_H_
#define SIMULATOR_PERCEPTION_NODE_H_

#include <memory>
#include <vector>

#include "common/logger/logger.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "localization_msgs/msg/localize_output.hpp"
#include "map_engine_adapter.h"
#include "object.h"
#include "perception_em_msgs/msg/em_obstacles.hpp"
#include "perception_em_msgs/msg/prediction_obstacles.hpp"
#include "perception_em_msgs/msg/prediction_lead_vehicle.hpp"
#include "perception_em_msgs/msg/prediction_lead_vehicles.hpp"
#include "platoon_control_msgs/msg/platoon_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "simulator/common/hdmap_interface/hdmap_interface.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lead_vehicle_sim.h"
#include "chassis_msgs/msg/chassis_info.hpp"
#include "control_msgs/msg/control.hpp"
// #include "chassis_msgs/msg/vehicle_body_info.hpp"
#include "chassis_msgs/msg/vehicle_body_info.hpp"

namespace deepway {
namespace simulator {

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode();

  ~PerceptionNode() = default;

 private:
  void InitParam();

  void ObjectTimerCallback();

  void UpdateObject();

  void PublishObject();

  double CalculateDesiredAcceleration(
      const std::shared_ptr<Object>& target_obj,
      const pnc::LineSegments& line_segs);

  void ObjectCommandCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  void LocalizeCallback(
      const localization_msgs::msg::LocalizeOutput::SharedPtr msg);

  perception_em_msgs::msg::PredictionObstacles GeneratePredObs();

  perception_em_msgs::msg::EmObstacles GenerateEmObs();

  void IsUseIdmCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  // platoon
  void UpdateLeadVehicle();

  void UpdateLeadVehicleInitState(
      double* const x, double* const y, double* const theta);

  void PublishPredicitonLeadVehicles();

  void PublishPSMState();

  void TimerCallback100Hz();

  void TimerCallback50Hz();

 private:
  rclcpp::Publisher<perception_em_msgs::msg::PredictionObstacles>::SharedPtr
      pred_object_pub_;
  rclcpp::Publisher<perception_em_msgs::msg::EmObstacles>::SharedPtr
      em_object_pub_;

  rclcpp::Publisher<perception_em_msgs::msg::EmObstacles>::SharedPtr
      safety_object_pub_;

  rclcpp::Publisher<perception_em_msgs::msg::PredictionLeadVehicles>::SharedPtr
      pre_lead_vehicles_pub_;

  rclcpp::Publisher<platoon_control_msgs::msg::PlatoonState>::SharedPtr
      psc_pub_;
  
  rclcpp::Publisher<localization_msgs::msg::LocalizeOutput>::SharedPtr 
      v2v_loc_pub_;
  rclcpp::Publisher<chassis_msgs::msg::ChassisInfo>::SharedPtr
      v2v_chassis_info_pub_;
//   rclcpp::Publisher<chassis_msgs::msg::VehicleBodyInfo>::SharedPtr
//       v2v_chassis_vehiclebodyinfo_pub_;
  rclcpp::Publisher<control_msgs::msg::Control>::SharedPtr
      v2v_pnc_control_pub_;

  rclcpp::TimerBase::SharedPtr object_timer_;
  rclcpp::TimerBase::SharedPtr timer_100Hz_, timer_50Hz_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      object_command_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      is_use_idm_sub_;
  rclcpp::Subscription<localization_msgs::msg::LocalizeOutput>::SharedPtr
      loc_sub_;
  
  std::unordered_map<int, std::shared_ptr<Object>> object_map_;

  int old_obj_size_ = 0;
  builtin_interfaces::msg::Time sim_time_;
  builtin_interfaces::msg::Time lead_veh_sim_time_;
  double loc_x_ = 0.0;
  double loc_y_ = 0.0;
  double loc_heading_ = 0.0;
  double loc_v_ = 0.0;

  std::shared_ptr<HDMapInterface> hdmap_interface_;
  std::string hdmap_config_file_;
  bool publish_pred_traj_ = true;
  double tractor_rear_to_back_ = 0.0;

  // map
  bool use_map_engine_ = true;
  std::string map_data_path_;
  std::string map_name_;
  //   std::shared_ptr<deepway::map::LocalizationAroundMap> around_map_;

  bool is_use_idm_ = false;

  bool platoon_mode_ = false;
  // ego truck state
  double default_start_x_ = 79.8727;
  double default_start_y_ = -34.3851;
  double default_start_heading_ = -0.0152659;

  LeadVehicleSim lead_vehicle_sim_;
  double lead_vehicle_cruise_speed_ = 0.0;
  bool safety_obstacles_test_ = false;
};

}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_PERCEPTION_NODE_H_