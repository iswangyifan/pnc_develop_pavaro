/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_H_
#define SIMULATOR_DEBUG_TOOL_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/logger/glog_helper.h"
#include "common/logger.h"
#include "common/math/vec2d.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common_msgs/proto/VehicleSignal.pb.h"
#include "em_lane.pb.h"
#include "geometry_msgs/proto/PoseWithCovarianceStamped.pb.h"
#include "geometry_msgs/proto/TransformStamped.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/EmObstacles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "calibration_msgs/proto/TransForms.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
//#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/proto/Clock.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"
#include "rviz_2d_overlay_msgs.pb.h"
#include "perception_em_msgs/proto/SensorFrameMessage.pb.h"
#include "simulator/debug_tool/matplotlibcpp.h"
//#include "tf2/LinearMath/Quaternion.h"
//#include "tf2/utils.h"
//#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
//#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/proto/MarkerArray.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "planning_msgs/proto/OccCluster.pb.h"
#include "control_msgs/proto/Control.pb.h"
#include "control_msgs/proto/ControlDebug.pb.h"
#include "perception_em_msgs/proto/PredictionReferenceLines.pb.h"
#include "perception_em_msgs/proto/PredictionReferenceLine.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"
#include "pavaro/component/component.h"

#include "TFMessage.pb.h"

namespace deepway {
namespace simulator {
namespace planning {

typedef double tf2Scalar;

tf2Scalar tf2Cos(tf2Scalar x) { return cos(x); }
tf2Scalar tf2Sin(tf2Scalar x) { return sin(x); }
tf2Scalar tf2Tan(tf2Scalar x) { return tan(x); }

class TransformBroadcaster {
public:
  TransformBroadcaster(std::shared_ptr<apollo::os::computing::Node>& node) {
    publisher_ = node->CreatePublisher<tf_msgs::msg::TFMessage>("/tf");
  }
  void sendTransform(geometry_msgs::msg::TransformStamped& transform) {
    //std::vector<std::shared_ptr<geometry_msgs::msg::TransformStamped>> v1;
    //v1.push_back(transform);
    //sendTransform(v1);
    auto tfmessage = std::make_shared<tf_msgs::msg::TFMessage>();
    auto* transfor = tfmessage->add_transforms();
    transfor->CopyFrom(transform);
    publisher_->Publish(tfmessage);
  }
  /*
  void sendTransform(const std::vector<std::shared_ptr<geometry_msgs::msg::TransformStamped>>& transforms) {
    auto message = std::make_shared<tf_msgs::msg::TFMessage>();
    for (std::vector<std::shared_ptr<geometry_msgs::msg::TransformStamped>>::const_iterator it
       = transforms.begin(); it != transforms.end(); ++it) {
       auto* transforms = 
       message.transforms.push_back(*it);
    }
    // publisher_->Publish(message);
  }
*/
private:
  std::shared_ptr<apollo::os::computing::Publisher<tf_msgs::msg::TFMessage>> publisher_;
};

class Quaternion {
public:
  Quaternion() {}
  void setRPY(const tf2Scalar& roll, const tf2Scalar& pitch, const tf2Scalar& yaw) {
		tf2Scalar halfYaw = tf2Scalar(yaw) * tf2Scalar(0.5);  
		tf2Scalar halfPitch = tf2Scalar(pitch) * tf2Scalar(0.5);  
		tf2Scalar halfRoll = tf2Scalar(roll) * tf2Scalar(0.5);  
		tf2Scalar cosYaw = tf2Cos(halfYaw);
		tf2Scalar sinYaw = tf2Sin(halfYaw);
		tf2Scalar cosPitch = tf2Cos(halfPitch);
		tf2Scalar sinPitch = tf2Sin(halfPitch);
		tf2Scalar cosRoll = tf2Cos(halfRoll);
		tf2Scalar sinRoll = tf2Sin(halfRoll);
		setValue(sinRoll * cosPitch * cosYaw - cosRoll * sinPitch * sinYaw, //x
                         cosRoll * sinPitch * cosYaw + sinRoll * cosPitch * sinYaw, //y
                         cosRoll * cosPitch * sinYaw - sinRoll * sinPitch * cosYaw, //z
                         cosRoll * cosPitch * cosYaw + sinRoll * sinPitch * sinYaw); //formerly yzx
	}
  void	setValue(const tf2Scalar& x, const tf2Scalar& y, const tf2Scalar& z,const tf2Scalar& w) {
			m_floats[0]=x;
			m_floats[1]=y;
			m_floats[2]=z;
			m_floats[3]=w;
	}
  const tf2Scalar& x() const { return m_floats[0]; }
	const tf2Scalar& y() const { return m_floats[1]; }
	const tf2Scalar& z() const { return m_floats[2]; }
  const tf2Scalar& w() const { return m_floats[3]; }
private:
  tf2Scalar	m_floats[4];
};

class DebugTool : public apollo::os::computing::Component<> {
 public:
  struct Statistics {
    double left_position_error = 0.0;
    double right_position_error = 0.0;
    double position_error = 0.0;
    double mean_position_error = 0.0;

    double speed_error = 0.0;
    double mean_speed_error = 0.0;
  };

  struct PoseInfo {
    double x;
    double y;
    double theta;
    double s;

    PoseInfo() = default;

    PoseInfo(const double _x, const double _y, 
             const double _theta, const double _s)
        : x(_x)
        , y(_y)
        , theta(_theta)
        , s(_s) {}
  };

  struct SpeedInfo {
    double timestamp;
    double speed;
    double acc;

    SpeedInfo() = default;

    SpeedInfo(const double time, const double _speed, const double _acc)
        : timestamp(time)
        , speed(_speed)
        , acc(_acc) {}
  };

 public:
  DebugTool(/*const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("debug_tool", options*/) {}
  bool Init(const std::string& mode);
  ~DebugTool() = default;

 private:
  void InitParam();

  void SimCmdCallback(
      const std::shared_ptr<geometry_msgs::msg::PoseWithCovarianceStamped>& msg);

  void PlanningTrajCallback(const std::shared_ptr<planning_msgs::msg::Planning>& msg);

  void OriginPlanningTrajCallback(
      const std::shared_ptr<planning_msgs::msg::Planning>& msg);

  void LocalizationCallback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);

  void TrailerDetectionCallback(
      const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);

  void V2VTrailerDetectionCallback(
      const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);

  void TrafficLightsCallback(
      const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg);

  void EmlanesCallback(const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg);

  void VehicleBodyCallback(
      const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg);

  void ChassisInfoCallback(const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg);

  void EmObstaclesCallback(
      const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg);

  void PredictionObstaclesCallback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg);

  void PredictionLeadVehicleCallback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg);

  void RoutingCallback(const std::shared_ptr<routing_msgs::msg::RoutingInfo>& msg);

  void PsmStateCallback(
      const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg);

  void LeadVehLocCallback(
      const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg);

  void ReferenceLinesCallback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg);

  void OriginReferenceLinesCallback(
      const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg);

  void SensorparamCallback(
      const std::shared_ptr<calibration_msgs::msg::TransForms>& msg);
  void OccClusterCallback(
      const std::shared_ptr<planning_msgs::msg::OccCluster>& msg);
  void EmInnerObstaclesCallback(
      const std::shared_ptr<perception_em_msgs::msg::SensorFrameMessage>& msg);
  void NNLodCallback(
      const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg);
  void NNFuodCallback(
      const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg);
  void OriginOccClusterCallback(
      const std::shared_ptr<planning_msgs::msg::OccCluster>& msg);
  void OccInfoCallback(const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg);
  std::string ToColorKeyWord(const float r, const float g, const float b);

  std::string ToLineTypeKeyWord(const uint val);

  void PublishPlanningDebugInfo();

  void PublishPathBoundDebugInfo();

  void PublishPlanningOverlayText();

  void PublishChassisOverlayText();

  void MarkerTimerCallback();

  void GenerateChart();

  void PublishClock();

  void PublishTF();

  void PublishRouting();

  void ShowLaneID(const double& s_step, const std::string& lane_id,
                  const std::string& lane_order,
                  const std::vector<deepway::pnc::Vec2d>& center_pts,
                  std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array);

  void CalculateOverlapPoints(
    const planning_msgs::msg::ReferenceLine& reference_line,
    std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array);

  // prls
  void CalculateOverlapPoints(
      const perception_em_msgs::msg::PredictionReferenceLine& reference_line,
      std::shared_ptr<visualization_msgs::msg::MarkerArray>& marker_array);

  void PRLsCallback(
      const std::shared_ptr<perception_em_msgs::msg::PredictionReferenceLines>& msg);
  // prls

  void HandlePoseHistory();

  void HandleSpeedHistory();

  void DataStatistics();

  PoseInfo FindMatchPoint();

  void PublishTrackMarker();

  void ControlInfoCallback(const std::shared_ptr<control_msgs::msg::Control>& msg);

  void ControlDebugInfoCallback(const std::shared_ptr<control_msgs::msg::ControlDebug>& msg);

  void PublishControlOverlayText();

  std::string HandleSensorParamsTopic();

  void ClearTimeOutTopicShow();

  void UpdateDynamicModelWithPerfectControl();
  // safety
  void SafetyControlInfoCallback(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);
  void SafetyMonitorInfoCallback(const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);
  void PublishSafetyControlOverlayText();
  void PublishSafetyMonitorOverlayText();
  // Draw AES fusion[0] box from safety_control_debug.reserved_1~5
  // (x, y, length, width, heading).
  void PublishSafetyFusion0BoxMarker();
  //void OccInfoCallback(
  //    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg);
  //void PublishOccPointClouds();
  void PublishOccPointPolygons();
 private:
  //rclcpp::TimerBase::SharedPtr marker_timer_;
  std::shared_ptr<apollo::os::computing::Subscriber<geometry_msgs::msg::PoseWithCovarianceStamped>>
      open_debug_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<planning_msgs::msg::Planning>>
      planning_traj_sub_,
      origin_planning_traj_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>>
      localization_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>>
      trailer_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>>
      v2v_trailer_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::EmLanes>>
      em_lanes_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_nn_msgs::msg::Objects>>
      traffic_lights_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::VehicleBodyInfo>>
      vehicle_body_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<chassis_msgs::msg::ChassisInfo>>
      chassis_info_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::EmObstacles>>
      em_obstacles_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionObstacles>>
      prediction_obstacles_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::PredictionLeadVehicles>>
  prediction_lead_vehicle_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<platoon_control_msgs::msg::PlatoonState>> psm_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<localization_msgs::msg::LocalizeOutput>> v2v_lead_loc_sub_;

  std::shared_ptr<apollo::os::computing::Subscriber<routing_msgs::msg::RoutingInfo>> routing_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<planning_msgs::msg::ReferenceLines>> ref_lines_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<planning_msgs::msg::ReferenceLines>> origin_ref_lines_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::TrailerDetection>> occ_info_sub_1_;
  std::shared_ptr<apollo::os::computing::Subscriber<calibration_msgs::msg::TransForms>> sensorparam_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<planning_msgs::msg::OccCluster>> occ_cluster_sub_, origin_occ_cluster_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::SensorFrameMessage>> em_iner_obs_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_nn_msgs::msg::Objects>> nn_lod_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_nn_msgs::msg::Objects>> nn_fuod_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<perception_em_msgs::msg::OccObstacles>> occ_info_sub_; 
  // prls
  std::shared_ptr<apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionReferenceLines>> prls_sub_;
  //std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
  //    pub_prediction_debug_marker_;
  // prls
   // prls
  //std::shared_ptr<apollo::os::computing::Subscriber<
  //    perception_em_msgs::msg::PredictionReferenceLines>> prls_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_prediction_debug_marker_;
  // prls
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      occ_cluster_maker_pub_, origin_occ_cluster_maker_pub_;

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      em_inner_radar_object_marker_pub_, em_inner_lidar_object_marker_pub_, nn_lod_marker_pub_, nn_fuod_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      ego_marker_pub_, lead_vehicle_marker_pub_,
      planning_debug_marker_pub_, origin_planning_debug_marker_pub_,
      em_lanes_marker_pub_, em_object_marker_pub_, pred_traj_marker_pub_,
      traffic_lights_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      path_bound_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::Marker>>
      routing_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_overlay_msgs::msg::OverlayText>>
      planning_overlay_pub_,
      chassis_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_debug_marker_;

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_origin_debug_marker_;

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_track_marker_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      ego_planning_loop_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>> occ_marker_pub_1_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::Control>> control_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_overlay_msgs::msg::OverlayText>>
      control_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::ControlDebug>> control_debug_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>> control_debug_marker_pub_;

  std::shared_ptr<apollo::os::computing::Subscriber<safety_msgs::msg::SafetyOutput>> safety_control_info_sub_;
  std::shared_ptr<apollo::os::computing::Subscriber<safety_msgs::msg::SafetyOutput>> safety_monitor_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_overlay_msgs::msg::OverlayText>>
      safety_control_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_overlay_msgs::msg::OverlayText>>
      safety_monitor_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      safety_fusion0_box_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>> occ_marker_pub_;

  std::unique_ptr<control_msgs::msg::Control> control_command_ = nullptr;
  std::unique_ptr<safety_msgs::msg::SafetyOutput> safety_command_ = nullptr;
  std::unique_ptr<safety_msgs::msg::SafetyOutput> safety_monitor_ = nullptr;
  //std::unique_ptr<perception_em_msgs::msg::TrailerDetection> occ_detection_ = nullptr;
  std::unique_ptr<perception_em_msgs::msg::OccObstacles> occ_detection_ = nullptr;
  bool figure_has_opened = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;
  std::unique_ptr<calibration_msgs::msg::TransForms> sensorparam_ = nullptr;
  std::unique_ptr<planning_msgs::msg::Planning> planning_traj_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ = nullptr;
  bool is_trailer_ = false;
  double trailer_angle_ = 0.0;
  double trailer_rec_time_ = 0.0;

  bool is_v2v_trailer_ = false;
  double v2v_trailer_angle_ = 0.0;
  double v2v_trailer_rec_time_ = 0.0;

  std::shared_ptr<apollo::os::computing::Publisher<rosgraph_msgs::msg::Clock>> clock_pub_;
  bool publish_clock_ = false;
  double sim_rate_ = 1.0;
  bool use_vld_ = false;
  bool rviz_use_utm_coordinate = false;
  //rclcpp::Time real_time_;
  //rosgraph_msgs::msg::Clock msg_;
  uint64_t real_time_;
  std::shared_ptr<rosgraph_msgs::msg::Clock> msg_;

  std::string control_mode_;
  double tractor_rear_to_back_;
  double tractor_length_;
  double tractor_width_;
  double tractor_height_;
  double front_edge_to_center_;
  double rear_axle_to_center_;
  double trailer_rear_to_back_;
  double trailer_length_;
  double trailer_width_;
  double trailer_height_;
  double tractor_rear_axle_to_hitch_;
  double trailer_wheel_base_;

  double x_1_ = 0.0;
  double y_1_ = 0.0;
  double theta_1_ = 0.0;
  double v_1_ = 0.0;
  double a_1_ = 0.0;
  double roll_ = 0.0;
  double yawrate_ = 0.0;

  double x_1_plannning_loop_ = 0.0;
  double y_1_plannning_loop_ = 0.0;
  double theta_1_plannning_loop_ = 0.0;
  int prev_point_index_ = 0;
  int next_point_index_ = 0;
  common_msgs::msg::TrajectoryPoint prev_point_;
  common_msgs::msg::TrajectoryPoint next_point_;

  int prediction_error_code_ = 0;

  int em_lane_quality_ = 0;
  std::string em_lane_source_;

  std::unique_ptr<chassis_msgs::msg::VehicleBodyInfo> vehicle_body_ = nullptr;
  std::unique_ptr<chassis_msgs::msg::ChassisInfo> chassis_info_ = nullptr;
  std::unique_ptr<TransformBroadcaster> tf_br_;

  std::unique_ptr<perception_em_msgs::msg::PredictionLeadVehicles> pre_lead_vehicle_ = nullptr;
  std::unique_ptr<perception_em_msgs::msg::PredictionLeadVehicle> lead_vehicle_ = nullptr;
  std::unique_ptr<platoon_control_msgs::msg::PlatoonState> psm_state_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> v2v_lead_veh_loc_ = nullptr;

  std::tuple<double, double, int> routing_info_;

  double max_speed_limit_ = 120.0;

  enum Color {
    RED = 0,
    GREEN = 1,
    YELLOW,
  };
  std::unordered_map<std::string, Color>
      traffic_lights_map_;  // <lane_ids, color>

  bool is_lead_vailed_;
  bool is_ego_vailed_;
  bool find_lead_vehicle_;
  std::mutex lv_pose_his_mut_;
  std::vector<PoseInfo> lv_pose_his_;
  std::vector<PoseInfo> ego_pose_his_;
  std::vector<SpeedInfo> lv_speed_his_;
  std::vector<SpeedInfo> ego_speed_his_;
  std::mutex stats_mutex_;
  Statistics all_statistics_;
  Statistics current_statistics_;
  uint64_t speed_sequence_num_ = 0;
  uint64_t position_sequence_num_ = 0;
  double ego_local_loc_x_ = 0.0;
  double ego_local_loc_y_ = 0.0;
  double ego_local_loc_theta_ = 0.0;

  double trajectory_time_used_by_control_ = 0.0;

  std::atomic<double> last_planning_timestamp_{0.0};
  std::atomic<double> last_path_bound_timestamp_{0.0};
  std::atomic<double> last_reference_lines_timestamp_{0.0};
  std::atomic<double> last_em_obstalces_timestamp_{0.0};
  std::atomic<double> last_em_lanes_timestamp_{0.0};
  std::atomic<double> last_prediction_timestamp_{0.0};
  std::atomic<double> last_traffic_lights_timestamp_{0.0};
  std::atomic<double> last_lead_vehicle_tiemstamp_{0.0};
  std::atomic<double> last_localization_timestamp_{0.0};
  std::atomic<double> last_control_timestamp_{0.0};

  bool use_rviz_sh_ = false;
};

inline std::string ToObsTypeString(int val) {
  switch (val) {
    case 0:
      return "UNKNOWN";
    case 1:
      return "VEHICLE";
    case 2:
      return "BICYCLE";
    case 3:
      return "BARRIER";
    case 4:
      return "SIGN";
    case 5:
      return "PEDESTRIAN";
    case 6:
      return "ANIMAL";
    case 7:
      return "GROUND";
    case 8:
      return "CURB";
    case 9:
      return "VEGETATION";
    case 10:
      return "TERRAIN";
    case 11:
      return "GATE";
    case 12:
      return "GENERAL_STATIC_OBSTACLE";
    case 13:
      return "BUILDING";
    case 14:
      return "POTHOLE";
    case 15:
      return "SPEED_BUMP";
    case 16:
      return "POLE";
    case 17:
      return "UNKNOWN_MOVABLE";
    case 18:
      return "UNKNOWN_UNMOVABLE";
    case 19:
      return "RESERVE1";
    case 20:
      return "RESERVE2";
    case 21:
      return "RESERVE3";
    case 22:
      return "RESERVE4";
    case 23:
      return "MAX_OBJECT_TYPE";
    default:
      return "UNKNOWN";
  }
};

inline std::string ToObsSubTypeString(int val) {
  switch (val) {
    case 0:
      return "ST_UNKNOWN";
    case 1:
      return "ST_CAR";
    case 2:
      return "ST_LIGHT_TRUCK";
    case 3:
      return "ST_TOW_TRUCK";
    case 4:
      return "ST_TRAILER";
    case 5:
      return "ST_FREIGHT_HAULER";
    case 6:
      return "ST_ENGINEERING_TRUCK";
    case 7:
      return "ST_BUS";
    case 8:
      return "ST_FIRE_ENGINE";
    case 9:
      return "ST_MOTORCYCLE";
    case 10:
      return "ST_TRICYCLE";
    case 11:
      return "ST_TRAFFIC_CONE";
    case 12:
      return "ST_WATER_BARRIER";
    case 13:
      return "ST_CRASH_BARREL";
    case 14:
      return "ST_STONE_BOLLARD";
    case 15:
      return "ST_LANE_DIVIDER_POST";
    case 16:
      return "ST_OTHER_CONE";
    case 17:
      return "ST_SIGN";
    case 18:
      return "ST_WARNING_TRIANGLE";
    case 19:
      return "ST_PEDESTRIAN";
    case 20:
      return "ST_CART";
    case 21:
      return "ST_LARGE_ANIMAL";
    case 22:
      return "ST_SMALL_ANIMAL";
    case 23:
      return "ST_NONSTANDARD_VEHICLE";
    case 24:
      return "ST_GROUND";
    case 25:
      return "ST_CURB";
    case 26:
      return "ST_VEGETATION";
    case 27:
      return "ST_TERRAIN";
    case 28:
      return "ST_BARRIER";
    case 29:
      return "ST_GATE";
    case 30:
      return "ST_GENERAL_STATIC_OBSTACLE";
    case 31:
      return "ST_BUILDING";
    case 32:
      return "ST_POTHOLE";
    case 33:
      return "ST_SPEED_BUMP";
    case 34:
      return "ST_POLE";
    case 35:
      return "ST_RESERVE1";
    case 36:
      return "ST_RESERVE2";
    case 37:
      return "ST_RESERVE3";
    case 38:
      return "ST_RESERVE4";
    case 39:
      return "ST_RESERVE5";
    case 40:
      return "ST_RESERVE6";
    case 41:
      return "ST_RESERVE7";
    case 42:
      return "ST_RESERVE8";
    case 43:
      return "ST_RESERVE9";
    case 44:
      return "ST_RESERVE10";
    case 45:
      return "ST_MAX_OBJECT_TYPE";
    default:
      return "ST_UNKNOWN";
  }
};

inline std::string ToPredictionManeuverTypeString(int val) {
  switch (val) {
    case 0:
      return "UNKNOWN";
    case 1:
      return "STATIONARY";
    case 2:
      return "MOVING";
    case 3:
      return "LEFT_CHANGE";
    case 4:
      return "STRAIGHT";
    case 5:
      return "RIGHT_CHANGE";
    default:
      return "UNKNOWN";
  }
}

}  // namespace planning
}  // namespace simulator
}  // namespace deepway
#endif  // SIMULATOR_DEBUG_TOOL_H_
