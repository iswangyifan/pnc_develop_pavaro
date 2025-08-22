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
#include "common/logger/logger.h"
#include "common/math/vec2d.h"
#include "common/time/time.h"
#include "common/truck_config/truck_config_provider.h"
#include "common_msgs/proto/VehicleSignal.pb.h"
#include "em_lane.pb.h"
#include "geometry_msgs/proto/PoseWithCovarianceStamped.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/EmObstacles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
//#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/proto/Clock.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"
#include "simulator/proto/rviz_2d_overlay_msgs.pb.h"
#include "simulator/debug_tool/matplotlibcpp.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/proto/MarkerArray.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "control_msgs/proto/Control.pb.h"
#include "control_msgs/proto/ControlDebug.pb.h"
#include "perception_em_msgs/proto/PredictionReferenceLines.pb.h"
#include "perception_em_msgs/proto/PredictionReferenceLine.pb.h"
#include "pavaro/component/Component.h"

namespace deepway {
namespace simulator {
namespace planning {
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

  std::string ToColorKeyWord(const float r, const float g, const float b);

  std::string ToLineTypeKeyWord(const uint val);

  void PublishPlanningDebugInfo();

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
                  visualization_msgs::msg::MarkerArray* const marker_array);

  void CalculateOverlapPoints(
    const planning_msgs::msg::ReferenceLine& reference_line,
    visualization_msgs::msg::MarkerArray* const marker_array);

  // prls
  void CalculateOverlapPoints(
      const perception_em_msgs::msg::PredictionReferenceLine& reference_line,
      visualization_msgs::msg::MarkerArray* const marker_array);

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

 // prls
  std::shared_ptr<apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionReferenceLines>> prls_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_prediction_debug_marker_;
  // prls

   // prls
  std::shared_ptr<apollo::os::computing::Subscriber<
      perception_em_msgs::msg::PredictionReferenceLines>> prls_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_prediction_debug_marker_;
  // prls

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      ego_marker_pub_, lead_vehicle_marker_pub_,
      planning_debug_marker_pub_, origin_planning_debug_marker_pub_,
      em_lanes_marker_pub_, em_object_marker_pub_, pred_traj_marker_pub_,
      traffic_lights_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::Marker>>
      routing_marker_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>>
      planning_overlay_pub_,
      chassis_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_debug_marker_;

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_origin_debug_marker_;

  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>>
      pub_track_marker_;

  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::Control>> control_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>>
      control_overlay_pub_;
  std::shared_ptr<apollo::os::computing::Subscriber<control_msgs::msg::ControlDebug>> control_debug_info_sub_;
  std::shared_ptr<apollo::os::computing::Publisher<visualization_msgs::msg::MarkerArray>> control_debug_marker_pub_;

  std::unique_ptr<control_msgs::msg::Control> control_command_ = nullptr;

  bool figure_has_opened = false;
  int row_num = 0;
  int col_num = 0;
  bool open_debug = false;

  std::unique_ptr<planning_msgs::msg::Planning> planning_traj_ = nullptr;
  std::unique_ptr<localization_msgs::msg::LocalizeOutput> localization_ =
      nullptr;
  std::unique_ptr<calibration_msgs::msg::TransForms> sensorparam_ = nullptr;
  bool is_trailer_ = false;
  double trailer_angle_ = 0.0;
  double trailer_rec_time_ = 0.0;

  std::shared_ptr<apollo::os::computing::Publisher<rosgraph_msgs::msg::Clock>> clock_pub_;
  bool publish_clock_ = false;
  double sim_rate_ = 1.0;
  //rclcpp::Time real_time_;
  //rosgraph_msgs::msg::Clock msg_;
  uint64_t real_time_;
  std::shared_ptr<rosgraph_msgs::msg::Clock> msg_;

  std::string control_mode_;
  double tractor_rear_to_back_;
  double tractor_length_;
  double tractor_width_;
  double tractor_height_;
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

  std::unique_ptr<chassis_msgs::msg::VehicleBodyInfo> vehicle_body_ = nullptr;
  std::unique_ptr<chassis_msgs::msg::ChassisInfo> chassis_info_ = nullptr;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;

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
  std::vector<PoseInfo> lv_pose_his_;
  std::vector<PoseInfo> ego_pose_his_;
  std::vector<SpeedInfo> lv_speed_his_;
  std::vector<SpeedInfo> ego_speed_his_;
  Statistics all_statistics_;
  Statistics current_statistics_;
  uint64_t speed_sequence_num_ = 0;
  uint64_t position_sequence_num_ = 0;
  uint64_t debug_tool_timer_id = 0;
};

inline std::string ToObsTypeString(int val) {
  switch (val) {
    case 0:
      return "UNKNOW";
    case 1:
      return "UNKNOWN_MOVABLE";
    case 2:
      return "UNKNOWN_UNMOVABLE";
    case 3:
      return "PEDESTRIAN";
    case 4:
      return "BICYCLE";
    case 5:
      return "VEHICLE";
    default:
      return "UNKNOW";
  }
};

inline std::string ToObsSubTypeString(int val) {
  switch (val) {
    case 0:
      return "ST_UNKNOWN";
    case 1:
      return "UNKNOWN_MOVABLE";
    case 2:
      return "UNKNOWN_UNMOVABLE";
    case 3:
      return "ST_CAR";
    case 4:
      return "ST_VAN";
    case 5:
      return "ST_TRUCK";
    case 6:
      return "ST_BUS";
    case 7:
      return "ST_CYCLIST";
    case 8:
      return "ST_MOTORCYCLIST";
    case 9:
      return "ST_TRICYCLIST";
    case 10:
      return "ST_PEDESTRIAN";
    case 11:
      return "ST_TRAFFICCONE";
    case 12:
      return "ST_CAT";
    case 13:
      return "ST_DOG";
    case 14:
      return "ST_TRAFFICCONE_DOWN";
    case 15:
      return "ST_SAFETY_TRIANGLE";
    case 16:
      return "ST_SECURITY_ARM_BARRIER";
    case 17:
      return "ST_VEGETATION";
    case 18:
      return "ST_FENCE";
    case 19:
      return "ST_BARRIER_CONE";
    case 20:
      return "ST_BARRIER_DELINEATOR";
    case 21:
      return "ST_BARRIER_WATER";
    case 22:
      return "ST_BARRIER_BUCKET";
    case 23:
      return "ST_BARRIER_CEMENT";
    case 24:
      return "ST_BARRIER_STONE";
    case 25:
      return "ST_BARRIER_NO_PARKING_SIGN";
    case 26:
      return "ST_BARRIER_TEMPORARY_SIGN";
    case 27:
      return "ST_BARRIER_TRIANGLE";
    case 28:
      return "ST_BARRIER_WHEEL_STOPPER";
    case 29:
      return "ST_BARRIER_PARKING_LOCK";
    case 30:
      return "ST_VAN_MICRO";
    case 31:
      return "ST_VAN_MEDIUM";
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