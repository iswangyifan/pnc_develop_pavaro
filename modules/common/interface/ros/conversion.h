/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_CONVERSION_H_
#define COMMON_INTERFACE_ROS_CONVERSION_H_

// common message
#include "common_msgs/proto/Header.pb.h"
#include "common_msgs/proto/PathPoint.pb.h"
#include "common_msgs/proto/Point2D.pb.h"
#include "common_msgs/proto/Point3D.pb.h"
#include "common_msgs/proto/TrajectoryPoint.pb.h"
#include "common_msgs/proto/Vector3D.pb.h"
#include "header.pb.h"
#include "pnc_point.pb.h"

// chassis message
#include "chassis.pb.h"
#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"

// control message
#include "control.pb.h"
#include "control_msgs/proto/Control.pb.h"

// safety message
#include "safety_output.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"

// localization message
#include "localization.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"

// prediction message
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "prediction_obstacle.pb.h"

// planning message
#include "planning.pb.h"
#include "planning_msgs/proto/Planning.pb.h"

// trailer detection message
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "trailer_detection.pb.h"

// emlanes message
#include "em_lane.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"

// traffic lights mesage
#include "traffic_lights.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"

// toll access message
#include "toll_access.pb.h"
#include "perception_nn_msgs/proto/TollAccess.pb.h"

// chart message
#include "chart_msgs/proto/Axis.pb.h"
#include "chart_msgs/proto/Chart.pb.h"
#include "chart_msgs/proto/ColorRGBA.pb.h"
#include "chart_msgs/proto/Debug.pb.h"
#include "chart_msgs/proto/DoubleVariablePari.pb.h"
#include "chart_msgs/proto/Line.pb.h"
#include "chart_msgs/proto/Options.pb.h"
#include "chart_msgs/proto/Polygon.pb.h"
#include "chart_msgs/proto/StringVariablePari.pb.h"
#include "debug.pb.h"

// HNPStatus message
#include "hnp_status.pb.h"

// platoon message
#include "lead_vehicle.pb.h"
#include "follow_vehicle.pb.h"
#include "platoon_state.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicle.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "hmi_msgs/proto/HmiVehicleConfig.pb.h"

//occ msg
#include "occpnc_detection.pb.h"
#include "em_occ_obstacle.pb.h"
#include "perception_em_msgs/proto/OccPolygons.pb.h"
#include "perception_em_msgs/proto/OccObstacles.pb.h"

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

// 上游值不在 proto 枚举里就取 fallback，直接 set 会触发 protobuf 断言崩溃
template <typename E>
E ToProtoEnum(int value, bool (*is_valid)(int), E fallback, const char* name) {
  if (is_valid(value)) {
    return static_cast<E>(value);
  }
  AERROR << "Invalid enum " << name << ": " << value;
  return fallback;
}

// common meesage converison
void HeaderConversion(const common_msgs::msg::Header& msg, Header* const proto);

void HeaderConversion(const Header& proto, common_msgs::msg::Header* const msg);

void Point2DConversion(const common_msgs::msg::Point2D& msg,
                       Point2D* const proto);

void Point2DConversion(const Point2D& proto, common_msgs::msg::Point2D* msg);

void Vector3DConversion(const common_msgs::msg::Vector3D& msg,
                        Point3D* const proto);
                        
void Vector3DConversion(const Point3D& proto,
                        common_msgs::msg::Vector3D* const msg);

void Point3DConversion(const common_msgs::msg::Point3D& msg,
                       Point3D* const proto);

void Point3DConversion(const Point3D& proto,
                       common_msgs::msg::Point3D* const msg);

void PathPointConversion(const common_msgs::msg::PathPoint& msg,
                         PathPoint* const proto);

void PathPointConversion(const PathPoint& proto,
                         common_msgs::msg::PathPoint* const msg);

void TrajectoryPointConversion(const common_msgs::msg::TrajectoryPoint& msg,
                               TrajectoryPoint* const proto);

void TrajectoryPointConversion(const TrajectoryPoint& proto,
                               common_msgs::msg::TrajectoryPoint* const msg);

// chassis info message conversion
void BrakeInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    BrakeInfo* const proto_ptr);

void ThrottleInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    ThrottleInfo* const proto_ptr);

void SteerInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    SteerInfo* const proto_ptr);

void VehicleSpeedInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    VehicleSpeedInfo* const proto_ptr);

void VehicleBodyInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg_ptr,
    VehicleBodyInfo* const proto_ptr);

void GearBoxInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    GearBoxInfo* const proto_ptr);

void BrakeInfoConversion(
    chassis_msgs::msg::ChassisInfo msg,
    BrakeInfo* proto_ptr);

void ThrottleInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    ThrottleInfo* const proto_ptr);

void SteerInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    SteerInfo* const proto_ptr);

void VehicleSpeedInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    VehicleSpeedInfo* const proto_ptr);

void VehicleBodyInfoConversion(
    const chassis_msgs::msg::VehicleBodyInfo& msg,
    VehicleBodyInfo* const proto_ptr);

void GearBoxInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    GearBoxInfo* const proto_ptr);

// control message conversion
void ControlConversion(const std::shared_ptr<control_msgs::msg::Control>& msg,
                       control::ControlCommand* const proto);

void ControlConversion(const control_msgs::msg::Control& msg,
                       control::ControlCommand* const proto);

//void ControlConversion(const std::shared_ptr<control::ControlCommand>& proto,
//                       std::shared_ptr<control_msgs::msg::Control>& msg);

void ControlConversion(const control::ControlCommand& proto,
    std::shared_ptr<control_msgs::msg::Control>& msg);

// safety message conversion
void SafetyOutputConversion(
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg,
    SafetyOutput* const proto);

// localization message conversion
void QuaternionConversion(const std::shared_ptr<common_msgs::msg::Quaternion>& msg,
                          Quaternion* const proto);

void LocalizationConversion(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg_ptr,
    Localization* const proto_ptr);

void GlobalLocalizationConversion(
    const std::shared_ptr<localization_msgs::msg::LocalizeOutput>& msg_ptr,
    Localization* const proto_ptr);

// prediction message conversion
void PerceptionObstacleConversion(const perception_em_msgs::msg::EmObstacle& msg,
                                  PerceptionObstacle* const proto_ptr);

void PredicitonTrajectoryConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionTrajectory>& msg,
    PredictionTrajectory* const proto_ptr);

void PredictionObstacleConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacle>& msg,
    PredictionObstacle* const proto_ptr);

void PredictionConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionObstacles>& msg_ptr,
    PredictionObstacles* const proto_ptr);

// planning message conversion
void PlanningConversion(const planning::ADCTrajectory& proto,
                        planning_msgs::msg::Planning* const msg_ptr);

void PlanningConversion(const std::shared_ptr<planning_msgs::msg::Planning>& msg_ptr,
                        planning::ADCTrajectory* const proto);

// trailer detection message conversion
void TrailerDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg_ptr,
    TrailerDetection* const proto_ptr);

// emlanes message conversion
void EmLanesConversion(const std::shared_ptr<perception_em_msgs::msg::EmLanes>& msg_ptr,
                       EmLanes* proto_ptr);

// traffic lights message conversion
void TrafficLightsConversion(
    const std::shared_ptr<perception_nn_msgs::msg::Objects>& msg_ptr,
    TrafficLights* proto_ptr);

// toll access message conversion
void TollAccessConversion(
    const std::shared_ptr<perception_nn_msgs::msg::TollAccess>& msg_ptr,
    TollAccess* proto_ptr);

// debug and chart message conversion
void DebugConversion(const Debug& proto, chart_msgs::msg::Debug* const msg);

void ChartConversion(const Chart& proto, chart_msgs::msg::Chart* const msg);

void LineConversion(const Line& proto, chart_msgs::msg::Line* const msg);

void PolygonConversion(const Polygon& proto,
                       chart_msgs::msg::Polygon* const msg);

void OptionsConversion(const Options& proto,
                       chart_msgs::msg::Options* const msg);

void AxisConversion(const Axis& proto, chart_msgs::msg::Axis* const msg);

void RGBAConverison(const std::string& color,
                    chart_msgs::msg::ColorRGBA* const msg);

void LineStyleConversion(const std::string& style, uint8_t* msg);
uint8_t LineStyleConversion(const std::string& style);
// HNPStatus message conversion
void HNPStatusConversion(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg_ptr,
    HNPStatus* const proto_ptr);

// platoon message conversion
void LeadVehiclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg_ptr,
    LeadVehicles* const proto_ptr);

void LeadVehicleConversion(
    const perception_em_msgs::msg::PredictionLeadVehicle& msg,
    LeadVehicle* const proto_ptr);

// void FollowVehiclesConversion(
//     FollowVehicle* const proto_ptr);

void PlatoonStateConversion(
    const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg_ptr,
    PlatoonState* const proto_ptr);

void HmiVehicleConfigConversion(
    const hmi_msgs::msg::HmiVehicleConfig& msg_ptr,
    HmiVehicleConfig* const proto_ptr);

void OccpncDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg_ptr,
    OccpncDetection* const proto_ptr);

void OccpncDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccPolygons> &msg_ptr,
    OccpncDetection *const proto_ptr);

void EmOccObstaclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles> &msg_ptr,
    EmOccObstacles *const proto_ptr);

void WheelSpeedInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg,
    WheelSpeedInfo* const proto_ptr);

void EmOccObstaclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg_ptr,
    EmOccObstacles* const proto_ptr);

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_CONVERSION_H_