#include "support/local_view_feeder.h"

#include <memory>

#include "chassis_msgs/proto/ChassisInfo.pb.h"
#include "chassis_msgs/proto/VehicleBodyInfo.pb.h"
#include "common/interface/ros/conversion.h"
#include "common/time/time.h"
#include "control_msgs/proto/Control.pb.h"
#include "geometry_msgs/proto/PoseStamped.pb.h"
#include "localization_msgs/proto/LocalizeOutput.pb.h"
#include "perception_em_msgs/proto/EmLanes.pb.h"
#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_em_msgs/proto/TrailerDetection.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"
#include "perception_nn_msgs/proto/TollAccess.pb.h"
#include "platoon_control_msgs/proto/PlatoonState.pb.h"
#include "routing_msgs/proto/RoutingInfo.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"
#include "safety_msgs/proto/SafetyOutput.pb.h"

namespace deepway {
namespace planning {
namespace test {

LocalViewFeeder::LocalViewFeeder() {
  local_view_.prediction_obstacles = std::make_shared<pnc::PredictionObstacles>();
  local_view_.chassis_info = std::make_shared<pnc::ChassisInfo>();
  local_view_.localization = std::make_shared<pnc::Localization>();
  local_view_.v2v_localization = std::make_shared<pnc::Localization>();
  local_view_.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  local_view_.em_lanes = std::make_shared<pnc::EmLanes>();
  local_view_.routing = std::make_shared<pnc::Routing>();
  local_view_.HNP_status = std::make_shared<pnc::HNPStatus>();
  local_view_.lane_change_by_paddle = std::make_shared<LaneChangeByPaddle>();
  local_view_.traffic_lights = std::make_shared<pnc::TrafficLights>();
  local_view_.toll_access = std::make_shared<pnc::TollAccess>();
  local_view_.lead_vehicles = std::make_shared<pnc::LeadVehicles>();
  local_view_.follow_vehicle = std::make_shared<pnc::FollowVehicle>();
  local_view_.platoon_state = std::make_shared<pnc::PlatoonState>();
  local_view_.control_command = std::make_shared<control::ControlCommand>();
  local_view_.safety_output = std::make_shared<pnc::SafetyOutput>();
}

bool LocalViewFeeder::Feed(const std::string& topic, const std::string& payload) {
  LocalView& lv = local_view_;
  if (topic == "/perception/em/prediction") {
    auto msg = Parse<perception_em_msgs::msg::PredictionObstacles>(payload);
    if (!msg) return false;
    pnc::PredictionConversion(msg, lv.prediction_obstacles.get());
  } else if (topic == "/perception/em/predictionleadervehicle") {
    auto msg = Parse<perception_em_msgs::msg::PredictionLeadVehicles>(payload);
    if (!msg) return false;
    pnc::LeadVehiclesConversion(msg, lv.lead_vehicles.get());
  } else if (topic == "/perception/em/inner/lidar_trailer_detection") {
    auto msg = Parse<perception_em_msgs::msg::TrailerDetection>(payload);
    if (!msg) return false;
    pnc::TrailerDetectionConversion(msg, lv.trailer_detection.get());
  } else if (topic == "/perception/em/lanes") {
    auto msg = Parse<perception_em_msgs::msg::EmLanes>(payload);
    if (!msg) return false;
    pnc::EmLanesConversion(msg, lv.em_lanes.get());
  } else if (topic == "/localization/output") {
    auto msg = Parse<localization_msgs::msg::LocalizeOutput>(payload);
    if (!msg) return false;
    pnc::LocalizationConversion(msg, lv.localization.get());
  } else if (topic == "/v2v/localization/output") {
    auto msg = Parse<localization_msgs::msg::LocalizeOutput>(payload);
    if (!msg) return false;
    pnc::LocalizationConversion(msg, lv.v2v_localization.get());
  } else if (topic == "/data_interface/chassis/chassis_info") {
    auto msg = Parse<chassis_msgs::msg::ChassisInfo>(payload);
    if (!msg) return false;
    pnc::BrakeInfoConversion(msg, lv.chassis_info->mutable_brake_info());
    pnc::ThrottleInfoConversion(msg, lv.chassis_info->mutable_throttle_info());
    pnc::SteerInfoConversion(msg, lv.chassis_info->mutable_steer_info());
    pnc::VehicleSpeedInfoConversion(
        msg, lv.chassis_info->mutable_vehicle_speed_info());
    pnc::GearBoxInfoConversion(msg, lv.chassis_info->mutable_gear_info());
  } else if (topic == "/data_interface/chassis/vehicle_body") {
    auto msg = Parse<chassis_msgs::msg::VehicleBodyInfo>(payload);
    if (!msg) return false;
    pnc::VehicleBodyInfoConversion(
        msg, lv.chassis_info->mutable_vehicle_body_info());
    pnc::HNPStatusConversion(msg, lv.HNP_status.get());
  } else if (topic == "/psc/state_output") {
    auto msg = Parse<platoon_control_msgs::msg::PlatoonState>(payload);
    if (!msg) return false;
    pnc::PlatoonStateConversion(msg, lv.platoon_state.get());
  } else if (topic == "/pnc/control") {
    auto msg = Parse<control_msgs::msg::Control>(payload);
    if (!msg) return false;
    pnc::ControlConversion(msg, lv.control_command.get());
  } else if (topic == "/pnc/safety_control") {
    auto msg = Parse<safety_msgs::msg::SafetyOutput>(payload);
    if (!msg) return false;
    pnc::SafetyOutputConversion(msg, lv.safety_output.get());
  } else if (topic == "/pnc/safety_guardian") {
    auto msg = Parse<safety_guardian_msgs::msg::SafetyGuardian>(payload);
    if (!msg) return false;
    const auto& control = msg->control();
    lv.safety_guardian_request.emergency_steering_required =
        msg->has_control() && control.has_emergency_steering_required() &&
        control.emergency_steering_required();
    lv.safety_guardian_request.emergency_brake_required =
        msg->has_control() && control.has_emergency_brake_required() &&
        control.emergency_brake_required();
  } else if (topic == "/perception/nn/tlr") {
    auto msg = Parse<perception_nn_msgs::msg::Objects>(payload);
    if (!msg) return false;
    pnc::TrafficLightsConversion(msg, lv.traffic_lights.get());
  } else if (topic == "/perception/nn/tan") {
    auto msg = Parse<perception_nn_msgs::msg::TollAccess>(payload);
    if (!msg) return false;
    pnc::TollAccessConversion(msg, lv.toll_access.get());
  } else if (topic == "/pnc/panel_cmd") {
    auto msg = Parse<geometry_msgs::msg::PoseStamped>(payload);
    if (!msg) return false;
    if (msg->header().frame_id() == "destination") {
      common_msgs::msg::Point2D destination;
      destination.set_x(msg->pose().position().x());
      destination.set_y(msg->pose().position().y());
      pnc::Point2DConversion(destination, lv.routing->mutable_destination());
      lv.routing->set_valid(true);
    } else if (msg->header().frame_id() == "lane_change") {
      lv.lane_change_by_paddle->lane_change_trigger = true;
      lv.lane_change_by_paddle->lane_change_command_from_panel =
          static_cast<int>(msg->pose().position().x());
    }
  } else if (topic == "/map/routing") {
    auto msg = Parse<routing_msgs::msg::RoutingInfo>(payload);
    if (!msg) return false;
    pnc::HeaderConversion(msg->common_header(), lv.routing->mutable_header());
    if (msg->e_mercator_x() != 0 || msg->e_mercator_y() != 0) {
      common_msgs::msg::Point2D destination;
      destination.set_x(msg->e_mercator_x());
      destination.set_y(msg->e_mercator_y());
      pnc::Point2DConversion(destination, lv.routing->mutable_destination());
      lv.routing->set_valid(true);
    }
    if (msg->mercator_x() != 0 || msg->mercator_y() != 0) {
      common_msgs::msg::Point2D change_point;
      change_point.set_x(msg->mercator_x());
      change_point.set_y(msg->mercator_y());
      pnc::Point2DConversion(change_point, lv.routing->mutable_change_point());
    }
    lv.routing->set_direction(
        static_cast<pnc::Routing::DirectionType>(msg->direction()));
    lv.routing->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    lv.routing->mutable_link_ids()->Clear();
    for (const auto& link_id : msg->link_ids()) {
      lv.routing->add_link_ids(std::to_string(link_id));
    }
    lv.routing->mutable_lane_ids()->Clear();
    for (const auto& lane_id : msg->lane_ids()) {
      lv.routing->add_lane_ids(std::to_string(lane_id));
    }
  } else {
    return false;
  }
  return true;
}

void LocalViewFeeder::AfterProcess() {
  if (lane_change_by_paddle_flag_) {
    local_view_.lane_change_by_paddle->lane_change_trigger = false;
    lane_change_by_paddle_flag_ = false;
  }
  if (local_view_.lane_change_by_paddle->lane_change_trigger) {
    lane_change_by_paddle_flag_ = true;
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
