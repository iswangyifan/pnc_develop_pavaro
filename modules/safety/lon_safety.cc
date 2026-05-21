/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "lon_safety.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

bool LonSafety::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lon safety init error. ";
    return false;
  }
  return true;
}

bool LonSafety::Process(const LocalView& local_view,
                        pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  AINFO << local_view_.safety_related_obstacles->header().ShortDebugString();

  if (!CheckObsSafety(safety)) {
    safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
    AERROR << "CheckObsSafety FAILED.";
  }

  if (!CheckOccSafety(safety)) {
    safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
    AERROR << "CheckOccSafety FAILED.";
  }

  return true;
}

bool LonSafety::CheckObsSafety(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_obs_safety()) {
    AINFO << "skip CheckObsSafety by config.";
    return true;
  }

  if (!local_view_.safety_related_obstacles->has_header()) {
    AERROR << "Input obstacle is not ready!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
    return true;
  }

  double lon_distance = 1000;
  double front_vehicle_speed = 0.0;
  int target_obstacle_id = 9999;

  if (!local_view_.safety_related_obstacles->perception_obstacle().empty()) {
    auto front_vehicle =
        local_view_.safety_related_obstacles->perception_obstacle()[0];
    lon_distance = front_vehicle.position().x();

    front_vehicle_speed = front_vehicle.velocity().x();
    target_obstacle_id = front_vehicle.id();
  } else {
    AINFO << "safety_related_obstacles is empty.";
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "ego speed: " << ego_speed;

  // RSS Model
  double current_distance = lon_distance - config_.vehicle_length();

  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (2 * config_.ego_max_brake_decel());
  double term4 = (front_vehicle_speed * front_vehicle_speed) /
                 (2 * config_.lead_max_brake_decel());

  double d_min = term1 + term2 - term3 + term4 +
                 config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  double term3_soft = (speed_after_reaction * speed_after_reaction) /
                      (2 * config_.ego_soft_brake_decel());
  double d_soft_min = term1 + term2 - term3_soft + term4 +
                      config_.safe_distance_buffer() +
                      FLAGS_longitudinal_distance_buffer_for_test;
  d_soft_min = std::max(d_soft_min, 0.0);

  AINFO << "current_distance: " << current_distance
        << " ,d_soft_min: " << d_soft_min << " ,d_min: " << d_min;

  double relative_speed = ego_speed - front_vehicle_speed;
  if (relative_speed < 0.01) {
    relative_speed = ego_speed - front_vehicle_speed;
  }

  double warning_distance =
      d_min + std::max(relative_speed * config_.warning_time_threshold(), 2.0);

  AINFO << "warning_distance: " << warning_distance;

  // ttc

  if ((current_distance - 2.0) <= 0.0) {
    current_distance = 0.01;
  }

  double ttc = 1000.0;

  if (relative_speed >= 0.01) {
    ttc = current_distance / relative_speed;
  }

  // if (ttc < config_.warning_ttc()) {
  //   AWARN << "TTC: " << ttc;
  //   safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
  //   safety->set_risk_level(pnc::SafetyOutput::WARNING);
  // } else {
  //   AINFO << "TTC: " << ttc;
  // }
  auto debug = safety->mutable_safety_control_debug();
  debug->set_current_distance(current_distance);
  debug->set_ttc(ttc);
  debug->set_d_min(d_min);
  debug->set_warning_distance(warning_distance);
  debug->set_target_obstacle_id(target_obstacle_id);


  if (current_distance > warning_distance) {
    AINFO << "current distance large  soft safe distance";
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
  } else {
    AWARN << "current distance less  soft safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  if (current_distance > d_min) {
    AINFO << "current distance large safe distance";
    // safety->set_risk_level(0);
  } else {
    AERROR << "current distance less safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_emergency_brake_required(config_.emergency_brake_required());
    safety->set_decelerate(config_.imminent_brake_cmd());
    safety->set_decelerate_isvalid(config_.decelerate_isvalid());
  }
  AINFO << "risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();
  return true;
}

bool LonSafety::CheckOccSafety(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_occ_safety()) {
    AINFO << "skip CheckOccSafety by config.";
    return true;
  }

  if (!local_view_.occ_detection->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    return true;
  }
  auto occ_polygons = local_view_.occ_detection->polygons();
  if (occ_polygons.empty()) {
    AINFO << "no occ detection in road.";
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  if ((ego_speed * 3.6) > config_.occ_speed_threshold()) {
    AINFO << "vehicle speed too high. ";
    return true;
  }

  bool steer_valid =
      local_view_.chassis_info->steer_info().steer_angle_isvalid();
  double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  AINFO << "steer angle : " << steer;
  double front_delta = steer / 1423.9 * (steer_valid ? 1 : 0);

  const double vehicle_heading = pnc::TruckStateProvider::tractor_heading();

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  const double wheel_base_tractor = truck_config.tractor_config().wheel_base();

  // choose nearest points in vehicle ahead
  for (const auto& occ_polygon : occ_polygons) {
    for (const auto& occ_point : occ_polygon.points()) {
      if (occ_point.x() < config_.occ_point_x_threshold() ||
          std::fabs(occ_point.y()) > config_.occ_point_x_threshold()) {
        continue;
      }

      double occ_lat_dis_threshold =
          vehicle_heading * occ_point.x() +
          front_delta / 2.0 / wheel_base_tractor * occ_point.x() * occ_point.x();

      if (std::fabs(occ_point.y() - occ_lat_dis_threshold) > 1.8) {
        AINFO << "lat distance too far .";
        continue;
      }

      if (occ_point.x() < occ_lon_distance_) {
        occ_lon_distance_ = occ_point.x();
        occ_lat_distance_ = occ_point.y();
      }
    }
  }

  // RSS Model
  double current_distance = occ_lon_distance_ - config_.vehicle_length();

  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (2 * config_.ego_max_brake_decel());

  double d_min = term1 + term2 - term3 + config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  AINFO << "current_distance: " << current_distance << " ,d_min: " << d_min;

  double warning_distance =
      d_min + std::max(ego_speed * config_.warning_time_threshold(), 2.0);

  AINFO << "warning_distance: " << warning_distance;

  auto debug = safety->mutable_safety_control_debug();
  debug->set_occ_x(occ_lon_distance_);
  debug->set_occ_y(occ_lat_distance_);
  debug->set_occ_d_min(d_min);
  debug->set_occ_warning_distance(warning_distance);

  if (current_distance < warning_distance) {
    occ_warning_seq_++;
  } else {
    occ_warning_seq_ = 0;
  }
  AINFO << "occ_warning_seq_: " << occ_warning_seq_;
  if (occ_warning_seq_ > config_.occ_warning_seq()) {
    AWARN << "current occ distance less than safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  if (current_distance < d_min) {
    occ_control_seq_++;
  } else {
    occ_control_seq_ = 0;
  }

  if (occ_control_seq_ > config_.occ_control_seq()) {
    AERROR << "current occ distance less than safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);

    safety->set_emergency_brake_required(config_.emergency_brake_required());
    safety->set_decelerate(config_.imminent_brake_cmd());
    safety->set_decelerate_isvalid(config_.decelerate_isvalid());
  }

  AINFO << "occ risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();

  return true;
}

}  // namespace safety
}  // namespace deepway
