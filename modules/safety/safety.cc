/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety.h"

// #include "common/alarm.h"
#include "common/file/file.h"
#include "common/logger.h"
#include "common/obstacle_frenet_converter.h"
#include "common/safety_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

bool Safety::Init(const std::string& proto_config_file_path) {
  if (!lon_safety_.Init(proto_config_file_path)) {
    return false;
  }

  // if (!lat_safety_.Init(proto_config_file_path)) {
  //   return false;
  // }

  if (!locp_.Init(proto_config_file_path)) {
    return false;
  }

  if (!eaes_.Init(proto_config_file_path)) {
    return false;
  }

  return true;
}

bool Safety::Process(const LocalView& local_view,
                     pnc::SafetyOutput* const safety) {
  AINFO << " ================ safety sequence_num: " << sequence_num_;

  // Alarm::Instance()->clear();
  local_view_ = local_view;
  PopulateObstacleFrenetState(&local_view_);
  FillHeader(safety);

  // const double start_timestamp = pnc::Time::NowInSeconds();

  // 1. check input
  if (!CheckInput()) {
    AERROR << "LocalView Input Check Failed.";
    safety->set_error_code(pnc::SafetyOutput::CHECK_INPUT_ERROR);
    return false;
  }

  // update vehicle state
  bool status = pnc::TruckStateProvider::Update(
      *(local_view_.localization), *(local_view_.chassis_info),
      *(local_view_.trailer_detection));
  // update vehicle mass
  if (local_view_.control_command) {
    pnc::TruckStateProvider::UpdateVehicleMass(
        local_view_.control_command->vehicle_mass());
  }

  // if (!status) {
  //   AERROR << "Truck State Provider Update Failed.";
  //   safety->set_error_code(pnc::SafetyOutput::UPDATE_VEHICLE_STATE_ERROR);
  //   return false;
  // }

  // pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  // pnc::LocalizePose localize_pose = pnc::TruckStateProvider::localize_pose();
  if (!IsHNPStatusReady() && !eAES_active_flg) {
    AINFO << "HNP status not ready !";
    eaes_.Reset();
    lon_safety_.Reset();
    locp_.Reset();
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    return true;
  }

  pnc::SafetyOutput lon_safety_output;
  pnc::SafetyOutput locp_output;
  pnc::SafetyOutput eaes_output;
  lon_safety_output.mutable_header()->CopyFrom(safety->header());
  locp_output.mutable_header()->CopyFrom(safety->header());
  eaes_output.mutable_header()->CopyFrom(safety->header());

  // 1. check longitudinal safe
  if (FLAGS_enable_lon_safety) {
    status = lon_safety_.Process(local_view_, &lon_safety_output);
    if (status) {
      AINFO << "lon success ";
    } else {
      AERROR << "CheckLonSafety Failed.";
      safety->set_error_code(pnc::SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
      // return false;
    }
  } else {
    AINFO << "lon safety disabled by config";
    lon_safety_output.set_risk_level(pnc::SafetyOutput::NO_RISK);
    lon_safety_output.set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
  }

  // 2. check lateral safe
  // status = lat_safety_.Process(local_view, safety);
  // if (status) {
  //   AINFO << "lat success ";
  // } else {
  //   AERROR << "CheckLatSafety Failed.";
  //   safety->set_error_code(pnc::SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
  //   return false;
  // }

  // 3. Lateral Obstacle Collision Prevention
  if (FLAGS_enable_locp_safety) {
    status = locp_.Process(local_view_, &locp_output);
    if (status) {
      AINFO << "locp success ";
    } else {
      AERROR << "CheckLocp Failed.";
      safety->set_error_code(pnc::SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
      // return false;
    }
  } else {
    AINFO << "locp safety disabled by config";
    locp_output.set_risk_level(pnc::SafetyOutput::NO_RISK);
    locp_output.set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
  }

  // 4. Enhanced Automatic Emergency Steering
  if (FLAGS_enable_eaes_safety) {
    status = eaes_.Process(local_view_, lon_safety_output, &eaes_output);
    eAES_active_flg = (eaes_output.emergency_steering_required()) || (eaes_output.emergency_brake_required());
    AINFO << "eAES_active_flg: " << eaes_output.emergency_steering_required()
          << ", " << eaes_output.emergency_brake_required();
    if (status) {
      AINFO << "eAES success ";
    } else {
      AERROR << "Check eAES Failed.";
      safety->set_error_code(pnc::SafetyOutput::CAL_SAFETY_CONTROL_ERROR);
      // return false;
    }
  } else {
    AINFO << "eAES safety disabled by config";
    eaes_output.set_risk_level(pnc::SafetyOutput::NO_RISK);
    eaes_output.set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
  }

  if (FLAGS_enable_cascade_pid_debug_log) {
    AINFO << "[locp_debug][pre_arbitrator_locp]"
          << " has_header=" << locp_output.has_header()
          << " has_risk_level=" << locp_output.has_risk_level()
          << " risk_level=" << locp_output.risk_level()
          << " has_risk_type=" << locp_output.has_risk_type()
          << " risk_type=" << locp_output.risk_type()
          << " has_error_code=" << locp_output.has_error_code()
          << " error_code=" << locp_output.error_code()
          << " has_emergency_steering_required="
          << locp_output.has_emergency_steering_required()
          << " emergency_steering_required="
          << locp_output.emergency_steering_required()
          << " has_steering=" << locp_output.has_steering()
          << " steering=" << locp_output.steering()
          << " has_steering_rate=" << locp_output.has_steering_rate()
          << " steering_rate=" << locp_output.steering_rate()
          << " has_steering_isvalid=" << locp_output.has_steering_isvalid()
          << " steering_isvalid=" << locp_output.steering_isvalid()
          << " has_emergency_brake_required="
          << locp_output.has_emergency_brake_required()
          << " emergency_brake_required="
          << locp_output.emergency_brake_required()
          << " has_decelerate=" << locp_output.has_decelerate()
          << " decelerate=" << locp_output.decelerate()
          << " has_decelerate_isvalid=" << locp_output.has_decelerate_isvalid()
          << " decelerate_isvalid=" << locp_output.decelerate_isvalid()
          << " has_safety_control_debug="
          << locp_output.has_safety_control_debug();
  }

  safety_arbitrator_.Process(lon_safety_output, locp_output, eaes_output,
                             safety);

  if (FLAGS_locp_debug_mode && locp_output.has_locp_debug()) {
    safety->mutable_locp_debug()->CopyFrom(locp_output.locp_debug());
  }

  if (FLAGS_enable_cascade_pid_debug_log) {
    AINFO << "[locp_debug][post_arbitrator_safety]"
          << " has_header=" << safety->has_header()
          << " has_risk_level=" << safety->has_risk_level()
          << " risk_level=" << safety->risk_level()
          << " has_risk_type=" << safety->has_risk_type()
          << " risk_type=" << safety->risk_type()
          << " has_error_code=" << safety->has_error_code()
          << " error_code=" << safety->error_code()
          << " has_emergency_steering_required="
          << safety->has_emergency_steering_required()
          << " emergency_steering_required="
          << safety->emergency_steering_required()
          << " has_steering=" << safety->has_steering()
          << " steering=" << safety->steering()
          << " has_steering_rate=" << safety->has_steering_rate()
          << " steering_rate=" << safety->steering_rate()
          << " has_steering_isvalid=" << safety->has_steering_isvalid()
          << " steering_isvalid=" << safety->steering_isvalid()
          << " has_emergency_brake_required="
          << safety->has_emergency_brake_required()
          << " emergency_brake_required=" << safety->emergency_brake_required()
          << " has_decelerate=" << safety->has_decelerate()
          << " decelerate=" << safety->decelerate()
          << " has_decelerate_isvalid=" << safety->has_decelerate_isvalid()
          << " decelerate_isvalid=" << safety->decelerate_isvalid()
          << " has_safety_control_debug="
          << safety->has_safety_control_debug();
  }

  InformationStatistics(safety);

  return true;
}

void Safety::InformationStatistics(pnc::SafetyOutput* const safety) {
  auto risk_level = safety->risk_level();
  auto risk_type = safety->risk_type();

  if (risk_level == pnc::SafetyOutput::WARNING &&
      last_risk_level_ != pnc::SafetyOutput::WARNING) {
    if (risk_type == pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK ||
        risk_type == pnc::SafetyOutput::LON_SOCIAL_VEHICLE_RISK ||
        risk_type == pnc::SafetyOutput::LON_NOT_VEHICLE_RISK ||
        risk_type == pnc::SafetyOutput::LON_OCC_RISK) {
      lon_safety_warning_count_++;
    }
  }

  if (risk_level == pnc::SafetyOutput::IMMINENT_BRAKE &&
      last_risk_level_ != pnc::SafetyOutput::IMMINENT_BRAKE) {
    lon_safety_control_count_++;
  }

  last_risk_level_ = risk_level;

  ADEBUG << "lon_safety_warning_count: " << lon_safety_warning_count_
         << " , lon_safety_control_count: " << lon_safety_control_count_;
}

bool Safety::CheckInput() {
  if (!FLAGS_test_condition_flg &&
      local_view_.safety_related_obstacles->perception_obstacle().empty()) {
    AINFO << "obstacle is not exist. ";
    return true;
  }

  bool is_input_ok = true;
  const double now = pnc::Time::NowInSeconds();
  if (std::fabs(
          now -
          local_view_.safety_related_obstacles->header().timestamp_sec()) >
      FLAGS_obstacle_msg_delay_threshold) {
    AERROR
        << "Input localization is delay! delay time: "
        << now - local_view_.safety_related_obstacles->header().timestamp_sec();
    // Alarm::Instance()->AddErrorType(ErrorType::kLocalizationDelay);
    if (!FLAGS_ignore_obstacle_message_delay) {
      is_input_ok = false;
    }
  }

  return is_input_ok;
}

bool Safety::IsHNPStatusReady() {
  if (!local_view_.HNP_status->has_status()) {
    return false;
  }
  if (local_view_.HNP_status->status() == pnc::HNPStatus::HNP_OFF ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_REJECT ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_READY ||
      local_view_.HNP_status->status() == pnc::HNPStatus::HNP_FAILURE) {
    return false;
  }
  return true;
}

void Safety::FillHeader(pnc::SafetyOutput* const safety) {
  double now_time = pnc::Time::NowInSeconds();
  auto* header = safety->mutable_header();
  header->set_module_name("safety_control");
  header->set_timestamp_sec(now_time);
  if (local_view_.prediction_obstacles &&
      local_view_.prediction_obstacles->has_header()) {
    safety->mutable_header()->set_lidar_timestamp(
        local_view_.prediction_obstacles->header().lidar_timestamp());
    safety->mutable_header()->set_camera_timestamp(
        local_view_.prediction_obstacles->header().camera_timestamp());
    safety->mutable_header()->set_radar_timestamp(
        local_view_.prediction_obstacles->header().radar_timestamp());
  }
  header->set_sequence_num(++sequence_num_);
  // header->set_frame_id("vehicle");

  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_lon_distance_buffer(static_cast<double>(FLAGS_aes_lon_distance_buffer_for_test));
  debug->set_aes_lat_distance_buffer(static_cast<double>(FLAGS_aes_lat_distance_buffer_for_test));
  debug->set_aeb_lon_distance_buffer(static_cast<double>(FLAGS_longitudinal_distance_buffer_for_test));
  debug->set_target_obstacle_id(9999);
  // debug->set_aeb_target_obstacle_id(9999);
}

}  // namespace safety
}  // namespace deepway
