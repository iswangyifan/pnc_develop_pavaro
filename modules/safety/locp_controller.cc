/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "locp_controller.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"

namespace deepway {
namespace safety {

bool LocpController::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lat obstacle collision prevention init error. ";
    return false;
  }

  state_machine_.Init(config_);

  double max_offset_with_boundary = 0.5;
  double max_offset_no_boundary = 0.3;
  double duration_base = 1.2;
  double duration_speed_factor = 0.005;

  quintic_polynomial_planner_ =
      TrajectoryPlanner(max_offset_with_boundary, max_offset_no_boundary,
                        duration_base, duration_speed_factor);

  const double wheel_base = 5.175;
  double dt = 1.0 / FLAGS_safety_loop_rate;
  cascade_pid_ = CascadePid(wheel_base, dt);
  AINFO << "locp init success. ";
  return true;
}

bool LocpController::Process(const LocalView& local_view,
                             pnc::SafetyOutput* const safety) {
  if (!config_.enable_locp_function()) {
    AINFO << "skip LocpController by config.";
    return true;
  }

  // 0. input messge
  local_view_ = local_view;
  ADEBUG << "sequence number: " << safety->header().sequence_num();

  // safety related obstacle
  if (!local_view_.safety_related_obstacles->has_header()) {
    AERROR << "Input obstacle is not ready!";
    // safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
  }

  // occ polygen
  if (!local_view_.occ_detection->has_header()) {
    AERROR << "occ polygen is not ready!";
    // safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
  }

  // 1. lat risk level, set input value

  // 2. state machine
  state_machine_.Update(input_, output_);

  if (output_.state != last_state_) {
    AINFO << "State changed to " << static_cast<int>(output_.state);
    last_state_ = output_.state;
  }

  // process according to state machine
  if (output_.state < LocpState::WARNING) {
    AINFO << "no lateral risk ";
    safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
  } else if (output_.state == LocpState::WARNING ||
             output_.state == LocpState::ASSIST_READY) {
    AWARN << "lateral warning state. ";
    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  } else if (output_.state == LocpState::ACTIVE ||
             output_.state == LocpState::HOLD ||
             output_.state == LocpState::RECOVER) {
    // 3. state trajectory planner
    double y0 = 0.0;
    double vy0 = 0.0;
    double ay0 = 0.0;
    double desired_d = 0.3;
    double v_kph = 20;
    bool boundary_valid = false;
    double max_left_allowed = 0.0;
    double max_right_allowed = 0.0;

    if (!quintic_polynomial_planner_.GenerateTrajectory(
            y0, vy0, ay0, desired_d, v_kph, boundary_valid, max_left_allowed,
            max_right_allowed)) {
      AERROR << "quintic_polynomial_planner failed ! ";
      return false;
    } else {
      AINFO << "trajectory duration: "
            << quintic_polynomial_planner_.GetDuration()
            << "trajectory target offset: "
            << quintic_polynomial_planner_.GetTargetOffset();
    }

    // 4. lateral pid controller
    double y_ref = 0.0;
    double ay_ref = 0.0;
    double y_act = 0.0;
    double psi_act = 0.0;
    double v_mps = 0.0;
    cascade_pid_.Compute(y_ref, ay_ref, y_act, psi_act, v_mps);

    safety->set_risk_type(pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_emergency_steering_required(
        config_.emergency_steering_required());
    safety->set_steering(config_.steering());
    safety->set_steering_rate(config_.steering_rate());
    safety->set_steering_isvalid(config_.steering_isvalid());

    // 5. dec command
  }

  AINFO << "locp risk_level: " << safety->risk_level()
        << " ,emergency_steering_required: "
        << safety->emergency_steering_required();
  return true;
}

pnc::SafetyOutput::RiskLevel LocpController::ComputeRisk() {
  return pnc::SafetyOutput::NO_RISK;
}

void LocpController::GenerateTrajectory() {}

void LocpController::Reset() {}

}  // namespace safety
}  // namespace deepway
