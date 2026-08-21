/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_arbitrator.h"

#include <algorithm>
#include "common/logger.h"
#include "common/safety_gflags.h"

namespace deepway {
namespace safety {

void SafetyArbitrator::Process(const pnc::SafetyOutput& lon_safety_output,
                               const pnc::SafetyOutput& locp_output,
                               const pnc::SafetyOutput& eaes_output,
                               pnc::SafetyOutput* const safety_output) const {
  if (safety_output == nullptr) {
    return;
  }

  const bool has_lon_control = HasLongitudinalControl(lon_safety_output);
  const bool has_eaes_lon_control = HasLongitudinalControl(eaes_output);

  if (has_lon_control || has_eaes_lon_control) {
    const pnc::SafetyOutput* selected_lon_output = nullptr;
    if (has_eaes_lon_control) {
      selected_lon_output = &eaes_output;
    } else if (has_lon_control) {
      selected_lon_output = &lon_safety_output;
    }

    safety_output->set_decelerate(selected_lon_output->decelerate());
    safety_output->set_decelerate_isvalid(
        !selected_lon_output->has_decelerate_isvalid() ||
        selected_lon_output->decelerate_isvalid());
    safety_output->set_emergency_brake_required(
        selected_lon_output->emergency_brake_required());
  }

  const pnc::SafetyOutput* selected_lat_output = nullptr;
  if (HasLateralControl(eaes_output)) {
    selected_lat_output = &eaes_output;
  } else if (HasLateralControl(locp_output)) {
    selected_lat_output = &locp_output;
  }

  if (selected_lat_output != nullptr) {
    safety_output->set_steering(selected_lat_output->steering());
    safety_output->set_steering_rate(selected_lat_output->steering_rate());
    safety_output->set_steering_isvalid(
        !selected_lat_output->has_steering_isvalid() ||
        selected_lat_output->steering_isvalid());
    safety_output->set_emergency_steering_required(
        selected_lat_output->emergency_steering_required());
  }

  if (lon_safety_output.has_safety_control_debug()) {
    safety_output->mutable_safety_control_debug()->MergeFrom(
        lon_safety_output.safety_control_debug());
  }
  if (locp_output.has_safety_control_debug()) {
    safety_output->mutable_safety_control_debug()->MergeFrom(
        locp_output.safety_control_debug());
  }
  if (eaes_output.has_safety_control_debug()) {
    safety_output->mutable_safety_control_debug()->MergeFrom(
        eaes_output.safety_control_debug());
  }

  if (lon_safety_output.has_error_code() &&
      lon_safety_output.error_code() != pnc::SafetyOutput::NO_ERROR_CODE) {
    safety_output->set_error_code(lon_safety_output.error_code());
  } else if (locp_output.has_error_code() &&
             locp_output.error_code() != pnc::SafetyOutput::NO_ERROR_CODE) {
    safety_output->set_error_code(locp_output.error_code());
  } else if (eaes_output.has_error_code() &&
             eaes_output.error_code() != pnc::SafetyOutput::NO_ERROR_CODE) {
    safety_output->set_error_code(eaes_output.error_code());
  }

  pnc::SafetyOutput::RiskLevel risk_level = pnc::SafetyOutput::NO_RISK;
  if (HasRisk(lon_safety_output)) {
    risk_level = MaxRiskLevel(risk_level, lon_safety_output.risk_level());
  }
  if (HasRisk(locp_output)) {
    risk_level = MaxRiskLevel(risk_level, locp_output.risk_level());
  }
  if (HasRisk(eaes_output)) {
    risk_level = MaxRiskLevel(risk_level, eaes_output.risk_level());
  }
  safety_output->set_risk_level(risk_level);

  const bool has_lon_risk = HasRisk(lon_safety_output);
  const bool has_locp_risk = HasRisk(locp_output);
  const bool has_eaes_risk = HasRisk(eaes_output);

  if (has_eaes_risk && IsLateralRisk(eaes_output)) {
    safety_output->set_risk_type(eaes_output.risk_type());
  } else if (has_lon_risk && has_locp_risk) {
    safety_output->set_risk_type(pnc::SafetyOutput::LON_LAT_RISK);
  } else if (has_locp_risk && IsLateralRisk(locp_output)) {
    safety_output->set_risk_type(locp_output.risk_type());
  } else if (has_lon_risk) {
    safety_output->set_risk_type(lon_safety_output.risk_type());
  } else {
    safety_output->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
  }

  if (!FLAGS_enable_safety_control_request) {
    safety_output->set_emergency_steering_required(false);
    safety_output->set_emergency_brake_required(false);
  }
  AINFO << "SafetyArbitrator: risk_type="
        << safety_output->risk_type()
        << ", risk_level=" << safety_output->risk_level()
        << ", emergency_steering_required="
        << safety_output->emergency_steering_required()
        << ", emergency_brake_required="
        << safety_output->emergency_brake_required();
}

bool SafetyArbitrator::HasLongitudinalControl(
    const pnc::SafetyOutput& safety_output) const {
  return safety_output.has_decelerate() &&
         (!safety_output.has_decelerate_isvalid() ||
          safety_output.decelerate_isvalid());
}

bool SafetyArbitrator::HasLateralControl(
    const pnc::SafetyOutput& safety_output) const {
  return (safety_output.has_steering() || safety_output.has_steering_rate() ||
          safety_output.emergency_steering_required() ||
          safety_output.steering_isvalid()) &&
         (!safety_output.has_steering_isvalid() ||
          safety_output.steering_isvalid());
}

bool SafetyArbitrator::HasRisk(const pnc::SafetyOutput& safety_output) const {
  return safety_output.has_risk_level() &&
         safety_output.risk_level() != pnc::SafetyOutput::NO_RISK;
}

bool SafetyArbitrator::IsLateralRisk(
    const pnc::SafetyOutput& safety_output) const {
  if (!safety_output.has_risk_type()) {
    return false;
  }
  return safety_output.risk_type() == pnc::SafetyOutput::LAT_VEHICLE_RISK ||
         safety_output.risk_type() == pnc::SafetyOutput::LAT_NOT_VEHICLE_RISK ||
         safety_output.risk_type() == pnc::SafetyOutput::LON_LAT_RISK ||
         safety_output.risk_type() == pnc::SafetyOutput::AES_LON_RISK;
}

pnc::SafetyOutput::RiskLevel SafetyArbitrator::MaxRiskLevel(
    pnc::SafetyOutput::RiskLevel lhs,
    pnc::SafetyOutput::RiskLevel rhs) const {
  return static_cast<pnc::SafetyOutput::RiskLevel>(
      std::max(static_cast<int>(lhs), static_cast<int>(rhs)));
}

}  // namespace safety
}  // namespace deepway
