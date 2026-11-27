/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/insufficient_braking_check.h"

#include <cmath>
#include <sstream>

#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {
namespace {

// Prefer the more urgent (more negative) of control / SG decelerate cmds.
bool ResolveACmd(bool control_decelerate_valid, double control_decelerate_mps2,
                 bool sg_decelerate_valid, double sg_decelerate_mps2,
                 double* a_cmd) {
  if (a_cmd == nullptr) {
    return false;
  }
  bool have = false;
  double cmd = 0.0;
  if (control_decelerate_valid && std::isfinite(control_decelerate_mps2)) {
    cmd = control_decelerate_mps2;
    have = true;
  }
  if (sg_decelerate_valid && std::isfinite(sg_decelerate_mps2)) {
    if (!have || sg_decelerate_mps2 < cmd) {
      cmd = sg_decelerate_mps2;
    }
    have = true;
  }
  *a_cmd = cmd;
  return have;
}

struct TrackingVerdict {
  bool active = false;
  double a_cmd = 0.0;
  double a_meas = 0.0;
  double hold_sec = 0.0;
  bool have_a_cmd = false;
  double grace_sec = 0.0;
  bool in_grace = false;
};

TrackingVerdict EvalTracking(bool speed_ok, bool ego_ax_valid,
                             double ego_acceleration_mps2,
                             bool control_decelerate_valid,
                             double control_decelerate_mps2,
                             bool sg_decelerate_valid,
                             double sg_decelerate_mps2, double period_sec,
                             std::size_t* risk_count, bool* had_intent,
                             double* grace_elapsed_sec,
                             const DynamicsMonitorConfig& config) {
  TrackingVerdict out;
  out.grace_sec = config.braking_tracking_grace_sec;
  out.have_a_cmd =
      ResolveACmd(control_decelerate_valid, control_decelerate_mps2,
                  sg_decelerate_valid, sg_decelerate_mps2, &out.a_cmd);

  const bool intent_ok =
      out.have_a_cmd && out.a_cmd <= config.braking_tracking_intent_mps2;
  if (!speed_ok || !intent_ok || !ego_ax_valid ||
      !std::isfinite(ego_acceleration_mps2)) {
    *risk_count = 0;
    *had_intent = false;
    *grace_elapsed_sec = 0.0;
    out.hold_sec = 0.0;
    out.active = false;
    out.in_grace = false;
    return out;
  }

  out.a_meas = ego_acceleration_mps2;
  const bool rising_edge = !(*had_intent);
  *had_intent = true;

  const double grace_cfg = config.braking_tracking_grace_sec;
  if (grace_cfg > 0.0) {
    if (rising_edge) {
      *grace_elapsed_sec = 0.0;
    }
    if (*grace_elapsed_sec < grace_cfg) {
      out.in_grace = true;
      *risk_count = 0;
      *grace_elapsed_sec += period_sec;
      out.hold_sec = 0.0;
      out.active = false;
      return out;
    }
  }

  // Insufficient: measured decel weaker than command by > margin.
  if (out.a_meas > out.a_cmd + config.braking_tracking_margin_mps2) {
    ++(*risk_count);
  } else {
    *risk_count = 0;
  }
  out.hold_sec = (*risk_count) * period_sec;
  out.active = out.hold_sec > config.braking_tracking_hold_sec &&
               config.braking_tracking_hold_sec >= 0.0;
  return out;
}

}  // namespace

void InsufficientBrakingCheck::Reset() {
  tracking_risk_count_ = 0;
  tracking_had_intent_ = false;
  tracking_grace_elapsed_sec_ = 0.0;
}

DynamicsMonitorCheckResult InsufficientBrakingCheck::Check(
    const ChassisState& chassis_state, bool ego_ax_valid,
    double ego_acceleration_mps2, bool control_decelerate_valid,
    double control_decelerate_mps2, bool sg_decelerate_valid,
    double sg_decelerate_mps2, const DynamicsMonitorConfig& config) {
  DynamicsMonitorCheckResult result;
  result.target_id = "insufficient_braking";
  if (!config.insufficient_braking_enabled) {
    result.info = "skip=disabled";
    Reset();
    return result;
  }

  const double period_sec = DynamicsNominalPeriodSec(config);
  const bool chassis_ok =
      chassis_state.valid && std::isfinite(chassis_state.speed_mps);
  const bool speed_ok =
      chassis_ok &&
      chassis_state.speed_mps > config.insufficient_braking_min_speed_mps;
  const bool ax_ok = ego_ax_valid && std::isfinite(ego_acceleration_mps2);

  const TrackingVerdict tracking = EvalTracking(
      speed_ok, ax_ok, ego_acceleration_mps2, control_decelerate_valid,
      control_decelerate_mps2, sg_decelerate_valid, sg_decelerate_mps2,
      period_sec, &tracking_risk_count_, &tracking_had_intent_,
      &tracking_grace_elapsed_sec_, config);

  std::ostringstream info;
  info << "a_cmd=" << (tracking.have_a_cmd ? tracking.a_cmd : 0.0)
       << " a_meas=" << (ax_ok ? ego_acceleration_mps2 : 0.0)
       << " tracking_sec=" << tracking.hold_sec
       << " tracking_grace_sec=" << tracking.grace_sec
       << " in_grace=" << Yn(tracking.in_grace);
  result.info = info.str();
  result.duration_sec = tracking.hold_sec;

  if (tracking.active) {
    result.triggered = true;
    result.code = "INSUFFICIENT_BRAKING_CAPACITY";
    result.reason = std::string("reason=tracking ") + result.info;
    result.metric_name = "a_meas_minus_a_cmd";
    result.metric = tracking.a_meas - tracking.a_cmd;
    result.metric_unit = "m/s2";
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
