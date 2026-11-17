/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/dynamics/insufficient_braking_check.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "tasks/risk/dynamics/dynamics_monitor_util.h"

namespace deepway {
namespace safety_guardian {
namespace {

double ClampControlMass(double control_mass_kg,
                        const DynamicsMonitorConfig& config) {
  return std::clamp(control_mass_kg, config.control_mass_min_kg,
                    config.control_mass_max_kg);
}

double MassHoldSec(const DynamicsMonitorConfig& config) {
  return config.mass_diff_hold_sec > 0.0
             ? config.mass_diff_hold_sec
             : config.insufficient_braking_skip_timer_sec;  // legacy key
}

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

struct MassVerdict {
  bool active = false;
  bool skipped = false;
  bool cooldown_suppressed = false;
  const char* skip_reason = "";
  double control_mass = 0.0;
  double ebs_mass = 0.0;
  double mass_diff = 0.0;
  double mass_diff_ratio = 0.0;
  double hold_sec = 0.0;
  double cooldown_sec = 0.0;
};

MassVerdict EvalMassDiff(bool* warmup_done, std::size_t* warmup_count,
                         std::size_t* risk_count, double* alarm_cooldown_sec,
                         bool speed_ok, bool control_valid,
                         double control_mass_kg, const ChassisState& chassis,
                         double period_sec,
                         const DynamicsMonitorConfig& config) {
  MassVerdict out;
  if (alarm_cooldown_sec == nullptr) {
    out.skipped = true;
    out.skip_reason = "no_cooldown_state";
    return out;
  }

  // Tick C re-alert cooldown every period (wall/sim time via nominal period).
  if (*alarm_cooldown_sec > 0.0) {
    *alarm_cooldown_sec = std::max(0.0, *alarm_cooldown_sec - period_sec);
  }
  out.cooldown_sec = *alarm_cooldown_sec;

  if (!(*warmup_done)) {
    ++(*warmup_count);
    if ((*warmup_count) * period_sec <
        config.vehicle_mass_estimated_skip_timer_sec) {
      out.skipped = true;
      out.skip_reason = "warmup";
      *risk_count = 0;
      return out;
    }
    *warmup_done = true;
  }

  if (!control_valid || !chassis.valid) {
    out.skipped = true;
    out.skip_reason = !control_valid ? "no_control" : "invalid_chassis";
    *risk_count = 0;
    return out;
  }
  if (!speed_ok) {
    out.skipped = true;
    out.skip_reason = "low_speed";
    *risk_count = 0;
    return out;
  }

  // Raw masses: either side at 0 / non-positive → skip C (do not clamp 0 up).
  out.ebs_mass = chassis.ebs_vehicle_mass_kg;
  out.control_mass = control_mass_kg;
  if (!IsPositiveFinite(out.control_mass) || !IsPositiveFinite(out.ebs_mass)) {
    out.skipped = true;
    if (!IsPositiveFinite(out.control_mass) &&
        !IsPositiveFinite(out.ebs_mass)) {
      out.skip_reason = "zero_mass";
    } else if (!IsPositiveFinite(out.control_mass)) {
      out.skip_reason = "zero_control_mass";
    } else {
      out.skip_reason = "zero_ebs_mass";
    }
    *risk_count = 0;
    return out;
  }

  out.control_mass = ClampControlMass(control_mass_kg, config);
  out.mass_diff = out.control_mass - out.ebs_mass;
  out.mass_diff_ratio = out.mass_diff / out.control_mass;
  if (out.mass_diff_ratio > config.vehicle_mass_diff_ratio) {
    ++(*risk_count);
  } else {
    *risk_count = 0;
  }
  out.hold_sec = (*risk_count) * period_sec;
  const bool condition_active = out.hold_sec > MassHoldSec(config);
  if (!condition_active) {
    return out;
  }

  // Report once, then suppress until mass_diff_alarm_interval_sec elapses.
  const double interval = config.mass_diff_alarm_interval_sec;
  if (interval > 0.0 && *alarm_cooldown_sec > 0.0) {
    out.cooldown_suppressed = true;
    out.cooldown_sec = *alarm_cooldown_sec;
    return out;
  }
  out.active = true;
  if (interval > 0.0) {
    *alarm_cooldown_sec = interval;
    out.cooldown_sec = *alarm_cooldown_sec;
  }
  return out;
}

void FillBrakingTrigger(DynamicsMonitorCheckResult* result,
                        const TrackingVerdict& tracking,
                        const MassVerdict& mass, bool ebs_fault) {
  std::ostringstream reason;
  reason << "reason=";
  bool first = true;
  auto append = [&](const char* tag) {
    if (!first) {
      reason << ",";
    }
    reason << tag;
    first = false;
  };
  if (tracking.active) {
    append("tracking");
  }
  if (mass.active) {
    append("mass_diff");
  }
  if (ebs_fault) {
    append("ebs_fault");
  }
  reason << " " << result->info;

  result->triggered = true;
  result->code = "INSUFFICIENT_BRAKING_CAPACITY";
  result->reason = reason.str();
  if (tracking.active) {
    result->metric_name = "a_meas_minus_a_cmd";
    result->metric = tracking.a_meas - tracking.a_cmd;
    result->metric_unit = "m/s2";
  } else if (mass.active) {
    result->metric_name = "control_minus_ebs_mass_ratio";
    result->metric = mass.mass_diff_ratio;
    result->metric_unit = "";
  } else {
    result->metric_name = "ebs_fault";
    result->metric = 1.0;
    result->metric_unit = "";
  }
}

}  // namespace

void InsufficientBrakingCheck::Reset() {
  mass_warmup_done_ = false;
  mass_warmup_count_ = 0;
  tracking_risk_count_ = 0;
  tracking_had_intent_ = false;
  tracking_grace_elapsed_sec_ = 0.0;
  mass_risk_count_ = 0;
  mass_alarm_cooldown_sec_ = 0.0;
}

DynamicsMonitorCheckResult InsufficientBrakingCheck::Check(
    const ChassisState& chassis_state, bool ego_ax_valid,
    double ego_acceleration_mps2, double control_mass_kg, bool control_valid,
    bool control_decelerate_valid, double control_decelerate_mps2,
    bool sg_decelerate_valid, double sg_decelerate_mps2,
    const DynamicsMonitorConfig& config) {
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

  // B: ebs_fault 失效门（当帧；无车速/持续窗）。
  const bool ebs_fault = chassis_state.valid && chassis_state.ebs_fault;
  const TrackingVerdict tracking = EvalTracking(
      speed_ok, ax_ok, ego_acceleration_mps2, control_decelerate_valid,
      control_decelerate_mps2, sg_decelerate_valid, sg_decelerate_mps2,
      period_sec, &tracking_risk_count_, &tracking_had_intent_,
      &tracking_grace_elapsed_sec_, config);
  const MassVerdict mass = EvalMassDiff(
      &mass_warmup_done_, &mass_warmup_count_, &mass_risk_count_,
      &mass_alarm_cooldown_sec_, speed_ok, control_valid, control_mass_kg,
      chassis_state, period_sec, config);

  std::ostringstream info;
  info << "a_cmd=" << (tracking.have_a_cmd ? tracking.a_cmd : 0.0)
       << " a_meas=" << (ax_ok ? ego_acceleration_mps2 : 0.0)
       << " tracking_sec=" << tracking.hold_sec
       << " tracking_grace_sec=" << tracking.grace_sec
       << " in_grace=" << Yn(tracking.in_grace)
       << " control_mass_kg=" << mass.control_mass
       << " ebs_mass_kg=" << mass.ebs_mass
       << " mass_diff_kg=" << mass.mass_diff
       << " mass_diff_ratio=" << mass.mass_diff_ratio
       << " mass_diff_threshold_ratio=" << config.vehicle_mass_diff_ratio
       << " mass_sec=" << mass.hold_sec
       << " mass_cooldown_sec=" << mass.cooldown_sec
       << " ebs_fault=" << Yn(ebs_fault);
  if (mass.skipped) {
    info << " mass_skip=" << mass.skip_reason;
  }
  if (mass.cooldown_suppressed) {
    info << " mass_cooldown_suppressed=Y";
  }
  result.info = info.str();
  result.duration_sec = std::max(
      tracking.hold_sec, std::max(mass.hold_sec, ebs_fault ? period_sec : 0.0));

  if (ebs_fault || tracking.active || mass.active) {
    FillBrakingTrigger(&result, tracking, mass, ebs_fault);
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway
