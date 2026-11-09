/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_

#include "common/config/safety_guardian_config.h"
#include "common/types/ego_state.h"
#include "tasks/risk/planning/planning_curve_suppress.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Path curvature: peak κ for curve suppress / limit scales; near κ for residual
// feedforward (hard_steering_ff_kappa_look_ahead_sec).
struct HardSteeringContext {
  // Peak |κ| in sway_curve_kappa_look_ahead_sec: curve suppress + κ scales.
  double path_kappa = 0.0;
  bool path_kappa_valid = false;
  // Peak |κ| in hard_steering_ff_kappa_look_ahead_sec: residual feedforward only.
  double ff_kappa = 0.0;
  bool ff_kappa_valid = false;
  double wheelbase_m = 5.0;
  double steering_ratio = 18.0;
  // Same ResolveLaneChangeIntentActive as sway B/C: LC / turn signal / path
  // residual. When true, Check clears both timers and returns without alarm.
  bool lane_change_intent_active = false;
};

// Chassis handwheel hard-steering: angle residual gate OR steer-rate gate.
// WARNING only (no IMMINENT / brake). Gates accumulate independently.
// Suppress on sharp curve via sway_type_b_curve_kappa_on / hold
// (ResolveSwayPeakPathKappa on path_kappa), and on lane-change intent
// (full early return). Residual ff uses ff_kappa (near look-ahead).
class PlannerHardSteeringCheck {
 public:
  PlannerHardSteeringCheck() = default;

  void Reset();
  // speed_mps is chassis speed when chassis is present, else localization.
  PlanningMonitorCheckResult Check(double timestamp_sec, double speed_mps,
                                   const ChassisState& chassis_state,
                                   const PlanningMonitorConfig& config,
                                   const HardSteeringContext* context);

 private:
  // Per-frame resolved measures / limits before timer accumulate.
  struct FrameMeasures {
    double speed_kph = 0.0;
    double steer_angle_deg = 0.0;
    double steer_rate_dps = 0.0;
    double path_kappa = 0.0;  // peak look-ahead (suppress / scales)
    double ff_kappa = 0.0;    // near look-ahead (residual ff)
    bool ff_kappa_valid = false;
    double feedforward_deg = 0.0;  // NaN when unused
    double angle_measure_deg = 0.0;  // NaN when angle gate off
    double angle_limit_deg = 0.0;    // NaN when angle gate off
    double rate_limit_dps = 0.0;
    double rate_scale = 1.0;
    double residual_scale = 1.0;
    bool angle_exceeded = false;
    bool rate_exceeded = false;
  };

  void ClearTimers();

  // Returns false when enabled/inputs/speed fail; clears timers on fail.
  bool PassesInputGate(double speed_mps, const ChassisState& chassis_state,
                       const PlanningMonitorConfig& config);

  FrameMeasures ResolveMeasures(double speed_mps,
                                const ChassisState& chassis_state,
                                const PlanningMonitorConfig& config,
                                const HardSteeringContext* context) const;

  void AccumulateTimers(double timestamp_sec,
                        const PlanningMonitorConfig& config,
                        bool angle_exceeded, bool rate_exceeded);

  void FillResult(const FrameMeasures& measures,
                  const PlanningMonitorConfig& config,
                  PlanningMonitorCheckResult* result) const;

  double angle_continuous_sec_ = 0.0;
  double rate_continuous_sec_ = 0.0;
  double last_timestamp_sec_ = 0.0;
  bool has_last_timestamp_ = false;
  PlanningCurveSuppressGate curve_suppress_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_HARD_STEERING_CHECK_H_
