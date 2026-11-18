/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_

#include <cstddef>
#include <deque>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/debug/planner_sway_debug.h"
#include "common/ego/ego_model.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/planning/planning_curve_suppress.h"
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Per-frame inputs for path-relative sway (A / B / C).
struct PlannerSwayContext {
  // ResolveLaneChangeIntentActive: planning LC PREPARE/ACTIVE / pull-over LC
  // stage, ego turn signal, or path kappa residual. No lead. Suppresses Type
  // B/C only; Type A oscillators keep updating.
  bool lane_change_intent_active = false;
  // When HnpControlGraceGate has not released (non-CONTROL or enter grace):
  // reset Type A oscillators and mask Type A warn/brake. Type B mag still
  // evaluates; Type C corner.events are cleared with the shared corner osc.
  bool suppress_type_a = false;
  // Prefer raw planning.trajectory (not control_adjusted).
  const std::vector<WorldModelTrajectoryPoint>* planning_path = nullptr;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  double ego_half_width_m = 1.3;
  // Peak |κ| for Type B/C curve suppress.
  double path_kappa = 0.0;
  bool path_kappa_valid = false;
};

// Path-relative sway: Type A osc (≥2 of heading/lat/corner) OR Type B joint-mag
// OR Type C single-swing. Level-2 upgrade only from A or B warn + brake gates
// (Type C stays WARNING). Intent gates B/C only.
class PlannerSwayCheck {
 public:
  PlannerSwayCheck() = default;

  void Reset();
  PlanningMonitorCheckResult Check(double timestamp_sec,
                                   const EgoModel& ego_model,
                                   const PlanningMonitorConfig& config,
                                   const PlannerSwayContext& context,
                                   PlannerSwayDebug* debug = nullptr);

 private:
  // Signed-threshold oscillator used by Type A (and corner events for Type C).
  class ChannelOscillator {
   public:
    void Clear();
    void Update(double timestamp_sec, double raw_value,
                const SwayChannelConfig& channel, double pair_window_sec,
                double total_window_sec, double min_half_cycle_sec,
                PlannerSwayChannelDebug* out);

   private:
    struct Sample {
      double timestamp_sec = 0.0;
      double value = 0.0;
    };
    struct Event {
      double timestamp_sec = 0.0;
    };

    // side: 1 = left (+thresh), 2 = right (-thresh). Same transitions as the
    // former duplicated left/right branches.
    void HandleSideExceed(int side, double timestamp_sec,
                          double pair_window_sec, double min_half_cycle_sec);

    std::deque<Sample> samples_;
    std::vector<Event> events_;
    double filtered_ = 0.0;
    bool has_filtered_ = false;
    double last_left_exceed_time_sec_ = 0.0;
    double last_right_exceed_time_sec_ = 0.0;
    int state_ = 0;  // 0 idle, 1 left, 2 right
  };

  struct SwayGeometry {
    bool path_valid = false;
    bool tracking_valid = false;
    bool corner_valid = false;
    double corner_excess = 0.0;
    double corner_signed_excess = 0.0;
  };

  // Intermediate warn flags for fired tags (EvaluateLevels → FillFiredAndResult).
  struct LevelEval {
    bool suppress_bc = false;
    bool warn_heading = false;
    bool warn_lat = false;
    bool warn_corner_osc = false;
    bool warn_corner_mag = false;
    bool warn_yaw_mag = false;
    bool warn_osc = false;
    bool warn_mag_both = false;
    bool warn_single_swing = false;
  };

  struct YawSample {
    double timestamp_sec = 0.0;
    double abs_yaw_dps = 0.0;
  };

  void ClearCountingState();

  SwayGeometry FillGeometry(const EgoModel& ego_model,
                            const PlannerSwayContext& context,
                            PlannerSwayDebug* dbg) const;

  void UpdateTypeAOscillators(double timestamp_sec,
                              const PlanningMonitorConfig& config,
                              const SwayGeometry& geom, bool suppress_type_a,
                              PlannerSwayDebug* dbg);

  void UpdateMagHolds(double timestamp_sec, const EgoModel& ego_model,
                      const PlanningMonitorConfig& config,
                      const SwayGeometry& geom, PlannerSwayDebug* dbg);

  void UpdateSameSignBlock(double timestamp_sec,
                           const PlanningMonitorConfig& config,
                           const SwayGeometry& geom, PlannerSwayDebug* dbg);

  void UpdateCurveSuppress(double timestamp_sec,
                           const PlanningMonitorConfig& config,
                           const PlannerSwayContext& context,
                           PlannerSwayDebug* dbg);

  LevelEval EvaluateLevels(const PlanningMonitorConfig& config,
                           const PlannerSwayContext& context,
                           const SwayGeometry& geom, PlannerSwayDebug* dbg);

  void FillFiredAndResult(const LevelEval& levels, PlannerSwayDebug* dbg,
                          PlanningMonitorCheckResult* result) const;

  // Type A oscillators.
  ChannelOscillator heading_;
  ChannelOscillator lat_;
  ChannelOscillator corner_;

  // Mag hold counters (Type B warn; brake is instantaneous).
  std::size_t corner_dev_hold_frames_ = 0;
  std::size_t yaw_abs_hold_frames_ = 0;

  // Type B same-sign run of corner_signed (-1 / 0 / +1).
  int corner_same_sign_ = 0;
  double corner_same_sign_start_sec_ = 0.0;
  bool has_corner_same_sign_start_ = false;

  // Type C recent |yaw| for peak-in-window.
  std::deque<YawSample> yaw_abs_history_;

  // Type B/C curve suppress (shared gate with hard steering).
  PlanningCurveSuppressGate curve_suppress_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
