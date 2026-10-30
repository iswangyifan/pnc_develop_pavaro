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
#include "tasks/risk/planning/planning_monitor_check.h"

namespace deepway {
namespace safety_guardian {

// Per-frame inputs for path-relative sway (A/B/C).
struct PlannerSwayContext {
  // LC PREPARE/ACTIVE, emergency pull-over LC stage, or exclusive turn signal.
  // When true, Check suppresses Type B/C only (Type A keeps updating).
  bool lane_change_intent_active = false;
  // HNP_CONTROL (hnp_work_status==3) only: Type A osc can fire. Outside HNP,
  // oscillators still update (B/C may use corner/yaw) but Type A is masked.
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

// OR of Type A osc / Type B joint-mag / Type C single-swing.
// Path-relative except yaw_rate. Intent gates B+C only.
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
  class ChannelOscillator {
   public:
    void Clear();
    void Update(double timestamp_sec, double raw_value,
                const SwayChannelConfig& channel,
                double pair_window_sec, double total_window_sec,
                double min_half_cycle_sec, PlannerSwayChannelDebug* out);

   private:
    struct Sample {
      double timestamp_sec = 0.0;
      double value = 0.0;
    };
    struct Event {
      double timestamp_sec = 0.0;
    };

    std::deque<Sample> samples_;
    std::vector<Event> events_;
    double filtered_ = 0.0;
    bool has_filtered_ = false;
    double last_left_exceed_time_sec_ = 0.0;
    double last_right_exceed_time_sec_ = 0.0;
    int state_ = 0;
  };

  void ClearCountingState();

  struct YawSample {
    double timestamp_sec = 0.0;
    double abs_yaw_dps = 0.0;
  };

  ChannelOscillator heading_;
  ChannelOscillator lat_;
  ChannelOscillator corner_;
  ChannelOscillator yaw_;
  std::size_t corner_dev_hold_frames_ = 0;
  std::size_t yaw_abs_hold_frames_ = 0;
  // Type B: corner_signed same-sign duration tracking.
  int corner_same_sign_ = 0;  // -1 / 0 / +1
  double corner_same_sign_start_sec_ = 0.0;
  bool has_corner_same_sign_start_ = false;
  // Type C: recent |yaw| samples for peak-in-window.
  std::deque<YawSample> yaw_abs_history_;
  // Type B/C curve suppress hold-until timestamp.
  double curve_suppress_until_sec_ = 0.0;
  bool has_curve_suppress_until_ = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
