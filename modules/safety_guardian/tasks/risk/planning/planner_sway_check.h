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

// Per-frame inputs for four-channel path-relative sway detection.
struct PlannerSwayContext {
  bool lane_change_intent_active = false;
  const std::vector<WorldModelTrajectoryPoint>* planning_path = nullptr;
  double ego_front_offset_m = 6.521;
  double ego_rear_offset_m = 1.454;
  double ego_half_width_m = 1.3;
};

// Detects ego sway as OR of: Type A oscillation (heading/lat/corner/yaw),
// Type B joint magnitude (corner_mag ∧ yaw_mag, short same-sign), Type C
// single large half-cycle. Path-relative except yaw_rate.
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
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNER_SWAY_CHECK_H_
