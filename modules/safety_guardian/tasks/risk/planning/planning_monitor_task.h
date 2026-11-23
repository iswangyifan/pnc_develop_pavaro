/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_

#include <cstdint>
#include <memory>
#include <string>

#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/risk/planning/planner_crosslane_check.h"
#include "tasks/risk/planning/planner_hard_steering_check.h"
#include "tasks/risk/planning/planner_road_departure_check.h"
#include "tasks/risk/planning/planner_sway_check.h"
#include "tasks/task.h"

namespace deepway {
namespace safety_guardian {

class PlanningMonitorTask : public Task {
 public:
  explicit PlanningMonitorTask(
      const std::shared_ptr<DependencyInjector>& injector);
  ~PlanningMonitorTask() override = default;

  bool Init() override;
  void Reset() override;
  bool Execute(Frame* frame, GuardianOutput* output) override;

 private:
  void RecordIssue(const PlanningMonitorCheckResult& result,
                   Frame* frame) const;
  PlanningMonitorCheckResult HoldIssue(
      TriggeredIssueHold<PlanningMonitorCheckResult>* hold,
      const PlanningMonitorCheckResult& raw, double timestamp_sec);
  // Stateful curve gate for the predicted road-departure channel. Returns true
  // while the ego-lane centerline ahead is a curve (with hysteresis and lane-id
  // hand-over hold).
  bool UpdateCurveGate(const Frame& frame,
                       const RoadDepartureCurveGateConfig& config);
  // Publishes the curve gate state, this frame's cap decision and the
  // planning-trajectory cross-check verdict so a missed suppression or a
  // deferred escalation can be diagnosed from the debug JSONL instead of the
  // reason string.
  void FillRoadDepartureDebug(Frame* frame, bool gate_active,
                              const std::string& cap_reason,
                              const PlanningMonitorCheckResult& reported,
                              bool toll_suppressed,
                              bool toll_in_scenario) const;

  // Suppresses the road departure while planning runs the toll-gate scenario,
  // and for `road_departure_toll_buffer_m` of travelled distance after it ends:
  // the queue at the booth and the stop that follows happen next to the same
  // AVM edge, after planning has already left the scenario. A missing or stale
  // /pnc/planning drops the hold -- an old scenario is not evidence about where
  // the ego is now. Returns true for every frame the scenario route suppresses;
  // `in_scenario` reports whether this frame's own message carried the scenario.
  struct TollScenarioHold {
    bool active = false;
    // Distance driven (m) since the scenario last matched.
    double traveled_m = 0.0;
    double last_timestamp_sec = -1.0;
  };
  bool UpdateTollScenarioHold(const Frame& frame,
                              const PlanningMonitorConfig& config,
                              double topic_timeout_sec, bool* in_scenario);

  struct CurveGateState {
    bool active = false;
    bool has_lane_id = false;
    int32_t lane_id = 0;
    double lane_id_change_sec = -1.0;
    double enter_since_sec = -1.0;
    double exit_since_sec = -1.0;
    double last_valid_sec = -1.0;
    // +1 left turn, -1 right turn, 0 unknown/straight. The gate only caps the
    // departure on the inside of the turn (inner corner cut).
    int inside_side = 0;
    // 1 lane center, 2 lane reference line, 3 right boundary, 4 left boundary,
    // 5 4 s projected trajectory, 6 planning path curvature, 7 ego motion
    // curvature (v / |yaw rate|), 0 none.
    int source = 0;
    // Consecutive frames the instantaneous sources (6/7) stayed inside
    // enter_radius_m; debounces single-sample yaw-rate noise.
    std::size_t extra_curve_frames = 0;
    // Last valid radius used for the enter/exit decision (m). Diagnostic only:
    // it is surfaced in the road-departure reason so an "arming" frame can be
    // told apart from a real straight-road frame without a rebuild.
    bool radius_valid = false;
    double radius_m = 0.0;
  };
  CurveGateState curve_gate_;
  TollScenarioHold toll_hold_;

  PlannerSwayCheck sway_check_;
  PlannerCrosslaneCheck crosslane_check_;
  PlannerHardSteeringCheck hard_steering_check_;
  PlannerRoadDepartureCheck road_departure_check_;
  TriggeredIssueHold<PlanningMonitorCheckResult> sway_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> sway_brake_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> crosslane_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> hard_steering_hold_;
  TriggeredIssueHold<PlanningMonitorCheckResult> road_departure_hold_;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_TASK_H_
