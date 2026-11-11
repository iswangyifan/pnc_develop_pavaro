/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_

#include <string>

namespace deepway {
namespace safety_guardian {

struct PlanningMonitorCheckResult {
  bool triggered = false;
  bool brake_triggered = false;
  std::string code;
  std::string side;
  std::string target_id;
  std::string reason;
  std::string metric_name;
  double metric = 1.0e9;
  std::string metric_unit;
  double duration_sec = 0.0;
  // Predicted future road-departure TTC (seconds). > 0 means the departure
  // was detected from yaw-rate trajectory projection, not current geometry.
  double predicted_ttc_sec = 1.0e9;
  // Current-body channels (lane / freespace / OCC guardrail) fired this frame.
  // The curve gate must never cap a current-body departure.
  bool current_body_hit = false;
  // Signed lateral exceed of the winning channel (m). Used by the curve gate
  // to distinguish a marginal corner cut from a real departure.
  double exceed_m = 0.0;
  // The winning side's physical road boundary is untrusted because the LEAD
  // vehicle is already well beyond it (map -> no-map transition). The hit is
  // still reported, but the ledger severity is capped at WARNING so ELKA
  // cannot arm on an edge that cannot be a real road edge ahead.
  bool boundary_geometry_untrusted = false;

  // Platoon-follow low-speed plan-hug: the ego closely tracks a valid LEAD in
  // platoon follow below a crawl speed, and the planning trajectory itself
  // crosses the same-side boundary while the ego faithfully follows that plan
  // (small lateral error). The departure is then the commanded follow behaviour,
  // not an unintended road exit, so the ledger severity is capped at WARNING and
  // ELKA cannot arm. Control not in place / no plan / non-lane channel / not
  // platoon / over speed / far LEAD all keep ELK armed.
  bool platoon_follow_plan_hug = false;

  // --- Narrow-corridor (no lateral escape room) ---
  // Both measured road boundaries sit within the narrow-corridor clearance
  // limit of the body on their own side, the body is still fully between them,
  // and no harder channel (freespace / OCC guardrail) fired. There is then
  // nowhere for ELK to steer to and the warning is boundary noise, so
  // PlanningMonitorTask drops the road departure outright: no alarm, no issue,
  // no ledger evidence. Published every frame the check runs, including when the
  // feature is off or the frame is not triggered, so a silent frame is still
  // explainable.
  bool narrow_corridor_no_escape = false;
  // Side clearances (m) behind that verdict; only meaningful when
  // `narrow_corridor_clearance_valid` (both sides measured this frame).
  bool narrow_corridor_clearance_valid = false;
  double narrow_left_room_m = 0.0;
  double narrow_right_room_m = 0.0;

  // --- Planning-trajectory cross-check (dual-trajectory gate for ELKA) ---
  // `plan_trajectory_available`: the planning trajectory was present and could
  // be projected, so its verdict is meaningful this frame.
  // `plan_trajectory_risk`: the planning body crosses / enters the margin of a
  // road boundary. When the trajectory is unavailable this stays true so a
  // missing plan can never defer escalation (fail-safe).
  // `plan_ttc_sec` / `plan_exceed_m`: earliest hit of that channel.
  // `plan_clear_deferred`: this frame had a yaw-rate (or current-body) hit, the
  // plan was clear, and the escalation was therefore held back to WARNING.
  bool plan_trajectory_available = false;
  bool plan_trajectory_risk = true;
  double plan_ttc_sec = 1.0e9;
  double plan_exceed_m = 0.0;
  bool plan_clear_deferred = false;
  // Raw yaw-rate channel verdict for THIS frame, before any plan-clear delay and
  // before the report-window filter. Diagnostic only: severity always comes
  // from predicted_ttc_sec, exactly like the curve gate. `raw_predicted_hit` is
  // the reported (window-filtered) hit; `raw_predicted_ttc_sec` keeps the
  // earliest hit even when it fell outside the report window, so a frame that
  // looks silent in the ledger is still explainable.
  bool raw_predicted_hit = false;
  double raw_predicted_ttc_sec = 1.0e9;
  double raw_predicted_exceed_m = 0.0;
  // The plan was the safer verdict on this predicted-only hit. Such a hit may
  // still arm ELKA (IMMINENT) but never escalates to CRITICAL: CRITICAL raises
  // the ELKA target-l slew to the escape rate, which is only justified when the
  // plan predicts the departure too. Applies to every plan-clear frame,
  // including the ones that pass the raised threshold thanks to the release
  // TTC.
  bool cap_severity_at_imminent = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_PLANNING_PLANNING_MONITOR_CHECK_H_
