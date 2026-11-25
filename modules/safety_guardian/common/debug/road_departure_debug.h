/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_ROAD_DEPARTURE_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_ROAD_DEPARTURE_DEBUG_H_

#include <cstdint>
#include <string>

namespace deepway {
namespace safety_guardian {

// Curve gate state for the predicted road-departure channel
// (PlanningMonitorTask::UpdateCurveGate).
//
// The gate caps a predicted-only, small, inside-of-turn departure at WARNING so
// ELKA cannot arm on a normal long-wheelbase corner cut. A missed suppression
// used to be diagnosable only from the free-text issue reason; publishing the
// radius, the arming progress and the cap decision makes it observable in the
// JSONL.
struct RoadDepartureDebug {
  bool gate_enabled = false;
  bool gate_active = false;
  // Radius estimation of the ego-lane geometry ahead.
  bool radius_valid = false;
  double radius_m = 0.0;
  int lane_id = 0;
  bool has_lane_id = false;
  // 1 lane center, 2 lane reference line, 3 right boundary, 4 left boundary,
  // 5 4 s projected trajectory, 0 none.
  int geometry_source = 0;
  // +1 left turn, -1 right turn, 0 unknown / straight.
  int inside_side = 0;
  // Seconds the radius has been continuously below enter_radius_m; 0 when not
  // arming. Reaching enter_hold_sec turns gate_active on.
  double arming_sec = 0.0;
  // Cap decision of this frame: true only when the departure was capped.
  bool capped = false;
  // ok / off / arming / no_geometry / outside / body_hit / large_exceed.
  std::string cap_reason;
  // LEAD-crossed boundary untrust. `leader_untrust_side` is "left"/"right"/""
  // and names the side whose physical road boundary was declared untrusted
  // because the LEAD is already well beyond it. The window fields describe
  // where that decision applies (ego-frame x, metres).
  bool leader_untrust_enabled = false;
  std::string leader_untrust_side;
  double leader_untrust_begin_m = 0.0;
  double leader_untrust_end_m = 0.0;
  double leader_untrust_beyond_m = 0.0;
  double leader_x_m = 0.0;
  double leader_y_m = 0.0;
  bool leader_valid = false;
  // True when this frame's reported road departure was capped to WARNING
  // because its side is untrusted.
  bool geometry_untrusted = false;

  // True when the departure was capped to WARNING by the platoon-follow
  // low-speed plan-hug guard: the ego closely tracks a valid LEAD in platoon
  // follow below a crawl speed and the planning trajectory itself crosses this
  // same-side boundary while the ego follows that plan (small tracking error).
  bool platoon_plan_hug = false;

  // True when this frame's road departure was dropped outright because both
  // measured road boundaries sit within the narrow-corridor clearance limit of
  // the body: a body-width corridor gives ELK no direction to steer to and the
  // warning is boundary noise, so neither the alarm nor the evidence is raised.
  // The room fields carry the clearance of THIS frame and stay published even
  // when nothing was suppressed; `narrow_clearance_valid` is false when one side
  // has no measured boundary, which is also when nothing is ever suppressed.
  bool narrow_corridor = false;
  bool narrow_clearance_valid = false;
  double narrow_left_room_m = 0.0;
  double narrow_right_room_m = 0.0;

  // --- Lane-marking quality gate (whole boundary geometry unusable) ---
  // `lane_quality_untrusted` marks a frame whose road departure was dropped
  // outright because at least one perception lane_mark reported quality ==
  // MARKING_INVALID: the EM road boundary comes from that same lane perception,
  // so every edge is unusable. Unlike the narrow corridor this covers every
  // channel, freespace and OCC guardrail included. The counts describe this
  // frame's em_lanes and stay published even when nothing was suppressed.
  bool lane_quality_gate_enabled = false;
  bool lane_quality_untrusted = false;
  int lane_mark_count = 0;
  int lane_mark_invalid_count = 0;

  // --- Toll plaza gate (whole road departure dropped) ---
  // True when this frame's road departure was dropped outright because the ego
  // is inside a toll plaza: either the map mark reports the toll scene, or
  // planning runs the toll-gate scenario (including its post-exit distance
  // hold). The AVM road boundary of a plaza runs beside the body and the
  // corridor leaves ELK nowhere to steer to, so neither the alarm nor the
  // evidence is raised. `toll_scenario` is the narrower statement: this frame's
  // planning message itself carried the toll-gate scenario, so a frame held
  // alive after the exit reads toll_suppressed with toll_scenario false.
  bool toll_suppressed = false;
  bool toll_scenario = false;

  // --- Planning-trajectory cross-check (dual-trajectory gate for ELKA) ---
  // The yaw-rate extrapolation can report the outer front corner leaving the
  // lane on a curve entry while the main function is already steering back.
  // These fields publish that comparison so a deferred (or not deferred)
  // escalation can be explained from the JSONL without re-deriving the
  // geometry:
  //   plan_cross_check_enabled : the feature switch was on this frame
  //   plan_available           : the planning trajectory was present/usable
  //   plan_risk                : the planning body reached a boundary inside
  //                              road_departure_plan_imminent_ttc_sec (true
  //                              when unavailable: fail-safe)
  //   plan_ttc_sec             : earliest planning-channel hit (>=1e9 = none)
  //   plan_exceed_m            : signed exceed of that hit
  //   plan_tracking_ok         : |tracking_lateral_error_m| within the trust
  //                              limit, i.e. the plan is the path the ego is
  //                              actually following
  //   tracking_error_m         : the value judged above (m)
  //   escalate_deferred        : this frame was reported but held at WARNING
  //                              because the plan was the safer verdict
  bool plan_cross_check_enabled = false;
  bool plan_available = false;
  bool plan_risk = true;
  double plan_ttc_sec = 1.0e9;
  double plan_exceed_m = 0.0;
  bool plan_tracking_ok = false;
  double plan_tracking_error_m = 0.0;
  bool escalate_deferred = false;
  // True when the plan-clear path may escalate but only up to IMMINENT
  // (CRITICAL is reserved for a departure the plan also sees).
  bool severity_capped_at_imminent = false;

  // Yaw-rate channel verdict of THIS frame, before the plan-clear delay and
  // before the severity mapping. Published so the panel can show the TTC the
  // channel actually computed: `predicted_ttc_sec` is 0 when there was no hit,
  // otherwise the earliest hit (>=1e9 means "outside the report window", i.e.
  // found but not reported). `predicted_escalation_ttc_sec` is the TTC that
  // actually drove the severity, and stays 1e9 when the frame was delayed.
  bool predicted_hit = false;
  double predicted_ttc_sec = 1.0e9;
  double predicted_exceed_m = 0.0;
  double predicted_escalation_ttc_sec = 1.0e9;
  bool current_body_hit = false;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_ROAD_DEPARTURE_DEBUG_H_