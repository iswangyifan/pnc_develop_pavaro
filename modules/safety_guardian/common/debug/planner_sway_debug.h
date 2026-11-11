/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_DEBUG_PLANNER_SWAY_DEBUG_H_
#define SAFETY_GUARDIAN_COMMON_DEBUG_PLANNER_SWAY_DEBUG_H_

#include <cstddef>
#include <string>

namespace deepway {
namespace safety_guardian {

struct PlannerSwayChannelDebug {
  bool active = false;
  double raw = 0.0;
  double filtered = 0.0;
  std::size_t events = 0;
  double peak_to_peak = 0.0;
  int state = 0;
  bool warn = false;
  bool brake_gate = false;
};

// Per-frame sway OR-channel snapshot for JSONL / bag tuning.
struct PlannerSwayDebug {
  bool valid = false;
  bool tracking_valid = false;
  bool path_valid = false;
  double l_m = 0.0;
  double psi_deg = 0.0;
  double yaw_rate_dps = 0.0;
  double d_fl_m = 0.0;
  double d_fr_m = 0.0;
  // max(|d_FL|,|d_FR|); on-path ≈ ego_half_width.
  double corner_dev_m = 0.0;
  // max(0, corner_dev_m - ego_half_width); magnitude / osc use this.
  double corner_excess_m = 0.0;
  double corner_signed_m = 0.0;
  std::size_t corner_dev_hold_frames = 0;
  bool corner_mag_warn = false;
  bool corner_mag_brake = false;
  std::size_t yaw_abs_hold_frames = 0;
  bool yaw_mag_warn = false;
  bool yaw_mag_brake = false;
  // Type B same-sign run (sec) of corner_signed; blocks joint-mag when long.
  double corner_same_sign_sec = 0.0;
  bool mag_same_sign_blocked = false;
  // Type B/C curve gate: peak |path_kappa| vs sway_type_b_curve_kappa_on,
  // with optional hold after last exceed.
  double path_kappa = 0.0;
  bool path_kappa_valid = false;
  bool type_b_curve_blocked = false;
  bool type_b_curve_hold_active = false;
  // Type C candidate before intent gate (or_warn uses gated result).
  double yaw_peak_window_dps = 0.0;
  bool single_swing_warn = false;
  // True when ResolveLaneChangeIntentActive (LC / turn signal / path residual)
  // → B/C suppressed; A still runs.
  bool intent_suppress_bc = false;
  // True when HNP is not CONTROL (status!=3) → Type A osc does not fire.
  bool type_a_suppressed = false;
  PlannerSwayChannelDebug heading;
  PlannerSwayChannelDebug lat;
  PlannerSwayChannelDebug corner;
  bool or_warn = false;
  bool or_brake = false;
  // Bit0 heading, bit1 lat, bit2 corner_osc, bit3 unused,
  // bit4 corner_mag, bit5 yaw_mag, bit6 single_swing.
  int fired_mask = 0;
  std::string fired;
};

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_DEBUG_PLANNER_SWAY_DEBUG_H_
