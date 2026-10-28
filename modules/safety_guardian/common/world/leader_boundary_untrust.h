/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_WORLD_LEADER_BOUNDARY_UNTRUST_H_
#define SAFETY_GUARDIAN_COMMON_WORLD_LEADER_BOUNDARY_UNTRUST_H_

#include "common/config/safety_guardian_config.h"
#include "common/frame/frame.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Side index used by all arrays below: 0 = left (+y), 1 = right (-y).
constexpr int kBoundarySideLeft = 0;
constexpr int kBoundarySideRight = 1;

// Per-side window in which the measured road boundary is considered
// untrustworthy because the LEAD vehicle is already well beyond it.
//
// Why: in a map->no-map transition the planner follows the LEAD reference line
// while the perception lane/road-boundary geometry can still belong to the
// previous map branch. The two frames then disagree by several metres and tens
// of degrees, so the ego "departs" a boundary the LEAD vehicle simply drove
// across. A boundary the LEAD has crossed cannot be a real road edge ahead of
// the ego, so the predicted (future-departure) channel must not escalate on it.
//
// The window is deliberately bounded and same-side only: an untrusted right
// edge may never suppress a left-edge hit.
struct BoundaryUntrustWindow {
  // Config switch was on and a fresh LEAD pose was available.
  bool enabled = false;
  bool leader_valid = false;
  double leader_x_m = 0.0;
  double leader_y_m = 0.0;
  // Per side: was the LEAD found beyond a physical boundary past the threshold.
  bool valid[2] = {false, false};
  // Ego-frame x range (m) in which the matching boundary is untrusted.
  double s_begin_m[2] = {0.0, 0.0};
  double s_end_m[2] = {0.0, 0.0};
  // How far beyond the innermost boundary the LEAD actually was (m, >0).
  double leader_beyond_m[2] = {0.0, 0.0};
  // Lateral position of that boundary at the LEAD station (m).
  double boundary_y_at_leader_m[2] = {0.0, 0.0};
};

// Evaluates the window for this frame. Returns a disabled window when the
// switch is off, the LEAD pose is missing/stale, or the LEAD is out of range.
BoundaryUntrustWindow ComputeLeaderBoundaryUntrust(
    const Frame& frame, const PlanningMonitorConfig& config);

// True when the given side is untrusted anywhere inside the window.
bool IsBoundarySideUntrusted(const BoundaryUntrustWindow& window, int side);

// True when the given side is untrusted at ego-frame station x.
bool IsBoundaryPointUntrusted(const BoundaryUntrustWindow& window, int side,
                              double point_x_m);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_WORLD_LEADER_BOUNDARY_UNTRUST_H_