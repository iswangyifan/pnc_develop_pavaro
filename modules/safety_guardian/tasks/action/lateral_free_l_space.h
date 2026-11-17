/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_
#define SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_

#include "common/action/trajectory_response.h"
#include "common/ego/ego_model.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

// Project moving-obstacle corners (over t = 0..min(2s, first collision TTC + 0.5s)
// when a finite nonnegative collision TTC is available; otherwise 0..2s)
// and static-obstacle
// corners (t = 0 only, s window v*3s), plus downsampled road boundaries
// and OCC guardrail polylines (v*3s window), onto the /pnc/ref_lines
// LEAD_VEHICLE reference, then return the complement of the occupied l union.
// Prediction obstacles occupy only when is_debug_obstacle == 1. Other OCC
// polygons are ignored.
// ego_front_x_m / ego_rear_x_m are vehicle-frame longitudinal bumper positions
// at t = 0 (+x forward; rear is typically negative). At each sample
// t = 0..horizon, predicted poses stay in the current vehicle frame; ego
// travel is subtracted from lead-Frenet s (not vehicle x) so a heading offset
// between ego and the lead does not leak into occupied l. The compensated s is
// tested against [rear - 5m, front + max(front_window_min_m, v * 0.5s)] for
// movers and [rear - 5m, front + max(front_window_min_m, v * 3s)] for static
// obstacles/boundaries (SearchSpaceTask passes
// lateral_escape.front_window_min_m; non-finite or negative falls back to 5m).
// window_front_m reports the mover window. Occupied l is
// the union over t (static contributes only t = 0). Obstacle boxes are
// four-side inflated by obstacle_buffer_m (SearchSpaceTask passes
// lateral_escape.occupied_obstacle_buffer_m). lateral_domain_m clips
// occupied/passable to [-domain, +domain] (SearchSpaceTask passes
// lateral_escape.lateral_domain_m; <=0 falls back to 12).
// Vehicles whose entire current uninflated body is behind ego_rear_x_m have
// their own occupied l trimmed around the current ego l, preserving a usable
// center interval after the half-width/buffer inset and minimum-width filter.
// Their occupancy outside that strip is retained. Other obstacles and road
// boundaries remain free to exclude the current ego l.
// Road boundaries and OCC guardrails extend occupied l inward by
// boundary_buffer_m (SearchSpaceTask passes occupied_boundary_buffer_m).
// LEFT_ROAD_BOUNDARY always bounds l from above; RIGHT_ROAD_BOUNDARY always
// bounds l from below, even when their projected l crosses zero. Boundaries
// without an explicit side (including OCC guardrails) use projected l's sign.
// Additionally shift each boundary sample inward along its local normal by
// boundary_closing_time_sec times the same-side tractor front corner's
// positive closing speed, including yaw rotation. Zero disables this term.
// Typed VIRTUAL road boundaries bound passable at l_left + extension / l_right
// - extension, without hard-boundary inflation or closing-speed margins. NONE
// remains unconstrained. The usual half-width/buffer inset still applies when
// producing lat_search_space. virtual_boundary_extension_m must be finite and
// nonnegative (invalid direct-call values fall back to 1m; zero uses the line).
// A caller-validated leader_position is in the current vehicle frame. If the
// already-passed LEAD reference crosses a virtual boundary from inside to
// outside and the leader is still >0.5m beyond it, ignore that entire virtual
// boundary, not just the crossing segment or a longitudinal subwindow. Physical
// edges and other boundaries remain active. nullptr disables this exception.
// Each side without a retained boundary sample in the static s window (including
// an ignored virtual edge without another usable edge) caps passable at
// no_boundary_side_domain_m from LEAD l=0, or the smaller lateral_domain_m.
// The half-width/buffer inset follows; this is not an extra vehicle-center
// offset. OCC guardrails count as edges. The cap defaults to 4m; invalid
// (non-finite or non-positive) direct-call values fall back to 4m.
LateralFreeLSpace BuildLateralFreeLSpace(const WorldModel& world_model,
                                         const EgoModel& ego_model,
                                         double ego_front_x_m = 6.521,
                                         double ego_rear_x_m = -1.454,
                                         double ego_half_width_m = 1.3,
                                         double lat_search_buffer_m = 0.2,
                                         double lat_search_min_width_m = 0.2,
                                         double obstacle_buffer_m = 0.0,
                                         double lateral_domain_m = 12.0,
                                         double boundary_buffer_m = 0.0,
                                         double boundary_closing_time_sec = 0.0,
                                         double front_window_min_m = 5.0,
                                         double vru_obstacle_buffer_m = -1.0,
                                         double dynamic_horizon_sec = 2.5,
                                         double vru_dynamic_horizon_sec = 2.5,
                                         double lateral_horizon_sec = -1.0,
                                         double vru_lateral_horizon_sec = -1.0,
                                         double crossing_heading_deg = 45.0,
                                         double virtual_boundary_extension_m = 1.0,
                                         const geometry::Point2D* leader_position = nullptr,
                                         double no_boundary_side_domain_m = 4.0);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_ACTION_LATERAL_FREE_L_SPACE_H_
