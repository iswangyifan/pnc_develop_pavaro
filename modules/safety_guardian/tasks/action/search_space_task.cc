/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/search_space_task.h"

#include <algorithm>
#include <cmath>

#include "common/config/safety_guardian_config.h"
#include "common/geometry/collision_buffer.h"
#include "common/geometry/collision_rear_filter.h"
#include "common/input/measurement_alignment.h"
#include "tasks/action/lateral_free_l_space.h"

namespace deepway {
namespace safety_guardian {
namespace {

double PositiveOr(double value, double fallback) {
  return value > 0.0 ? value : fallback;
}

bool ReadBoundaryLeaderPosition(const Frame& frame,
                                geometry::Point2D* position) {
  const auto& planning = frame.input_snapshot().planning_snapshot;
  const double age_sec = frame.timestamp_sec() - planning.timestamp_sec;
  if (position == nullptr || !frame.ego_model().HasState() ||
      !planning.has_message || !planning.find_valid_leading_vehicle ||
      !IsMeasurementTimeValid(planning.timestamp_sec) ||
      !std::isfinite(age_sec) || std::fabs(age_sec) > 0.5 ||
      !std::isfinite(planning.leading_vehicle_x) ||
      !std::isfinite(planning.leading_vehicle_y)) {
    return false;
  }
  // The planning leader position is still in planning's observation frame;
  // aligned planning snapshots currently transform only trajectory points.
  const auto& current = frame.ego_model().State();
  EgoState source;
  if (!ReadMeasurementPose(planning.source_pose, current, &source)) {
    return false;
  }
  *position = {planning.leading_vehicle_x, planning.leading_vehicle_y};
  VehicleFrameTransform(source, current).Transform(&position->x, &position->y);
  return geometry::IsFinitePoint(*position) && position->x > 0.0 &&
         std::hypot(position->x, position->y) <= 150.0;
}

void FillLateralFreeL(const Frame& frame, const SafetyGuardianConfig& config,
                      TrajectorySearchSpace* space) {
  if (space == nullptr) {
    return;
  }
  if (frame.world_model().HasUnalignedObstacleGeometry()) {
    space->lateral_free_l.invalid_reason = "unaligned obstacle geometry";
    return;
  }
  double ego_front_x_m = 6.521;
  double ego_rear_offset_m = 1.454;
  if (config.ego_geometry.ego_front_offset_m > 0.0) {
    ego_front_x_m = config.ego_geometry.ego_front_offset_m;
  }
  if (config.ego_geometry.ego_rear_offset_m > 0.0) {
    ego_rear_offset_m = config.ego_geometry.ego_rear_offset_m;
  }
  const bool trailer_jointed = frame.ego_model().HasChassis() &&
                               frame.ego_model().Chassis().trailer_jointed;
  const double ego_rear_x_m = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, config.ego_geometry.trailer, ego_rear_offset_m);
  const double ego_half_width_m =
      PositiveOr(config.ego_geometry.ego_half_width_m, 1.3);
  const double lat_search_buffer_m =
      std::max(0.0, config.lateral_escape.lat_search_buffer_m);
  const double lat_search_min_width_m =
      std::max(0.0, config.lateral_escape.lat_search_min_width_m);
  const double obstacle_buffer_m = CollisionBufferOrZero(
      config.lateral_escape.occupied_obstacle_buffer_m);
  const double lateral_domain_m =
      PositiveOr(config.lateral_escape.lateral_domain_m, 12.0);
  geometry::Point2D leader_position;
  const bool has_leader = ReadBoundaryLeaderPosition(frame, &leader_position);
  space->lateral_free_l = BuildLateralFreeLSpace(
      frame.world_model(), frame.ego_model(), ego_front_x_m, ego_rear_x_m,
      ego_half_width_m, lat_search_buffer_m, lat_search_min_width_m,
      obstacle_buffer_m, lateral_domain_m,
      config.lateral_escape.occupied_boundary_buffer_m,
      config.lateral_escape.occupied_boundary_closing_time_sec,
      config.lateral_escape.front_window_min_m,
      config.lateral_escape.occupied_vru_obstacle_buffer_m,
      config.lateral_escape.occupied_dynamic_horizon_sec,
      config.lateral_escape.occupied_vru_dynamic_horizon_sec,
      config.lateral_escape.occupied_lateral_horizon_sec,
      config.lateral_escape.occupied_vru_lateral_horizon_sec,
      config.lateral_escape.occupied_crossing_heading_deg,
      config.lateral_escape.virtual_boundary_extension_m,
      has_leader ? &leader_position : nullptr,
      config.lateral_escape.no_boundary_side_domain_m);
}

}  // namespace

SearchSpaceTask::SearchSpaceTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SearchSpaceTask";
}

bool SearchSpaceTask::Init() { return true; }

void SearchSpaceTask::Reset() {}

bool SearchSpaceTask::Execute(Frame* frame, GuardianOutput* output) {
  if (frame == nullptr || output == nullptr || injector_ == nullptr) {
    return false;
  }
  auto* search_space = frame->mutable_safety_codriver_model()
                           ->action_workspace.mutable_search_space();
  *search_space = TrajectorySearchSpace{};
  FillLateralFreeL(*frame, injector_->internal()->config(), search_space);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
