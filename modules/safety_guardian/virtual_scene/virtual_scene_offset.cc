/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "virtual_scene/virtual_scene_offset.h"

#include <algorithm>
#include <limits>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr int32_t kLateralOffsetIdBase = 800000;

bool InRange(double value, double min_value, double max_value) {
  const double lo = std::min(min_value, max_value);
  const double hi = std::max(min_value, max_value);
  return value >= lo && value <= hi;
}

// PredictionObstacles from /perception/em/prediction are already in the
// vehicle frame (ego at origin, x forward, y left), same as spawned virtual
// objects. Do not run world<->vehicle transforms here.
void ShiftVehicleY(double y_offset, double* y) {
  if (y != nullptr) {
    *y += y_offset;
  }
}

void OffsetObstacleGeometry(double y_offset, pnc::PredictionObstacle* obstacle) {
  auto* perception = obstacle->mutable_perception_obstacle();
  double y = perception->position().y();
  ShiftVehicleY(y_offset, &y);
  perception->mutable_position()->set_y(y);

  for (int i = 0; i < perception->polygon_point_size(); ++i) {
    auto* point = perception->mutable_polygon_point(i);
    double py = point->y();
    ShiftVehicleY(y_offset, &py);
    point->set_y(py);
  }

  for (int t = 0; t < obstacle->prediction_trajectory_size(); ++t) {
    auto* traj =
        obstacle->mutable_prediction_trajectory(t)->mutable_trajectory();
    for (int i = 0; i < traj->trajectory_point_size(); ++i) {
      auto* path = traj->mutable_trajectory_point(i)->mutable_path_point();
      double ty = path->y();
      ShiftVehicleY(y_offset, &ty);
      path->set_y(ty);
    }
  }
}

bool InVehicleRoi(const VirtualSceneRuntimeConfig::RoiOffsetConfig& roi,
                  const pnc::PerceptionObstacle& obstacle) {
  return InRange(obstacle.position().x(), roi.x_min, roi.x_max) &&
         InRange(obstacle.position().y(), roi.y_min, roi.y_max);
}

}  // namespace

void AppendLateralOffsetObstacles(
    const VirtualSceneRuntimeConfig& config, const VirtualSceneEgoInput& ego,
    const pnc::PredictionObstacles& input, pnc::PredictionObstacles* dest,
    std::unordered_map<uint32_t, double>* measurement_times) {
  (void)ego;
  if (!config.offset.enabled || dest == nullptr) {
    return;
  }
  const bool dest_was_empty = dest->prediction_obstacle_size() == 0;
  for (const auto& src : input.prediction_obstacle()) {
    if (!src.has_perception_obstacle()) {
      continue;
    }
    if (!InVehicleRoi(config.roi_offset, src.perception_obstacle())) {
      continue;
    }
    auto* copy = dest->add_prediction_obstacle();
    copy->CopyFrom(src);
    OffsetObstacleGeometry(config.offset.y_offset, copy);
    auto* perception = copy->mutable_perception_obstacle();
    perception->set_id(perception->id() + kLateralOffsetIdBase);
    if (measurement_times != nullptr) {
      (*measurement_times)[perception->id()] = input.header().has_timestamp_sec()
          ? input.header().timestamp_sec()
          : std::numeric_limits<double>::quiet_NaN();
    }
  }
  if (dest_was_empty && dest->prediction_obstacle_size() > 0) {
    dest->mutable_header()->CopyFrom(input.header());
    dest->mutable_header()->set_module_name("virtual_scene");
    dest->mutable_localization_pose()->CopyFrom(input.localization_pose());
  }
}

}  // namespace safety_guardian
}  // namespace deepway
