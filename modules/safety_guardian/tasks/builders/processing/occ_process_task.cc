/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/processing/occ_process_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDefaultDynamicOccSpeedThresholdMps = 0.2;
constexpr double kMinimumOccPolygonAreaM2 = 1.0e-6;
// Perception type BARRIER + subtype ST_BARRIER. OCC guardrails use id -1.
constexpr uint32_t kOccGuardrailType = 3;
constexpr uint32_t kOccGuardrailSubType = 28;

bool IsOccGuardrail(const WorldModelOccPolygon& polygon) {
  return polygon.type == kOccGuardrailType &&
         polygon.sub_type == kOccGuardrailSubType;
}

std::size_t FinitePointCount(const WorldModelOccPolygon& polygon) {
  return static_cast<std::size_t>(std::count_if(
      polygon.points.begin(), polygon.points.end(),
      [](const WorldModelOccPoint& point) {
        return std::isfinite(point.x) && std::isfinite(point.y);
      }));
}

std::string OccTargetId(const WorldModelOccPolygon& polygon,
                        std::size_t source_index) {
  return polygon.has_id ? std::to_string(polygon.id)
                        : std::to_string(source_index);
}

bool HasFinitePoints(const WorldModelOccPolygon& polygon) {
  return std::all_of(
      polygon.points.begin(), polygon.points.end(),
      [](const WorldModelOccPoint& point) {
        return std::isfinite(point.x) && std::isfinite(point.y);
      });
}

double PolygonArea(const WorldModelOccPolygon& polygon) {
  double twice_area = 0.0;
  for (std::size_t i = 0; i < polygon.points.size(); ++i) {
    const auto& current = polygon.points[i];
    const auto& next = polygon.points[(i + 1) % polygon.points.size()];
    twice_area += current.x * next.y - next.x * current.y;
  }
  return std::fabs(twice_area) * 0.5;
}

bool IsValidOccPolygon(const WorldModelOccPolygon& polygon,
                       std::size_t source_index, WorldModel* world_model) {
  const std::string target_id = OccTargetId(polygon, source_index);
  if (polygon.points.size() < 3U) {
    world_model->issues.emplace_back(ModelIssue{
        "OCC_POLYGON_POINT_COUNT_INVALID",
        "OCC polygon has fewer than three points", target_id, "point_count",
        static_cast<double>(polygon.points.size()), "count", 0.0});
    return false;
  }
  if (!HasFinitePoints(polygon)) {
    world_model->issues.emplace_back(ModelIssue{
        "OCC_POLYGON_POINT_INVALID", "OCC polygon contains non-finite points",
        target_id, "points_finite", 0.0, "bool", 0.0});
    return false;
  }
  const double area_m2 = PolygonArea(polygon);
  if (area_m2 <= kMinimumOccPolygonAreaM2) {
    world_model->issues.emplace_back(ModelIssue{
        "OCC_POLYGON_AREA_INVALID", "OCC polygon has degenerate area",
        target_id, "area", area_m2, "m2", 0.0});
    return false;
  }
  return true;
}

bool IsDynamicOccPolygon(const WorldModelOccPolygon& polygon,
                         double dynamic_speed_threshold_mps) {
  return polygon.has_velocity &&
         std::hypot(polygon.vx, polygon.vy) >
             std::max(0.0, dynamic_speed_threshold_mps);
}

void BuildProcessedOccPolygons(WorldModel* world_model,
                               double dynamic_speed_threshold_mps) {
  if (world_model == nullptr) {
    return;
  }
  world_model->processed_occ_polygons.clear();
  world_model->processed_occ_polygons.reserve(
      world_model->occ_polygons.size());
  for (std::size_t index = 0; index < world_model->occ_polygons.size();
       ++index) {
    const auto& source_polygon = world_model->occ_polygons[index];
    // Guardrail id is -1. Keep the polyline when it has at least two finite
    // points; do not reject it for the sentinel id or a near-zero area.
    if (IsOccGuardrail(source_polygon)) {
      if (FinitePointCount(source_polygon) < 2U) {
        world_model->issues.emplace_back(ModelIssue{
            "OCC_GUARDRAIL_POINT_COUNT_INVALID",
            "OCC guardrail has fewer than two finite points",
            OccTargetId(source_polygon, index), "point_count",
            static_cast<double>(source_polygon.points.size()), "count", 0.0});
        continue;
      }
    } else if (!IsValidOccPolygon(source_polygon, index, world_model)) {
      continue;
    }
    WorldModelOccPolygon processed_polygon = world_model->occ_polygons[index];
    if (IsOccGuardrail(processed_polygon)) {
      processed_polygon.points.erase(
          std::remove_if(processed_polygon.points.begin(),
                         processed_polygon.points.end(),
                         [](const WorldModelOccPoint& point) {
                           return !std::isfinite(point.x) ||
                                  !std::isfinite(point.y);
                         }),
          processed_polygon.points.end());
    }
    processed_polygon.occ_source_index = static_cast<uint64_t>(index);
    processed_polygon.has_occ_source_index = true;
    processed_polygon.is_static =
        !IsDynamicOccPolygon(processed_polygon, dynamic_speed_threshold_mps);
    world_model->processed_occ_polygons.emplace_back(
        std::move(processed_polygon));
  }
  world_model->has_processed_occ_polygons =
      !world_model->processed_occ_polygons.empty();
}

}  // namespace

OccProcessTask::OccProcessTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "OccProcessTask";
}

bool OccProcessTask::Init() { return true; }

void OccProcessTask::Reset() {}

bool OccProcessTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }
  auto* world_model = frame->mutable_world_model();
  world_model->processed_occ_polygons.clear();
  world_model->has_processed_occ_polygons = false;
  if (!world_model->HasOccPolygons()) {
    return true;
  }

  double dynamic_speed_threshold_mps = kDefaultDynamicOccSpeedThresholdMps;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    dynamic_speed_threshold_mps = injector_->internal()
                                      ->config()
                                      .free_space
                                      .static_obstacle_speed_threshold_mps;
  }
  BuildProcessedOccPolygons(world_model, dynamic_speed_threshold_mps);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
