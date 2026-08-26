/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/geometry/occupancy_collision_query.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = ::deepway::safety_guardian::geometry;

WorldModelTrajectoryPoint OccupancySampleToTrajectoryPoint(
    const EgoPredictedTrajectorySample& sample, bool trailer) {
  WorldModelTrajectoryPoint point;
  point.relative_time = sample.relative_time;
  point.s = sample.path_s;
  if (trailer && sample.trailer_valid) {
    point.x = sample.trailer_axle_x;
    point.y = sample.trailer_axle_y;
    point.theta = sample.trailer_heading;
    point.articulation_angle_rad =
        geom::NormalizeAngle(sample.theta - sample.trailer_heading);
    point.articulation_angle_valid = true;
  } else {
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
  }
  return point;
}

geom::Polygon2D BuildBufferedTractorPolygon(
    const EgoPredictedTrajectorySample& sample,
    const PredictionObstacleCollisionConfig& config, double lateral_buffer_m) {
  return geom::BuildVehicleBoxFromReference(
      {sample.x, sample.y}, sample.theta,
      std::max(0.0, config.ego_front_offset_m),
      std::max(0.0, config.ego_rear_offset_m),
      std::max(0.0, config.ego_half_width_m + lateral_buffer_m));
}

geom::Polygon2D BuildBufferedTrailerPolygon(
    const EgoPredictedTrajectorySample& sample,
    const TrailerCollisionConfig& config, double lateral_buffer_m) {
  return geom::BuildVehicleBoxFromReference(
      {sample.trailer_axle_x, sample.trailer_axle_y},
      sample.trailer_heading,
      std::max(0.0, config.trailer_front_offset_m),
      std::max(0.0, config.trailer_rear_offset_m),
      std::max(0.0, config.trailer_half_width_m + lateral_buffer_m));
}

std::vector<CollisionQueryPolygonSample> BuildOccupancySamples(
    const std::vector<EgoPredictedTrajectorySample>& trajectory_samples,
    bool trailer, bool buffered,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config,
    double lateral_buffer_m) {
  std::vector<CollisionQueryPolygonSample> query_samples;
  query_samples.reserve(trajectory_samples.size());
  for (const auto& occ : trajectory_samples) {
    if (trailer && !occ.trailer_valid) {
      continue;
    }
    CollisionQueryPolygonSample query_sample;
    query_sample.time_begin = occ.relative_time;
    query_sample.time_end = occ.relative_time;
    query_sample.path_s_begin = occ.path_s;
    query_sample.path_s_end = occ.path_s;
    if (trailer) {
      query_sample.polygon =
          buffered
              ? BuildBufferedTrailerPolygon(occ, trailer_config, lateral_buffer_m)
              : occ.trailer_polygon;
    } else {
      query_sample.polygon =
          buffered
              ? BuildBufferedTractorPolygon(occ, tractor_config, lateral_buffer_m)
              : occ.tractor_polygon;
    }
    if (query_sample.polygon.empty()) {
      continue;
    }
    query_samples.emplace_back(std::move(query_sample));
  }
  return query_samples;
}

CollisionQueryVehicleShape BuildTractorShape(
    const PredictionObstacleCollisionConfig& config, const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRACTOR";
  shape.ego_half_width_m = config.ego_half_width_m;
  shape.ego_front_offset_m = config.ego_front_offset_m;
  shape.ego_rear_offset_m = config.ego_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

CollisionQueryVehicleShape BuildTrailerShape(
    const TrailerCollisionConfig& config, const std::string& label,
    double lateral_buffer_m) {
  CollisionQueryVehicleShape shape;
  shape.label = label;
  shape.body = "TRAILER";
  shape.ego_half_width_m = config.trailer_half_width_m;
  shape.ego_front_offset_m = config.trailer_front_offset_m;
  shape.ego_rear_offset_m = config.trailer_rear_offset_m;
  shape.lateral_buffer_m = lateral_buffer_m;
  return shape;
}

void FillContactDetail(CollisionQueryContact& contact,
                       const EgoPredictedTrajectorySample& sample, bool trailer,
                       const CollisionQueryVehicleShape& shape) {
  if (!contact.valid || contact.clearance_m > geom::kEpsilon) {
    return;
  }
  const geom::Point2D reference =
      trailer ? geom::Point2D{sample.trailer_axle_x, sample.trailer_axle_y}
              : geom::Point2D{sample.x, sample.y};
  const double heading =
      trailer ? sample.trailer_heading : sample.theta;
  contact.contact_detail =
      DescribeCollisionContact(contact.ego_polygon, contact.object_polygon,
                               reference, heading, shape,
                               sample.relative_time, sample.path_s);
  if (trailer) {
    contact.contact_detail.articulation_angle_valid = true;
    contact.contact_detail.articulation_angle_rad =
        geom::NormalizeAngle(sample.theta - sample.trailer_heading);
  }
}

void AccumulateOccupancyResult(
    const CollisionQueryResult& result,
    const std::vector<EgoPredictedTrajectorySample>& samples,
    bool trailer, const CollisionQueryVehicleShape& body_shape,
    const CollisionQueryVehicleShape& buffered_shape,
    const std::string& body_label, const std::string& buffered_label,
    OccupancyPathCollisionClearance* clearance) {
  if (clearance == nullptr) {
    return;
  }
  const auto* body = result.FindShape(body_label);
  const auto* buffered = result.FindShape(buffered_label);
  const double prior_buffered = clearance->buffered_clearance_m;
  if (body != nullptr && body->evaluated) {
    clearance->valid = true;
    clearance->body_clearance_m =
        std::min(clearance->body_clearance_m, body->min_clearance_m);
  }
  if (buffered != nullptr && buffered->evaluated) {
    clearance->valid = true;
    clearance->buffered_clearance_m =
        std::min(clearance->buffered_clearance_m, buffered->min_clearance_m);
  }

  const auto pick_contact = [&](const CollisionQueryShapeResult* shape_result,
                                const CollisionQueryVehicleShape& shape) {
    if (shape_result == nullptr || !shape_result->closest.valid) {
      return;
    }
    CollisionQueryContact contact = shape_result->closest;
    std::size_t best_index = 0;
    double best_dt = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < samples.size(); ++i) {
      const double dt =
          std::fabs(samples[i].relative_time - contact.time_begin);
      if (dt < best_dt) {
        best_dt = dt;
        best_index = i;
      }
    }
    const auto& occ = samples[best_index];
    FillContactDetail(contact, occ, trailer, shape);
    const auto& detail = contact.contact_detail;
    if (detail.valid &&
        (!clearance->contact_detail.valid ||
         detail.time_sec < clearance->contact_detail.time_sec)) {
      clearance->contact_detail = detail;
      clearance->closest_point =
          OccupancySampleToTrajectoryPoint(occ, trailer);
    }
  };

  if (body != nullptr && body->has_overlap) {
    pick_contact(body, body_shape);
    return;
  }
  if (!clearance->contact_detail.valid && buffered != nullptr &&
      buffered->closest.valid &&
      buffered->min_clearance_m <= prior_buffered) {
    pick_contact(buffered, buffered_shape);
  }
}

CollisionQueryResult QueryOccupancyLayer(
    const std::vector<EgoPredictedTrajectorySample>& samples,
    const std::vector<CollisionQueryObject>& objects, bool trailer,
    bool buffered, const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, double lateral_buffer_m,
    const std::string& shape_label, double broad_phase_expansion_m) {
  const auto polygon_samples =
      BuildOccupancySamples(samples, trailer, buffered,
                            tractor_config, trailer_config, lateral_buffer_m);
  auto result =
      QueryPolygonSamplesCollision(polygon_samples, objects, shape_label,
                                   broad_phase_expansion_m, false);
  const CollisionQueryVehicleShape shape =
      trailer ? BuildTrailerShape(trailer_config, shape_label, lateral_buffer_m)
              : BuildTractorShape(tractor_config, shape_label, lateral_buffer_m);
  if (result.shapes.empty()) {
    return result;
  }
  auto& shape_result = result.shapes.front();
  if (shape_result.closest.valid) {
    const double t = shape_result.closest.time_begin;
    for (std::size_t i = 0; i < samples.size(); ++i) {
      if (std::fabs(samples[i].relative_time - t) <= 0.05) {
        const auto& occ = samples[i];
        FillContactDetail(shape_result.closest, occ, trailer, shape);
        break;
      }
    }
  }
  return result;
}

}  // namespace

OccupancyPathCollisionClearance QueryOccupancyPathCollision(
    const EgoPredictedTrajectory& predicted_path,
    const std::vector<CollisionQueryObject>& objects,
    const PredictionObstacleCollisionConfig& tractor_config,
    const TrailerCollisionConfig& trailer_config, bool trailer_jointed,
    double broad_phase_expansion_m) {
  OccupancyPathCollisionClearance clearance;
  if (!predicted_path.HasTimeTrajectory() || objects.empty()) {
    return clearance;
  }
  const auto& samples = predicted_path.samples;
  const CollisionQueryVehicleShape tractor_body_shape =
      BuildTractorShape(tractor_config, "body", 0.0);
  const CollisionQueryVehicleShape tractor_buffered_shape =
      BuildTractorShape(tractor_config, "buffered",
                        tractor_config.lateral_buffer_m);
  AccumulateOccupancyResult(
      QueryOccupancyLayer(samples, objects, false, false,
                          tractor_config, trailer_config, 0.0, "body",
                          broad_phase_expansion_m),
      samples, false, tractor_body_shape, tractor_buffered_shape,
      "body", "buffered", &clearance);
  AccumulateOccupancyResult(
      QueryOccupancyLayer(samples, objects, false, true,
                          tractor_config, trailer_config,
                          tractor_config.lateral_buffer_m, "buffered",
                          broad_phase_expansion_m),
      samples, false, tractor_body_shape, tractor_buffered_shape,
      "body", "buffered", &clearance);

  if (trailer_jointed && trailer_config.enabled) {
    const CollisionQueryVehicleShape trailer_body_shape =
        BuildTrailerShape(trailer_config, "trailer_body", 0.0);
    const CollisionQueryVehicleShape trailer_buffered_shape =
        BuildTrailerShape(trailer_config, "trailer_buffered",
                          tractor_config.lateral_buffer_m);
    AccumulateOccupancyResult(
        QueryOccupancyLayer(samples, objects, true, false,
                            tractor_config, trailer_config, 0.0,
                            "trailer_body", broad_phase_expansion_m),
        samples, true, trailer_body_shape, trailer_buffered_shape,
        "trailer_body", "trailer_buffered", &clearance);
    AccumulateOccupancyResult(
        QueryOccupancyLayer(samples, objects, true, true,
                            tractor_config, trailer_config,
                            tractor_config.lateral_buffer_m, "trailer_buffered",
                            broad_phase_expansion_m),
        samples, true, trailer_body_shape, trailer_buffered_shape,
        "trailer_body", "trailer_buffered", &clearance);
  }
  return clearance;
}

}  // namespace safety_guardian
}  // namespace deepway
