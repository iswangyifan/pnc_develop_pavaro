/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/lateral_escape/lateral_neighbor_suppress.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "common/geometry/geometry2d.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_ordering.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr double kEps = 1.0e-3;
constexpr double kMainTtcCapSec = 10.0;
constexpr double kSafeDivFallbackSec = 25.5;

double SafeDivAbs(double num, double den, double fallback) {
  if (!std::isfinite(num) || !std::isfinite(den) || std::fabs(den) < kEps) {
    return fallback;
  }
  return std::fabs(num) / std::fabs(den);
}

bool HasMeaningfulTtc(double ttc_sec) {
  return std::isfinite(ttc_sec) && ttc_sec > 0.0 && ttc_sec < 1.0e8;
}

double PrimaryTtcSec(const RiskLedger& ledger) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.source != RiskSource::COLLISION &&
        evidence.source != RiskSource::OCC_COLLISION) {
      continue;
    }
    if (HasMeaningfulTtc(evidence.ttc_sec)) {
      best = std::min(best, evidence.ttc_sec);
    }
  }
  if (!std::isfinite(best) || best >= kMainTtcCapSec) {
    return 0.0;
  }
  return best;
}

bool ObstacleBoxExtents(const WorldModelObstacle& obstacle, double* min_x,
                        double* max_x, double* min_y, double* max_y) {
  const auto& c = obstacle.box_corners;
  const bool has_corners =
      std::isfinite(c.box_lt_x) && std::isfinite(c.box_lt_y) &&
      std::isfinite(c.box_rt_x) && std::isfinite(c.box_rt_y) &&
      std::isfinite(c.box_lb_x) && std::isfinite(c.box_lb_y) &&
      std::isfinite(c.box_rb_x) && std::isfinite(c.box_rb_y) &&
      (std::fabs(c.box_lt_x) + std::fabs(c.box_rt_x) + std::fabs(c.box_lb_x) +
           std::fabs(c.box_rb_x) >
       kEps);
  if (has_corners) {
    *min_x = std::min({c.box_lt_x, c.box_rt_x, c.box_lb_x, c.box_rb_x});
    *max_x = std::max({c.box_lt_x, c.box_rt_x, c.box_lb_x, c.box_rb_x});
    *min_y = std::min({c.box_lt_y, c.box_rt_y, c.box_lb_y, c.box_rb_y});
    *max_y = std::max({c.box_lt_y, c.box_rt_y, c.box_lb_y, c.box_rb_y});
    return true;
  }
  if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y) ||
      !std::isfinite(obstacle.length) || !std::isfinite(obstacle.width) ||
      obstacle.length <= 0.0 || obstacle.width <= 0.0) {
    return false;
  }
  const geom::Polygon2D box = geom::BuildOrientedBox(
      {obstacle.x, obstacle.y}, obstacle.heading, 0.5 * obstacle.length,
      0.5 * obstacle.width);
  if (box.size() < 4) {
    return false;
  }
  *min_x = *max_x = box[0].x;
  *min_y = *max_y = box[0].y;
  for (const auto& p : box) {
    *min_x = std::min(*min_x, p.x);
    *max_x = std::max(*max_x, p.x);
    *min_y = std::min(*min_y, p.y);
    *max_y = std::max(*max_y, p.y);
  }
  return true;
}

void CheckNeighborObj(const Frame& frame,
                      const LateralNeighborSuppressConfig& config,
                      double ego_half_width_m, double ego_speed_mps,
                      const std::string& exclude_target_id, bool* left_out,
                      bool* right_out, uint32_t* hit_id_out) {
  *left_out = false;
  *right_out = false;
  if (hit_id_out != nullptr) {
    *hit_id_out = 0;
  }
  if (!config.obj_enable) {
    return;
  }

  const double main_ttc =
      PrimaryTtcSec(frame.safety_codriver_model().risk_ledger);
  const auto& processed =
      frame.world_model().QueryProcessedPredictionObstacles();

  for (const auto& obstacle : processed) {
    const std::string id_str = std::to_string(obstacle.id);
    if (!exclude_target_id.empty() && id_str == exclude_target_id) {
      continue;
    }

    double min_x = 0.0;
    double max_x = 0.0;
    double min_y = 0.0;
    double max_y = 0.0;
    if (!ObstacleBoxExtents(obstacle, &min_x, &max_x, &min_y, &max_y)) {
      continue;
    }

    const bool in_front = (min_x <= config.obj_long_front_m && max_x >= 0.0);
    const bool in_rear = (max_x >= -config.obj_long_rear_m && min_x <= 0.0);
    if (!in_front && !in_rear) {
      continue;
    }

    const double center_y_static = 0.5 * (min_y + max_y);
    const double center_y_dynamic =
        (std::isfinite(obstacle.y) ? obstacle.y : center_y_static) +
        (std::isfinite(obstacle.vel_y_rel) ? obstacle.vel_y_rel : 0.0) *
            main_ttc;
    const double obj_half_width = 0.5 * std::fabs(max_y - min_y);
    const double lat_band =
        ego_half_width_m + obj_half_width + config.obj_lat_thr_m;
    const bool lat_overlap_static = std::fabs(center_y_static) < lat_band;
    const bool lat_overlap_dynamic = std::fabs(center_y_dynamic) < lat_band;
    if (!lat_overlap_static && !lat_overlap_dynamic) {
      continue;
    }

    const double rel_vel_long =
        std::isfinite(obstacle.vel_x_rel)
            ? obstacle.vel_x_rel
            : ((std::isfinite(obstacle.vx) ? obstacle.vx : 0.0) -
               ego_speed_mps);
    const double rear_ttc =
        SafeDivAbs(max_x, rel_vel_long, kSafeDivFallbackSec);
    const double obj_ttc =
        HasMeaningfulTtc(obstacle.ttc_sec)
            ? obstacle.ttc_sec
            : (HasMeaningfulTtc(obstacle.collision_info.ttc_sec)
                   ? obstacle.collision_info.ttc_sec
                   : kSafeDivFallbackSec);

    bool approaching = false;
    if (min_x > config.obj_far_front_m) {
      approaching = obj_ttc <= config.obj_ttc_thr_sec;
    } else if (max_x < -config.obj_far_rear_m) {
      approaching = (rel_vel_long >= config.obj_approach_vel_thr_mps) &&
                    (rear_ttc <= config.obj_ttc_thr_sec);
    } else {
      approaching = true;
    }
    if (!approaching) {
      continue;
    }

    const bool left_pred = (center_y_static > 0.0) || (center_y_dynamic > 0.0);
    const bool right_pred =
        (center_y_static <= 0.0) || (center_y_dynamic <= 0.0);
    if (left_pred) {
      *left_out = true;
      if (hit_id_out != nullptr && *hit_id_out == 0) {
        *hit_id_out = obstacle.id;
      }
    }
    if (right_pred) {
      *right_out = true;
      if (hit_id_out != nullptr && *hit_id_out == 0) {
        *hit_id_out = obstacle.id;
      }
    }
    if (*left_out && *right_out) {
      break;
    }
  }
}

void CheckNeighborOcc(const Frame& frame,
                      const LateralNeighborSuppressConfig& config,
                      double ego_half_width_m, bool* left_out, bool* right_out,
                      std::string* hit_id_out) {
  *left_out = false;
  *right_out = false;
  if (hit_id_out != nullptr) {
    hit_id_out->clear();
  }
  if (!config.occ_enable) {
    return;
  }

  const double left_y_min = ego_half_width_m;
  const double left_y_max = ego_half_width_m + config.occ_lat_range_m;
  const double right_y_min = -(ego_half_width_m + config.occ_lat_range_m);
  const double right_y_max = -ego_half_width_m;
  const double dt = std::max(0.1, config.occ_preview_dt_sec);
  const double preview = std::max(0.0, config.occ_preview_time_sec);
  const double min_dist = std::max(0.0, config.occ_point_min_dist_m);

  double last_left_x = -1.0;
  double last_left_y = -1.0;
  double last_right_x = -1.0;
  double last_right_y = -1.0;
  bool have_last_left = false;
  bool have_last_right = false;

  const auto& polygons = frame.world_model().QueryProcessedOccPolygons();
  for (std::size_t pi = 0; pi < polygons.size(); ++pi) {
    const auto& polygon = polygons[pi];
    const double vx = polygon.has_velocity && std::isfinite(polygon.vx)
                          ? polygon.vx
                          : 0.0;
    const double vy = polygon.has_velocity && std::isfinite(polygon.vy)
                          ? polygon.vy
                          : 0.0;
    const double ax =
        polygon.has_acceleration && std::isfinite(polygon.ax) ? polygon.ax
                                                              : 0.0;
    const double ay =
        polygon.has_acceleration && std::isfinite(polygon.ay) ? polygon.ay
                                                              : 0.0;

    for (const auto& point : polygon.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      bool point_left = false;
      bool point_right = false;
      for (double t = 0.0; t <= preview + 0.5 * dt; t += dt) {
        const double px = point.x + vx * t + 0.5 * ax * t * t;
        const double py = point.y + vy * t + 0.5 * ay * t * t;
        if (px > config.occ_long_front_m || px < -config.occ_long_rear_m) {
          continue;
        }
        if (!point_left && py >= left_y_min && py <= left_y_max) {
          const double dist =
              have_last_left
                  ? std::hypot(last_left_x - px, last_left_y - py)
                  : min_dist;
          if (dist >= min_dist) {
            last_left_x = px;
            last_left_y = py;
            have_last_left = true;
            point_left = true;
            *left_out = true;
            if (hit_id_out != nullptr && hit_id_out->empty()) {
              *hit_id_out = polygon.has_occ_source_index
                                ? ("occ_polygon:" +
                                   std::to_string(polygon.occ_source_index))
                                : ("occ_polygon:" + std::to_string(pi));
            }
          }
        }
        if (!point_right && py >= right_y_min && py <= right_y_max) {
          const double dist =
              have_last_right
                  ? std::hypot(last_right_x - px, last_right_y - py)
                  : min_dist;
          if (dist >= min_dist) {
            last_right_x = px;
            last_right_y = py;
            have_last_right = true;
            point_right = true;
            *right_out = true;
            if (hit_id_out != nullptr && hit_id_out->empty()) {
              *hit_id_out = polygon.has_occ_source_index
                                ? ("occ_polygon:" +
                                   std::to_string(polygon.occ_source_index))
                                : ("occ_polygon:" + std::to_string(pi));
            }
          }
        }
        if (point_left && point_right) {
          break;
        }
      }
      if (*left_out && *right_out) {
        break;
      }
    }
    if (*left_out && *right_out) {
      break;
    }
  }
}

}  // namespace

std::string FindPrimaryNeighborExcludeTargetId(const RiskLedger& ledger) {
  const RiskEvidence* best = nullptr;
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.source != RiskSource::COLLISION &&
        evidence.source != RiskSource::OCC_COLLISION) {
      continue;
    }
    if (evidence.target_id.empty()) {
      continue;
    }
    if (best == nullptr ||
        RiskSeverityPriority(evidence.severity) >
            RiskSeverityPriority(best->severity)) {
      best = &evidence;
    }
  }
  return best == nullptr ? std::string() : best->target_id;
}

bool EvaluateLateralNeighborSuppress(
    const Frame& frame, const LateralNeighborSuppressConfig& config,
    double ego_half_width_m, double ego_speed_mps,
    const std::string& exclude_target_id,
    LateralNeighborSuppressResult* result) {
  if (result == nullptr) {
    return false;
  }
  *result = LateralNeighborSuppressResult{};
  if (!config.enabled) {
    return true;
  }

  bool left_obj = false;
  bool right_obj = false;
  uint32_t obj_hit_id = 0;
  CheckNeighborObj(frame, config, ego_half_width_m, ego_speed_mps,
                   exclude_target_id, &left_obj, &right_obj, &obj_hit_id);

  bool left_occ = false;
  bool right_occ = false;
  std::string occ_hit_id;
  CheckNeighborOcc(frame, config, ego_half_width_m, &left_occ, &right_occ,
                   &occ_hit_id);

  result->forbid_left = left_obj || left_occ;
  result->forbid_right = right_obj || right_occ;
  result->obj_hit_id = obj_hit_id;
  result->occ_hit_id = std::move(occ_hit_id);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
