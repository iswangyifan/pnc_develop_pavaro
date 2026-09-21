/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/obstacle_frenet_converter.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>

#include "common/logger.h"
#include "common/math/path_matcher.h"

namespace deepway {
namespace safety {
namespace {

constexpr double kMinFrenetJacobian = 1.0e-6;

bool IsFiniteReferencePath(const std::vector<pnc::PathPoint>& path_points) {
  if (path_points.empty()) {
    return false;
  }
  for (const auto& point : path_points) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y()) ||
        !std::isfinite(point.s()) || !std::isfinite(point.theta()) ||
        !std::isfinite(point.kappa())) {
      return false;
    }
  }
  return true;
}

bool CalculateFrenetState(const std::vector<pnc::PathPoint>& path_points,
                          const double x, const double y, const double vx,
                          const double vy, const double s_ego,
                          ObstacleFrenetState* state) {
  *state = ObstacleFrenetState();
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return false;
  }

  const pnc::PathPoint matched_point =
      pnc::PathMatcher::MatchToPath(path_points, x, y);
  if (!std::isfinite(matched_point.x()) ||
      !std::isfinite(matched_point.y()) ||
      !std::isfinite(matched_point.s()) ||
      !std::isfinite(matched_point.theta()) ||
      !std::isfinite(matched_point.kappa())) {
    return false;
  }

  const double delta_x = x - matched_point.x();
  const double delta_y = y - matched_point.y();
  const double cos_theta = std::cos(matched_point.theta());
  const double sin_theta = std::sin(matched_point.theta());
  const double cross = cos_theta * delta_y - sin_theta * delta_x;
  state->s = matched_point.s() - s_ego;  // Relative to ego position
  state->l = std::copysign(std::hypot(delta_x, delta_y), cross);
  state->sl_valid = true;

  if (!std::isfinite(vx) || !std::isfinite(vy)) {
    return false;
  }
  if (vx == 0.0 && vy == 0.0) {
    state->velocity_valid = true;
    return true;
  }

  const double frenet_jacobian = 1.0 - matched_point.kappa() * state->l;
  if (!std::isfinite(frenet_jacobian) ||
      std::fabs(frenet_jacobian) < kMinFrenetJacobian) {
    return false;
  }
  const double tangent_velocity = vx * cos_theta + vy * sin_theta;
  const double normal_velocity = -vx * sin_theta + vy * cos_theta;
  state->s_dot = tangent_velocity / frenet_jacobian;
  state->l_dot = normal_velocity;
  if (!std::isfinite(state->s_dot) || !std::isfinite(state->l_dot)) {
    state->s_dot = 0.0;
    state->l_dot = 0.0;
    return false;
  }
  state->velocity_valid = true;
  return true;
}

void CalculateOccPointFrenetStates(
    const std::vector<pnc::PathPoint>& path_points,
    const pnc::EmOccObstacle& obstacle,
    const double s_ego,
    std::vector<ObstacleFrenetState>* states,
    int* failure_count) {
  states->clear();
  const double vx = obstacle.velocity().x();
  const double vy = obstacle.velocity().y();
  states->resize(obstacle.points_size());
  for (int j = 0; j < obstacle.points_size(); ++j) {
    const auto& pt = obstacle.points(j);
    if (!CalculateFrenetState(path_points, pt.x(), pt.y(), vx, vy, s_ego,
                              &states->at(j))) {
      ++(*failure_count);
    }
  }
}

void LogConversionFailures(const int failure_count) {
  if (failure_count == 0) {
    return;
  }
  static std::atomic<uint64_t> warning_count{0};
  const uint64_t count = warning_count.fetch_add(1, std::memory_order_relaxed);
  if (count % 100 == 0) {
    AWARN << "Failed to populate Frenet state for " << failure_count
          << " safety obstacles in the current frame.";
  }
}

void ClearFrenetStates(LocalView* local_view) {
  local_view->safety_related_obstacle_frenet_states.clear();
  local_view->occ_obstacle_frenet_states.clear();
  local_view->occ_target_frenet_states.clear();
  local_view->lead_vehicle_frenet_states.clear();
}

}  // namespace

void PopulateObstacleFrenetState(LocalView* local_view) {
  if (local_view == nullptr) {
    AERROR << "Cannot populate safety obstacle Frenet state: local_view is null.";
    return;
  }
  ClearFrenetStates(local_view);
  AINFO << "PopulateObstacleFrenetState: adc_trajectory="
        << (local_view->adc_trajectory != nullptr)
        << ", safety_obstacles="
        << (local_view->safety_related_obstacles != nullptr);
  if (local_view->adc_trajectory == nullptr) {
    AERROR << "Cannot populate safety obstacle Frenet state: "
           << "adc_trajectory is null; Frenet states remain empty.";
    return;
  }

  std::vector<pnc::PathPoint> path_points(
      local_view->adc_trajectory->path_point().begin(),
      local_view->adc_trajectory->path_point().end());
  const char* path_source = "path_point";
  if (path_points.empty()) {
    path_source = "trajectory_point.path_point";
    path_points.reserve(local_view->adc_trajectory->trajectory_point_size());
    for (const auto& trajectory_point :
         local_view->adc_trajectory->trajectory_point()) {
      path_points.push_back(trajectory_point.path_point());
    }
  }
  AINFO << "PopulateObstacleFrenetState: path_source=" << path_source
        << ", path_point_count=" << path_points.size()
        << ", adc_path_point_count="
        << local_view->adc_trajectory->path_point_size()
        << ", trajectory_point_count="
        << local_view->adc_trajectory->trajectory_point_size();
  if (!IsFiniteReferencePath(path_points)) {
    if (path_points.empty()) {
      AERROR << "ADC reference path is empty; cannot calculate Frenet states.";
    } else {
      for (int i = 0; i < static_cast<int>(path_points.size()); ++i) {
        const auto& point = path_points[i];
        if (!std::isfinite(point.x()) || !std::isfinite(point.y()) ||
            !std::isfinite(point.s()) || !std::isfinite(point.theta()) ||
            !std::isfinite(point.kappa())) {
          AERROR << "ADC reference path has invalid point: index=" << i
                 << ", x=" << point.x() << ", y=" << point.y()
                 << ", s=" << point.s() << ", theta=" << point.theta()
                 << ", kappa=" << point.kappa();
          break;
        }
      }
    }
    static std::atomic<uint64_t> warning_count{0};
    const uint64_t count =
        warning_count.fetch_add(1, std::memory_order_relaxed);
    if (count % 100 == 0) {
      AWARN << "Cannot populate safety obstacle Frenet state: ADC path is "
               "empty or invalid; path point count="
            << path_points.size();
    }
    return;
  }

  // Calculate ego's projection on the reference path to get s_ego
  // This ensures Frenet s is relative to ego's current position
  const pnc::PathPoint ego_matched =
      pnc::PathMatcher::MatchToPath(path_points, 0.0, 0.0);
  const double s_ego = ego_matched.s();

  int failure_count = 0;
  if (local_view->safety_related_obstacles != nullptr) {
    const auto& obstacles =
        local_view->safety_related_obstacles->perception_obstacle();
    local_view->safety_related_obstacle_frenet_states.resize(
        obstacles.size());
    int success_count = 0;
    for (int i = 0; i < obstacles.size(); ++i) {
      const auto& obstacle = obstacles.Get(i);
      if (!CalculateFrenetState(
              path_points, obstacle.position().x(), obstacle.position().y(),
              obstacle.velocity().x(), obstacle.velocity().y(), s_ego,
              &local_view->safety_related_obstacle_frenet_states[i])) {
        ++failure_count;
        if (failure_count <= 3) {
          AWARN << "Failed to calculate safety obstacle Frenet state: index="
                << i << ", id=" << obstacle.id()
                << ", type=" << obstacle.type()
                << ", position=(" << obstacle.position().x() << ","
                << obstacle.position().y() << ")"
                << ", velocity=(" << obstacle.velocity().x() << ","
                << obstacle.velocity().y() << ")";
        }
      } else {
        ++success_count;
      }
    }
    AINFO << "Safety obstacle Frenet conversion result: obstacle_count="
          << obstacles.size() << ", state_count="
          << local_view->safety_related_obstacle_frenet_states.size()
          << ", success_count=" << success_count
          << ", failure_count=" << failure_count
          << ", s_ego=" << s_ego;
    const int state_count = static_cast<int>(
        local_view->safety_related_obstacle_frenet_states.size());
    for (int i = 0; i < std::min(6, state_count); ++i) {
      const auto& state = local_view->safety_related_obstacle_frenet_states[i];
      AINFO << "Safety obstacle Frenet state[" << i << "]: sl_valid="
            << state.sl_valid << ", velocity_valid="
            << state.velocity_valid << ", s=" << state.s << ", l="
            << state.l << ", s_dot=" << state.s_dot
            << ", l_dot=" << state.l_dot;
    }
  } else {
    AERROR << "Cannot populate safety obstacle Frenet state: "
           << "safety_related_obstacles is null.";
  }

  const auto populate_occ_obstacles =
      [&path_points, s_ego, &failure_count](
          const pnc::EmOccObstacles* obstacles,
          std::vector<std::vector<ObstacleFrenetState>>* states) {
        if (obstacles == nullptr) {
          return;
        }
        states->resize(obstacles->occ_obstacles_size());
        for (int i = 0; i < obstacles->occ_obstacles_size(); ++i) {
          CalculateOccPointFrenetStates(path_points,
                                        obstacles->occ_obstacles(i),
                                        s_ego,
                                        &states->at(i),
                                        &failure_count);
        }
      };
  populate_occ_obstacles(local_view->occ_obstacles.get(),
                         &local_view->occ_obstacle_frenet_states);
  populate_occ_obstacles(local_view->occ_obstacles_targets.get(),
                         &local_view->occ_target_frenet_states);

  if (local_view->lead_vehicles != nullptr) {
    const auto& lead_vehicles = local_view->lead_vehicles->lead_vehicles();
    local_view->lead_vehicle_frenet_states.resize(lead_vehicles.size());
    for (int i = 0; i < lead_vehicles.size(); ++i) {
      const auto& lead_vehicle = lead_vehicles.Get(i);
      if (i >= static_cast<int>(local_view->lead_vehicle_velocities.size())) {
        ++failure_count;
        continue;
      }
      const auto& velocity = local_view->lead_vehicle_velocities[i];
      if (!CalculateFrenetState(
              path_points, lead_vehicle.position().x(),
              lead_vehicle.position().y(), velocity.x(), velocity.y(), s_ego,
              &local_view->lead_vehicle_frenet_states[i])) {
        ++failure_count;
      }
    }
  }
  LogConversionFailures(failure_count);
}

}  // namespace safety
}  // namespace deepway
