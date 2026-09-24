/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {
namespace {
// 估算曲率时前后点至少跨这么长
constexpr double kMinCurvatureSpan = 2.0;  // m
}  // namespace

bool PurePursuitController::Init(double wheelbase, double lookahead_dist_ratio,
                                 double min_lookahead_dist) {
  wheelbase_ = wheelbase;
  lookahead_dist_ratio_ = lookahead_dist_ratio;
  min_lookahead_dist_ = min_lookahead_dist;
  is_initialized_ = true;
  return true;
}

bool PurePursuitController::ComputeControlCommand(
    const std::vector<pnc::PathPoint>& path,
    const Eigen::Vector4d& vehicle_state, double* const steer) {
  return ComputeControlCommandWithShift(path, vehicle_state,
                                        /*lat_track_offset=*/0.0, steer);
}

bool PurePursuitController::ComputeControlCommandWithShift(
    const std::vector<pnc::PathPoint>& path,
    const Eigen::Vector4d& vehicle_state, double lat_track_offset,
    double* const steer) {
  if (!is_initialized_) {
    AERROR << "PurePursuitController has not been initialized.";
    return false;
  }
  if (path.empty()) {
    AERROR << "Path is empty.";
    return false;
  }
  if (steer == nullptr) {
    AERROR << "Steer pointer is null.";
    return false;
  }

  // 1. Calculate Lookahead Distance
  const int closest_index = FindClosestIndex(path, vehicle_state);
  const double lookahead_dist =
      vehicle_state(3) * lookahead_dist_ratio_ + min_lookahead_dist_;

  // 2. Search for the Target Point
  pnc::PathPoint target_point;
  bool extrapolated = false;
  if (!SearchTargetPoint(path, vehicle_state(0), vehicle_state(1),
                         closest_index, lookahead_dist, &target_point,
                         &extrapolated)) {
    AWARN << "Failed to find target point.";
    return false;
  }

  // Shift target_point laterally by lat_track_offset toward ego vehicle
  // along the reference line's lateral coordinate system.
  const double sin_theta = std::sin(target_point.theta());
  const double cos_theta = std::cos(target_point.theta());
  target_point.set_x(target_point.x() + lat_track_offset * (-sin_theta));
  target_point.set_y(target_point.y() + lat_track_offset * cos_theta);

  // 3. Calculate the steering angle
  const double alpha = SightAngle(vehicle_state(0), vehicle_state(1),
                                  vehicle_state(2), target_point);
  double kappa_ref = 0.0;
  double alpha_ref = 0.0;
  if (!extrapolated) {
    ComputeReferenceBaseline(path, closest_index, vehicle_state(0),
                             vehicle_state(1), lookahead_dist, &kappa_ref,
                             &alpha_ref);
  }
  *steer = std::atan(wheelbase_ * kappa_ref) +
           std::atan2(2.0 * wheelbase_ * std::sin(alpha - alpha_ref),
                      lookahead_dist);
  return true;
}

bool PurePursuitController::ComputeReferenceBaseline(
    const std::vector<pnc::PathPoint>& path, const int closest_index,
    const double x, const double y, const double lookahead_dist,
    double* const kappa_ref, double* const alpha_ref) const {
  *kappa_ref = 0.0;
  *alpha_ref = 0.0;
  if (closest_index < 0 || closest_index >= static_cast<int>(path.size())) {
    return false;
  }

  const pnc::PathPoint& anchor = path[closest_index];
  pnc::PathPoint ref_target;
  bool extrapolated = false;
  if (!SearchTargetPoint(path, anchor.x(), anchor.y(), closest_index,
                         lookahead_dist, &ref_target, &extrapolated) ||
      extrapolated) {
    return false;
  }

  // 不读 kappa 字段（障碍物预测轨迹全填 0），和 alpha_ref 一样按几何算
  double kappa = 0.0;
  if (!InterpolateCurvature(path, closest_index, x, y, &kappa)) {
    return false;
  }
  *kappa_ref = kappa;
  *alpha_ref = SightAngle(anchor.x(), anchor.y(), anchor.theta(), ref_target);
  return true;
}

bool PurePursuitController::InterpolateCurvature(
    const std::vector<pnc::PathPoint>& path, const int closest_index,
    const double x, const double y, double* const kappa) {
  const int n = static_cast<int>(path.size());
  if (n < 2 || closest_index < 0) {
    return false;
  }
  auto projection_ratio = [&path, x, y](const int i) {
    const double dx = path[i + 1].x() - path[i].x();
    const double dy = path[i + 1].y() - path[i].y();
    const double len_sq = dx * dx + dy * dy;
    if (len_sq < 1e-9) {
      return 0.0;
    }
    return ((x - path[i].x()) * dx + (y - path[i].y()) * dy) / len_sq;
  };

  int i = std::min(closest_index, n - 2);
  double t = projection_ratio(i);
  if (t < 0.0 && i > 0) {
    --i;
    t = projection_ratio(i);
  }
  t = pnc::Clamp(t, 0.0, 1.0);

  double kappa_begin = 0.0;
  double kappa_end = 0.0;
  if (!PointCurvature(path, i, &kappa_begin) ||
      !PointCurvature(path, i + 1, &kappa_end)) {
    return false;
  }
  *kappa = kappa_begin + t * (kappa_end - kappa_begin);
  return true;
}

bool PurePursuitController::PointCurvature(
    const std::vector<pnc::PathPoint>& path, const int index,
    double* const kappa) {
  const int last = static_cast<int>(path.size()) - 1;
  int lo = index;
  int hi = index;
  // 跨度不够就往两边扩，免得重复点、过密点把 heading 噪声放大
  while (path[hi].s() - path[lo].s() < kMinCurvatureSpan) {
    if (lo == 0 && hi == last) {
      return false;
    }
    lo = std::max(lo - 1, 0);
    hi = std::min(hi + 1, last);
  }
  *kappa = pnc::AngleDiff(path[lo].theta(), path[hi].theta()) /
           (path[hi].s() - path[lo].s());
  return true;
}

double PurePursuitController::SightAngle(
    const double x, const double y, const double theta,
    const pnc::PathPoint& target) const {
  const double dx = target.x() - x;
  const double dy = target.y() - y;
  return std::atan2(-dx * std::sin(theta) + dy * std::cos(theta),
                    dx * std::cos(theta) + dy * std::sin(theta));
}

int PurePursuitController::FindClosestIndex(
    const std::vector<pnc::PathPoint>& path,
    const Eigen::Vector4d& vehicle_state) const {
  const double rear_axle_x = vehicle_state(0);  // x from [x, y, theta, v]
  const double rear_axle_y = vehicle_state(1);  // y from [x, y, theta, v]
  double min_dist_sq = std::numeric_limits<double>::max();
  int closest_index = -1;
  for (int i = 0; i < static_cast<int>(path.size()); ++i) {
    const double dx = path[i].x() - rear_axle_x;
    const double dy = path[i].y() - rear_axle_y;
    const double dist_sq = dx * dx + dy * dy;
    if (dist_sq < min_dist_sq) {
      min_dist_sq = dist_sq;
      closest_index = i;
    }
  }
  return closest_index;
}

bool PurePursuitController::SearchTargetPoint(
    const std::vector<pnc::PathPoint>& path, const double anchor_x,
    const double anchor_y, const int closest_index, const double lookahead_dist,
    pnc::PathPoint* const target_point, bool* const extrapolated) const {
  // 空路径时 closest_index 为 -1，由下面的越界判断一并挡掉。
  if (closest_index < 0 || closest_index >= static_cast<int>(path.size())) {
    return false;
  }
  *extrapolated = false;

  // Boundary protection: if the closest point is the last path point, the
  // vehicle has reached or driven past the end of the finite-length path.
  // Pinning the target to the fixed last point would make pure pursuit curl
  // back toward it once the vehicle overshoots; extrapolate a virtual target
  // straight ahead along the end heading instead.
  if (closest_index == static_cast<int>(path.size()) - 1) {
    *target_point = ExtrapolateTargetBeyondEnd(path.back(), anchor_x, anchor_y,
                                               lookahead_dist);
    *extrapolated = true;
    return true;
  }

  // Starting from the closest point, search backwards for the first point with
  // a distance greater than the lookahead distance
  for (int i = closest_index; i < static_cast<int>(path.size()); ++i) {
    const double dx = path[i].x() - anchor_x;
    const double dy = path[i].y() - anchor_y;
    const double dist = std::sqrt(dx * dx + dy * dy);

    if (dist >= lookahead_dist) {
      // If the found point is the first point, use it directly
      if (i == 0) {
        *target_point = path[i];
        return true;
      }

      // Linearly interpolate between the previous point and the current point
      // to find the exact lookahead point
      const auto& prev_pt = path[i - 1];
      const auto& curr_pt = path[i];
      const double prev_dist = std::sqrt(std::pow(prev_pt.x() - anchor_x, 2) +
                                         std::pow(prev_pt.y() - anchor_y, 2));

      const double ratio = (lookahead_dist - prev_dist) / (dist - prev_dist);

      pnc::PathPoint interpolated_path_point;
      interpolated_path_point.set_x(prev_pt.x() +
                                    ratio * (curr_pt.x() - prev_pt.x()));
      interpolated_path_point.set_y(prev_pt.y() +
                                    ratio * (curr_pt.y() - prev_pt.y()));
      interpolated_path_point.set_theta(pnc::NormalizeAngle(
          prev_pt.theta() +
          ratio * pnc::AngleDiff(prev_pt.theta(), curr_pt.theta())));
      if (prev_pt.has_kappa() && curr_pt.has_kappa()) {
        interpolated_path_point.set_kappa(
            prev_pt.kappa() + ratio * (curr_pt.kappa() - prev_pt.kappa()));
      }
      *target_point = interpolated_path_point;
      return true;
    }
  }

  // No point beyond the lookahead distance was found before the path ended:
  // the vehicle is near/past the end. Extrapolate straight ahead rather than
  // pinning the target to the last point.
  *target_point = ExtrapolateTargetBeyondEnd(path.back(), anchor_x, anchor_y,
                                             lookahead_dist);
  *extrapolated = true;
  return true;
}

pnc::PathPoint PurePursuitController::ExtrapolateTargetBeyondEnd(
    const pnc::PathPoint& last_point, const double anchor_x,
    const double anchor_y, double lookahead_dist) const {
  const double heading = last_point.theta();
  const double dir_x = std::cos(heading);
  const double dir_y = std::sin(heading);

  // Longitudinal coordinate of the vehicle relative to the last path point,
  // measured along the end heading (positive => vehicle is past the end).
  const double s_vehicle =
      (anchor_x - last_point.x()) * dir_x + (anchor_y - last_point.y()) * dir_y;

  // Keep the target a full lookahead distance ahead of the vehicle so the
  // resulting steering points straight forward along the end heading.
  const double target_s = s_vehicle + lookahead_dist;

  pnc::PathPoint target;
  target.set_x(last_point.x() + target_s * dir_x);
  target.set_y(last_point.y() + target_s * dir_y);
  target.set_theta(heading);
  return target;
}

}  // namespace planning
}  // namespace deepway
