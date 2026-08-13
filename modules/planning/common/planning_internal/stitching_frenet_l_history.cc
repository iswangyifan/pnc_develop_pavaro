/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/planning_internal/stitching_frenet_l_history.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "common/path/path_data.h"
#include "common/trajectory/discretized_trajectory.h"

namespace deepway {
namespace planning {

namespace {

constexpr double kTimeEpsilon = 1.0e-3;
constexpr double kStitchingFrenetLHistoryDuration = 1.0;

bool InterpolateFrenetLByPathS(const PathData& path_data,
                               const double path_s, double* const l) {
  if (l == nullptr || !std::isfinite(path_s)) {
    return false;
  }

  const auto& planned_path = path_data.planned_path();
  const auto& frenet_points = path_data.frenet_points();
  if (planned_path.empty() || planned_path.size() != frenet_points.size() ||
      path_s < planned_path.front().s() || path_s > planned_path.back().s()) {
    return false;
  }

  const auto upper = std::lower_bound(
      planned_path.begin(), planned_path.end(), path_s,
      [](const pnc::PathPoint& point, const double s) {
        return point.s() < s;
      });
  if (upper == planned_path.begin()) {
    *l = frenet_points.front().l();
    return std::isfinite(*l);
  }
  if (upper == planned_path.end()) {
    *l = frenet_points.back().l();
    return std::isfinite(*l);
  }

  const size_t upper_index =
      static_cast<size_t>(std::distance(planned_path.begin(), upper));
  const size_t lower_index = upper_index - 1;
  const double interval = planned_path[upper_index].s() -
      planned_path[lower_index].s();
  if (interval <= 0.0) {
    return false;
  }
  const double ratio = std::max(
      0.0, std::min(1.0, (path_s - planned_path[lower_index].s()) / interval));
  *l = frenet_points[lower_index].l() +
      ratio * (frenet_points[upper_index].l() - frenet_points[lower_index].l());
  return std::isfinite(*l);
}

}  // namespace

bool StitchingFrenetLHistory::UpdateFromTrajectory(
    const std::string& reference_line_id, const double planning_timestamp,
    const DiscretizedTrajectory& trajectory, const PathData& path_data) {
  Clear();
  if (reference_line_id.empty() || !std::isfinite(planning_timestamp) ||
      trajectory.empty() || !trajectory.front().has_path_point()) {
    return false;
  }

  const double first_relative_time = trajectory.front().relative_time();
  const double first_path_s = trajectory.front().path_point().s();
  if (!std::isfinite(first_relative_time) || !std::isfinite(first_path_s)) {
    return false;
  }

  std::vector<Sample> samples;
  samples.reserve(trajectory.size());
  for (const auto& trajectory_point : trajectory) {
    if (!trajectory_point.has_path_point() ||
        !std::isfinite(trajectory_point.relative_time()) ||
        !std::isfinite(trajectory_point.path_point().s())) {
      return false;
    }

    const double relative_time =
        trajectory_point.relative_time() - first_relative_time;
    if (relative_time < 0.0) {
      return false;
    }
    if (relative_time > kStitchingFrenetLHistoryDuration) {
      break;
    }

    double l = 0.0;
    const double local_path_s =
        trajectory_point.path_point().s() - first_path_s;
    if (!InterpolateFrenetLByPathS(path_data, local_path_s, &l)) {
      return false;
    }
    samples.push_back({planning_timestamp + trajectory_point.relative_time(),
                       l});
  }

  return CommitSamples(reference_line_id, std::move(samples));
}

bool StitchingFrenetLHistory::CommitSamples(
    const std::string& reference_line_id, std::vector<Sample> samples) {
  Clear();
  if (reference_line_id.empty() || samples.empty()) {
    return false;
  }

  for (size_t i = 0; i < samples.size(); ++i) {
    if (!std::isfinite(samples[i].absolute_time) ||
        !std::isfinite(samples[i].l) ||
        (i > 0 && samples[i].absolute_time <=
                      samples[i - 1].absolute_time)) {
      return false;
    }
  }

  reference_line_id_ = reference_line_id;
  samples_ = std::move(samples);
  valid_ = true;
  return true;
}

bool StitchingFrenetLHistory::Query(const std::string& reference_line_id,
                                    const double absolute_time,
                                    double* const l) const {
  if (l == nullptr || !valid_ || reference_line_id.empty() ||
      reference_line_id != reference_line_id_ ||
      !std::isfinite(absolute_time)) {
    return false;
  }

  if (absolute_time < samples_.front().absolute_time - kTimeEpsilon ||
      absolute_time > samples_.back().absolute_time + kTimeEpsilon) {
    return false;
  }

  const auto upper = std::lower_bound(
      samples_.begin(), samples_.end(), absolute_time,
      [](const Sample& sample, const double time) {
        return sample.absolute_time < time;
      });
  if (upper == samples_.begin()) {
    *l = upper->l;
    return true;
  }
  if (upper == samples_.end()) {
    *l = samples_.back().l;
    return true;
  }

  const Sample& lower = *(upper - 1);
  const double interval = upper->absolute_time - lower.absolute_time;
  if (interval <= 0.0) {
    return false;
  }
  const double ratio = std::max(
      0.0, std::min(1.0, (absolute_time - lower.absolute_time) / interval));
  *l = lower.l + ratio * (upper->l - lower.l);
  return true;
}

void StitchingFrenetLHistory::Clear() {
  reference_line_id_.clear();
  samples_.clear();
  valid_ = false;
}

}  // namespace planning
}  // namespace deepway
