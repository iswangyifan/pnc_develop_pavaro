/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/trajectory_analyzer.h"

#include "Eigen/Core"
#include "common/control_gflags.h"
#include "common/logger/logger.h"
#include "common/math/golden_search.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace control {
namespace {
double PointDistanceSquare(const pnc::TrajectoryPoint &point, const double x,
                           const double y) {
  const double dx = point.path_point().x() - x;
  const double dy = point.path_point().y() - y;
  return dx * dx + dy * dy;
}
}  // namespace

void TrajectoryAnalyzer::Update(
    const planning::ADCTrajectory *planning_published_trajectory) {
  header_time_ = planning_published_trajectory->header().timestamp_sec();

  trajectory_points_ = std::vector<deepway::pnc::TrajectoryPoint>(
      planning_published_trajectory->trajectory_point().begin(),
      planning_published_trajectory->trajectory_point().end());

  // for (size_t i = trajectory_points_.size() - 15; i < trajectory_points_.size();
  //      i++) {
  //   ADEBUG << "trajectory_points_: " << trajectory_points_[i].ShortDebugString();
  // }

}

void TrajectoryAnalyzer::ExtendTrajectoryInHeadingDirection() {
  pnc::TrajectoryPoint back_point = trajectory_points_.back();
  double heading = back_point.path_point().theta();
  double x = back_point.path_point().x();
  double y = back_point.path_point().y();
  double relative_time = back_point.relative_time();
  double speed = back_point.v();

  for (int i = 1; i <= 10; i++) {
    if (speed > 10.0) {
      back_point.mutable_path_point()->set_x(x + 0.1 * i * speed *
                                                     std::cos(heading));
      back_point.mutable_path_point()->set_y(y + 0.1 * i * speed *
                                                     std::sin(heading));
    } else {
      back_point.mutable_path_point()->set_x(x + i * std::cos(heading));
      back_point.mutable_path_point()->set_y(y + i * std::sin(heading));
    }

    back_point.set_relative_time(relative_time + 0.1 * i);
    back_point.set_a(0.0);
    trajectory_points_.emplace_back(back_point);
  }
}

pnc::TrajectoryPoint TrajectoryAnalyzer::FindMinDistancePoint(
    const pnc::TrajectoryPoint &p0, const pnc::TrajectoryPoint &p1,
    const double x, const double y) const {
  auto dist_square = [&p0, &p1, &x, &y](const double s) {
    double px = pnc::lerp(p0.path_point().x(), p0.path_point().s(),
                          p1.path_point().x(), p1.path_point().s(), s);
    double py = pnc::lerp(p0.path_point().y(), p0.path_point().s(),
                          p1.path_point().y(), p1.path_point().s(), s);
    double dx = px - x;
    double dy = py - y;
    return dx * dx + dy * dy;
  };
  double s =
      pnc::GoldenSearch(dist_square, p0.path_point().s(), p1.path_point().s());

  pnc::TrajectoryPoint p = p0;
  p.mutable_path_point()->set_s(s);
  p.mutable_path_point()->set_x(
      pnc::lerp(p0.path_point().x(), p0.path_point().s(), p1.path_point().x(),
                p1.path_point().s(), s));
  p.mutable_path_point()->set_y(
      pnc::lerp(p0.path_point().y(), p0.path_point().s(), p1.path_point().y(),
                p1.path_point().s(), s));
  p.mutable_path_point()->set_theta(
      pnc::AngleSlerp(p0.path_point().theta(), p0.path_point().s(),
                      p1.path_point().theta(), p1.path_point().s(), s));
  // approximate the curvature at the intermediate point
  p.mutable_path_point()->set_kappa(
      pnc::lerp(p0.path_point().kappa(), p0.path_point().s(),
                p1.path_point().kappa(), p1.path_point().s(), s));

  p.set_v(
      pnc::lerp(p0.v(), p0.path_point().s(), p1.v(), p1.path_point().s(), s));
  p.set_a(
      pnc::lerp(p0.a(), p0.path_point().s(), p1.a(), p1.path_point().s(), s));
  p.set_relative_time(pnc::lerp(p0.relative_time(), p0.path_point().s(),
                                p1.relative_time(), p1.path_point().s(), s));
  return p;
}

pnc::TrajectoryPoint TrajectoryAnalyzer::QueryMatchedTrajectoryPoint(
    const double x, const double y) {
  // CHECK_GT(trajectory_points_.size(), 0U);

  double d_min = PointDistanceSquare(trajectory_points_.front(), x, y);
  size_t index_min = 0;
  // ADEBUG << "d_min: " << d_min;

  for (size_t i = 1; i < trajectory_points_.size(); ++i) {
    double d_temp = PointDistanceSquare(trajectory_points_[i], x, y);
    // ADEBUG << "QueryMatchedTrajectoryPoint point: "
    //        << trajectory_points_[i].path_point().ShortDebugString();
    // ADEBUG << "d_temp: " << d_temp;
    if (d_temp < d_min) {
      d_min = d_temp;
      index_min = i;
    }
  }

  index_start_ = index_min == 0 ? index_min : index_min - 1;
  size_t index_end =
      index_min + 1 == trajectory_points_.size() ? index_min : index_min + 1;

  // ADEBUG << "index start: " << index_start_;
  // ADEBUG << "index end: " << index_end;

  const double kEpsilon = 0.001;
  if (index_start_ == index_end ||
      std::fabs(trajectory_points_[index_start_].path_point().s() -
                trajectory_points_[index_end].path_point().s()) <= kEpsilon) {
    return trajectory_points_[index_start_];
  }
  return FindMinDistancePoint(trajectory_points_[index_start_],
                              trajectory_points_[index_end], x, y);
}

void TrajectoryAnalyzer::ToTrajectoryFrame(const double x, const double y,
                                           const double theta, const double v,
                                           const pnc::PathPoint &ref_point,
                                           double *ptr_s, double *ptr_s_dot,
                                           double *ptr_d,
                                           double *ptr_d_dot) const {
  double dx = x - ref_point.x();
  double dy = y - ref_point.y();

  double cos_ref_theta = std::cos(ref_point.theta());
  double sin_ref_theta = std::sin(ref_point.theta());

  // the sin of diff angle between vector (cos_ref_theta, sin_ref_theta) and
  // (dx, dy)
  double cross_rd_nd = cos_ref_theta * dy - sin_ref_theta * dx;
  *ptr_d = cross_rd_nd;

  // the cos of diff angle between vector (cos_ref_theta, sin_ref_theta) and
  // (dx, dy)
  double dot_rd_nd = dx * cos_ref_theta + dy * sin_ref_theta;
  *ptr_s = ref_point.s() + dot_rd_nd;

  double delta_theta = theta - ref_point.theta();
  double cos_delta_theta = std::cos(delta_theta);
  double sin_delta_theta = std::sin(delta_theta);

  *ptr_d_dot = v * sin_delta_theta;

  double one_minus_kappa_r_d = 1 - ref_point.kappa() * (*ptr_d);
  if (one_minus_kappa_r_d <= 0.0) {
    AERROR << "TrajectoryAnalyzer::ToTrajectoryFrame "
              "found fatal reference and actual difference. "
              "Control output might be unstable:"
           << " ref_point.kappa:" << ref_point.kappa()
           << " ref_point.x:" << ref_point.x()
           << " ref_point.y:" << ref_point.y() << " car x:" << x
           << " car y:" << y << " *ptr_d:" << *ptr_d
           << " one_minus_kappa_r_d:" << one_minus_kappa_r_d;
    // currently set to a small value to avoid control crash.
    one_minus_kappa_r_d = 0.01;
  }

  *ptr_s_dot = v * cos_delta_theta / one_minus_kappa_r_d;
}

std::pair<int, pnc::TrajectoryPoint>
TrajectoryAnalyzer::QueryNearestPointByAbsoluteTime(const double t) {
  return QueryNearestPointByRelativeTime(t - header_time_);
}

std::pair<int, pnc::TrajectoryPoint>
TrajectoryAnalyzer::QueryNearestPointByRelativeTime(const double t) {
  auto func_comp = [](const pnc::TrajectoryPoint &point,
                      const double relative_time) {
    return point.relative_time() < relative_time;
  };

  auto it_low = std::lower_bound(trajectory_points_.begin(),
                                 trajectory_points_.end(), t, func_comp);

  size_t index = it_low - trajectory_points_.begin();
  if (it_low == trajectory_points_.begin()) {
    return {0, trajectory_points_.front()};
  }

  if (it_low == trajectory_points_.end()) {
    return {trajectory_points_.size() - 1, trajectory_points_.back()};
  }

  return {index, pnc::Interpolate(*(it_low - 1), *it_low, t)};
}

const std::vector<pnc::TrajectoryPoint> &TrajectoryAnalyzer::trajectory_points()
    const {
  return trajectory_points_;
}

bool TrajectoryAnalyzer::ResampleTrajectory(
    const std::vector<double> &ref_time,
    std::vector<pnc::TrajectoryPoint> *const ret) {
  size_t i = 1;
  for (int j = 0; j < ref_time.size(); ++j) {
    if (ref_time[j] >= trajectory_points_.back().relative_time()) {
      ret->emplace_back(trajectory_points_[trajectory_points_.size() - 1]);
    } else if (ref_time[j] <= trajectory_points_.front().relative_time()) {
      ret->emplace_back(trajectory_points_[0]);
    } else {
      while (ref_time[j] > trajectory_points_[i].relative_time()) {
        ++i;
      }
      ret->emplace_back(std::move(pnc::Interpolate(
          trajectory_points_[i - 1], trajectory_points_[i], ref_time[j])));
    }
  }

  return true;
}

}  // namespace control
}  // namespace deepway