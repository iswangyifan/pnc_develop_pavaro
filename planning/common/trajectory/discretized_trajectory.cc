/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/trajectory/discretized_trajectory.h"

#include <limits>

#include "common/logger/logger.h"
#include "common/math/linear_interpolation.h"

namespace deepway {
namespace planning {

using TrajectoryPoint = pnc::TrajectoryPoint;

DiscretizedTrajectory::DiscretizedTrajectory(
    const ADCTrajectory& trajectory) {
  assign(trajectory.trajectory_point().begin(),
         trajectory.trajectory_point().end());
  if (empty()) {
    AWARN << "trajectory points is empty!";
  }
}
    

DiscretizedTrajectory::DiscretizedTrajectory(
    const std::vector<TrajectoryPoint>& trajectory_points)
    : std::vector<TrajectoryPoint>(trajectory_points) {
  if (trajectory_points.empty()) {
    AWARN << "trajectory points is empty!";
  }
}
  
void DiscretizedTrajectory::set_trajectory_points(
    const std::vector<TrajectoryPoint>& trajectory_points) {
  assign(trajectory_points.begin(), trajectory_points.end());
}
    
TrajectoryPoint DiscretizedTrajectory::StartPoint() const {
  if (empty()) {
    AWARN << "trajectory is empty, return a default construct TrajectoryPoint.";
    TrajectoryPoint tp;
    return tp;
  }
  return front();
}

double DiscretizedTrajectory::GetTemporalLength() const {
  if (empty()) {
    return 0.0;
  }
  return back().relative_time() - front().relative_time();
}

double DiscretizedTrajectory::GetSptialLength() const {
   if (empty()) {
    return 0.0;
  }
  return back().path_point().s() - front().path_point().s();
}

TrajectoryPoint DiscretizedTrajectory::Evaluate(
    const double relative_time) const {
  auto comp = [](const TrajectoryPoint& pt, const double time) {
    return pt.relative_time() < time;
  };

  auto it_lower = std::lower_bound(begin(), end(), relative_time, comp);
  if (it_lower == begin()) {
    return front();
  } else if (it_lower == end()) {
    return back();
  }
  return pnc::Interpolate(*(it_lower - 1), *it_lower, relative_time);
}

bool DiscretizedTrajectory::QueryLowerBoundPoint(
    const double relative_time, size_t* const index, const double epsilon) const {
  if (empty()) {
    return false;
  }

  if (index == nullptr) {
    return false;
  }

  if (relative_time >= back().relative_time()) {
    *index = size() - 1;
    return true;
  }
  auto comp = [&epsilon](const TrajectoryPoint& tp, 
                         const double time) {
    return tp.relative_time() + epsilon < time;                  
  };
  auto it_lower = std::lower_bound(begin(), end(), relative_time, comp);
  *index = std::distance(begin(), it_lower);
  return true;
}

size_t DiscretizedTrajectory::QueryNearestPoint(
    const pnc::Vec2d& position) const {
  double dist_sqrt_min = std::numeric_limits<double>::max();
  size_t index_min = 0;
  for (size_t i = 0; i < size(); ++i) {
    const pnc::Vec2d curr_pt(data()[i].path_point().x(), 
                             data()[i].path_point().y());
    const double dist_sqr = curr_pt.DistanceSquareTo(position);
    if (dist_sqr < dist_sqrt_min) {
      dist_sqrt_min = dist_sqr;
      index_min = i;
    }
  }
  return index_min;
}

bool DiscretizedTrajectory::AppendTrajectoryPoint(
    const TrajectoryPoint& trajectory_point) {
  if (!empty()) {
    if (trajectory_point.relative_time() <= back().relative_time()) {
      AERROR << "AppendTrajectoryPoint relative time error.";
      return false;
    }
  }
  push_back(trajectory_point);
  return true;
}

bool DiscretizedTrajectory::AppendTrajectoryPoints(
    const std::vector<TrajectoryPoint>& trajectory_points) {
  if (!empty()) {
    if (trajectory_points.front().relative_time() <= back().relative_time()) {
      AERROR << "AppendTrajectoryPoints relative time error.";
      return false;
    }
  }
  for (const auto& pt : trajectory_points) {
    push_back(pt);
  }
  return true;
}

bool DiscretizedTrajectory::PrependTrajectoryPoint(
    const pnc::TrajectoryPoint& trajectory_point) {
  if (!empty()) {
    if (trajectory_point.relative_time() >= front().relative_time()) {
      AERROR << "PrependTrajectoryPoint relative time error.";
      return false;
    }
  }
  insert(begin(), trajectory_point);
  return true;
}

bool DiscretizedTrajectory::PrependTrajectoryPoints(
    const std::vector<TrajectoryPoint>& trajectory_points) {
  if (!empty() && trajectory_points.size() > 1) {
    if (trajectory_points.back().relative_time() >=
        front().relative_time()) {
      AERROR << "PrependTrajectoryPoints relative time error.";
      return false;
    }
  }
  insert(begin(), trajectory_points.begin(), trajectory_points.end());
  return true;
}
      
const TrajectoryPoint& DiscretizedTrajectory::TrajectoryPointAt(
    const size_t index) const {
  return data()[index];
}

void DiscretizedTrajectory::UpdateRelativeTime(const double dt) {
  for (size_t i = 0; i < size(); ++i) {
    data()[i].set_relative_time(data()[i].relative_time() + dt);
  }
}

} // namespace planning
} // namespace deepway