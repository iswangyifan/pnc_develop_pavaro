/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/lookup_table_1d.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/logger.h"

namespace deepway {
namespace safety {
namespace {

constexpr double kDoubleEpsilon = 1.0e-9;

}  // namespace

LookupTable1D::LookupTable1D(const Points& points, ExtrapolationMode mode) {
  const bool initialized = Init(points, mode);
  if (!initialized) {
    AERROR << "LookupTable1D constructor failed to initialize from points.";
  }
}

LookupTable1D::LookupTable1D(Points&& points, ExtrapolationMode mode) {
  const bool initialized = Init(points, mode);
  if (!initialized) {
    AERROR << "LookupTable1D constructor failed to initialize from points.";
  }
}

bool LookupTable1D::Init(const Points& points, ExtrapolationMode mode) {
  if (points.size() < 2U) {
    AERROR << "LookupTable1D init failed: at least 2 points are required.";
    return false;
  }

  Points sorted_points = points;
  std::sort(
      sorted_points.begin(), sorted_points.end(),
      [](const Point& lhs, const Point& rhs) { return lhs.first < rhs.first; });

  for (const auto& point : sorted_points) {
    if (!IsFinite(point.first) || !IsFinite(point.second)) {
      AERROR << "LookupTable1D init failed: x/y must be finite values.";
      return false;
    }
  }

  for (std::size_t i = 1; i < sorted_points.size(); ++i) {
    const double x_prev = sorted_points[i - 1].first;
    const double x_curr = sorted_points[i].first;
    if (x_curr - x_prev <= kDoubleEpsilon) {
      AERROR << "LookupTable1D init failed: x values must be strictly "
                "increasing with no duplicates.";
      return false;
    }
  }

  points_ = std::move(sorted_points);
  mode_ = mode;
  return true;
}

double LookupTable1D::Lookup(double x) const {
  double y = 0.0;
  if (Lookup(x, &y)) {
    return y;
  }

  if (!IsInitialized()) {
    AERROR << "LookupTable1D lookup failed: table is not initialized.";
    return 0.0;
  }

  // kInvalid mode can fail for out-of-range x. Return clamped endpoint as safe
  // fallback in this convenience API.
  if (x <= points_.front().first) {
    return points_.front().second;
  }
  return points_.back().second;
}

bool LookupTable1D::Lookup(double x, double* y) const {
  if (y == nullptr) {
    AERROR << "LookupTable1D lookup failed: output pointer is null.";
    return false;
  }

  if (!IsInitialized()) {
    AERROR << "LookupTable1D lookup failed: table is not initialized.";
    return false;
  }

  const double min_x = points_.front().first;
  const double max_x = points_.back().first;

  if (x < min_x) {
    if (mode_ == ExtrapolationMode::kInvalid) {
      return false;
    }
    if (mode_ == ExtrapolationMode::kClamp) {
      *y = points_.front().second;
      return true;
    }
    *y = InterpolateAtSegment(0U, x);
    return true;
  }

  if (x > max_x) {
    if (mode_ == ExtrapolationMode::kInvalid) {
      return false;
    }
    if (mode_ == ExtrapolationMode::kClamp) {
      *y = points_.back().second;
      return true;
    }
    *y = InterpolateAtSegment(points_.size() - 2U, x);
    return true;
  }

  auto lower_it = std::lower_bound(
      points_.begin(), points_.end(), x,
      [](const Point& point, double value) { return point.first < value; });

  if (lower_it != points_.end() &&
      std::fabs(lower_it->first - x) <= kDoubleEpsilon) {
    *y = lower_it->second;
    return true;
  }

  if (lower_it == points_.begin()) {
    *y = lower_it->second;
    return true;
  }

  const std::size_t segment_index =
      static_cast<std::size_t>(std::distance(points_.begin(), lower_it) - 1);
  *y = InterpolateAtSegment(segment_index, x);
  return true;
}

std::vector<double> LookupTable1D::LookupBatch(
    const std::vector<double>& xs) const {
  std::vector<double> ys;
  ys.reserve(xs.size());
  for (const double x : xs) {
    ys.push_back(Lookup(x));
  }
  return ys;
}

bool LookupTable1D::Slope(double x, double* slope) const {
  if (slope == nullptr) {
    AERROR << "LookupTable1D slope query failed: output pointer is null.";
    return false;
  }

  if (!IsInitialized()) {
    AERROR << "LookupTable1D slope query failed: table is not initialized.";
    return false;
  }

  if (mode_ == ExtrapolationMode::kInvalid &&
      (x < points_.front().first || x > points_.back().first)) {
    return false;
  }

  const std::size_t segment_index = FindSegmentIndexForSlope(x);
  const double x0 = points_[segment_index].first;
  const double y0 = points_[segment_index].second;
  const double x1 = points_[segment_index + 1U].first;
  const double y1 = points_[segment_index + 1U].second;
  const double dx = x1 - x0;

  if (std::fabs(dx) <= kDoubleEpsilon) {
    AERROR << "LookupTable1D slope query failed: segment has near-zero dx.";
    return false;
  }

  *slope = (y1 - y0) / dx;
  return true;
}

bool LookupTable1D::Empty() const { return points_.empty(); }

std::size_t LookupTable1D::Size() const { return points_.size(); }

double LookupTable1D::MinX() const {
  if (!IsInitialized()) {
    AERROR << "LookupTable1D MinX query failed: table is not initialized.";
    return 0.0;
  }
  return points_.front().first;
}

double LookupTable1D::MaxX() const {
  if (!IsInitialized()) {
    AERROR << "LookupTable1D MaxX query failed: table is not initialized.";
    return 0.0;
  }
  return points_.back().first;
}

bool LookupTable1D::IsMonotonicX() const {
  if (!IsInitialized()) {
    return false;
  }

  for (std::size_t i = 1; i < points_.size(); ++i) {
    if (points_[i].first - points_[i - 1U].first <= kDoubleEpsilon) {
      return false;
    }
  }
  return true;
}

bool LookupTable1D::IsInitialized() const { return points_.size() >= 2U; }

bool LookupTable1D::IsFinite(double value) {
  return std::isfinite(value);
}

std::size_t LookupTable1D::FindSegmentIndexForSlope(double x) const {
  if (x <= points_.front().first) {
    return 0U;
  }

  if (x >= points_.back().first) {
    return points_.size() - 2U;
  }

  auto lower_it = std::lower_bound(
      points_.begin(), points_.end(), x,
      [](const Point& point, double value) { return point.first < value; });

  if (lower_it == points_.begin()) {
    return 0U;
  }

  if (lower_it == points_.end()) {
    return points_.size() - 2U;
  }

  const std::size_t lower_index =
      static_cast<std::size_t>(std::distance(points_.begin(), lower_it));

  if (std::fabs(lower_it->first - x) <= kDoubleEpsilon) {
    if (lower_index == points_.size() - 1U) {
      return points_.size() - 2U;
    }
    return lower_index;
  }

  return lower_index - 1U;
}

double LookupTable1D::InterpolateAtSegment(std::size_t segment_index,
                                           double x) const {
  const double x0 = points_[segment_index].first;
  const double y0 = points_[segment_index].second;
  const double x1 = points_[segment_index + 1U].first;
  const double y1 = points_[segment_index + 1U].second;
  const double dx = x1 - x0;

  if (std::fabs(dx) <= kDoubleEpsilon) {
    AWARN << "LookupTable1D interpolate: near-zero dx, fallback to y0.";
    return y0;
  }

  const double ratio = (x - x0) / dx;
  return y0 + ratio * (y1 - y0);
}

}  // namespace safety
}  // namespace deepway
