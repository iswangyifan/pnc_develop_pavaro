/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PATH_PATH_DATA_H_
#define PLANNING_COMMON_PATH_PATH_DATA_H_

#include <vector>

#include "pnc_point.pb.h"
#include "common/path/discretized_path.h"

namespace deepway {
namespace planning {

class PathData {
 public:
  PathData() = default;
  ~PathData() = default;

  void set_reference_points(const std::vector<pnc::PathPoint>& points) {
    reference_points_ = points;
  }

  void set_start_point(const pnc::PathPoint& point) {
    start_point_ = point;
  }

  const std::vector<pnc::PathPoint>& reference_points() const {
    return reference_points_;
  }

  void set_planned_path(const std::vector<pnc::PathPoint>& points) {
    planned_path_ = points;
  }

  const std::vector<pnc::FrenetFramePoint>& frenet_points() const {
    return frenet_points_;
  }

  bool set_frenet_points(const std::vector<pnc::FrenetFramePoint>& points);

  const std::vector<pnc::PathPoint>& planned_path() const {
    return planned_path_;
  }

  double TotalLength() const;

  bool GetPathPointByS(const double s, pnc::PathPoint* const pt) const;

  std::string DebugString() const;

  std::string label() const {
    return label_;
  }

  void set_label(const std::string& label) {
    label_ = label;
  }
  
 private:
  bool FrenetPathToCartesianPath();

  void UpdatePlannedPath();

  void UpdateTrailerState();

  void GetFutureTrailerTheta(
    const pnc::PathPoint& cur_pt, pnc::PathPoint* const next_pt);

  pnc::PathPoint FrenetPointToCartesianPoint(
      const pnc::FrenetFramePoint& frenet_point,
      const pnc::PathPoint& ref_point);
  
  std::vector<pnc::PathPoint>::const_iterator QueryLowerBound(
    const std::vector<pnc::PathPoint>& points, const double s) const;

  std::vector<pnc::PathPoint>::const_iterator QueryUpperBound(
    const std::vector<pnc::PathPoint>& points, const double s) const;

 private:
  std::vector<pnc::PathPoint> reference_points_;
  std::vector<pnc::PathPoint> planned_path_;
  std::vector<pnc::FrenetFramePoint> frenet_points_;
  std::string label_ = "regular";
  pnc::PathPoint start_point_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_PATH_PATH_DATA_H_
