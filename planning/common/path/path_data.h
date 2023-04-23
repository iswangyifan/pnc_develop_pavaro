/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PATH_PATH_DATA_H_
#define PLANNING_COMMON_PATH_PATH_DATA_H_

#include <vector>

#include "pnc_point.pb.h"

namespace deepway {
namespace planning {

class PathData {
 public:
  PathData() = default;
  ~PathData() = default;

  void set_reference_points(const std::vector<pnc::PathPoint>& points);

  bool set_frenet_points(const std::vector<pnc::FrenetFramePoint>& points);

  const std::vector<pnc::PathPoint>& planned_path() const;

  double TotalLength() const;

  pnc::PathPoint GetPathPointByS(const double) const;
  
 private:
  bool FrenetPathToCartesianPath();
  bool FrenetPointToCartesianPoint(
      const pnc::FrenetFramePoint& frenet_point,
      const pnc::PathPoint& path_point);

 private:
  std::vector<pnc::PathPoint> reference_points_;
  std::vector<pnc::PathPoint> planned_path_;
  std::vector<pnc::FrenetFramePoint> frenet_points_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_PATH_PATH_DATA_H_