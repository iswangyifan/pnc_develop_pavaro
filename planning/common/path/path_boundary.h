/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PATH_PATH_BOUNDARY_H_
#define PLANNING_COMMON_PATH_PATH_BOUNDARY_H_

#include <vector>

namespace deepway {
namespace planning {

class PathBoundary {
 public:
  PathBoundary() = default;
  PathBoundary(const double start_s, const double delta_s,
               const std::vector<std::pair<double, double>>& lane_boundary,
               const std::vector<std::pair<double, double>>& obstacle_boundary);
  PathBoundary(const double start_s, const double delta_s,
               const std::vector<std::pair<double, double>>& path_boundary);

  const double start_s() const;
  const double delta_s() const;

  void set_lane_boundary(const std::vector<std::pair<double, double>>& boundary);
  void set_obstacle_boundary(const std::vector<std::pair<double, double>>& boundary);
  void set_path_boundary(const std::vector<std::pair<double, double>>& boundary);

  const std::vector<std::pair<double, double>>& lane_boundary() const;
  const std::vector<std::pair<double, double>>& obstacle_boundary() const;
  const std::vector<std::pair<double, double>>& path_boundary() const;
 private:
  void MergeBoundary();
 private:
  double start_s_ = 0.0;
  double delta_s_ = 0.0;
  std::vector<std::pair<double, double>> lane_boundary_;
  std::vector<std::pair<double, double>> obstacle_boundary_;
  // merge lane_boundary_ and obstacle_boundary_
  std::vector<std::pair<double, double>> path_boundary_;
};

} // namespace planning 
} // namespace deepway

#endif // PLANNING_COMMON_PATH_PATH_BOUNDARY_H_