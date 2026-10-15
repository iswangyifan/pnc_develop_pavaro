/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_PATH_PATH_BOUNDARY_H_
#define PLANNING_COMMON_PATH_PATH_BOUNDARY_H_

#include <vector>
#include <string>

#include "pnc_point.pb.h"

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

  void set_label(const std::string& label);
  const std::string& label() const;

  void set_start_s(const double& start_s);
  const double start_s() const;

  void set_delta_s(const double& delta_s);
  const double delta_s() const;

  void set_lane_boundary(const std::vector<std::pair<double, double>>& boundary);
  const std::vector<std::pair<double, double>>& lane_boundary() const;

  void set_obstacle_boundary(const std::vector<std::pair<double, double>>& boundary);
  const std::vector<std::pair<double, double>>& obstacle_boundary() const;

  void set_path_boundary(const std::vector<std::pair<double, double>>& boundary);
  const std::vector<std::pair<double, double>>& path_boundary() const;

  void set_blocking_obstacle_id(const std::string& obs_id);
  const std::string& blocking_obstacle_id() const;

  void set_is_path_boundary_clear(const bool is_path_boundary_clear);

  const bool is_path_boundary_clear() const;

  void set_toll_gate_occ_pass_through_point(const pnc::PathPoint& point);
  bool has_toll_gate_occ_pass_through_point() const;
  const pnc::PathPoint& toll_gate_occ_pass_through_point() const;

  void set_has_toll_gate_bilateral_constraint(const bool active) {
    has_toll_gate_bilateral_constraint_ = active;
  }
  bool has_toll_gate_bilateral_constraint() const {
    return has_toll_gate_bilateral_constraint_;
  }

  bool Vailed() const;

  double Length() const;

 private:
  void MergeBoundary();
 private:
  std::string label_ = "regular";
  double start_s_ = 0.0;
  double delta_s_ = 0.0;
  std::vector<std::pair<double, double>> lane_boundary_;
  std::vector<std::pair<double, double>> obstacle_boundary_;
  // merge lane_boundary_ and obstacle_boundary_
  std::vector<std::pair<double, double>> path_boundary_;
  std::string blocking_obstacle_id_ = "";
  bool is_path_boundary_clear_ = true;
  bool has_toll_gate_occ_pass_through_point_ = false;
  // Current AVM CURB observations pass the 0.5/2/4/6 m narrow-width gate.
  bool has_toll_gate_bilateral_constraint_ = false;
  pnc::PathPoint toll_gate_occ_pass_through_point_;
};

} // namespace planning 
} // namespace deepway

#endif // PLANNING_COMMON_PATH_PATH_BOUNDARY_H_
