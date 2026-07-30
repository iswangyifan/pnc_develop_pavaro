/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef SAFETY_COMMON_TRAJECTORY_PLANNER_H_
#define SAFETY_COMMON_TRAJECTORY_PLANNER_H_

#include <vector>

#include "safety_config.pb.h"

namespace deepway {
namespace safety {

class TrajectoryPlanner {
 public:
  using Coefficients = std::array<double, 6>;

  TrajectoryPlanner(double max_offset_with_boundary = 0.5,
                    double max_offset_no_boundary = 0.3,
                    double duration_base = 1.2,
                    double duration_speed_factor = 0.005,
                    std::vector<double> duration_speed_bp = {},
                    std::vector<double> duration_values = {});

  bool GenerateTrajectory(double y0, double vy0, double ay0, double desired_d,
                          double v_kph, bool boundary_valid,
                          double max_left_allowed = 0.0,
                          double max_right_allowed = 0.0);

  bool GetReference(double t, double& y, double& vy, double& ay) const;

  double GetDuration() const { return duration_; }

  double GetTargetOffset() const { return target_offset_; }

  void TrajectoryDebug();

 private:
  static Coefficients ComputeCoefficients(double y0, double vy0, double ay0,
                                          double yT, double vyT, double ayT,
                                          double T);

  double ComputeDuration(double v_kph) const;

  double LimitOffset(double desired, bool boundary_valid,
                     double max_left_allowed, double max_right_allowed) const;

 private:
  double max_offset_with_boundary_;
  double max_offset_no_boundary_;
  double duration_base_;
  double duration_speed_factor_;
  std::vector<double> duration_speed_bp_;
  std::vector<double> duration_values_;

  Coefficients coeffs_;
  double duration_;
  double target_offset_;
  bool trajectory_valid_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_TRAJECTORY_PLANNER_H_
