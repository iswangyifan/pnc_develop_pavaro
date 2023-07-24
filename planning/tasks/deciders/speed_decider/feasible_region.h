/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_FEASIBLE_REGION_H_
#define PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_FEASIBLE_REGION_H_

#include <array>

namespace deepway {
namespace planning {
class FeasibleRegion {
 public:
  explicit FeasibleRegion(const std::array<double, 3>& init_s);

  double SUpper(const double t) const;

  double SLower(const double t) const;

  double VUpper(const double t) const;

  double VLower(const double t) const;

  double TLower(const double s) const;

 private:
  std::array<double, 3> init_s_;
  
  double v_max_ = 40.0;

  double t_at_zero_speed_;
  
  double t_at_max_speed_;

  double s_at_zero_speed_;
  double s_at_max_speed_;
};
} // namespace planning
} // namespace deepway
#endif // PLANNING_TASKS_DECIDERS_SPEED_DEICEIR_FEASIBLE_REGION_H_