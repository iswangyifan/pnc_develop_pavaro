/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_TASKS_OPTIMIZERS_KINEMATIC_LIMIT_H_
#define PLANNING_TASKS_OPTIMIZERS_KINEMATIC_LIMIT_H_

#include <vector>

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

struct KinematicState {
  KinematicState(double _t, double _s, double _v, double _a, double _j)
      : t(_t), s(_s), v(_v), a(_a), j(_j) {}
  double t, s, v, a, j;
};

class KinematicLimit {
 public:
  KinematicLimit() = default;
  KinematicLimit(double s0, double v0, double a0, double j0, double vmax,
                 double amin, double amax, double jmin, double jmax)
      : s_0_(s0),
        v_0_(v0),
        a_0_(a0),
        j_0_(j0),
        v_max_(vmax),
        a_min_(amin),
        a_max_(amax),
        j_min_(jmin),
        j_max_(jmax) {
    upper_states_.emplace_back(0.0, s_0_, v_0_, a_0_, j_0_);
    lower_states_.emplace_back(0.0, s_0_, v_0_, a_0_, j_0_);
    for (double t = t_step_; t <= t_max_; t += t_step_) {
      // upper_state
      double s = upper_states_.back().s;
      double v = upper_states_.back().v;
      double a = upper_states_.back().a;
      double j = j_max_;

      if (a + j_max_ * t_step_ >= a_max_) {
        a = a_max_;
        j = 0.0;
      } else {
        a = a + j_max_ * t_step_;
      }

      if (v + a * t_step_ >= v_max_) {
        v = v_max_;
        a = 0.0;
      } else {
        v = v + a * t_step_;
      }

      s = s + v * t_step_;

      upper_states_.emplace_back(t, s, v, a, j);

      // lower_state
      s = lower_states_.back().s;
      v = lower_states_.back().v;
      a = lower_states_.back().a;
      j = j_min_;

      if (a + j_min_ * t_step_ <= a_min_) {
        a = a_min_;
        j = 0.0;
      } else {
        a = a + j_min_ * t_step_;
      }

      if (v + a * t_step_ <= 0.0) {
        v = 0.0;
        a = 0.0;
      } else {
        v = v + a * t_step_;
      }

      s = s + v * t_step_;

      lower_states_.emplace_back(t, s, v, a, j);
    }
  }

  const std::pair<KinematicState, KinematicState>& GetLimit(double t) {
    int size = t / t_step_;
    if (size < 0) {
      size = 0;
    }

    if (size > lower_states_.size() - 1) {
      size = lower_states_.size() - 1;
    }
    return std::make_pair(lower_states_[size], upper_states_[size]);
  }

  const KinematicState& GetLowerLimit(double t) { return GetLimit(t).first; }

  const KinematicState& GetUpperLimit(double t) { return GetLimit(t).second; }

  const std::vector<KinematicState>& GetLowerLimit() { return lower_states_; }

  const std::vector<KinematicState>& GetUpperLimit() { return upper_states_; }

  ~KinematicLimit() = default;

 private:
  double t_max_ = 8.0;
  double t_step_ = 0.1;

  double v_min_ = 0.0;
  double v_max_ = 20.0;

  double a_min_ = -4.0;
  double a_max_ = 4.0;

  double j_min_ = -2.0;
  double j_max_ = -2.0;

  double s_0_, v_0_, a_0_, j_0_;
  std::vector<KinematicState> upper_states_;
  std::vector<KinematicState> lower_states_;
};

}  // namespace planning
}  // namespace deepway

#endif