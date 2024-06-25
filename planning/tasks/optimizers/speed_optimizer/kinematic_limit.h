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
  void DebugString() const {
    ADEBUG << "t: " << t << ", s: " << s << ", v: " << v << ", a: " << a
           << ", j: " << j;
  }
};

class KinematicLimit {
 public:
  KinematicLimit() = default;
  KinematicLimit(const double s0, const double v0, const double a0,
                 const double j0, const double vmax, const double amin,
                 const double amax, const double jmin, const double jmax,
                 const double delta_t, const double total_t)
      : s_0_(s0),
        v_0_(v0),
        a_0_(a0),
        j_0_(j0),
        v_max_(vmax),
        a_min_(amin),
        a_max_(amax),
        j_min_(jmin),
        j_max_(jmax),
        t_step_(delta_t),
        t_max_(total_t) {
    constexpr double kMathEpsilon = 1e-5;
    if (t_step_ < kMathEpsilon) {
      t_step_ = 0.1;
    }
    if (t_max_ <= t_step_ + kMathEpsilon) {
      t_max_ = 8.0;
    }
    upper_states_.emplace_back(0.0, s_0_, v_0_, a_0_, j_0_);
    lower_states_.emplace_back(0.0, s_0_, v_0_, a_0_, j_0_);
    for (double t = t_step_; t <= t_max_; t += t_step_) {
      // upper_state
      double last_s = upper_states_.back().s;
      double last_v = upper_states_.back().v;
      double last_a = upper_states_.back().a;
      double j = j_max_;
      double a = last_a + j * t_step_;
      if (a >= a_max_) {
        a = a_max_;
        j = 0;
      }
      double v = last_v + last_a * t_step_ + 1 / 2 * j * t_step_ * t_step_;
      if (v >= v_max_) {
        v = v_max_;
        a = 0.0;
        j = 0.0;
      }

      double s = last_s + last_v * t_step_ +
                 1 / 2 * last_a * t_step_ * t_step_ +
                 1 / 6 * j * t_step_ * t_step_ * t_step_;

      upper_states_.emplace_back(t, s, v, a, j);

      // lower_state
      // upper_state
      last_s = lower_states_.back().s;
      last_v = lower_states_.back().v;
      last_a = lower_states_.back().a;
      j = j_min_;
      a = last_a + j * t_step_;
      if (a <= a_min_) {
        a = a_min_;
        j = 0;
      }
      v = last_v + last_a * t_step_ + 1 / 2 * j * t_step_ * t_step_;
      if (v <= v_min_) {
        v = v_min_;
        a = 0.0;
        j = 0.0;
      }

      s = last_s + last_v * t_step_ + 1 / 2 * last_a * t_step_ * t_step_ +
          1 / 6 * j * t_step_ * t_step_ * t_step_;

      lower_states_.emplace_back(t, s, v, a, j);
    }
  }

  const std::pair<KinematicState, KinematicState> GetLimit(double t) const {
    int size = static_cast<int>(t / t_step_);
    if (size < 0) {
      size = 0;
    }

    if (size > lower_states_.size() - 1) {
      size = static_cast<int>(lower_states_.size()) - 1;
    }
    return std::make_pair(lower_states_[size], upper_states_[size]);
  }

  const KinematicState GetLowerLimit(double t) const {
    return GetLimit(t).first;
  }

  const KinematicState GetUpperLimit(double t) const {
    return GetLimit(t).second;
  }

  const std::vector<KinematicState> GetLowerLimit() const {
    return lower_states_;
  }

  const std::vector<KinematicState> GetUpperLimit() const {
    return upper_states_;
  }

  ~KinematicLimit() = default;

 private:
  double t_max_ = 8.0;
  double t_step_ = 0.1;

  double v_min_ = 0.0;
  double v_max_ = 30.0;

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