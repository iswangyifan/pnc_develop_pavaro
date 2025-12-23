/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/pure_pursuite_controller.h"

#include <limits>

#include "common/truck_config/truck_config_provider.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "common/math/linear_interpolation.h"

namespace deepway {
namespace planning {

Trajectory1d::Trajectory1d(const std::vector<double> &xs, const std::vector<double> &ys) {
  resize(xs.size());
  for(int i = 0; i < size(); i++) {
    this->at(i) = Vec2d(xs[i], ys[i]);
  }
}

Trajectory1d::Trajectory1d(const std::vector<double> &xs, double y) {
  resize(xs.size());
  for(int i = 0; i < size(); i++) {
    this->at(i) = Vec2d(xs[i], y);
  }
}

double Trajectory1d::Evaluate(double x) const {
  if(x > back().x()) {
    return back().y();
  }

  auto iter = std::lower_bound(begin(), end(), x, [](const Vec2d &a, double xx) {
    return a.x() < xx;
  });

  if(iter == begin()) {
    return iter->y();
  }

  auto prev = std::prev(iter, 1);
  return pnc::lerp(prev->y(), prev->x(), iter->y(), iter->x(), x);
}

Trajectory1d Trajectory1d::Interpolate1d(const std::vector<double> &xi) const {
  std::vector<double> ys(xi.size());
  for (size_t i = 0; i < xi.size(); i++) {
    ys[i] = Evaluate(xi[i]);
  }
  return { xi, ys };
}

void PurePursuitController::Init(
    const PurePursuiteControllerConfig& config) {
  Reset();
  nominal_v_ = config.nominal_v();
  intergrate_n_ = config.intergrate_n();
  dt_ = config.dt();
  max_rollout_time_ = config.max_rollout_time();
  lookahead_distance_ = config.lookahead_distance();
  
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double steer_ratio = truck_config.tractor_config().steer_ratio();
  wheel_base_ = truck_config.tractor_config().wheel_base();
  max_steer_angle_rate_ = truck_config.tractor_config().max_steer_angle_rate() / steer_ratio / 180.0 * M_PI * 2.0;
  max_steer_angle_ = truck_config.tractor_config().max_steer_angle() / steer_ratio / 180.0 * M_PI;

  mean_filter_ = pnc::MeanFilter(
      static_cast<std::uint_fast8_t>(config.mean_filter_window()));
}

bool PurePursuitController::Track(
    std::vector<PathPoint>* const path_points) {
  if (path_points == nullptr || path_points->empty()) {
    AERROR << "Input ptr is null or input points is empty.";
    return false;
  }

  Reset();

  followed_path_ = *path_points;
  // Resample(&followed_path_);
  cur_state_ = followed_path_.front();
  cur_state_.set_s(0.0);

  std::vector<PathPoint> smooth_path;
  smooth_path.push_back(cur_state_);
  ranges_.emplace_back(0, followed_path_.size());
  
  last_index_ = static_cast<int>(followed_path_.size() - 1);
  while (cur_time_ < max_rollout_time_ && lookahead_index_ < last_index_ - 1) {
    GetLookaheadIndex();
    ImprovedController(&smooth_path);
    cur_time_ += dt_;
  }

  Resample(smooth_path, path_points);
  // ADEBUG << "resample length: " << path_points->front().s() << ", " << path_points->back().s();
  return true;
}

void PurePursuitController::GetLookaheadIndex() {
  bool found_lookahead = false;
  double min_distance = std::numeric_limits<double>::max();
  int follow_path_size = static_cast<int>(followed_path_.size());
  int range = 50;
  int end = (car_index_ + range) < follow_path_size - 1
                ? (car_index_ + range)
                : follow_path_size - 1;
  // ADEBUG << "cur_state_ x, y, theta: " << cur_state_.x() << ", " << cur_state_.y() << ", " << cur_state_.theta();
  for (int i = car_index_; i < end; i++) {
    double distance = distance_to_path(i, cur_state_.x(), cur_state_.y());
    if (distance < min_distance) {
      car_index_ = i;
      min_distance = distance;
    }
  }
  for (int i = car_index_; i < end; i++) {
    double distance = distance_to_path(i, cur_state_.x(), cur_state_.y());
    if (distance >= lookahead_distance_) {
      lookahead_index_ = i;
      lookahead_index_ = lookahead_index_ - 10 >= car_index_ ? lookahead_index_ : car_index_ + 10;
      lookahead_index_ = lookahead_index_ >= last_lookahead_index_ ? lookahead_index_ : last_lookahead_index_;
      lookahead_index_ = std::min(lookahead_index_, follow_path_size - 1);
      found_lookahead = true;
      break;
    }
  }
  if (!found_lookahead) {
    lookahead_index_ = end - 1;
  }
  last_lookahead_index_ = lookahead_index_;
  // ADEBUG << "car_index_: " << car_index_;
}

void PurePursuitController::ImprovedController(
    std::vector<PathPoint>* const smooth_path) {
  PathPoint& lookahead = followed_path_[lookahead_index_];
  // ADEBUG << "lookahead x, y: " << lookahead.x() << ", " << lookahead.y();
  double lookahead_distance =
      distance_to_path(lookahead_index_, cur_state_.x(), cur_state_.y());
  double eta = std::atan2(lookahead.y() - cur_state_.y(), lookahead.x() - cur_state_.x()) -
               cur_state_.theta();
  double delta = std::atan2(2.0 * wheel_base_ * std::sin(eta) / lookahead_distance, 1.0);
  double dt = dt_ / intergrate_n_;
  
  double max_steer_angle_rate = max_steer_angle_rate_;
  double max_steer_angle = max_steer_angle_;
  double current_speed = pnc::TruckStateProvider::speed();
  if (current_speed < 36.0 / 3.6) {
    max_steer_angle_rate = max_steer_angle_rate_ * 5.0;
    max_steer_angle = max_steer_angle_ * 1.2;
  }

  double steer_angle_rate = pnc::NormalizeAngle(delta - pre_delta_) / dt_;
  // ADEBUG << "lookahead_index_: " << lookahead_index_;
  double used_steer_angle_rate = steer_angle_rate;
  if (std::fabs(used_steer_angle_rate) > max_steer_angle_rate) {
    used_steer_angle_rate =
      used_steer_angle_rate > 0 ? max_steer_angle_rate : -max_steer_angle_rate;
  }

  PathPoint pt = cur_state_;
  double input_delta = 0.0;
  for (int i = 1; i <= intergrate_n_; ++i) {
    input_delta = pre_delta_ + used_steer_angle_rate * dt * i;
    if (std::fabs(input_delta) > max_steer_angle) {
      input_delta = input_delta > 0 ? max_steer_angle : -max_steer_angle;
    }
    // input_delta = mean_filter_.Update(input_delta);
    UpdateVehicleState(input_delta, dt, &pt);
    smooth_path->emplace_back(pt);
  }

  // double t_used = fabs((delta - pre_delta_) / max_steer_angle_rate_);
  // int n_used = int(t_used / dt);
  // n_used = n_used > intergrate_n_ ? intergrate_n_ : n_used;
  // double steer_angle_rate = (delta - pre_delta_) / dt_;
  // double used_steer_angle_rate = steer_angle_rate;
  // if (std::fabs(used_steer_angle_rate) > max_steer_angle_rate_) {
  //   used_steer_angle_rate =
  //     steer_angle_rate > 0 ? max_steer_angle_rate_ : -max_steer_angle_rate_;
  // }
  // PathPoint pt = cur_state_;
  // for (int i = 1; i <= n_used; ++i) {
  //   double input_delta = pre_delta_ + used_steer_angle_rate * dt * i;
  //   if (fabs(input_delta) > max_steer_angle_) {
  //     input_delta = input_delta > 0 ? max_steer_angle_ : -max_steer_angle_;
  //   }
  //   UpdateVehicleState(input_delta, dt, &pt);
  //   smooth_path->emplace_back(pt);
  // }
  // double input_delta = pre_delta_ + used_steer_angle_rate * dt * n_used;
  // for (int i = n_used + 1; i <= intergrate_n_; ++i) {
  //   if (fabs(input_delta) > max_steer_angle_) {
  //     input_delta = input_delta > 0 ? max_steer_angle_ : -max_steer_angle_;
  //   }
  //   UpdateVehicleState(input_delta, dt, &pt);
  //   smooth_path->emplace_back(pt);
  // }
  // pre_delta_ = input_delta;
  // cur_state_ = pt;

  pre_delta_ = input_delta;
  cur_state_ = pt;
}
  
void PurePursuitController::UpdateVehicleState(
    const double delta, const double dt, PathPoint* const state) {
  double x = state->x() + nominal_v_ * std::cos(state->theta()) * dt;
  double y = state->y() + nominal_v_ * std::sin(state->theta()) * dt;
  intergrate_s_ += std::hypot(x - state->x(), y - state->y());
  state->set_x(x);
  state->set_y(y);
  state->set_s(intergrate_s_);
  double theta = pnc::NormalizeAngle(state->theta() + nominal_v_ / wheel_base_ * std::tan(delta) * dt);
  state->set_theta(theta);
  double kappa = std::tan(delta) / wheel_base_;
  state->set_dkappa(kappa - state->kappa());
  state->set_kappa(kappa);
}

void PurePursuitController::Reset() {
  last_index_ = 0;
  car_index_ = 0;
  lookahead_index_ = 0;
  last_lookahead_index_ = -1;
  pre_delta_ = 0.0;
  cur_time_ = 0.0;
  intergrate_s_ = 0.0;
  mean_filter_.Clear();
}

void PurePursuitController::Resample(
    const std::vector<PathPoint>& path,
    std::vector<PathPoint>* const smooth_path) {
  smooth_path->clear();
  double last_s = -0.5;
  for (const auto pt : path) {
    double delta_s = pt.s() - last_s;
    if (std::fabs(delta_s - 0.5) < 0.01 || delta_s > 0.5 - pnc::kMathEpsilon) {
      smooth_path->push_back(pt);
      last_s = pt.s();
    }
  }
}

void PurePursuitController::Resample(
    std::vector<PathPoint>* const sample_path) {
  double s_integral = 0;
  std::vector<double> xx, yy, thetas, ss;
  for (int i = 0; i < static_cast<int>(sample_path->size()); i++) {
    xx.emplace_back(sample_path->at(i).x());
    yy.emplace_back(sample_path->at(i).y());
    thetas.emplace_back(sample_path->at(i).theta());
    if (i < static_cast<int>(sample_path->size() - 1)) {
      ss.emplace_back(s_integral);
      s_integral += std::hypot(sample_path->at(i + 1).y() - sample_path->at(i).y(),
                               sample_path->at(i + 1).x() - sample_path->at(i).x());

    } else {
      ss.emplace_back(s_integral);
    }
  }
  double step = 0.2;
  int N = static_cast<int>(s_integral / step);
  auto time_sampled = LinSpaced(0, s_integral, N);
  auto new_x =
      Trajectory1d(ss, xx).Interpolate1d(time_sampled).GetY();
  auto new_y =
      Trajectory1d(ss, yy).Interpolate1d(time_sampled).GetY();
  auto new_theta =
      ToContinuousAngle(Trajectory1d(ss, thetas)
                                          .Interpolate1d(time_sampled)
                                          .GetY());
  sample_path->clear();
  for (int i = 0; i < static_cast<int>(new_x.size()); i++) {
    PathPoint pt;
    pt.set_x(new_x[i]);
    pt.set_y(new_y[i]);
    pt.set_theta(new_theta[i]);
    sample_path->emplace_back(pt);
  }
}

} // namespace planning
} // namespace deepway