#include "common/trajectory_planner.h"

#include "common/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

TrajectoryPlanner::TrajectoryPlanner(double max_offset_with_boundary,
                                     double max_offset_no_boundary,
                                     double duration_base,
                                     double duration_speed_factor)
    : max_offset_with_boundary_(max_offset_with_boundary),
      max_offset_no_boundary_(max_offset_no_boundary),
      duration_base_(duration_base),
      duration_speed_factor_(duration_speed_factor),
      duration_(1.0),
      target_offset_(0.0),
      trajectory_valid_(false) {
  coeffs_.fill(0.0);
}

TrajectoryPlanner::Coefficients TrajectoryPlanner::ComputeCoefficients(
    double y0, double vy0, double ay0, double yT, double vyT, double ayT,
    double T) {
  Coefficients coeff;
  double T2 = T * T;
  double T3 = T2 * T;
  double T4 = T3 * T;
  double T5 = T4 * T;

  coeff[0] = y0;
  coeff[1] = vy0;
  coeff[2] = ay0 / 2.0;

  double delta_y = yT - y0;
  //   double delta_vy = vyT - vy0;
  //   double delta_ay = ayT - ay0;

  // a3 = (20*dy - 8*vy0*T - (ay0 - 3*ayT)*T^2) / (2*T^3)
  double term1 = 20.0 * delta_y;
  double term2 = T * (8.0 * vy0 + 2.0 * vyT);
  double term3 = T2 * (ay0 - 3.0 * ayT);
  coeff[3] = (term1 - term2 + term3) / (2.0 * T3);

  double term4 = 30.0 * delta_y;
  double term5 = T * (14.0 * vy0 + 16.0 * vyT);
  double term6 = T2 * (2.0 * ay0 - 7.0 * ayT);
  coeff[4] = (term4 - term5 + term6) / (2.0 * T4);

  double term7 = 12.0 * delta_y;
  double term8 = T * (6.0 * vy0 + 6.0 * vyT);
  double term9 = T2 * (ay0 - 2.0 * ayT);
  coeff[5] = (term7 - term8 + term9) / (2.0 * T5);

  return coeff;
}

double TrajectoryPlanner::ComputeDuration(double v_kph) const {
  // 时长随车速增加而减小，但不低于最小0.6秒，不超过1.5秒
  double T = duration_base_ - duration_speed_factor_ * (v_kph - 30.0);
  T = pnc::Clamp(T, 0.6, 1.5);
  return T;
}

double TrajectoryPlanner::LimitOffset(double desired, bool boundary_valid,
                                      double max_left_allowed,
                                      double max_right_allowed) const {
  double max_offset =
      boundary_valid ? max_offset_with_boundary_ : max_offset_no_boundary_;

  double left_limit = (max_left_allowed > 0.0) ? max_left_allowed : max_offset;
  double right_limit =
      (max_right_allowed > 0.0) ? max_right_allowed : max_offset;

  if (desired > 0.0) {
    return pnc::Clamp(desired, 0.0, left_limit);
  } else {
    return pnc::Clamp(desired, -right_limit, 0.0);
  }
}

// 生成轨迹
bool TrajectoryPlanner::GenerateTrajectory(double y0, double vy0, double ay0,
                                           double desired_d, double v_kph,
                                           bool boundary_valid,
                                           double max_left_allowed,
                                           double max_right_allowed) {
  target_offset_ = LimitOffset(desired_d, boundary_valid, max_left_allowed,
                               max_right_allowed);
  if (std::abs(target_offset_) < 1e-4) {
    trajectory_valid_ = false;
    return false;
  }

  duration_ = ComputeDuration(v_kph);
  if (duration_ <= 0.0) {
    trajectory_valid_ = false;
    return false;
  }

  double yT = target_offset_;
  double vyT = 0.0;
  double ayT = 0.0;

  coeffs_ = ComputeCoefficients(y0, vy0, ay0, yT, vyT, ayT, duration_);
  trajectory_valid_ = true;
  return true;
}


bool TrajectoryPlanner::GetReference(double t, double& y, double& vy,
                                     double& ay) const {
  if (!trajectory_valid_ || t < 0.0 || t > duration_) {
    y = vy = ay = 0.0;
    return false;
  }

  double t2 = t * t;
  double t3 = t2 * t;
  double t4 = t3 * t;
  double t5 = t4 * t;

  y = coeffs_[0] + coeffs_[1] * t + coeffs_[2] * t2 + coeffs_[3] * t3 +
      coeffs_[4] * t4 + coeffs_[5] * t5;
  vy = coeffs_[1] + 2.0 * coeffs_[2] * t + 3.0 * coeffs_[3] * t2 +
       4.0 * coeffs_[4] * t3 + 5.0 * coeffs_[5] * t4;
  ay = 2.0 * coeffs_[2] + 6.0 * coeffs_[3] * t + 12.0 * coeffs_[4] * t2 +
       20.0 * coeffs_[5] * t3;

  return true;
}

}  // namespace safety
}  // namespace deepway