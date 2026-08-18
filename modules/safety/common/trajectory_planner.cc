#include "common/trajectory_planner.h"

#include "common/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

TrajectoryPlanner::TrajectoryPlanner(double max_offset_with_boundary,
                                     double max_offset_no_boundary,
                                     double duration_base,
                                     double duration_speed_factor,
                                     std::vector<double> duration_speed_bp,
                                     std::vector<double> duration_values)
    : max_offset_with_boundary_(max_offset_with_boundary),
      max_offset_no_boundary_(max_offset_no_boundary),
      duration_base_(duration_base),
      duration_speed_factor_(duration_speed_factor),
      duration_speed_bp_(std::move(duration_speed_bp)),
      duration_values_(std::move(duration_values)),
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

  double b0 = yT - y0 - vy0 * T - (ay0 / 2.0) * T2;
  double b1 = vyT - vy0 - ay0 * T;
  double b2 = ayT - ay0;

  coeff[3] = (20.0 * b0 - 8.0 * b1 * T - b2 * T2) / (2.0 * T3);
  coeff[4] = (-30.0 * b0 + 14.0 * b1 * T + b2 * T2) / (2.0 * T4);
  coeff[5] = (12.0 * b0 - 6.0 * b1 * T - b2 * T2) / (2.0 * T5);
  AINFO << "coeff[0] : "  << coeff[0]  << " ,coeff[1] : "  << coeff[1] << " ,coeff[2] : " << coeff[2]
  << " ,coeff[3] : "  << coeff[3] << " ,coeff[4] : "  << coeff[4] << " ,coeff[5] : " << coeff[5];
  
  return coeff;

}

double TrajectoryPlanner::ComputeDuration(double v_kph) const {
  double T = 1.2;
  if (!duration_speed_bp_.empty() && duration_speed_bp_.size() == duration_values_.size()) {
    // Use config-supplied LUT via linear interpolation.
    if (v_kph <= duration_speed_bp_.front()) {
      T = duration_values_.front();
    } else if (v_kph >= duration_speed_bp_.back()) {
      T = duration_values_.back();
    } else {
      for (size_t i = 0; i + 1 < duration_speed_bp_.size(); ++i) {
        if (v_kph >= duration_speed_bp_[i] && v_kph <= duration_speed_bp_[i + 1]) {
          const double ratio = (v_kph - duration_speed_bp_[i]) /
              (duration_speed_bp_[i + 1] - duration_speed_bp_[i]);
          T = duration_values_[i] +
              ratio * (duration_values_[i + 1] - duration_values_[i]);
          break;
        }
      }
    }
  } else {
    // Fallback: use linear formula when no LUT configured.
    T = duration_base_ - duration_speed_factor_ * v_kph;
  }
  T = pnc::Clamp(T, 0.6, 3.0);
  return T;
}

double TrajectoryPlanner::LimitOffset(double desired, bool boundary_valid,
                                      double max_left_allowed,
                                      double max_right_allowed) const {
  double left_limit =
      boundary_valid ? max_left_allowed : max_offset_no_boundary_;
  double right_limit =
      boundary_valid ? max_right_allowed : max_offset_no_boundary_;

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
    // The desired avoidance side is blocked by a boundary (e.g. double-yellow
    // line).  We do NOT try the opposite side because the obstacle is on that
    // side and the trajectory planner has no knowledge of obstacle risk.
    // Instead, generate a short-duration zero-offset hold trajectory so the
    // controller can maintain position while the state machine transitions
    // out of ACTIVE.
    AWARN << "trajectory target_offset clamped to zero by boundary: "
          << "desired=" << desired_d
          << " boundary_valid=" << boundary_valid
          << " max_left=" << max_left_allowed
          << " max_right=" << max_right_allowed
          << " — generating zero-offset hold trajectory as fallback";
    target_offset_ = 0.0;
    duration_ = std::max(0.3, ComputeDuration(v_kph) * 0.3);
    coeffs_.fill(0.0);
    trajectory_valid_ = true;
    return true;
  }

  duration_ = ComputeDuration(v_kph);
  AINFO << "v_kph: "  << v_kph;
  
  if (duration_ <= 0.0) {
    AERROR << "trajectory duration invalid: " << duration_;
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

void TrajectoryPlanner::TrajectoryDebug() {

  for (size_t i = 0; i < static_cast<size_t> (duration_ / 0.1); i++)
  {
    double t = static_cast<double>(i) * 0.1;
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    double y = coeffs_[0] + coeffs_[1] * t + coeffs_[2] * t2 + coeffs_[3] * t3 +
      coeffs_[4] * t4 + coeffs_[5] * t5;
    AINFO << "TrajectoryDebug()_time: " << t << " , y: " << y;
    
  }
  
  
}


}  // namespace safety
}  // namespace deepway