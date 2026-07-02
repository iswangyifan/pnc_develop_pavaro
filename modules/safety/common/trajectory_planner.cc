#include "common/trajectory_planner.h"

#include "common/lookup_table_1d.h"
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
  const LookupTable1D::Points duration_control_points = {
      {20.0, 1.5}, {40.0, 1.25}, {60.0, 1.19},
      {80.0, 1.2}, {100.0, 1.2}, {120.0, 1.1}};
  const LookupTable1D duration_lut(duration_control_points,
                                   LookupTable1D::ExtrapolationMode::kClamp);

  double T = duration_lut.Lookup(v_kph);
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
    AINFO << "target_offset_: " << target_offset_;

    // trajectory_valid_ = false;
    // return false;
  }

  duration_ = ComputeDuration(v_kph);
  AINFO << "v_kph: "  << v_kph;
  
  if (duration_ <= 0.0) {
    AINFO << "111111111111";
    // trajectory_valid_ = false;
    // return false;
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