#include "common/cascade_pid.h"

#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

namespace {
constexpr double kRadToDeg = 57.29577951308232;
}  // namespace

CascadePid::CascadePid(double wheelbase, double dt, double kp_y, double kp_psi,
                       double kd_psi, double max_yaw_des, double max_yaw_rate,
                       double max_delta, double max_delta_rate)
    : wheelbase_(wheelbase),
      dt_(dt),
      kp_y_(kp_y),
      max_yaw_des_(max_yaw_des),
      inner_pid_(kp_psi, 0.0, kd_psi, dt, 0.0),
      max_yaw_rate_(max_yaw_rate),
      max_delta_(max_delta),
      max_delta_rate_(max_delta_rate),
      prev_delta_cmd_(0.0),
      prev_time_(0.0) {
  Reset();
}

void CascadePid::Reset() {
  inner_pid_.Reset();
  prev_delta_cmd_ = 0.0;
}

void CascadePid::SetGains(double kp_y, double kp_psi, double kd_psi) {
  kp_y_ = kp_y;
  inner_pid_.SetGains(kp_psi, 0.0, kd_psi);
}

double CascadePid::Compute(double y_ref, double ay_ref, double y_act,
                           double psi_act, double v_mps) {
  const double min_speed = 0.5;  // m/s
  const double v = std::max(v_mps, min_speed);


  // 1. Feedforward steering: delta_ff = atan2(L * ay_ref, v^2)
  double delta_ff_raw = 0.0;
  bool ff_applied = false;
  if (std::abs(ay_ref) > 1e-4) {
    delta_ff_raw = std::atan2(wheelbase_ * ay_ref, v * v);
    ff_applied = true;
    // AINFO << "DEBUG: wheelbase_=" << wheelbase_ << ", v=" << v << ", v*v=" << v*v;
  }
  const double delta_ff = pnc::Clamp(delta_ff_raw, -max_delta_, max_delta_);

  // 2. Outer loop: lateral error -> desired heading
  const double y_err = y_ref - y_act;
  const double psi_des_raw = kp_y_ * y_err;
  const double psi_des = pnc::Clamp(psi_des_raw, -max_yaw_des_, max_yaw_des_);

  // 3. Inner loop: heading error -> desired yaw rate
  const double psi_err_raw = psi_des - psi_act;
  const double psi_err_norm = pnc::NormalizeAngle(psi_err_raw);
  const double psi_dot_des_raw = inner_pid_.Update(psi_err_norm);
  const double psi_dot_des =
      pnc::Clamp(psi_dot_des_raw, -max_yaw_rate_, max_yaw_rate_);

  // 4. Feedback steering: delta_fb = psi_dot_des * L / v
  const double delta_fb_raw = psi_dot_des * wheelbase_ / v;
  const double delta_fb = pnc::Clamp(delta_fb_raw, -max_delta_, max_delta_);

  // 5. Compose steering command
  const double delta_cmd_raw = delta_ff + delta_fb;
  double delta_cmd = pnc::Clamp(delta_cmd_raw, -max_delta_, max_delta_);

  // 6. Rate limiting
  const double delta_rate = (delta_cmd - prev_delta_cmd_) / dt_;
  bool rate_limited = false;
  if (std::abs(delta_rate) > max_delta_rate_) {
    delta_cmd =
        prev_delta_cmd_ + std::copysign(max_delta_rate_ * dt_, delta_rate);
    delta_cmd = pnc::Clamp(delta_cmd, -max_delta_, max_delta_);
    rate_limited = true;
  }

  prev_delta_cmd_ = delta_cmd;

  return delta_cmd;
}

}  // namespace safety
}  // namespace deepway