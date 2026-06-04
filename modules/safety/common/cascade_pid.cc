#include "common/cascade_pid.h"

#include "common/math/math_utils.h"

namespace deepway {
namespace safety {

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
  const double MIN_SPEED = 0.5;  // m/s
  double v = std::max(v_mps, MIN_SPEED);

  // 1. 前馈转角：δ_ff = atan( L * ay_ref / v^2 )
  double delta_ff = 0.0;
  if (std::abs(ay_ref) > 1e-4) {
    delta_ff = std::atan2(wheelbase_ * ay_ref, v * v);
    delta_ff = pnc::Clamp(delta_ff, -max_delta_, max_delta_);
  }

  // 2. 外环：位置误差 → 期望航向角
  double y_err = y_ref - y_act;
  double psi_des = kp_y_ * y_err;
  psi_des = pnc::Clamp(psi_des, -max_yaw_des_, max_yaw_des_);

  // 3. 内环：航向角误差 → 期望横摆角速度
  double psi_err = psi_des - psi_act;
  // 角度归一化到 [-π, π]
  // if (psi_err > M_PI) psi_err -= 2.0 * M_PI;
  // if (psi_err < -M_PI) psi_err += 2.0 * M_PI;
  psi_err = pnc::NormalizeAngle(psi_err);
  
  double psi_dot_des = inner_pid_.Update(psi_err);
  psi_dot_des = pnc::Clamp(psi_dot_des, -max_yaw_rate_, max_yaw_rate_);

  // 4. 反馈转角：δ_fb = ψ_dot_des * L / v
  double delta_fb = psi_dot_des * wheelbase_ / v;
  delta_fb = pnc::Clamp(delta_fb, -max_delta_, max_delta_);

  // 5. 合成总转角
  double delta_cmd = delta_ff + delta_fb;
  delta_cmd = pnc::Clamp(delta_cmd, -max_delta_, max_delta_);

  // 6. 速率限制（避免突变）
  double delta_rate = (delta_cmd - prev_delta_cmd_) / dt_;
  if (std::abs(delta_rate) > max_delta_rate_) {
    delta_cmd =
        prev_delta_cmd_ + std::copysign(max_delta_rate_ * dt_, delta_rate);
    delta_cmd = pnc::Clamp(delta_cmd, -max_delta_, max_delta_);
  }
  prev_delta_cmd_ = delta_cmd;

  return delta_cmd;
}

}  // namespace safety
}  // namespace deepway