#include "common/cascade_pid.h"

#include "common/math/math_utils.h"
#include "logger.h"
#include "safety_gflags.h"

namespace deepway {
namespace safety {

namespace {
constexpr double kRadToDeg = 180.0 / M_PI;
}  // namespace

CascadePid::CascadePid(double wheelbase, double dt, double kp_y, double kp_psi,
                       double kd_psi, double max_yaw_des, double max_yaw_rate,
                       double max_delta, double max_delta_rate,
                       double max_delta_ff)
    : wheelbase_(wheelbase),
      dt_(dt),
      kp_y_(kp_y),
      max_yaw_des_(max_yaw_des),
      inner_pid_(kp_psi, 0.0, kd_psi, dt, 0.0),
      max_yaw_rate_(max_yaw_rate),
      max_delta_(max_delta),
      max_delta_rate_(max_delta_rate),
      max_delta_ff_(max_delta_ff),
      prev_delta_cmd_(0.0),
      prev_time_(0.0) {
  if (FLAGS_enable_cascade_pid_debug_log) {
    AINFO << "CascadePid ctor: wheelbase=" << wheelbase_
          << " dt=" << dt_
          << " kp_y=" << kp_y
          << " kp_psi=" << kp_psi
          << " kd_psi=" << kd_psi
          << " max_yaw_des=" << max_yaw_des_
          << " max_yaw_rate=" << max_yaw_rate_
          << " max_delta=" << max_delta_
          << " max_delta_rate=" << max_delta_rate_
          << " max_delta_ff=" << max_delta_ff_;
  }
  Reset();
}

void CascadePid::Reset() {
  inner_pid_.Reset();
  prev_delta_cmd_ = 0.0;
  if (FLAGS_enable_cascade_pid_debug_log) {
    AINFO << "CascadePid reset: prev_delta_cmd reset to 0";
  }
}

void CascadePid::SetGains(double kp_y, double kp_psi, double kd_psi) {
  kp_y_ = kp_y;
  inner_pid_.SetGains(kp_psi, 0.0, kd_psi);
  if (FLAGS_enable_cascade_pid_debug_log) {
    AINFO << "CascadePid set gains: kp_y=" << kp_y
          << " kp_psi=" << kp_psi << " kd_psi=" << kd_psi;
  }
}

double CascadePid::Compute(double y_ref, double ay_ref, double y_act,
                           double psi_act, double v_mps) {
  // Guard against NaN inputs to prevent steering output corruption.
  // Holds the previous valid command when non-finite inputs are detected.
  if (!std::isfinite(y_ref) || !std::isfinite(ay_ref) ||
      !std::isfinite(y_act) || !std::isfinite(psi_act) ||
      !std::isfinite(v_mps)) {
    AWARN << "CascadePid: non-finite input detected, holding previous command";
    return prev_delta_cmd_;
  }

  const bool enable_debug = FLAGS_enable_cascade_pid_debug_log;
  const double min_speed = 0.5;  // m/s
  const double v = std::max(v_mps, min_speed);

  if (enable_debug) {
    AINFO << "CascadePid input: y_ref=" << y_ref
          << " ay_ref=" << ay_ref
          << " y_act=" << y_act
          << " psi_act(rad)=" << psi_act
          << " psi_act(deg)=" << psi_act * kRadToDeg
          << " v_mps_in=" << v_mps
          << " v_mps_eff=" << v
          << " dt=" << dt_
          << " prev_delta_cmd(rad)=" << prev_delta_cmd_
          << " prev_delta_cmd(deg)=" << prev_delta_cmd_ * kRadToDeg;
  }

  // 1. Feedforward steering: delta_ff = atan2(L * ay_ref, v^2)
  double delta_ff_raw = 0.0;
  bool ff_applied = false;
  if (std::abs(ay_ref) > 1e-4) {
    delta_ff_raw = std::atan2(wheelbase_ * ay_ref, v * v);
    ff_applied = true;
    // AINFO << "DEBUG: wheelbase_=" << wheelbase_ << ", v=" << v << ", v*v=" << v*v;
  }
  const double delta_ff = pnc::Clamp(delta_ff_raw, -max_delta_ff_, max_delta_ff_);
  if (enable_debug) {
    AINFO << "CascadePid FF: ay_ref=" << ay_ref
          << " threshold_hit=" << ff_applied
          << " max_delta_ff=" << max_delta_ff_
          << " delta_ff_raw(rad)=" << delta_ff_raw
          << " delta_ff_raw(deg)=" << delta_ff_raw * kRadToDeg
          << " delta_ff_clamped(rad)=" << delta_ff
          << " delta_ff_clamped(deg)=" << delta_ff * kRadToDeg;
  }

  // 2. Outer loop: lateral error -> desired heading
  const double y_err = y_ref - y_act;
  const double psi_des_raw = kp_y_ * y_err;
  const double psi_des = pnc::Clamp(psi_des_raw, -max_yaw_des_, max_yaw_des_);
  if (enable_debug) {
    AINFO << "CascadePid outer: y_err=" << y_err
          << " kp_y=" << kp_y_
          << " psi_des_raw(rad)=" << psi_des_raw
          << " psi_des_raw(deg)=" << psi_des_raw * kRadToDeg
          << " psi_des_clamped(rad)=" << psi_des
          << " psi_des_clamped(deg)=" << psi_des * kRadToDeg;
  }

  // 3. Inner loop: heading error -> desired yaw rate
  const double psi_err_raw = psi_des - psi_act;
  const double psi_err_norm = pnc::NormalizeAngle(psi_err_raw);
  const double psi_dot_des_raw = inner_pid_.Update(psi_err_norm);
  const double psi_dot_des =
      pnc::Clamp(psi_dot_des_raw, -max_yaw_rate_, max_yaw_rate_);
  if (enable_debug) {
    AINFO << "CascadePid inner: psi_err_raw(rad)=" << psi_err_raw
          << " psi_err_raw(deg)=" << psi_err_raw * kRadToDeg
          << " psi_err_norm(rad)=" << psi_err_norm
          << " psi_err_norm(deg)=" << psi_err_norm * kRadToDeg
          << " psi_dot_des_raw(rad/s)=" << psi_dot_des_raw
          << " psi_dot_des_clamped(rad/s)=" << psi_dot_des;
  }

  // 4. Feedback steering: delta_fb = psi_dot_des * L / v
  const double delta_fb_raw = psi_dot_des * wheelbase_ / v;
  const double delta_fb = pnc::Clamp(delta_fb_raw, -max_delta_, max_delta_);
  if (enable_debug) {
    AINFO << "CascadePid FB: delta_fb_raw(rad)=" << delta_fb_raw
          << " delta_fb_raw(deg)=" << delta_fb_raw * kRadToDeg
          << " delta_fb_clamped(rad)=" << delta_fb
          << " delta_fb_clamped(deg)=" << delta_fb * kRadToDeg;
  }

  // 5. Compose steering command
  const double delta_cmd_raw = delta_ff + delta_fb;
  double delta_cmd = pnc::Clamp(delta_cmd_raw, -max_delta_, max_delta_);
  if (enable_debug) {
    AINFO << "CascadePid compose: delta_cmd_raw(rad)=" << delta_cmd_raw
          << " delta_cmd_raw(deg)=" << delta_cmd_raw * kRadToDeg
          << " delta_cmd_clamped(rad)=" << delta_cmd
          << " delta_cmd_clamped(deg)=" << delta_cmd * kRadToDeg;
  }

  // 6. Rate limiting
  const double delta_rate = (delta_cmd - prev_delta_cmd_) / dt_;
  bool rate_limited = false;
  if (std::abs(delta_rate) > max_delta_rate_) {
    delta_cmd =
        prev_delta_cmd_ + std::copysign(max_delta_rate_ * dt_, delta_rate);
    delta_cmd = pnc::Clamp(delta_cmd, -max_delta_, max_delta_);
    rate_limited = true;
  }
  if (enable_debug) {
    AINFO << "CascadePid rate limit: delta_rate(rad/s)=" << delta_rate
          << " max_delta_rate(rad/s)=" << max_delta_rate_
          << " triggered=" << rate_limited
          << " delta_cmd_after_rate(rad)=" << delta_cmd
          << " delta_cmd_after_rate(deg)=" << delta_cmd * kRadToDeg;
  }

  prev_delta_cmd_ = delta_cmd;
  if (enable_debug) {
    AINFO << "CascadePid output: delta_cmd(rad)=" << delta_cmd
          << " delta_cmd(deg)=" << delta_cmd * kRadToDeg;
  }

  return delta_cmd;
}

}  // namespace safety
}  // namespace deepway