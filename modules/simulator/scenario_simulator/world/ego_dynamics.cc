/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "world/ego_dynamics.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "common/logger.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace simulator {

namespace {
constexpr double kGravity = 9.8;
}  // namespace

bool EgoDynamics::Init(const std::string& control_mode, bool with_trailer) {
  if (control_mode == "p") {
    control_mode_ = ControlMode::PERFECT;
  } else if (control_mode == "t") {
    control_mode_ = ControlMode::TORQUE;
  } else {
    control_mode_ = ControlMode::KINEMATICS;
  }
  with_trailer_ = with_trailer;

  const auto& cfg = pnc::TruckConfigProvider::GetConfig();
  const auto& tractor = cfg.tractor_config();
  tractor_wheel_base_ = tractor.wheel_base();
  trailer_wheel_base_ = cfg.trailer_config().wheel_base();
  rear_axle_to_hitch_ = cfg.tractor_rear_axle_to_hitch();
  steer_ratio_ = tractor.steer_ratio();
  min_acc_ = -tractor.max_deceleration();
  max_acc_ = tractor.max_acceleration();
  min_speed_ = cfg.min_vehicle_speed() / 3.6;
  max_speed_ = cfg.max_vehicle_speed() / 3.6;
  wheel_radius_ = cfg.wheel_rolling_radius();
  default_mass_ = 0.5 * (tractor.tractor_mass_min_limit() +
                         tractor.tractor_mass_max_limit());
  if (const char* mass = std::getenv("SIM_CASE_MASS_KG")) {
    char* end = nullptr;
    physical_mass_override_ = std::strtod(mass, &end);
    if (!end || *end || !std::isfinite(physical_mass_override_) || physical_mass_override_ <= 0) return false;
  }

  if (tractor_wheel_base_ < 1e-3 || steer_ratio_ < 1e-3 ||
      wheel_radius_ < 1e-3) {
    AERROR << "invalid truck config: wheel_base " << tractor_wheel_base_
           << ", steer_ratio " << steer_ratio_ << ", wheel_radius "
           << wheel_radius_;
    return false;
  }

  AINFO << "ego dynamics inited, mode "
        << static_cast<int>(control_mode_) << ", trailer " << with_trailer_
        << ", wheel_base " << tractor_wheel_base_ << ", steer_ratio "
        << steer_ratio_ << ", acc [" << min_acc_ << ", " << max_acc_
        << "], speed [" << min_speed_ << ", " << max_speed_ << "]";
  return true;
}

void EgoDynamics::Reset(EgoState* ego) const {
  ego->v = std::max(0.0, ego->v);
  ego->a = 0.0;
  ego->kappa = 0.0;
  ego->front_wheel_angle = 0.0;
  ego->with_trailer = with_trailer_;
  ego->trailer_theta = ego->theta;
  UpdateTrailerPose(ego);
}

void EgoDynamics::UpdateTrailerPose(EgoState* ego) const {
  const double hinge_x = ego->x - rear_axle_to_hitch_ * std::cos(ego->theta);
  const double hinge_y = ego->y - rear_axle_to_hitch_ * std::sin(ego->theta);
  ego->trailer_x = hinge_x - trailer_wheel_base_ * std::cos(ego->trailer_theta);
  ego->trailer_y = hinge_y - trailer_wheel_base_ * std::sin(ego->trailer_theta);
}

double EgoDynamics::AccFromTorque(double torque, double mass, double v) const {
  const double m = physical_mass_override_ > 0.0 ? physical_mass_override_ : (mass > 1e-3 ? mass : default_mass_);
  const double drive_force = torque / wheel_radius_;
  const double drag = 0.5 * drag_coefficient_ * air_density_ * frontal_area_ * v * v;
  const double grade = m * kGravity * std::sin(slope_);
  const double rolling = rolling_resistance_ * m * kGravity * std::cos(slope_);
  return (drive_force - drag - grade - rolling) / m;
}

void EgoDynamics::Step(double now_sec, double dt, const ControlInput& control,
                       const PlanningTrajectory& trajectory, EgoState* ego) {
  if (ego == nullptr || dt <= 0.0) {
    return;
  }
  ego->with_trailer = with_trailer_;

  if (control_mode_ == ControlMode::PERFECT) {
    StepPerfect(now_sec, trajectory, ego);
  } else {
    StepKinematics(dt, control, ego);
  }
  UpdateTrailerPose(ego);
}

void EgoDynamics::StepKinematics(double dt, const ControlInput& control,
                                 EgoState* ego) {
  // 未收到控制指令时按零加速度匀速走，estop 按最大减速度刹停。
  // 两者都**不能**直接把 v 写 0：控制起来前那几帧会把场景的 init_speed 抹掉，
  // 编队场景里自车就从 0 起步，领航车早跑出有效距离窗口了。
  // control 上电头几帧通常带 estop，直接置零等于瞬移，也不是真实的刹车过程。
  const bool has_control = control.valid;

  // 各模式都把收到的轮扭矩回填，底盘反馈才是完整的
  ego->wheel_torque = has_control ? control.wheel_torque : 0.0;

  double acc_cmd = 0.0;
  if (control.is_estop) {
    acc_cmd = min_acc_;
  } else if (!has_control) {
    acc_cmd = 0.0;
  } else if (control_mode_ == ControlMode::TORQUE) {
    acc_cmd = control.wheel_torque > 0.0
                  ? AccFromTorque(control.wheel_torque, control.vehicle_mass,
                                  ego->v)
                  : control.deceleration;
  } else {
    acc_cmd = control.acceleration;
  }
  acc_cmd = std::max(min_acc_, std::min(max_acc_, acc_cmd));
  // 已经停住时不再往后退
  if (ego->v <= 0.0 && acc_cmd < 0.0) {
    acc_cmd = 0.0;
  }

  const double delta = (has_control && !control.is_estop)
                           ? pnc::ToRadian(control.steering / steer_ratio_)
                           : 0.0;
  ego->front_wheel_angle = delta;

  const double lambda = ego->theta - ego->trailer_theta;
  double d_theta = ego->v * std::tan(delta) / tractor_wheel_base_;
  double vx = ego->v * std::cos(ego->theta);
  double vy = ego->v * std::sin(ego->theta);
  double ax = acc_cmd * std::cos(ego->theta);
  double ay = acc_cmd * std::sin(ego->theta);

  const double next_v = ego->v + acc_cmd * dt;
  if (next_v >= pnc::kMathEpsilon) {
    ego->v = std::min(next_v, max_speed_);
    ego->a = acc_cmd;
  } else {
    ego->v = 0.0;
    ego->a = 0.0;
    vx = vy = ax = ay = 0.0;
    d_theta = 0.0;
  }

  ego->x += vx * dt + 0.5 * ax * dt * dt;
  ego->y += vy * dt + 0.5 * ay * dt * dt;
  ego->theta = pnc::NormalizeAngle(ego->theta + d_theta * dt);
  ego->kappa = std::tan(delta) / tractor_wheel_base_;

  if (with_trailer_) {
    // 只积分铰接角，挂车后轴位置由铰接几何约束反算（UpdateTrailerPose）
    const double d_theta_trailer =
        ego->v *
        (std::sin(lambda) - rear_axle_to_hitch_ * std::cos(lambda) *
                                std::tan(delta) / tractor_wheel_base_) /
        trailer_wheel_base_;
    ego->trailer_theta =
        pnc::NormalizeAngle(ego->trailer_theta + d_theta_trailer * dt);
  } else {
    ego->trailer_theta = ego->theta;
  }
}

void EgoDynamics::StepPerfect(double now_sec,
                              const PlanningTrajectory& trajectory,
                              EgoState* ego) {
  const auto& points = trajectory.points;
  if (points.empty()) {
    ego->v = 0.0;
    ego->a = 0.0;
    ego->kappa = 0.0;
    return;
  }

  if (points.size() == 1) {
    const auto& p = points.front();
    ego->x = p.x;
    ego->y = p.y;
    ego->theta = p.theta;
    ego->trailer_theta = p.theta_sub;
    ego->kappa = p.kappa;
    ego->v = 0.0;
    ego->a = 0.0;
    prev_point_index_ = next_point_index_;
    return;
  }

  // 找到第一个绝对时间超过当前时刻的轨迹点
  next_point_index_ = static_cast<int>(points.size()) - 1;
  for (size_t i = 0; i < points.size(); ++i) {
    if (points[i].relative_time + trajectory.timestamp_sec > now_sec) {
      next_point_index_ = static_cast<int>(i);
      break;
    }
  }
  prev_point_index_ = std::max(0, next_point_index_ - 1);
  const auto& prev = points[prev_point_index_];
  const auto& next = points[next_point_index_];

  const double next_abs_time = next.relative_time + trajectory.timestamp_sec;
  const double dt_seg = next.relative_time - prev.relative_time;
  if (next_point_index_ == prev_point_index_ || now_sec >= next_abs_time ||
      std::fabs(dt_seg) <= pnc::kMathEpsilon) {
    ego->x = next.x;
    ego->y = next.y;
    ego->theta = next.theta;
    ego->trailer_theta = next.theta_sub;
    ego->kappa = next.kappa;
    ego->v = next.v;
    ego->a = next.a;
    return;
  }

  const double ratio =
      (now_sec - prev.relative_time - trajectory.timestamp_sec) / dt_seg;
  ego->x = pnc::lerp(prev.x, next.x, ratio);
  ego->y = pnc::lerp(prev.y, next.y, ratio);
  ego->theta = pnc::AngleSlerp(prev.theta, next.theta, ratio);
  ego->trailer_theta = pnc::AngleSlerp(prev.theta_sub, next.theta_sub, ratio);
  ego->kappa = pnc::lerp(prev.kappa, next.kappa, ratio);
  ego->v = pnc::lerp(prev.v, next.v, ratio);
  ego->a = pnc::lerp(prev.a, next.a, ratio);
}

}  // namespace simulator
}  // namespace deepway
