/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_projection.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/math/math_utils.h"

#include <cmath>
#include <algorithm>
#include <limits>

namespace deepway {
namespace planning {
namespace {

// 回正时横向力减小，jerk 上限放宽到此值，并按实车方向盘回正速度封顶
constexpr double kUnwindLatJerkLimit = 3.0;     // m/s^3
constexpr double kUnwindSteerWheelRate = 500.0;  // deg/s

}  // namespace

void ConstraintProjection::Init(const MultiCandiTrajOptimizerConfig& config) {
  truck_config_ = pnc::TruckConfigProvider::GetConfig();
  config_ = config;
  horizon_ = config_.horizon();
  dt_ = config_.time_step();
  
  double acc_min = FLAGS_longitudinal_acceleration_lower_bound - 0.5;
  // 只取查表值：GetMaxAcceleration 会被控制写回，再加 0.5 会逐帧累积
  double acc_max = pnc::TruckStateProvider::GetMaxAccelerationCapacity() + 0.5;
  ADEBUG << "ConstraintProjection Init: acc_min=" << acc_min
         << ", acc_max=" << acc_max;
  double steer_ratio = truck_config_.tractor_config().steer_ratio();
  double steer_limit = 950.0 / 180.0 * M_PI / steer_ratio;
  kappa_max_ =
      std::tan(steer_limit) / truck_config_.tractor_config().wheel_base();
  ADEBUG << "ConstraintProjection Init: steer_limit=" << steer_limit << " rad ("
         << steer_limit * steer_ratio * 180.0 / M_PI
         << " deg at wheel), equivalent kappa: " << kappa_max_;

  u_min_ << acc_min, -steer_limit;
  u_max_ << acc_max, steer_limit;

  // 制动按舒适 jerk 增大；未配置或非负时视为瞬时到位
  brake_jerk_ = FLAGS_comfortable_longitudinal_jerk_lower_bound < 0.0
                    ? FLAGS_comfortable_longitudinal_jerk_lower_bound
                    : -std::numeric_limits<double>::infinity();

  road_.Init(config_);
  obstacle_walls_.Init(config_, kappa_max_);
  decider_.Init(config_, brake_jerk_, -u_min_(0));
}

void ConstraintProjection::ControlBounds(const Control& u_prev, const double v,
                                         Control* const lo,
                                         Control* const hi) const {
  *lo = u_min_;
  *hi = u_max_;
  // 显式加入 v_next >= 0，避免静止时保留负加速度、靠速度截断形成无法起步的
  // 平坦区。
  (*lo)(0) = std::max((*lo)(0), -v / dt_);
  // 车速下限仅防除零
  const double wheel_base = truck_config_.tractor_config().wheel_base();
  const double v2 = std::max(v * v, 1.0);
  const double max_step = kLatJerkLimit * wheel_base * dt_ / v2;
  const double unwind_step =
      std::min(kUnwindLatJerkLimit * wheel_base * dt_ / v2,
               kUnwindSteerWheelRate / 180.0 * M_PI /
                   truck_config_.tractor_config().steer_ratio() * dt_);
  // 朝 0 一侧为回正，按回正步长放宽，最多到 0
  const double steer = u_prev(1);
  double lo_steer = steer - max_step;
  double hi_steer = steer + max_step;
  if (steer > 0.0) {
    lo_steer = std::min(lo_steer, std::max(steer - unwind_step, 0.0));
  } else if (steer < 0.0) {
    hi_steer = std::max(hi_steer, std::min(steer + unwind_step, 0.0));
  }
  // Lateral jerk alone permits excessive steering changes at low speed.
  // Always enforce the vehicle's mechanical steering-wheel rate limit.
  const double mechanical_step =
      truck_config_.tractor_config().max_steer_angle_rate() / 180.0 * M_PI /
      truck_config_.tractor_config().steer_ratio() * dt_;
  lo_steer = std::max(lo_steer, steer - mechanical_step);
  hi_steer = std::min(hi_steer, steer + mechanical_step);
  (*lo)(1) = pnc::Clamp(lo_steer, u_min_(1), u_max_(1));
  (*hi)(1) = pnc::Clamp(hi_steer, u_min_(1), u_max_(1));
}

bool ConstraintProjection::ProjectControl(const std::vector<Control>& U_traj,
                                          AdmmData* const admm_data) {
  if (admm_data == nullptr || admm_data->sigma <= 0) {
    return false;
  }
  if (U_traj.size() != horizon_ || admm_data->lambda_u.size() != horizon_) {
    return false;
  }
  admm_data->z_u.resize(horizon_);
  double sigma = admm_data->sigma;

  for (int i = 0; i < horizon_; ++i) {
    Control u_target = U_traj[i] + admm_data->lambda_u[i] / sigma;
    Control z_u = u_target.cwiseMax(u_min_).cwiseMin(u_max_);
    admm_data->z_u[i] = z_u;
  }

  return true;
}

bool ConstraintProjection::ProjectState(const std::vector<State>& X_traj,
                                        const std::vector<State>& X_ref,
                                        AdmmData* const admm_data) {
  if (X_traj.size() != horizon_ + 1 || X_ref.size() != horizon_ + 1) {
    return false;
  }
  if (admm_data == nullptr || admm_data->sigma <= 0 ||
      admm_data->lambda_x.size() != horizon_ + 1) {
    return false;
  }

  admm_data->z_x.resize(horizon_ + 1);
  // X[0] 是固定初始状态，z_x[0] 必须等于它，否则 lambda_x[0] 会累积发散。
  admm_data->z_x[0] = X_traj[0];
  for (int i = 1; i <= horizon_; ++i) {
    admm_data->z_x[i] = X_traj[i] + admm_data->lambda_x[i] / admm_data->sigma;
  }

  // xy：障碍物与路沿的半平面一起解交集。
  ProjectXyHalfPlanes(admm_data);
  ProjectThetaAndVelocity(X_ref, admm_data);

  return true;
}

void ConstraintProjection::ProjectXyHalfPlanes(AdmmData* const admm_data) {
  infeasible_steps_ = 0;
  worst_infeasibility_ = 0.0;
  if (static_cast<int>(steps_.size()) != horizon_ + 1) {
    return;
  }
  // 半平面通常 2~4 条，角度分散，几轮循环投影即可
  constexpr int kMaxSweeps = 8;
  constexpr double kFeasTol = 1e-3;
  for (int i = 1; i <= horizon_; ++i) {
    const StepWalls& step = steps_[i];
    if (step.fixed.empty() && step.hard.empty()) {
      continue;
    }
    Position p = admm_data->z_x[i].head<2>();
    const double residual =
        StepWalls::Project(step.fixed, step.hard, kMaxSweeps, &p);
    admm_data->z_x[i](0) = p(0);
    admm_data->z_x[i](1) = p(1);
    if (residual > kFeasTol) {
      ++infeasible_steps_;
      worst_infeasibility_ = std::max(worst_infeasibility_, residual);
    }
  }
}

void ConstraintProjection::ProjectThetaAndVelocity(
    const std::vector<State>& X_ref,
    AdmmData* const admm_data) {
  if (admm_data == nullptr || X_ref.size() != horizon_ + 1) {
    return;
  }

  double v_min = 0.0;
  double v_max = 30.0;

  constexpr double kMaxThetaDeviation = M_PI / 10.0;
  // 逐步航向变化上限取自行车模型极限 dθ = v·dt·κ_max，与转向限幅同源。

  for (int i = 0; i <= horizon_; ++i) {
    double v_target = admm_data->z_x[i](3);
    admm_data->z_x[i](3) = pnc::Clamp(v_target, v_min, v_max);

    double theta_target = admm_data->z_x[i](2);
    double theta_ref = X_ref[i](2);
    
    // 相对参考航向的偏离限幅
    double theta_diff = pnc::AngleDiff(theta_ref, theta_target);
    if (std::abs(theta_diff) > kMaxThetaDeviation) {
      double sign = (theta_diff > 0) ? 1.0 : -1.0;
      theta_target = pnc::NormalizeAngle(theta_ref + sign * kMaxThetaDeviation);
    }

    // 相邻两点的航向变化限幅：取运动学极限与参考自身变化率 1.2 倍中的大者。
    if (i > 0) {
      // 该区间的航向变化由段起点速度驱动，与自行车模型一步推进口径一致。
      const double kin_delta =
          std::max(0.0, X_ref[i - 1](3)) * config_.time_step() * kappa_max_;
      double ref_delta =
          std::abs(pnc::AngleDiff(X_ref[i - 1](2), X_ref[i](2)));
      double theta_delta_limit = std::max(kin_delta, ref_delta * 1.2);
      double theta_prev = admm_data->z_x[i - 1](2);
      double delta_theta = pnc::AngleDiff(theta_prev, theta_target);
      if (std::abs(delta_theta) > theta_delta_limit) {
        double sign = (delta_theta > 0) ? 1.0 : -1.0;
        theta_target = pnc::NormalizeAngle(theta_prev + sign * theta_delta_limit);
      }
    }

    admm_data->z_x[i](2) = pnc::NormalizeAngle(theta_target);
  }
}

// 约束硬度：路沿 > 车身硬间距 > 障碍物舒适余量、路沿多留层 > 保持车道。后两级
// 分别由 AppendRoadHalfPlanes 和 RelaxInfeasibleSteps 退让，路沿硬间距不退。
void ConstraintProjection::BuildStepConstraints(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<State>& X_ref) {
  steps_.assign(horizon_ + 1, StepWalls());
  infeasible_steps_ = 0;
  worst_infeasibility_ = 0.0;
  stop_ids_.clear();
  slow_overtakers_.clear();
  road_.Reset();
  if (static_cast<int>(X_ref.size()) != horizon_ + 1) {
    AERROR << "BuildStepConstraints: X_ref size mismatch, expected "
           << horizon_ + 1 << " got " << X_ref.size();
    return;
  }
  // 自车从起点按 jerk 制动到停的路程，用于判断能否刹住
  decider_.PrepareBrakeProfiles(
      std::max(0.0, X_ref[0](3)),
      frame != nullptr ? frame->planning_start_point().a() : 0.0);

  obstacle_walls_.BuildCollisionPolygons(X_ref);
  obstacle_walls_.MarkSqueezing(frame, X_ref);

  // 道路边界和硬边界墙先按种子建，判绕行侧要用
  road_.Build(frame, reference_line_info, X_ref, &steps_);

  ObstacleDecider::Context ctx;
  ctx.road = &road_;
  ctx.walls = &steps_;
  ctx.ego_geo = &obstacle_walls_.ego_geo();
  ctx.pred_t0 = obstacle_walls_.pred_t0();
  decider_.SetContext(ctx);

  Eigen::MatrixXd tx_ref(1, horizon_ + 1), ty_ref(1, horizon_ + 1);
  for (int i = 0; i <= horizon_; ++i) {
    tx_ref(0, i) = std::cos(X_ref[i](2));
    ty_ref(0, i) = std::sin(X_ref[i](2));
  }

  for (auto& obs : obstacle_walls_.obstacles()) {
    if (obs.obstacle_ptr == nullptr ||
        static_cast<int>(obs.geo_polys.size()) != horizon_ + 1) {
      continue;
    }
    obs.treatment = decider_.DecideTreatment(frame, reference_line_info, obs,
                                             X_ref, tx_ref, ty_ref);
    const ObstacleTreatment& treat = obs.treatment;
    ADEBUG << "[MultiCandiOpt] obst " << obs.obstacle_ptr->id() << " treat="
           << ObstacleTreatment::Name(treat.action) << "/"
           << (treat.side > 0 ? "left" : treat.side < 0 ? "right" : "-")
           << " why=" << ObstacleTreatment::Name(treat.reason)
           << " squeeze=" << treat.squeeze
           << " steps=" << treat.first_step << "-" << treat.worst_step << "/"
           << treat.conflict_steps << " depth=" << treat.depth
           << " dv=" << treat.dv << " need_l=" << treat.need_l << " side=["
           << treat.side_min << "," << treat.side_max << "] faster="
           << treat.faster << " close=" << treat.lat.push_speed;
    if (treat.action == ObstacleTreatment::Action::kStop) {
      stop_ids_.push_back(obs.obstacle_ptr->id());
    }
    // Faster-pass cars are kept too, so the hold gap hysteresis carries over
    // when one drops out of faster pass
    if (treat.reason == ObstacleTreatment::Reason::kSlowOvertake ||
        treat.reason == ObstacleTreatment::Reason::kFasterPass) {
      slow_overtakers_.push_back(obs.obstacle_ptr->id());
    }
    // 让行时 EUDM 推演中对方让行的假设不成立；挤压车已换为原始预测
    if (treat.action == ObstacleTreatment::Action::kYield && !treat.squeeze) {
      obstacle_walls_.UseRawPrediction(&obs);
    }
    obstacle_walls_.AppendObstacleHalfPlanes(obs, X_ref, road_, &steps_);
  }

  // 路沿两条追加在障碍物墙之后
  road_.AppendRoadHalfPlanes(frame, reference_line_info, X_ref, &steps_);
  RelaxInfeasibleSteps(X_ref);
}

double ConstraintProjection::MaxWallViolation(
    const std::vector<State>& X, std::vector<double>* const step_viol) const {
  double max_viol = 0.0;
  if (step_viol != nullptr) {
    step_viol->assign(X.size(), 0.0);
  }
  if (static_cast<int>(X.size()) != horizon_ + 1 ||
      static_cast<int>(steps_.size()) != horizon_ + 1) {
    return max_viol;
  }
  for (int i = 1; i <= horizon_; ++i) {
    for (const Wall& w : steps_[i].fixed) {
      if (!w.obstacle) {
        continue;
      }
      const double v = w.b - w.n.dot(X[i].head<2>());
      if (v > 0.0) {
        max_viol = std::max(max_viol, v);
        if (step_viol != nullptr) {
          (*step_viol)[i] = std::max((*step_viol)[i], v);
        }
      }
    }
  }
  return max_viol;
}

bool ConstraintProjection::ShapeReference(
    std::vector<State>* const X_ref) const {
  if (X_ref == nullptr || static_cast<int>(X_ref->size()) != horizon_ + 1 ||
      static_cast<int>(steps_.size()) != horizon_ + 1) {
    return false;
  }
  constexpr int kSweeps = 8;
  constexpr double kMinShift = 1e-3;  // m
  std::vector<Wall> hs;
  int first = -1;
  int worst = -1;
  double max_shift = 0.0;
  for (int i = 1; i <= horizon_; ++i) {
    hs.clear();
    for (const Wall& w : steps_[i].fixed) {
      if (w.hold) {
        hs.push_back(w);
      }
    }
    if (hs.empty()) {
      continue;
    }
    Position p = (*X_ref)[i].head<2>();
    StepWalls::Project(hs, kSweeps, &p);
    const double shift = (p - (*X_ref)[i].head<2>()).norm();
    if (shift < kMinShift) {
      continue;
    }
    (*X_ref)[i](0) = p(0);
    (*X_ref)[i](1) = p(1);
    if (first < 0) {
      first = i;
    }
    if (shift > max_shift) {
      max_shift = shift;
      worst = i;
    }
  }
  // 硬边界：每步内移量按横向计算，再向前后线性展开，使种子提前平缓靠拢
  constexpr int kHardShapeRampSteps = 20;
  std::vector<double> need(horizon_ + 1, 0.0);
  bool any_hard = false;
  for (int i = 1; i <= horizon_; ++i) {
    if (steps_[i].hard.empty()) {
      continue;
    }
    Position p = (*X_ref)[i].head<2>();
    StepWalls::Project(steps_[i].hard, kSweeps, &p);
    const Position n((-std::sin((*X_ref)[i](2))), std::cos((*X_ref)[i](2)));
    need[i] = n.dot(p - (*X_ref)[i].head<2>());
    any_hard = any_hard || std::fabs(need[i]) >= kMinShift;
  }
  if (any_hard) {
    for (int i = 1; i <= horizon_; ++i) {
      double left = 0.0;
      double right = 0.0;
      const int lo = std::max(1, i - kHardShapeRampSteps);
      const int hi = std::min(horizon_, i + kHardShapeRampSteps);
      for (int j = lo; j <= hi; ++j) {
        const double w =
            1.0 - static_cast<double>(std::abs(j - i)) / kHardShapeRampSteps;
        left = std::max(left, need[j] * w);
        right = std::min(right, need[j] * w);
      }
      const double shift = left + right;
      if (std::fabs(shift) < kMinShift) {
        continue;
      }
      const Position n((-std::sin((*X_ref)[i](2))), std::cos((*X_ref)[i](2)));
      (*X_ref)[i](0) += shift * n(0);
      (*X_ref)[i](1) += shift * n(1);
      if (first < 0 || i < first) {
        first = i;
      }
      if (std::fabs(shift) > max_shift) {
        max_shift = std::fabs(shift);
        worst = i;
      }
    }
  }
  if (first < 0) {
    return false;
  }
  // 航向按移动后的点重算，速度不变
  for (int i = std::max(1, first - 1); i <= horizon_; ++i) {
    const Position d = (*X_ref)[std::min(i + 1, horizon_)].head<2>() -
                       (*X_ref)[i - 1].head<2>();
    if (d.norm() > 1e-6) {
      (*X_ref)[i](2) = std::atan2(d(1), d(0));
    }
  }
  ADEBUG << "[MultiCandiOpt] reference shaped off squeezing obstacles and "
         << "hard road boundary from step " << first << ", max shift " << max_shift << "m at step "
         << worst;
  return true;
}

void ConstraintProjection::RelaxInfeasibleSteps(
    const std::vector<State>& X_ref) {
  constexpr int kSweeps = 6;
  constexpr double kFeasTol = 1e-3;
  constexpr int kLevels = 4;
  std::vector<double> b_full;
  for (int i = 1; i <= horizon_; ++i) {
    // 硬边界不参与
    std::vector<Wall>& hs = steps_[i].fixed;
    if (hs.size() < 2) {
      continue;
    }
    Position p = X_ref[i].head<2>();
    if (StepWalls::Project(hs, kSweeps, &p) <= kFeasTol) {
      continue;
    }
    b_full.clear();
    for (const auto& h : hs) {
      b_full.push_back(h.b);
    }
    // 逐级退让，可行即止，不一次退到底
    for (int k = 1; k <= kLevels; ++k) {
      const double t = static_cast<double>(k) / kLevels;
      for (size_t j = 0; j < hs.size(); ++j) {
        hs[j].b = (1.0 - t) * b_full[j] + t * hs[j].b_floor;
      }
      p = X_ref[i].head<2>();
      if (StepWalls::Project(hs, kSweeps, &p) <= kFeasTol) {
        break;
      }
    }
  }
}

}  // namespace planning
}  // namespace deepway
