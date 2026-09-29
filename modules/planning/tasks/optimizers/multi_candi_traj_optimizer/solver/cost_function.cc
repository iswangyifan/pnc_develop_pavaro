/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/solver/cost_function.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace planning {

void CostFunction::Init(const TrajectoryWeights& weights) {
  Q_.setIdentity();
  Qf_.setIdentity();
  R_.setIdentity();
  Rd_.setIdentity();

  Q_(0, 0) = weights.x();
  Q_(1, 1) = weights.y();
  Q_(2, 2) = weights.theta();
  Q_(3, 3) = weights.vel();
  Qf_(0, 0) = weights.x_terminal();
  Qf_(1, 1) = weights.y_terminal();
  Qf_(2, 2) = weights.theta_terminal();
  Qf_(3, 3) = weights.vel_terminal();
  R_(0, 0) = weights.acc();
  R_(1, 1) = weights.steer();
  Rd_(0, 0) = weights.delta_acc();
  Rd_(1, 1) = weights.delta_steer();
}

bool CostFunction::ComputeTotalCost(const std::vector<State>& X,
                                    const std::vector<State>& X_ref,
                                    const std::vector<Control>& U,
                                    const Control& u_prev_init,
                                    const AdmmData& admm_data, int horizon,
                                    const std::vector<LateralAnchor>& anchors,
                                    double* const cost) {
  if (X.size() != horizon + 1 || X_ref.size() != horizon + 1 ||
      U.size() != horizon || admm_data.z_x.size() != horizon + 1 ||
      admm_data.z_u.size() != horizon ||
      admm_data.lambda_x.size() != horizon + 1 ||
      admm_data.lambda_u.size() != horizon ||
      (!anchors.empty() && anchors.size() != horizon + 1)) {
    return false;
  }
  *cost = 0.0;

  const LateralAnchor no_anchor;
  for (int i = 0; i < horizon; ++i) {
    StepAdmmData step_admm_data(admm_data.sigma, admm_data.z_x[i],
                                admm_data.z_u[i], admm_data.lambda_x[i],
                                admm_data.lambda_u[i]);
    Control u_prev = (i == 0) ? u_prev_init : U[i - 1];
    *cost += ComputeStageCost(X[i], X_ref[i], U[i], u_prev, step_admm_data,
                              anchors.empty() ? no_anchor : anchors[i]);
  }

  StepAdmmData step_admm_data(admm_data.sigma, admm_data.z_x[horizon],
                              Control::Zero(), admm_data.lambda_x[horizon],
                              Control::Zero());
  *cost += ComputeTerminalCost(X[horizon], X_ref[horizon], step_admm_data);
  return true;
}

State CostFunction::TrackingError(const State& x, const State& x_ref) const {
  State e = x - x_ref;
  e(2) = pnc::NormalizeAngle(e(2));
  return e;
}

double CostFunction::AnchorDistance(const State& x,
                                    const LateralAnchor& anchor) const {
  return anchor.nx * (x(0) - anchor.x) + anchor.ny * (x(1) - anchor.y);
}

double CostFunction::AnchorWeight(const LateralAnchor& anchor) const {
  return anchor.ratio * Q_(1, 1);
}

double CostFunction::AnchorSteerWeight(const LateralAnchor& anchor) const {
  return anchor.ratio * R_(1, 1);
}

double CostFunction::ComputeStageCost(const State& x, const State& x_ref,
                                      const Control& u, const Control& u_prev,
                                      const StepAdmmData& step_admm_data,
                                      const LateralAnchor& anchor) {
  // 1. Tracking Cost
  State x_diff = TrackingError(x, x_ref);
  double cost_tracking = 0.5 * x_diff.transpose() * Q_ * x_diff;
  const double d = AnchorDistance(x, anchor);
  cost_tracking += 0.5 * AnchorWeight(anchor) * d * d;

  // 2. Control Cost
  double cost_control = 0.5 * u.transpose() * R_ * u;
  const double d_steer = u(1) - anchor.steer;
  cost_control += 0.5 * AnchorSteerWeight(anchor) * d_steer * d_steer;

  // 3. Control Rate Cost
  Control delta_u = u - u_prev;
  double cost_control_rate = 0.5 * delta_u.transpose() * Rd_ * delta_u;

  // 4. ADMM Penalties for full state
  State state_target =
      step_admm_data.z_x - step_admm_data.lambda_x / step_admm_data.sigma;
  State diff_state = x - state_target;
  double cost_admm_x = 0.5 * step_admm_data.sigma * diff_state.squaredNorm();

  Control control_target =
      step_admm_data.z_u - step_admm_data.lambda_u / step_admm_data.sigma;
  Control diff_u = u - control_target;
  double cost_admm_u = 0.5 * step_admm_data.sigma * diff_u.squaredNorm();

  return cost_tracking + cost_control + cost_control_rate + cost_admm_x +
         cost_admm_u;
}

double CostFunction::ComputeTerminalCost(const State& x, const State& x_ref,
                                         const StepAdmmData& step_admm_data) {
  // 1. Tracking Cost
  State x_diff = TrackingError(x, x_ref);
  double cost_tracking = 0.5 * x_diff.transpose() * Qf_ * x_diff;

  // 2. ADMM Penalties for full state
  State state_target =
      step_admm_data.z_x - step_admm_data.lambda_x / step_admm_data.sigma;
  State diff_state = x - state_target;
  double cost_admm_x = 0.5 * step_admm_data.sigma * diff_state.squaredNorm();

  return cost_tracking + cost_admm_x;
}

void CostFunction::ComputeDerivatives(const State& x, const State& x_ref,
                                      const Control& u, const Control& u_prev,
                                      const StepAdmmData& step_admm_data,
                                      const LateralAnchor& anchor,
                                      GradientX* const lx, GradientU* const lu,
                                      HessianXX* const lxx,
                                      HessianUU* const luu,
                                      HessianUX* const lux) {
  CalculateGradients(x, x_ref, u, u_prev, step_admm_data, lx, lu);
  CalculateHessians(step_admm_data.sigma, lxx, luu, lux);

  const double w = AnchorWeight(anchor);
  if (w > 0.0) {
    const Eigen::Vector2d n(anchor.nx, anchor.ny);
    lx->head<2>() += w * AnchorDistance(x, anchor) * n;
    lxx->topLeftCorner<2, 2>() += w * n * n.transpose();
  }
  const double w_steer = AnchorSteerWeight(anchor);
  if (w_steer > 0.0) {
    (*lu)(1) += w_steer * (u(1) - anchor.steer);
    (*luu)(1, 1) += w_steer;
  }
}

void CostFunction::CalculateGradients(const State& x, const State& x_ref,
                                      const Control& u, const Control& u_prev,
                                      const StepAdmmData& step_admm_data,
                                      GradientX* const lx,
                                      GradientU* const lu) {
  State state_target =
      step_admm_data.z_x - step_admm_data.lambda_x / step_admm_data.sigma;
  State diff_state = x - state_target;

  *lx = Q_ * TrackingError(x, x_ref) + step_admm_data.sigma * diff_state;

  Control control_target =
      step_admm_data.z_u - step_admm_data.lambda_u / step_admm_data.sigma;
  Control diff_u = u - control_target;
  Control delta_u = u - u_prev;
  *lu = R_ * u + Rd_ * delta_u + step_admm_data.sigma * diff_u;
}

void CostFunction::CalculateHessians(double sigma, HessianXX* const lxx,
                                     HessianUU* const luu,
                                     HessianUX* const lux) {
  *lxx = Q_;
  lxx->diagonal().array() += sigma;  // Add sigma to all state dimensions

  *luu = R_ + Rd_;
  luu->diagonal().array() += sigma;

  lux->setZero();
}

void CostFunction::ComputeTerminalDerivatives(
    const State& x, const State& x_ref, const StepAdmmData& step_admm_data,
    GradientX* const lx, HessianXX* const lxx) {
  State state_target =
      step_admm_data.z_x - step_admm_data.lambda_x / step_admm_data.sigma;
  State diff_state = x - state_target;
  *lx = Qf_ * TrackingError(x, x_ref) + step_admm_data.sigma * diff_state;

  *lxx = Qf_;
  lxx->diagonal().array() += step_admm_data.sigma;  // Add sigma to all state dimensions
}

}  // namespace planning
}  // namespace deepway
