/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"
#include "planning_task_config.pb.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/time/time.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace deepway {
namespace planning {

void AdmmIlqrSolver::Init(const std::shared_ptr<PlanningInternal>& internal,
                          const MultiCandiTrajOptimizerConfig& config) {
  internal_ = internal;
  config_ = config;
  horizon_ = config_.horizon();

  // Resize trajectories
  X_.resize(horizon_ + 1);
  U_.resize(horizon_);
  X_ref_.resize(horizon_ + 1);

  // Resize ADMM variables
  admm_data_.z_x.resize(horizon_ + 1);
  admm_data_.z_u.resize(horizon_);
  admm_data_.lambda_x.resize(horizon_ + 1);
  admm_data_.lambda_u.resize(horizon_);
  admm_data_.sigma = config_.admm_ilqr_solver_config().sigma();

  // Resize Workspace
  A_vec_.resize(horizon_);
  B_vec_.resize(horizon_);
  K_vec_.resize(horizon_);
  d_vec_.resize(horizon_);

  // Resize Derivatives
  lx_.resize(horizon_ + 1);
  lu_.resize(horizon_);
  lxx_.resize(horizon_ + 1);
  luu_.resize(horizon_);
  lux_.resize(horizon_);  // Only needed for N steps

  // Initialize with zeros
  for (auto& x : X_) x.setZero();
  for (auto& u : U_) u.setZero();

  dynamics_.Init(
      config_.time_step(),
      pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base());
  cost_func_.Init(config_.trajectory_weights());
  constraints_.Init(internal, config_);
}

double AdmmIlqrSolver::GetFinalCost() const {
  return current_cost_;
}

bool AdmmIlqrSolver::Solve(
    const State& x0, const Control& u_prev_init,
    const std::vector<Control>& U_init,
    const std::vector<State>& reference, Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    std::vector<State>* const opt_X, std::vector<Control>* const opt_U) {
  u_prev_init_ = u_prev_init;
  if (horizon_ == 0) {
    return false;
  }
  double solve_start_time = pnc::Time::WallNowInSeconds();
  ADEBUG << "ADMM-iLQR Solver started for lane: "
         << reference_line_info->path_id();
  ADEBUG << "Initial state: " << x0.transpose();

  // 1. Setup Reference
  if (reference.size() != horizon_ + 1) {
    std::cerr << "Error: Reference trajectory length mismatch!" << std::endl;
    return false;
  }
  X_ref_ = reference;

  ScheduleWeights(x0(3), reference_line_info);

  // 2. Initialization (Cold/Warm Start)
  // If U_ is already populated (from previous run) and warm start enabled, keep
  // it. Otherwise, zero it out.
  if (config_.admm_ilqr_solver_config().enable_warm_start() &&
      U_init.size() == horizon_) {
    U_ = U_init;
  } else {
    U_.assign(horizon_, Control::Zero());
  }

  // Rollout initial trajectory X from x0 and U
  X_[0] = x0;
  for (int k = 0; k < horizon_; ++k) {
    X_[k + 1] = dynamics_.Step(X_[k], U_[k]);
  }

  // Initialize ADMM variables
  admm_data_.z_u = U_;
  for (int i = 0; i <= horizon_; ++i) {
    admm_data_.z_x[i] = X_[i];  // Initialize with full state
  }
  for (auto& l : admm_data_.lambda_x) l.setZero();
  for (auto& l : admm_data_.lambda_u) l.setZero();

  // Calculate initial cost for convergence check
  cost_func_.ComputeTotalCost(X_, X_ref_, U_, u_prev_init_, admm_data_,
                              horizon_, &current_cost_);

  constraints_.GenerateObstacleEllipsePlatoon(frame, reference_line_info);
  // Pre-compute Minkowski collision polygons for this candidate's X_ref
  // (no-op unless use_polygon_projection is enabled). Reused across all ADMM
  // iterations below; each candidate trajectory has its own reference heading.
  constraints_.BuildCollisionPolygons(X_ref_);

  int max_admm_iter = config_.admm_ilqr_solver_config().max_admm_iter();
  int max_ilqr_iter = config_.admm_ilqr_solver_config().max_ilqr_iter();
  int total_admm_iter = 0;
  // Over-relaxation factor. Theoretical convergence range is (0, 2).
  // alpha == 1 -> standard ADMM. Typical accelerating values: 1.5 ~ 1.8.
  double alpha_or = config_.admm_ilqr_solver_config().alpha_or();
  if (alpha_or <= 0.0 || alpha_or >= 2.0) {
    AWARN << "alpha_or out of valid range (0, 2), got " << alpha_or
          << ", falling back to 1.0";
    alpha_or = 1.0;
  }
  std::vector<State> X_hat(horizon_ + 1);
  std::vector<Control> U_hat(horizon_);
  for (int iter_admm = 0; iter_admm < max_admm_iter; ++iter_admm) {
    // --- Step 1: iLQR Optimization (Primal Update x, u) ---
    for (int iter_ilqr = 0; iter_ilqr < max_ilqr_iter; ++iter_ilqr) {
      double prev_cost = current_cost_;
      std::vector<Control> prev_U = U_;

      // Linearize dynamics & Compute quadratic cost approx
      // (Pass 1: Linearization around current X, U)
      for (int k = 0; k < horizon_; ++k) {
        dynamics_.GetLinearization(X_[k], U_[k], &A_vec_[k], &B_vec_[k]);
        Control u_prev = (k == 0) ? u_prev_init_ : U_[k - 1];
        StepAdmmData step_admm_data(admm_data_.sigma, admm_data_.z_x[k],
                                    admm_data_.z_u[k], admm_data_.lambda_x[k],
                                    admm_data_.lambda_u[k]);
        cost_func_.ComputeDerivatives(X_[k], X_ref_[k], U_[k], u_prev,
                                      step_admm_data, &lx_[k], &lu_[k],
                                      &lxx_[k], &luu_[k], &lux_[k]);
      }
      // Terminal derivatives
      StepAdmmData step_admm_data(
          admm_data_.sigma, admm_data_.z_x[horizon_], Control::Zero(),
          admm_data_.lambda_x[horizon_], Control::Zero());
      cost_func_.ComputeTerminalDerivatives(X_[horizon_], X_ref_[horizon_],
                                            step_admm_data, &lx_[horizon_],
                                            &lxx_[horizon_]);

      // Backward Pass
      if (!BackwardPass()) {
        AERROR << "Backward pass failed.";
        return false;
      }

      // Forward Pass
      if (!ForwardPass()) {
        AWARN << "Forward pass failed to decrease cost.";
        break;
      }

      // Check convergence of iLQR
      double cost_change = std::abs(current_cost_ - prev_cost);
      double u_change = 0.0;
      for (int k = 0; k < horizon_; ++k) {
        u_change += (U_[k] - prev_U[k]).norm();
      }

      if (cost_change < config_.admm_ilqr_solver_config().ilqr_tol() &&
          u_change < config_.admm_ilqr_solver_config().ilqr_tol()) {
        // ADEBUG << "iLQR converged in " << iter_ilqr + 1
        //        << " iterations, Cost Change: " << cost_change
        //        << ", Control Change: " << u_change
        //        << ", Current Cost: " << current_cost_;
        break;
      }
      // if (iter_ilqr == max_ilqr_iter - 1) {
      //   AWARN << "iLQR reached maximum iterations: " << max_ilqr_iter
      //         << ", Cost Change: " << cost_change
      //         << ", Control Change: " << u_change
      //         << ", Current Cost: " << current_cost_;
      // }
    }

    // --- Step 2: Over-relaxation + Projection (Primal Update z) ---
    // Snapshot z BEFORE the projection overwrites it; x_hat needs z^k.
    // Build x_hat = alpha * x + (1 - alpha) * z_old. With alpha = 1 this is a
    // copy; the (1 - alpha) term and the snapshot can both be elided.
    if (std::abs(alpha_or - 1.0) < 1e-9) {
      X_hat = X_;
      U_hat = U_;
    } else {
      const std::vector<State>& z_x_old = admm_data_.z_x;
      const std::vector<Control>& z_u_old = admm_data_.z_u;
      for (int k = 0; k <= horizon_; ++k) {
        X_hat[k] = alpha_or * X_[k] + (1.0 - alpha_or) * z_x_old[k];
      }
      // Initial state is a hard boundary condition; never relax it. (Numerically
      // also equal because z_x_old[0] is forced to X_[0] in ProjectState, but
      // make it explicit to avoid any FP drift across iterations.)
      X_hat[0] = X_[0];
      for (int k = 0; k < horizon_; ++k) {
        U_hat[k] = alpha_or * U_[k] + (1.0 - alpha_or) * z_u_old[k];
      }
    }
    if (!UpdateProjection(X_hat, U_hat, frame, reference_line_info)) {
      AERROR << "Constraints projection failed.";
      return false;
    }

    // --- Step 3: Multiplier Update (Dual Ascent) ---
    // Uses x_hat (not x_) so the dual update is consistent with the relaxed
    // z-update; otherwise lambda would drift.
    UpdateMultipliers(X_hat, U_hat);

    // --- Step 4: Convergence Check ---
    // Primal residual ||x - z|| (standard ADMM definition; alpha_or only
    // affects internal iterates, not the residual semantics).
    //
    // Normalized to PER-STEP AVERAGE so tol_admm is horizon-independent and
    // interpretable as "average per-step state/control mismatch". Old behavior
    // summed across all 81 + 80 steps, making tol_admm = 0.1 effectively ~1mm
    // per step.
    double primal_res_u = 0.0;
    double primal_res_x = 0.0;
    for (int k = 0; k < horizon_; ++k) {
      primal_res_u += (U_[k] - admm_data_.z_u[k]).norm();
      primal_res_x += (X_[k] - admm_data_.z_x[k]).norm();
    }
    primal_res_x += (X_[horizon_] - admm_data_.z_x[horizon_]).norm();
    primal_res_u /= static_cast<double>(horizon_);
    primal_res_x /= static_cast<double>(horizon_ + 1);

    double primal_res = primal_res_u + primal_res_x;

    // ADEBUG << "ADMM iter: " << iter_admm << ", current_cost_: " << current_cost_
    //        << ", primal_res_u: " << primal_res_u
    //        << ", primal_res_x: " << primal_res_x
    //        << ", primal_res: " << primal_res;
    if (!std::isfinite(primal_res)) {
      AWARN << "ADMM primal residual is invalid (nan/inf). "
            << "iter: " << total_admm_iter
            << ", primal_res_u: " << primal_res_u
            << ", primal_res_x: " << primal_res_x
            << ", Final Cost: " << current_cost_<< ", Solve Time: "
             << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000 << " ms";
      primal_res = std::numeric_limits<double>::infinity();
      return false;
    }

    total_admm_iter = iter_admm + 1;
    if (primal_res < config_.admm_ilqr_solver_config().tol_admm()) {
      ADEBUG << "Lane " << reference_line_info->path_id()
             << ", ADMM converged in " << total_admm_iter
             << " iterations, Primal Residual: " << primal_res
             << ", Final Cost: " << current_cost_ << ", Solve Time: "
             << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000
             << " ms";
      break;
    }
    if (iter_admm == max_admm_iter - 1) {
      AWARN << "Lane " << reference_line_info->path_id()
            << ", ADMM reached maximum iterations: " << max_admm_iter
            << ", Primal Residual: " << primal_res
            << ", Final Cost: " << current_cost_ << ", Solve Time: "
            << (pnc::Time::WallNowInSeconds() - solve_start_time) * 1000
            << " ms";
    }
  }

  if (opt_X) {
    *opt_X = X_;
  }
  if (opt_U) {
    *opt_U = U_;
  }

  return true;
}

bool AdmmIlqrSolver::BackwardPass() {
  // Initialize Value Function derivatives at terminal step
  GradientX Vx = lx_[horizon_];
  HessianXX Vxx = lxx_[horizon_];

  double reg_mu = 1e-6;  // Regularization for numerical stability

  for (int k = horizon_ - 1; k >= 0; --k) {
    // Qx = lx + A' * Vx
    GradientX Qx = lx_[k] + A_vec_[k].transpose() * Vx;
    // Qu = lu + B' * Vx
    GradientU Qu = lu_[k] + B_vec_[k].transpose() * Vx;

    // Qxx = lxx + A' * Vxx * A
    HessianXX Qxx = lxx_[k] + A_vec_[k].transpose() * Vxx * A_vec_[k];
    // Quu = luu + B' * Vxx * B
    HessianUU Quu = luu_[k] + B_vec_[k].transpose() * Vxx * B_vec_[k];
    // Qux = lux + B' * Vxx * A
    HessianUX Qux = lux_[k] + B_vec_[k].transpose() * Vxx * A_vec_[k];

    // Regularization for Quu inversion
    // Using LLT (Cholesky) is faster and robust for checking positive
    // definiteness
    Eigen::LLT<HessianUU> lltOfQuu(Quu);
    if (lltOfQuu.info() == Eigen::NumericalIssue) {
      Eigen::SelfAdjointEigenSolver<HessianUU> es(Quu);
      Quu = es.eigenvectors() *
            es.eigenvalues().cwiseMax(reg_mu).asDiagonal() *
            es.eigenvectors().transpose();
      lltOfQuu.compute(Quu);
    }

    // K = -Quu^-1 * Qux
    K_vec_[k] = -lltOfQuu.solve(Qux);
    // d = -Quu^-1 * Qu
    d_vec_[k] = -lltOfQuu.solve(Qu);

    Vx = Qx - K_vec_[k].transpose() * Quu * d_vec_[k];
    Vxx = Qxx - K_vec_[k].transpose() * Quu * K_vec_[k];

    // Ensure symmetry
    Vxx = 0.5 * (Vxx + Vxx.transpose());
  }

  return true;
}

bool AdmmIlqrSolver::ForwardPass() {
  // Line search
  double alpha = 1.0;
  double min_alpha = 1e-1;
  std::vector<State> X_new(horizon_ + 1);
  std::vector<Control> U_new(horizon_);

  // Simple line search (Backtracking could be added)
  // For this implementation, we just try full step alpha=1.0
  // Real implementation should compute cost and reduce alpha if cost increases.

  double cost_old = 0.0;
  if (!cost_func_.ComputeTotalCost(X_, X_ref_, U_, u_prev_init_, admm_data_,
                                   horizon_, &cost_old)) {
    return false;
  }

  double cost_new = 0.0;
  bool line_search_success = false;

  while (alpha > min_alpha) {
    X_new[0] = X_[0];

    for (int k = 0; k < horizon_; ++k) {
      // Control law: u = u_bar + d + K * (x - x_bar)
      Control delta_u = alpha * d_vec_[k] + K_vec_[k] * (X_new[k] - X_[k]);
      U_new[k] = U_[k] + delta_u;

      // Simulate
      X_new[k + 1] = dynamics_.Step(X_new[k], U_new[k]);
    }
    if (!cost_func_.ComputeTotalCost(X_new, X_ref_, U_new, u_prev_init_,
                                     admm_data_, horizon_, &cost_new)) {
      return false;
    }
    if (cost_new < cost_old * 1.05) {
      current_cost_ = cost_new;
      line_search_success = true;
      break;
    } else {
      alpha *= 0.5;
    }
  }

  if (!line_search_success) {
    AWARN << "Forward pass line search failed to decrease cost."
          << " cost_old: " << cost_old << ", best cost_new: " << cost_new
          << ", min_alpha: " << min_alpha;
    return false;
  }

  // Update trajectories
  X_ = X_new;
  U_ = U_new;

  return true;
}

bool AdmmIlqrSolver::UpdateProjection(
    const std::vector<State>& X_hat,
    const std::vector<Control>& U_hat,
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  // z-update with the over-relaxed primal iterate x_hat in place of x.

  // Control Projection
  bool ret = constraints_.ProjectControl(U_hat, &admm_data_);
  if (!ret) {
    AERROR << "Control projection failed.";
    return false;
  }

  // State Projection
  ret = constraints_.ProjectState(frame, reference_line_info, X_hat, X_ref_,
                                  &admm_data_);
  if (!ret) {
    AERROR << "State projection failed.";
    return false;
  }

  return true;
}

void AdmmIlqrSolver::UpdateMultipliers(const std::vector<State>& X_hat,
                                       const std::vector<Control>& U_hat) {
  double sigma = admm_data_.sigma;
  // k=0 is skipped for lambda_x: X[0] is the fixed initial state and z_x[0] is
  // forced to X[0] in ProjectState, so the residual is always zero.
  // Updating lambda_x[0] would cause unbounded accumulation if constraints
  // ever push z_x[0] away from X[0].
  for (int k = 1; k < horizon_; ++k) {
    // lambda = lambda + sigma * (x_hat - z)
    admm_data_.lambda_u[k] += sigma * (U_hat[k] - admm_data_.z_u[k]);
    admm_data_.lambda_x[k] += sigma * (X_hat[k] - admm_data_.z_x[k]);

    // Velocity lower-bound guard: when z_x velocity is at the floor (0),
    // lambda_v should be non-negative.  A negative lambda would act as a
    // "push-down" signal for iLQR, creating the same divergence spiral seen
    // with theta.  Clip it to prevent unbounded negative accumulation.
    // constexpr double kVelocityMin = 0.0;
    // if (admm_data_.z_x[k](3) <= kVelocityMin + 1e-6) {
    //   admm_data_.lambda_x[k](3) = std::max(0.0, admm_data_.lambda_x[k](3));
    // }
  }
  admm_data_.lambda_x[horizon_] +=
      sigma * (X_hat[horizon_] - admm_data_.z_x[horizon_]);
  // if (admm_data_.z_x[horizon_](3) <= 1e-6) {
  //   admm_data_.lambda_x[horizon_](3) =
  //       std::max(0.0, admm_data_.lambda_x[horizon_](3));
  // }
}

void AdmmIlqrSolver::ScheduleWeights(
    double v, std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  auto weights = config_.trajectory_weights();
  const double speed_scale = std::max(1.0, std::abs(v));
  weights.set_x(weights.x() * speed_scale / 2.0);
  weights.set_y(weights.y() * speed_scale / 2.0);
  weights.set_steer(weights.steer() * std::pow(speed_scale, 2) * 2);
  weights.set_delta_steer(weights.delta_steer() * std::pow(speed_scale, 2) * 2);

  const double lookahead_s = std::max(0.0, std::abs(v)) * 2.0;
  double base_s = reference_line_info->tractor_sl_boundary().start_s();
  base_s = std::min(
      base_s,
      reference_line_info->reference_line().reference_points().back().s());
  const double target_s = std::min(
      reference_line_info->tractor_sl_boundary().end_s() + lookahead_s,
      reference_line_info->reference_line().reference_points().back().s());
  const double lookahead_kappa =
      reference_line_info->reference_line().GetReferencePoint(target_s).kappa();
  const double base_kappa =
      reference_line_info->reference_line().GetReferencePoint(base_s).kappa();
  const double kappa =
      std::max(std::abs(lookahead_kappa), std::abs(base_kappa));

  const double curvature_scale = 1.0 + 1000.0 * std::abs(kappa);
  // ADEBUG << "Scheduling weights with speed_scale: " << speed_scale
  //        << ", curvature_scale: " << curvature_scale
  //        << ", base_kappa: " << base_kappa
  //        << ", lookahead_kappa: " << lookahead_kappa
  //        << ", kappa: " << kappa;

  weights.set_x(weights.x() * 20.0 * curvature_scale);
  weights.set_y(weights.y() * 20.0 * curvature_scale);
  weights.set_steer(weights.steer() / curvature_scale);
  weights.set_delta_steer(weights.delta_steer() / (20.0 * curvature_scale));

  cost_func_.Init(weights);
}

}  // namespace planning
}  // namespace deepway