; /******************************************************************************
   * Copyright 2023 The DeepWay Authors. All Rights Reserved.
   *****************************************************************************/

#include "tasks/optimizers/speed_optimizer/piecewise_jerk_phralm.h"

#include "common/logger/logger.h"
#include "common/time/time.h"
#include "common/planning_gflags/planning_gflags.h"

namespace {
constexpr double kDoubleEpsilon = 1.0e-6;
constexpr double kMaxVariableRange = 1.0e10;
}  // namespace

namespace deepway {
namespace planning {
PiecewiseJerkPhrAlm::PiecewiseJerkPhrAlm(const int num_of_knots,
                                         const double delta_t,
                                         const std::array<double, 3>& s_init,
                                         bool warm_start)
    : PiecewiseJerkSpeedOptimizer(num_of_knots, delta_t, s_init),
      warm_start_(warm_start) {
  n_ = 3;
  m_ = 3;
  r_ = 1;  // jerk, slack_a, slack_jerk;
  num_of_constriants_ = 8 * num_of_knots_ - 2;
  init_state_.resize(n_, 1);
  init_state_ = (Eigen::VectorXd(3) << s_init[0] * scale_factor_[0],
                 s_init[1] * scale_factor_[1], s_init[2] * scale_factor_[2])
                    .finished();
  predictState_.resize(num_of_knots_, init_state_);

  init_opt_vars_.reserve(r_ * (num_of_knots_ - 1));
  ADEBUG << "init_state, s: " << init_state_(0) << ", ds: " << init_state_(1)
         << ", dds: " << init_state_(2);
}

bool PiecewiseJerkPhrAlm::Optimize(std::vector<double>* s,
                                   std::vector<double>* ds,
                                   std::vector<double>* dds) {
  double time_1 = pnc::Time::NowInSeconds();
  UpdatePhrParmeter();
  lbfgs_params_ = UpdateLbfgsParameter();
  int num_opt_variables = r_ * (num_of_knots_ - 1);
  double* u = new double[num_opt_variables];
  SetWarmStartX();
  for (int i = 0; i < num_opt_variables - 1; ++i) {
    u[i] = init_opt_vars_[i] * scale_factor_[3];
  }
  // update end constraint;
  if (has_end_constraint_) {
    s_bounds_.back().first = end_s_;
    s_bounds_.back().second = end_s_;
    ds_bounds_.back().first = end_v_;
    ds_bounds_.back().second = end_v_;
  }
  int ret = SolverPHR(u);
  if (ret >= 0) {
    s->clear();
    ds->clear();
    dds->clear();
    s->emplace_back(init_state_(0) / scale_factor_[0]);
    ds->emplace_back(init_state_(1) / scale_factor_[1]);
    dds->emplace_back(init_state_(2) / scale_factor_[2]);
    double dt2_ = delta_t_ * delta_t_;
    double dt3_ = dt2_ * delta_t_;
    for (int i = 0; i < num_of_knots_ - 1; ++i) {
      s->emplace_back(s->back() + ds->back() * delta_t_ +
                      dds->back() * dt2_ / 2 +
                      u[i] / scale_factor_[3] * dt3_ / 6);
      ds->emplace_back(ds->back() + dds->back() * delta_t_ +
                       u[i] / scale_factor_[3] * dt2_ / 2);
      dds->emplace_back(dds->back() + u[i] / scale_factor_[3] * delta_t_);
    }
  }

  delete[] u;
  std::free(lbfgs_params_);
  double time_2 = pnc::Time::NowInSeconds();
  time_consumed_ = (time_2 - time_1) * 1e3;
  ADEBUG << "The cost time for PiecewiseJerkPhrAlm Optimize = " << time_consumed_
         << " ms";
  return ret >= 0 ? true : false;
}

int PiecewiseJerkPhrAlm::SolverPHR(double* u) {
  Eigen::Map<Eigen::MatrixXd> inputs(u, r_, num_of_knots_ - 1);
  inputs.setZero();
  bool found = false;
  int ret = -1, loop_count = 0;
  double gradient_norm = 0.0;
  int iteration_count = 1;
  double kkt_1 = 100, g_e = 0.0;
  phr_mu_.setZero();
  while (!found) {
    g_e = phr_xi_ * std::min(1.0, std::fmax(g_e, kkt_1));
    if (g_e < phr_e_prec_) {
      g_e = phr_e_prec_;
    }
    lbfgs_params_->g_epsilon = g_e;  // gradient-based convergence test

    ret = lbfgs::lbfgs_optimize(r_ * (num_of_knots_ - 1), u, &objectove_value_,
                                &PHRObjeciveFunction, nullptr, nullptr, this,
                                lbfgs_params_, gradient_norm, iteration_count);

    Eigen::VectorXd xk = init_state_, xk_1 = init_state_;
    predictState_[0] = xk;
    for (int i = 0; i < num_of_knots_ - 1; ++i) {
      Forward(xk, inputs.col(i), xk_1);
      predictState_[i + 1] = xk_1;
      xk = xk_1;
    }
    // update outer loop stop criterion
    kkt_1 = 0.0;
    for (int k = 0; k < num_of_knots_; ++k) {
      // s_bound
      UpdateKKTError(predictState_[k](0), s_bounds_[k].first * scale_factor_[0],
                     s_bounds_[k].second * scale_factor_[0], k, 0, kkt_1);
      // ds_bound
      UpdateKKTError(predictState_[k](1),
                     ds_bounds_[k].first * scale_factor_[1],
                     ds_bounds_[k].second * scale_factor_[1], k, 1, kkt_1);
      // dds_bound
      UpdateKKTError(predictState_[k](2),
                     (dds_bounds_[k].first + slack_dds_bounds_[k].first) * scale_factor_[2],
                     (dds_bounds_[k].second + slack_dds_bounds_[k].second)* scale_factor_[2], k, 2, kkt_1);

      if (k < num_of_knots_ - 1) {
        // control var bound
        UpdateKKTError(inputs.col(k)(0),
                       (ddds_bounds_[k].first + slack_ddds_bounds_[k].first) * scale_factor_[3],
                       (ddds_bounds_[k].second + slack_ddds_bounds_[k].second) * scale_factor_[3],
                       k, 3, kkt_1);
        // UpdateKKTError(
        //     inputs.col(k)(1), slack_dds_bounds_[k].first * scale_factor_[2],
        //     slack_dds_bounds_[k].second * scale_factor_[2], k, 4, kkt_1);

        // UpdateKKTError(
        //     inputs.col(k)(1), slack_ddds_bounds_[k].first * scale_factor_[3],
        //     slack_ddds_bounds_[k].second * scale_factor_[3], k, 4, kkt_1);
      }
    }
    // stop criterion
    if (kkt_1 < phr_e_cons_ && gradient_norm < phr_e_prec_) {
      found = true;
    }

    // dual variable ascent
    for (int k = 0; k < num_of_knots_; ++k) {
      // s_bound
      UpdateDualVarWithBoxConstraint(
          predictState_[k](0), s_bounds_[k].first * scale_factor_[0],
          s_bounds_[k].second * scale_factor_[0], k, 0);
      // ds_bound
      UpdateDualVarWithBoxConstraint(
          predictState_[k](1), ds_bounds_[k].first * scale_factor_[1],
          ds_bounds_[k].second * scale_factor_[1], k, 1);
      // dds_bound
      UpdateDualVarWithBoxConstraint(
          predictState_[k](2), 
          (dds_bounds_[k].first + slack_dds_bounds_[k].first) * scale_factor_[2],
          (dds_bounds_[k].second + slack_dds_bounds_[k].second) * scale_factor_[2], k, 2);

      if (k < num_of_knots_ - 1) {
        // ddds bound
        UpdateDualVarWithBoxConstraint(
            inputs.col(k)(0), 
            (ddds_bounds_[k].first + slack_ddds_bounds_[k].first)  * scale_factor_[3],
            (ddds_bounds_[k].second + slack_ddds_bounds_[k].second) * scale_factor_[3], 
            k, 3);
        // UpdateDualVarWithBoxConstraint(
        //     inputs.col(k)(1), slack_dds_bounds_[k].first * scale_factor_[2],
        //     slack_dds_bounds_[k].second * scale_factor_[2], k, 4);
        // UpdateDualVarWithBoxConstraint(
        //     inputs.col(k)(1), slack_ddds_bounds_[k].first * scale_factor_[3],
        //     slack_ddds_bounds_[k].second * scale_factor_[3], k, 4);
      }
    }
    // update rho
    phr_rho_ = std::min((1 + phr_gamma_) * phr_rho_, phr_beta_);

    // update xi
    phr_xi_ = phr_xi_ * 0.1;
    if (phr_xi_ < 1e-5) {
      phr_xi_ = 1e-5;
    }

#if 0
    ADEBUG << "************************************************************";
    ADEBUG << "out loop: " << loop_count << std::endl
           << "inner loop: " << iteration_count << std::endl
           << "L-BFGS: " << lbfgs::lbfgs_strerror(ret) << std::endl
           << "kkt_1: " << kkt_1 << std::endl
           << "gnorm: " << gradient_norm << std::endl
           << "g_epsilon: " << lbfgs_params_->g_epsilon << std::endl
           << "cost: " << objectove_value_ << std::endl
           << "max_mu: " << phr_mu_.cwiseAbs().maxCoeff() << std::endl
           << "pht_rho_: " << phr_rho_ << std::endl
           << "jerk_0: " << inputs.col(0)(0) << std::endl;

#endif
    loop_count++;
    if (loop_count > phr_max_iterations_) {
      found = true;
    }
  }
#if 1
  ADEBUG << "************************************************************";
    ADEBUG << "out loop: " << loop_count - 1 << std::endl
          << "inner loop: " << iteration_count << std::endl
          << "L-BFGS: " << lbfgs::lbfgs_strerror(ret) << std::endl
          << "kkt_1: " << kkt_1 << std::endl
          << "gnorm: " << gradient_norm << std::endl
          << "g_epsilon: " << lbfgs_params_->g_epsilon << std::endl
          << "cost: " << objectove_value_ << std::endl
          << "max_mu: " << phr_mu_.cwiseAbs().maxCoeff() << std::endl
          << "pht_rho_: " << phr_rho_ << std::endl
          << "jerk_0: " << inputs.col(0)(0) << std::endl;
#endif
  return ret;
}

double PiecewiseJerkPhrAlm::PHRObjeciveFunction(void* ptr, const double* u,
                                                double* grad) {
  auto obj = reinterpret_cast<PiecewiseJerkPhrAlm*>(ptr);
  Eigen::Map<const Eigen::MatrixXd> inputs(u, obj->r_, obj->num_of_knots_ - 1);
  Eigen::Map<Eigen::MatrixXd> grad_inputs(grad, obj->r_,
                                          obj->num_of_knots_ - 1);
  // 1. forward propogate
  Eigen::VectorXd xk = obj->init_state_, xk_1 = obj->init_state_;
  std::vector<Eigen::VectorXd> state_vars;
  state_vars.reserve(obj->num_of_knots_);
  state_vars.emplace_back(xk);
  for (int i = 0; i < obj->num_of_knots_ - 1; ++i) {
    obj->Forward(xk, inputs.col(i), xk_1);
    state_vars.emplace_back(xk_1);
    xk = xk_1;
  }
  // 2. cost and gradient
  double total_cost = 0.0;
  Eigen::VectorXd grad_xk, grad_xk_1, grad_uk;
  grad_xk.setZero(obj->n_);
  grad_uk.setZero(obj->r_);

  for (int k = obj->num_of_knots_ - 2; k >= 0; --k) {
    // 1. calculate the cost and gradient of state variables in k+1 step
    total_cost +=
        obj->CostGradOfStateVariables(k + 1, state_vars[k + 1], grad_xk_1);
    grad_xk_1 = grad_xk_1 + grad_xk;

    // 2. backward
    obj->Backward(grad_xk_1, grad_xk, grad_uk);
    grad_inputs.col(k) = grad_uk;

    // 3. update the cost and gradient of control variables in k step
    total_cost += obj->CostGradOfControlVariables(k, inputs.col(k), grad_uk);
    grad_inputs.col(k) += grad_uk;
  }
  return total_cost;
}

double PiecewiseJerkPhrAlm::CostGradOfStateVariables(const int k,
                                                     const Eigen::VectorXd& x,
                                                     Eigen::VectorXd& grad_x) {
  double cost = 0.0;
  grad_x.resize(n_);
  // 1. primal object function cost and gradient
  //  s- s_ref
  double s_error = x(0) / scale_factor_[0]  - s_ref_[k];
  if (k != num_of_knots_ - 1) {
    cost += weight_s_ref_ * s_error * s_error;
    grad_x(0) = 2 * weight_s_ref_ * s_error / scale_factor_[0];
  } else {
    cost += weight_s_ref_ * 1e4 * s_error * s_error;
    grad_x(0) = 2 * weight_s_ref_ * 1e4 * s_error / scale_factor_[0];
  }
  // v - v_ref
  double ds_error = x(1) / scale_factor_[1] - ds_ref_[k];
  if (k != num_of_knots_ - 1) {
    cost += weight_ds_ref_ * ds_error * ds_error;
    grad_x(1) = 2 * weight_ds_ref_ * ds_error / scale_factor_[1];
  } else {
    cost += weight_ds_ref_ * 1e4 * ds_error * ds_error;
    grad_x(1) = 2 * weight_ds_ref_ * 1e4 * ds_error / scale_factor_[1];
  }
  // ac
  cost += weight_a_c_ * x(1) * x(1) / scale_factor_[1] / scale_factor_[1] *
          std::fabs(kappa_ref_[k]);
  grad_x(1) += 2 * weight_a_c_ * x(1) * std::fabs(kappa_ref_[k]) / scale_factor_[1] / scale_factor_[1];
  // a
  cost += weight_dds_ * x(2) * x(2) / scale_factor_[2] / scale_factor_[2];
  grad_x(2) = 2 * weight_dds_ * x(2) / scale_factor_[2] / scale_factor_[2];

  // 2. penalty term cost and gradient
  cost += PhrAlmBoxConstriant(x(0), s_bounds_[k].first * scale_factor_[0],
                              s_bounds_[k].second * scale_factor_[0], grad_x(0),
                              k, 0);
  cost += PhrAlmBoxConstriant(x(1), ds_bounds_[k].first * scale_factor_[1],
                              ds_bounds_[k].second * scale_factor_[1],
                              grad_x(1), k, 1);
  cost += PhrAlmBoxConstriant(
      x(2),
      (dds_bounds_[k].first + slack_dds_bounds_[k].first) * scale_factor_[2],
      (dds_bounds_[k].second + slack_dds_bounds_[k].second) * scale_factor_[2],
      grad_x(2), k, 2);
  return cost;
}

double PiecewiseJerkPhrAlm::CostGradOfControlVariables(
    const int k, const Eigen::VectorXd& u, Eigen::VectorXd& grad_u) {
  double cost = 0.0;
  // 1. primal object function cost and gradient
  grad_u.setZero(r_);
  // ddds
  cost += weight_ddds_ * u(0) * u(0) / scale_factor_[3] / scale_factor_[3];
  grad_u(0) = 2 * weight_ddds_ * u(0) / scale_factor_[3] / scale_factor_[3];

  // 2. penalty term cost and gradient
  // dds
  cost += PhrAlmBoxConstriant(
      u(0), (ddds_bounds_[k].first + slack_ddds_bounds_[k].first) * scale_factor_[3],
      (ddds_bounds_[k].second + slack_ddds_bounds_[k].second) * scale_factor_[3],
      grad_u(0), k, 3);
  // // slack_dds
  // cost += PhrAlmBoxConstriant(
  //     u(1), slack_dds_bounds_[k].first * scale_factor_[2],
  //     slack_dds_bounds_[k].second * scale_factor_[2], grad_u(1), k, 4);
  // // slack_ddds
  // cost += PhrAlmBoxConstriant(
  //     u(1), slack_ddds_bounds_[k].first * scale_factor_[3],
  //     slack_ddds_bounds_[k].second * scale_factor_[3], grad_u(1), k, 4);

  return cost;
}

double PiecewiseJerkPhrAlm::PhrAlmBoxConstriant(const double x,
                                                const double lower_bound,
                                                const double upper_bound,
                                                double& grad, const int k,
                                                const int i) {
  
  int index = CalculateMuIndex(k, i);
  double cost = 0.0;
  double l_pen = lower_bound - x + phr_mu_(index) / phr_rho_;
  double u_pen = x - upper_bound + phr_mu_(index + 1) / phr_rho_;

  if (std::fmax(l_pen, 0.0) > 0.0) {
    cost += l_pen * l_pen * phr_rho_ / 2;
    grad += -phr_rho_ * l_pen;
  }
  if (std::fmax(u_pen, 0.0) > 0.0) {
    cost += u_pen * u_pen * phr_rho_ / 2;
    grad += phr_rho_ * u_pen;
  }
  return cost;
}
void PiecewiseJerkPhrAlm::Forward(const Eigen::VectorXd& xk,
                                  const Eigen::VectorXd& uk,
                                  Eigen::VectorXd& xk_1) {
  double dt2_ = delta_t_ * delta_t_;
  double dt3_ = dt2_ * delta_t_;
  xk_1 = xk;
  // a = a0 + j * t;
  xk_1(2) += uk(0) / scale_factor_[3] * delta_t_ * scale_factor_[2];
  // v = v0 + a0 * t + 1 / 2 * j * t ^ 2;
  xk_1(1) += xk(2) / scale_factor_[2] * delta_t_ * scale_factor_[1] +
             uk(0) / scale_factor_[3] * dt2_ / 2 * scale_factor_[1];
  // s = s0 + v0 * t + 1 / 2 * a0 * t ^ 2 + 1 / 6 * j * t ^ 3;
  xk_1(0) += xk(1) / scale_factor_[1] * delta_t_ * scale_factor_[0] +
             xk(2) / scale_factor_[2] * dt2_ / 2 * scale_factor_[0] +
             uk(0) / scale_factor_[3] * dt3_ / 6 * scale_factor_[0];
}

void PiecewiseJerkPhrAlm::Backward(const Eigen::VectorXd& grad_xk_1,
                                   Eigen::VectorXd& grad_xk,
                                   Eigen::VectorXd& grad_uk) {
  double dt2_ = delta_t_ * delta_t_;
  double dt3_ = dt2_ * delta_t_;
  grad_uk.setZero();
  grad_xk = grad_xk_1;

  grad_uk(0) += grad_xk_1(2) / scale_factor_[3] * delta_t_ * scale_factor_[2];

  grad_xk(2) += grad_xk_1(1) / scale_factor_[2] * delta_t_ * scale_factor_[1];
  grad_uk(0) += grad_xk_1(1) / scale_factor_[3] * dt2_ / 2 * scale_factor_[1];

  grad_xk(1) += grad_xk_1(0) / scale_factor_[1] * delta_t_ * scale_factor_[0];
  grad_xk(2) += grad_xk_1(0) / scale_factor_[2] * dt2_ / 2 * scale_factor_[0];
  grad_uk(0) += grad_xk_1(0) / scale_factor_[3] * dt3_ / 6 * scale_factor_[0];
}

// mu = max[mu + phr*g(x) , 0]
void PiecewiseJerkPhrAlm::UpdateDualVarWithBoxConstraint(
    const double x, const double lower_bound, const double upper_bound,
    const int k, const int i) {
  int index = CalculateMuIndex(k, i);
  double l_mu = phr_mu_(index) + phr_rho_ * (lower_bound - x);
  phr_mu_(index) = std::fmax(0.0, l_mu);

  double up_mu = phr_mu_(index + 1) + phr_rho_ * (x - upper_bound);
  phr_mu_(index + 1) = std::fmax(0.0, up_mu);

  return;
}

// ||max[g(x), -mu / phr]||_{\infty}
void PiecewiseJerkPhrAlm::UpdateKKTError(const double x,
                                         const double lower_bound,
                                         const double upper_bound, const int k,
                                         const int i, double& kkt_error) {
  int index = CalculateMuIndex(k, i);
  double l_bound = lower_bound - x;
  l_bound = std::fabs(std::fmax(l_bound, -phr_mu_(index) / phr_rho_));
  kkt_error = std::fmax(kkt_error, l_bound);
  double u_bound = x - upper_bound;
  u_bound =
      std::fabs(std::fmax(u_bound, -phr_mu_(index + 1) / phr_rho_));
  kkt_error = std::fmax(u_bound, kkt_error);
  return;
}

void PiecewiseJerkPhrAlm::SetWarmStartX() {
  if (!warm_start_ || (warm_start_val_.size() != r_ * (num_of_knots_ - 1))) {
    init_opt_vars_.resize(r_ * (num_of_knots_ - 1));
    std::fill(init_opt_vars_.begin(), init_opt_vars_.end(), 0.0);
  } else {
    init_opt_vars_ = warm_start_val_;
  }
}

lbfgs::lbfgs_parameter_t* PiecewiseJerkPhrAlm::UpdateLbfgsParameter() {
  lbfgs::lbfgs_parameter_t* lbfgs_params =
      reinterpret_cast<lbfgs::lbfgs_parameter_t*>(
          malloc(sizeof(lbfgs::lbfgs_parameter_t)));

  lbfgs::lbfgs_load_default_parameters(lbfgs_params);
  lbfgs_params->mem_size = 8;
  lbfgs_params->past = 3;

  lbfgs_params->g_epsilon = 1e-2;  // gradient-based convergence test
  lbfgs_params->min_step = 1e-16;
  // lbfgs_params->max_step = 1e16;
  lbfgs_params->delta = 1e-3;  // delta-based convergence test 1e-4

  lbfgs_params->line_search_type = 0;
  lbfgs_params->max_linesearch = 500;
  lbfgs_params->max_iterations = 1000;
  return lbfgs_params;
}

void PiecewiseJerkPhrAlm::UpdatePhrParmeter() {
  phr_rho_ = 1;
  phr_gamma_ = 1;
  phr_beta_ = 100000.0;
  phr_xi_ = 0.1;
  phr_mu_.setZero(num_of_constriants_);
  phr_e_cons_ = 1e-2;
  phr_e_prec_ = 1e-2;
  phr_max_iterations_ = 50;
  return;
}
int PiecewiseJerkPhrAlm::CalculateMuIndex(int knots_index, int var_order) {
  /*var_order 
      0:s, 1:ds, 2:dds,
      3:ddds,  4:slack_dds, 5: slack_ddds,
  */
  return 8 * knots_index   + 2 * var_order;

}


}  // namespace planning
}  // namespace deepway