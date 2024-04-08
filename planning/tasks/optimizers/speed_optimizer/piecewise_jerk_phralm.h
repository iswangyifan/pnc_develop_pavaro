/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIER_PIECEWISE_JERK_PHRALM_H_
#define PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIER_PIECEWISE_JERK_PHRALM_H_

#include <Eigen/Core>
#include <Eigen/Eigen>

#include "common/math/lbfgs_raw.hpp"
// #include "planning/tasks/optimizers/speed_optimizer/lbfgs.hpp"
#include "planning_task_config.pb.h"
#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

namespace deepway {
namespace planning {
class PiecewiseJerkPhrAlm : public PiecewiseJerkSpeedOptimizer {
 public:
  PiecewiseJerkPhrAlm(const int num_of_knots, const double delta_t,
                      const std::array<double, 3>& s_init, bool warm_start);

  ~PiecewiseJerkPhrAlm() = default;


  bool Optimize(std::vector<double>* s, std::vector<double>* ds,
                std::vector<double>* dds) override;
  
 private:

  int solverPHR(double* u);
  static double PHRObjeciveFunction(void* ptr, const double* x, double* grad,
                                    const int n);

  inline void forward(const Eigen::VectorXd& xk, const Eigen::VectorXd& uk,
                      Eigen::VectorXd& xk_1);

  inline void backward(const Eigen::VectorXd& xk, const Eigen::VectorXd& uk,
                       const Eigen::VectorXd& grad_xk_1,
                       Eigen::VectorXd& grad_xk, Eigen::VectorXd& grad_uk);

  double CostGradOfStateVariables(const int k, const Eigen::VectorXd& x,
                                  Eigen::VectorXd& grad_x);

  double CostGradOfControlVariables(const int k, const Eigen::VectorXd& u,
                                    Eigen::VectorXd& grad_u);

  double PhrAlmBoxConstriant(const double x, const double lower_bound,
                             const double upper_bound, double& grad,
                             const int k, const int i);

  void updateDualVarWithBoxConstraint(const double x, const double upper_bound,
                              const double lower_bound, const int k,
                              const int i);
  void updateKKTError(const double x, const double lower_bound,
                      const double upper_bound, const int k, const int i,
                      double& kkt_error);

  lbfgs::lbfgs_parameter_t* updateLbfgsParameter();

  void updatePhrParmeter();
  int CalculateMuIndex(int knots_index, int var_order);
  void SetWarmStartX();

 private:
  lbfgs::lbfgs_parameter_t* lbfgs_params_ = nullptr;
  int n_;                // Number of state variables
  int r_;                // Number of control variables
  int m_;                // Number of output variables
  int num_of_constriants_; // 
  bool warm_start_;

  // phralm parameter 
  double phr_rho_;
  double phr_gamma_;
  double phr_beta_;
  double phr_xi_;
  double phr_alpha_;
  double phr_delta_;
  double phr_max_iterations_;
  int phr_max_iter_;
  Eigen::VectorXd phr_mu_;  // X_0, U_0, X_1, U_1,.....
  double phr_e_cons_ = 1e-4;
  double phr_e_prec_ = 1e-4;
  
  // 
  Eigen::VectorXd init_state_;
  std::vector<double> init_opt_vars_;
  std::vector<Eigen::VectorXd> predictState_;

};
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TASK_OPTIMIZERS_SPEED_OPTIMIER_PIECEWISE_JERK_PHRALM_H_