/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/third_party/hpipm_cpp/interface/ocp_qp_ipm_solver.h"

#include <algorithm>
#include <cstdlib>

#include "common/logger/logger.h"

extern "C" {
#include "hpipm_d_ocp_qp_ipm.h"
}

namespace deepway {
namespace pnc {
namespace hpipm {

std::string to_string(const HpipmStatus& hpipm_status) {
  switch (hpipm_status) {
    case HpipmStatus::Success:
      return "HpipmStatus::Success"; 
    case HpipmStatus::MaxIterReached:
      return "HpipmStatus::MaxIterReached"; 
    case HpipmStatus::MinStepLengthReached:
      return "HpipmStatus::MinStepLengthReached"; 
    case HpipmStatus::NaNDetected:
      return "HpipmStatus::NaNDetected"; 
    default:
      return "HpipmStatus::UnKnownFailure"; 
  }
}

std::ostream& operator<<(std::ostream& os, const HpipmStatus& hpipm_status) {
  os << to_string(hpipm_status);
  return os;
}

OcpQpIpmSolver::OcpQpIpmSolver() 
  : solver_settings_(),
    solver_statistics_(),
    dim_() {}

OcpQpIpmSolver::~OcpQpIpmSolver() {} 

void OcpQpIpmSolver::set_solver_settings(
    const OcpQpIpmSolverSettings& solver_settings) {
  solver_settings_ = solver_settings;
}

bool OcpQpIpmSolver::resize(const std::vector<OcpQp>& ocp_qp) {
  if (!dim_.resize(ocp_qp)) {
    return false;
  }

  // resize ptr vecotrs
  A_ptr_.resize(dim_.N);
  B_ptr_.resize(dim_.N);
  b_ptr_.resize(dim_.N);
  Q_ptr_.resize(dim_.N + 1);
  S_ptr_.resize(dim_.N + 1);
  R_ptr_.resize(dim_.N + 1);
  q_ptr_.resize(dim_.N + 1);
  r_ptr_.resize(dim_.N + 1);
  idxbx_ptr_.resize(dim_.N + 1);
  lbx_ptr_.resize(dim_.N + 1);
  ubx_ptr_.resize(dim_.N + 1);
  lbx_mask_ptr_.resize(dim_.N + 1);
  ubx_mask_ptr_.resize(dim_.N + 1);
  idxbu_ptr_.resize(dim_.N + 1);
  lbu_ptr_.resize(dim_.N + 1);
  ubu_ptr_.resize(dim_.N + 1);
  lbu_mask_ptr_.resize(dim_.N + 1);
  ubu_mask_ptr_.resize(dim_.N + 1);
  C_ptr_.resize(dim_.N + 1);
  D_ptr_.resize(dim_.N + 1);
  lg_ptr_.resize(dim_.N + 1);
  ug_ptr_.resize(dim_.N + 1);
  lg_mask_ptr_.resize(dim_.N + 1);
  ug_mask_ptr_.resize(dim_.N + 1);
  Zl_ptr_.resize(dim_.N + 1);
  Zu_ptr_.resize(dim_.N + 1);
  zl_ptr_.resize(dim_.N + 1);
  zu_ptr_.resize(dim_.N + 1);
  idxs_ptr_.resize(dim_.N + 1);
  lls_ptr_.resize(dim_.N + 1);
  lus_ptr_.resize(dim_.N + 1);
  return true;
}

HpipmStatus OcpQpIpmSolver::solve(
    std::vector<OcpQp>& ocp_qp,
    std::vector<OcpQpSolution>& solution) {

  if (!resize(ocp_qp)) {
    AERROR << "Ocp qp dim error.";
    return HpipmStatus::UnKnownFailure;
  }
  // set QP data
  for (int i = 0; i < dim_.N; ++i) {
    A_ptr_[i] = ocp_qp[i].A.data();
    B_ptr_[i] = ocp_qp[i].B.data();
    b_ptr_[i] = ocp_qp[i].b.data();
  }

  for (int i = 0; i < dim_.N; ++i) {
    Q_ptr_[i] = ocp_qp[i].Q.data();
    S_ptr_[i] = ocp_qp[i].S.data();
    R_ptr_[i] = ocp_qp[i].R.data();
    q_ptr_[i] = ocp_qp[i].q.data();
    r_ptr_[i] = ocp_qp[i].r.data();
    r_ptr_[i] = ocp_qp[i].r.data();
  }
  Q_ptr_[dim_.N] = ocp_qp[dim_.N].Q.data();
  q_ptr_[dim_.N] = ocp_qp[dim_.N].q.data();

  for (int i = 0; i <= dim_.N; ++i) {
    idxbx_ptr_[i] = ocp_qp[i].idxbx.data();
    lbx_ptr_[i] = ocp_qp[i].lbx.data();
    ubx_ptr_[i] = ocp_qp[i].ubx.data();
  }

  for (int i = 0; i < dim_.N; ++i) {
    idxbu_ptr_[i] = ocp_qp[i].idxbu.data();
    lbu_ptr_[i] = ocp_qp[i].lbu.data();
    ubu_ptr_[i] = ocp_qp[i].ubu.data();
  }

  for (int i = 0; i < dim_.N; ++i) {
    C_ptr_[i] = ocp_qp[i].C.data();
    D_ptr_[i] = ocp_qp[i].D.data();
    lg_ptr_[i] = ocp_qp[i].lg.data();
    ug_ptr_[i] = ocp_qp[i].ug.data();
  }
  C_ptr_[dim_.N] = ocp_qp[dim_.N].C.data();
  lg_ptr_[dim_.N] = ocp_qp[dim_.N].lg.data();
  ug_ptr_[dim_.N] = ocp_qp[dim_.N].ug.data();

  for (int i = 0; i <= dim_.N; ++i) {
    Zl_ptr_[i] = ocp_qp[i].Zl.data();
    Zu_ptr_[i] = ocp_qp[i].Zu.data();
    zl_ptr_[i] = ocp_qp[i].zl.data();
    zu_ptr_[i] = ocp_qp[i].zu.data();
  }
  for (int i = 0; i <= dim_.N; ++i) {
    idxs_ptr_[i] = ocp_qp[i].idxs.data();
    lls_ptr_[i] = ocp_qp[i].lls.data();
    lus_ptr_[i] = ocp_qp[i].lus.data();
  }

/************************************************
* ocp qp dim
************************************************/
  int N = dim_.N;
	int dim_size = static_cast<int>(d_ocp_qp_dim_memsize(N));
	void *dim_mem = malloc(dim_size);

	struct d_ocp_qp_dim dim;
	d_ocp_qp_dim_create(N, &dim, dim_mem);

  d_ocp_qp_dim_set_all(dim_.nx.data(), dim_.nu.data(), 
                       dim_.nbx.data(), dim_.nbu.data(), dim_.ng.data(), 
                       dim_.nsbx.data(), dim_.nsbu.data(), dim_.nsg.data(), 
                       &dim);

/************************************************
* ocp qp
************************************************/

	int qp_size = static_cast<int>(d_ocp_qp_memsize(&dim));
	void *qp_mem = malloc(qp_size);

	struct d_ocp_qp qp;
	d_ocp_qp_create(&dim, &qp, qp_mem);

	d_ocp_qp_set_all(A_ptr_.data(), B_ptr_.data(), b_ptr_.data(), 
                   Q_ptr_.data(), S_ptr_.data(), R_ptr_.data(), q_ptr_.data(), r_ptr_.data(), 
                   idxbx_ptr_.data(), lbx_ptr_.data(), ubx_ptr_.data(),
                   idxbu_ptr_.data(), lbu_ptr_.data(), ubu_ptr_.data(),
                   C_ptr_.data(), D_ptr_.data(), lg_ptr_.data(), ug_ptr_.data(), 
                   Zl_ptr_.data(), Zu_ptr_.data(), zl_ptr_.data(), zu_ptr_.data(), 
                   idxs_ptr_.data(), lls_ptr_.data(), lus_ptr_.data(), &qp);

/************************************************
* ocp qp sol
************************************************/

	int qp_sol_size = static_cast<int>(d_ocp_qp_sol_memsize(&dim));
	void *qp_sol_mem = malloc(qp_sol_size);

	struct d_ocp_qp_sol qp_sol;
	d_ocp_qp_sol_create(&dim, &qp_sol, qp_sol_mem);

/************************************************
* ipm arg
************************************************/

	int ipm_arg_size = static_cast<int>(d_ocp_qp_ipm_arg_memsize(&dim));
	void *ipm_arg_mem = malloc(ipm_arg_size);

	struct d_ocp_qp_ipm_arg arg;
	d_ocp_qp_ipm_arg_create(&dim, &arg, ipm_arg_mem);

  auto convertHpipmMode = [](const HpipmMode mode) {
    switch (mode) {
    case HpipmMode::SpeedAbs:
      return hpipm_mode::SPEED_ABS;
      break;
    case HpipmMode::Speed:
      return hpipm_mode::SPEED;
    case HpipmMode::Balance:
      return hpipm_mode::BALANCE;
    case HpipmMode::Robust:
      return hpipm_mode::ROBUST;
    default:
      return hpipm_mode::SPEED;
      break;
    }
  };
  auto hpipm_mode = convertHpipmMode(solver_settings_.mode);

 	d_ocp_qp_ipm_arg_set_default(hpipm_mode, &arg);

	d_ocp_qp_ipm_arg_set_mu0(&solver_settings_.mu0, &arg);
	d_ocp_qp_ipm_arg_set_iter_max(&solver_settings_.iter_max, &arg);
	d_ocp_qp_ipm_arg_set_alpha_min(&solver_settings_.alpha_min, &arg);
	d_ocp_qp_ipm_arg_set_mu0(&solver_settings_.mu0, &arg);
	d_ocp_qp_ipm_arg_set_tol_stat(&solver_settings_.tol_stat, &arg);
	d_ocp_qp_ipm_arg_set_tol_eq(&solver_settings_.tol_eq, &arg);
	d_ocp_qp_ipm_arg_set_tol_ineq(&solver_settings_.tol_ineq, &arg);
	d_ocp_qp_ipm_arg_set_tol_comp(&solver_settings_.tol_comp, &arg);
	d_ocp_qp_ipm_arg_set_reg_prim(&solver_settings_.reg_prim, &arg);
	d_ocp_qp_ipm_arg_set_warm_start(&solver_settings_.warm_start, &arg);
	d_ocp_qp_ipm_arg_set_pred_corr(&solver_settings_.pred_corr, &arg);
	d_ocp_qp_ipm_arg_set_ric_alg(&solver_settings_.ric_alg, &arg);
  d_ocp_qp_ipm_arg_set_split_step(&solver_settings_.split_step, &arg);

/************************************************
* ipm workspace
************************************************/

	int ipm_size = static_cast<int>(d_ocp_qp_ipm_ws_memsize(&dim, &arg));
	void *ipm_mem = malloc(ipm_size);

	struct d_ocp_qp_ipm_ws workspace;
	d_ocp_qp_ipm_ws_create(&dim, &arg, &workspace, ipm_mem);

/************************************************
* ipm solver
************************************************/
  if (solver_settings_.warm_start) {
    for (int i = 0; i < dim_.N; ++i) {
      d_ocp_qp_sol_set_x(i, solution[i].x.data(), &qp_sol);
      d_ocp_qp_sol_set_u(i, solution[i].u.data(), &qp_sol);
    }
    d_ocp_qp_sol_set_x(dim_.N, solution[dim_.N].x.data(), &qp_sol);
  }

	d_ocp_qp_ipm_solve(&qp, &qp_sol, &arg, &workspace);

  for (int i = 0; i < dim_.N; ++i) {
    d_ocp_qp_sol_get_x(i, &qp_sol, solution[i].x.data());
    d_ocp_qp_sol_get_u(i, &qp_sol, solution[i].u.data());
  }
  d_ocp_qp_sol_get_x(dim_.N, &qp_sol, solution[dim_.N].x.data());
  
  int hpipm_status;
	d_ocp_qp_ipm_get_status(&workspace, &hpipm_status);

  // get solver statistics
  d_ocp_qp_ipm_get_iter(&workspace, &solver_statistics_.iter);
  d_ocp_qp_ipm_get_max_res_stat(&workspace, &solver_statistics_.max_res_stat);
  d_ocp_qp_ipm_get_max_res_eq(&workspace, &solver_statistics_.max_res_eq);
  d_ocp_qp_ipm_get_max_res_ineq(&workspace, &solver_statistics_.max_res_ineq);
  d_ocp_qp_ipm_get_max_res_comp(&workspace, &solver_statistics_.max_res_comp);

  const int stat_m = 18;
  solver_statistics_.clear();
  solver_statistics_.reserve(solver_statistics_.iter + 2);
  for (int i = 0; i <= solver_statistics_.iter + 1; ++i) {
    solver_statistics_.alpha_aff.push_back(workspace.stat[stat_m * i + 0]);
    solver_statistics_.mu_aff.push_back(workspace.stat[stat_m * i + 1]);
    solver_statistics_.sigma.push_back(workspace.stat[stat_m * i + 2]);
    solver_statistics_.alpha_prim.push_back(workspace.stat[stat_m * i + 3]);
    solver_statistics_.alpha_dual.push_back(workspace.stat[stat_m * i + 4]);
    solver_statistics_.mu.push_back(workspace.stat[stat_m * i + 5]);
    solver_statistics_.res_stat.push_back(workspace.stat[stat_m * i + 6]);
    solver_statistics_.res_eq.push_back(workspace.stat[stat_m * i + 7]);
    solver_statistics_.res_ineq.push_back(workspace.stat[stat_m * i + 8]);
    solver_statistics_.res_comp.push_back(workspace.stat[stat_m * i + 9]);
    solver_statistics_.obj.push_back(workspace.stat[stat_m * i + 10]);
    solver_statistics_.lq_fact.push_back(workspace.stat[stat_m * i + 11]);
    solver_statistics_.itref_pred.push_back(workspace.stat[stat_m * i + 12]);
    solver_statistics_.itref_corr.push_back(workspace.stat[stat_m * i + 13]);
    solver_statistics_.lin_res_stat.push_back(workspace.stat[stat_m * i + 14]);
    solver_statistics_.lin_res_eq.push_back(workspace.stat[stat_m * i + 15]);
    solver_statistics_.lin_res_ineq.push_back(workspace.stat[stat_m * i + 16]);
    solver_statistics_.lin_res_comp.push_back(workspace.stat[stat_m * i + 17]);
  }
  if (!solver_statistics_.obj.empty()) {
    solver_statistics_.obj_val = solver_statistics_.obj[solver_statistics_.iter];
  }

  free(dim_mem);
  free(qp_mem);
	free(qp_sol_mem);
	free(ipm_arg_mem);
	free(ipm_mem);
  
  if (0 <= hpipm_status && hpipm_status <= 3) {
    return static_cast<HpipmStatus>(hpipm_status);
  } else {
    return HpipmStatus::UnKnownFailure;
  }
}

const OcpQpIpmSolverSettings& OcpQpIpmSolver::solver_settings() const {
  return solver_settings_;
}

const OcpQpIpmSolverStatistics& OcpQpIpmSolver::solver_statistics() const {
  return solver_statistics_;
}

} // namespace hpipm
} // namespace pnc
} // namespace deepway