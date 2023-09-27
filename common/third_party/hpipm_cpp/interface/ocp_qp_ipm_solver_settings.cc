/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/third_party/hpipm_cpp/interface/ocp_qp_ipm_solver_settings.h"

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {
namespace hpipm {

bool OcpQpIpmSolverSettings::CheckSettings() const {
  if (!(iter_max > 0)) {
    AERROR << "OcpQpIpmSolverSettings.iter_max must be positive";
    return false;
  }  
  if (!(alpha_min > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.alpha_min must be positive";
    return false;
  }  
  if (!(alpha_min <= 1.0)) {
    AERROR << "OcpQpIpmSolverSettings.alpha_min must be less than 1.0";
    return false;
  }  
  if (!(mu0 > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.mu0 must be positive";
    return false;
  }  
  if (!(tol_stat > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.tol_stat must be positive";
    return false;
  }  
  if (!(tol_eq > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.tol_eq must be positive";
    return false;
  }  
  if (!(tol_ineq > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.tol_ineq must be positive";
    return false;
  }  
  if (!(tol_comp > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.tol_comp must be positive";
    return false;
  }  
  if (!(reg_prim > 0.0)) {
    AERROR << "OcpQpIpmSolverSettings.reg_prim must be positive";
    return false;
  }  
  return true;
}

} // namespace hpipm
} // namespace pnc
} // namespace deepway