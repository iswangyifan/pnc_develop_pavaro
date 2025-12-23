/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/third_party/hpipm_cpp/interface/ocp_qp_dim.h"

#include <string>

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {
namespace hpipm {

OcpQpDim::OcpQpDim(const unsigned int N) {
  resize(N);
}

void OcpQpDim::resize(const unsigned int _N) {
  N = _N;
  nx.resize(N + 1);
  nu.resize(N + 1);
  nbx.resize(N + 1);
  nbu.resize(N + 1);
  ng.resize(N + 1);
  nsbx.resize(N + 1);
  nsbu.resize(N + 1);
  nsg.resize(N + 1);
}

bool OcpQpDim::resize(const std::vector<OcpQp>& ocp_qp) {
  if (ocp_qp.empty()) {
    AERROR << "Error! ocp_qp is empty.";
    return false;
  }

  resize(static_cast<int>(ocp_qp.size() - 1));
  for (unsigned int i = 0; i < N; ++i) {
    nx[i] = static_cast<int>(ocp_qp[i].q.size());
    nu[i] = static_cast<int>(ocp_qp[i].r.size());
    nbx[i] = static_cast<int>(ocp_qp[i].idxbx.size());
    nbu[i] = static_cast<int>(ocp_qp[i].idxbu.size());
    ng[i] = static_cast<int>(ocp_qp[i].lg.size());
    nsbx[i] = static_cast<int>(ocp_qp[i].idxs.size());
    nsbu[i] = 0;
    nsg[i] = 0;
  }
  nx[N] = static_cast<int>(ocp_qp[N].q.size());
  nu[N] = 0;
  nbx[N] = static_cast<int>(ocp_qp[N].idxbx.size());
  nbu[N] = 0;
  ng[N] = static_cast<int>(ocp_qp[N].lg.size());
  nsbx[N] = static_cast<int>(ocp_qp[N].idxs.size());
  nsbu[N] = 0;
  nsg[N] = 0;
  return CheckSize(ocp_qp);
}

bool OcpQpDim::CheckSize(const std::vector<OcpQp>& ocp_qp) const {
  // check dynamics
  for (unsigned int i = 0; i < N; ++i) {
    if (ocp_qp[i].A.rows() != nx[i + 1]) { 
      AERROR << "ocp_qp[" << i << "].A.rows() must to be " << nx[i + 1];
      return false;
    }
    if (ocp_qp[i].A.cols() != nx[i]) { 
      AERROR << "ocp_qp[" << i << "].A.cols() must to be " << nx[i];
      return false;
    }
    if (ocp_qp[i].B.rows() != nx[i + 1]) { 
      AERROR << "ocp_qp[" << i << "].B.rows() must to be " << nx[i + 1];
      return false;
    }
    if (ocp_qp[i].B.cols() != nu[i]) { 
      AERROR << "ocp_qp[" << i << "].B.cols() must to be " << nu[i];
      return false;
    }
    if (ocp_qp[i].b.size() != nx[i]) { 
      AERROR << "ocp_qp[" << i << "].b.size() must to be " << nx[i];
      return false;
    }
  }
  // check cost
  for (unsigned int i = 0; i < N; ++i) {
    if (ocp_qp[i].Q.rows() != nx[i]) {
      AERROR << "ocp_qp[" << i << "].Q.rows() must to be " << nx[i];
      return false;
    }
    if (ocp_qp[i].Q.cols() != nx[i]) {
      AERROR << "ocp_qp[" << i << "].Q.cols() must to be " << nx[i];
      return false;
    }
    if (ocp_qp[i].S.rows() != nu[i]) {
      AERROR << "ocp_qp[" << i << "].S.rows() must to be " << nu[i];
      return false;
    }
    if (ocp_qp[i].S.cols() != nx[i]) {
      AERROR << "ocp_qp[" << i << "].S.cols() must to be " << nx[i];
      return false;
    }
    if (ocp_qp[i].R.rows() != nu[i]) {
      AERROR << "ocp_qp[" << i << "].R.rows() must to be " << nu[i];
      return false;
    }
    if (ocp_qp[i].R.cols() != nu[i]) {
      AERROR << "ocp_qp[" << i << "].R.cols() must to be " << nu[i];
      return false;
    }
    if (ocp_qp[i].q.size() != nx[i]) {
      AERROR << "ocp_qp[" << i << "].q.size() must to be " << nx[i];
      return false;
    }
    if (ocp_qp[i].r.size() != nu[i]) {
      AERROR << "ocp_qp[" << i << "].r.size() must to be " << nu[i];
      return false;
    }
  }

  if (ocp_qp[N].Q.rows() != nx[N]) {
    AERROR << "ocp_qp[" << N << "].Q.rows() must to be " << nx[N];
    return false;
  }
  if (ocp_qp[N].Q.cols() != nx[N]) {
    AERROR << "ocp_qp[" << N << "].Q.cols() must to be " << nx[N];
    return false;
  }  
  if (ocp_qp[N].q.size() != nx[N]) {
    AERROR << "ocp_qp[" << N << "].q.size() must to be " << nx[N];
    return false;
  }  
  // check box constraints on x
  for (unsigned int i = 0; i <= N; ++i) {
    if (ocp_qp[i].idxbx.size() != nbx[i]) {
      AERROR << "ocp_qp[" << i << "].idxbx.size() must to be " << nbx[i];
      return false;
    }  
    if (ocp_qp[i].lbx.size() != nbx[i]) {
      AERROR << "ocp_qp[" << i << "].lbx.size() must to be " << nbx[i];
      return false;
    }  
    if (ocp_qp[i].ubx.size() != nbx[i]) {
      AERROR << "ocp_qp[" << i << "].ubx.size() must to be " << nbx[i];
      return false;
    }  
    if (ocp_qp[i].lbx_mask.size() != 0) {
      if (ocp_qp[i].lbx_mask.size() != nbx[i]) {
        AERROR << "ocp_qp[" << i << "].lbx_mask.size() must to be " << nbx[i];
        return false;
      }  
    }
    if (ocp_qp[i].ubx_mask.size() != 0) {
      if (ocp_qp[i].ubx_mask.size() != nbx[i]) {
        AERROR << "ocp_qp[" << i << "].ubx_mask.size() must to be " << nbx[i];
        return false;
      }  
    }
  }
  // check box constraints on u
  for (unsigned int i = 0; i < N; ++i) {
    if (ocp_qp[i].idxbu.size() != nbu[i]) {
      AERROR << "ocp_qp[" << i << "].idxbu.size() must to be " << nbu[i];
      return false;
    }
    if (ocp_qp[i].lbu.size() != nbu[i]) {
      AERROR << "ocp_qp[" << i << "].lbu.size() must to be " << nbu[i];
      return false;
    }
    if (ocp_qp[i].ubu.size() != nbu[i]) {
      AERROR << "ocp_qp[" << i << "].ubu.size() must to be " << nbu[i];
      return false;
    }
    if (ocp_qp[i].lbu_mask.size() != 0) {
      if (ocp_qp[i].lbu_mask.size() != nbu[i]) {
        AERROR << "ocp_qp[" << i << "].lbu.size() must to be " << nbu[i];
        return false;
      }
    }
    if (ocp_qp[i].ubu_mask.size() != 0) {
      if (ocp_qp[i].ubu_mask.size() != nbu[i]) {
        AERROR << "ocp_qp[" << i << "].ubu.size() must to be " << nbu[i];
        return false;
      }
    }
  }
  // check general constraints
  for (unsigned int i = 0; i < N; ++i) {
    if (ocp_qp[i].C.rows() != ng[i]) { 
      AERROR << "ocp_qp[" << i << "].C.rows() must to be " << ng[i];
      return false;
    }
    if (ng[i] > 0) {
      if (ocp_qp[i].C.cols() != nx[i]) {
        AERROR << "ocp_qp[" << i << "].C.cols() must to be " << nx[i];
        return false;
      }
    }
    if (ocp_qp[i].D.rows() != ng[i]) { 
      AERROR << "ocp_qp[" << i << "].D.rows() must to be " << ng[i];
      return false;
    }
    if (ng[i] > 0) {
      if (ocp_qp[i].D.cols() != nu[i]) {
        AERROR << "ocp_qp[" << i << "].D.cols() must to be " << nu[i];
        return false;
      }
    }
    if (ocp_qp[i].lg.size() != ng[i]) {
      AERROR << "ocp_qp[" << i << "].lg.size() must to be " << ng[i];
      return false;
    }
    if (ocp_qp[i].ug.size() != ng[i]) {
      AERROR << "ocp_qp[" << i << "].ug.size() must to be " << ng[i];
      return false;
    }
    if (ocp_qp[i].lg_mask.size() != 0) {
      if (ocp_qp[i].lg_mask.size() != ng[i]) {
        AERROR << "ocp_qp[" << i << "].lg_mask.size() must to be " << ng[i];
        return false;
      }
    }
    if (ocp_qp[i].ug_mask.size() != 0) {
      if (ocp_qp[i].ug_mask.size() != ng[i]) {
        AERROR << "ocp_qp[" << i << "].ug_mask.size() must to be " << ng[i];
        return false;
      }
    }
  }
  if (ocp_qp[N].C.rows() != ng[N]) { 
    AERROR << "ocp_qp[" << N << "].C.rows() must to be " << ng[N];
    return false;
  }  
  if (ng[N] > 0) {
    if (ocp_qp[N].C.cols() != nx[N]) {
      AERROR << "ocp_qp[" << N << "].C.cols() must to be " << nx[N];
      return false;
    }  
  }
  if (ocp_qp[N].lg.size() != ng[N]) {
    AERROR << "ocp_qp[" << N << "].lg.size() must to be " << ng[N];
    return false;
  }  
  if (ocp_qp[N].ug.size() != ng[N]) {
    AERROR << "ocp_qp[" << N << "].ug.size() must to be " << ng[N];
    return false;
  }  
  if (ocp_qp[N].lg_mask.size() != 0) {
    if (ocp_qp[N].lg_mask.size() != ng[N]) {
      AERROR << "ocp_qp[" << N << "].lg_mask.size() must to be " << ng[N];
      return false;
    }  
  }
  if (ocp_qp[N].ug_mask.size() != 0) {
    if (ocp_qp[N].ug_mask.size() != ng[N]) {
      AERROR << "ocp_qp[" << N << "].ug_mask.size() must to be " << ng[N];
      return false;
    }  
  }

  return true;
}

} // namespace hpipm
} // namespace pnc
} // namespace deepway