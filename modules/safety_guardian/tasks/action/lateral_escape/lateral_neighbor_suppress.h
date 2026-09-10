/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_NEIGHBOR_SUPPRESS_H_
#define SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_NEIGHBOR_SUPPRESS_H_

#include <cstdint>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/frame/frame.h"

namespace deepway {
namespace safety_guardian {

// eAES-style adjacent-lane OD / OCC occupancy used by SearchSpace to close
// left/right escape axes. Does not write RiskLedger evidence (no HMI noise).
struct LateralNeighborSuppressResult {
  bool forbid_left = false;
  bool forbid_right = false;
  uint32_t obj_hit_id = 0;
  std::string occ_hit_id;
};

// Primary COLLISION / OCC target id to exclude (escape subject, not neighbor).
std::string FindPrimaryNeighborExcludeTargetId(const RiskLedger& ledger);

// Mirror eAES CheckNeighbor_obj / CheckNeighbor_occ against processed OD+OCC.
bool EvaluateLateralNeighborSuppress(
    const Frame& frame, const LateralNeighborSuppressConfig& config,
    double ego_half_width_m, double ego_speed_mps,
    const std::string& exclude_target_id,
    LateralNeighborSuppressResult* result);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_ACTION_LATERAL_ESCAPE_LATERAL_NEIGHBOR_SUPPRESS_H_
