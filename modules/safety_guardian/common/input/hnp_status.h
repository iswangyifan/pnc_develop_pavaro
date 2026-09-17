/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_INPUT_HNP_STATUS_H_
#define SAFETY_GUARDIAN_COMMON_INPUT_HNP_STATUS_H_

#include "common/input/input_snapshot.h"

namespace deepway {
namespace safety_guardian {

// Mirrors deepway::safety::Safety::IsHNPStatusReady using chassis
// VehicleBodyInfo.hnp_work_status (same enum values as pnc::HNPStatus::Status).
// True means the primary function is active (CONTROL / MRM), not merely READY.
inline bool IsHnpStatusReady(const InputSnapshot& input) {
  const auto& body = input.chassis_snapshot.vehicle_body_info();
  if (!body.has_hnp_work_status()) {
    return false;
  }
  const int status = body.hnp_work_status();
  if (status == 0 ||  // HNP_OFF
      status == 1 ||  // HNP_REJECT
      status == 2 ||  // HNP_READY
      status == 7) {  // HNP_FAILURE
    return false;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_INPUT_HNP_STATUS_H_
