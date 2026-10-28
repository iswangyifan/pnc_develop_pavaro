/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_INPUT_DEBUG_LEAD_OFFSET_H_
#define SAFETY_GUARDIAN_COMMON_INPUT_DEBUG_LEAD_OFFSET_H_

#include <cstdint>

#include "common/config/safety_guardian_config.h"
#include "common/input/input_snapshot.h"

namespace deepway {
namespace safety_guardian {

// Id of the shifted lead published on the virtual-scene topic for debugging.
constexpr uint32_t kDebugLeadObstacleId = 99990U;

// Debug only: shift the followed lead (follow_vehicle_id, else the only lead)
// backward along its own heading by debug_lead_backward_offset_m, together
// with the perception obstacle matching its perception_id. Applied to the
// per-frame input before SafetyGuardian::Process so every task and the debug
// frame see the shifted lead. Returns the shifted lead, or nullptr.
const pnc::LeadVehicle* ApplyDebugLeadBackwardOffset(
    const WorldModelConfig& config, InputSnapshot* input);

// Shifted lead as a prediction obstacle (id kDebugLeadObstacleId) for the
// published virtual-scene topic only; never fed back into the SG input.
bool BuildDebugLeadPredictionObstacle(const pnc::LeadVehicle& lead,
                                      pnc::PredictionObstacle* obstacle);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_INPUT_DEBUG_LEAD_OFFSET_H_
