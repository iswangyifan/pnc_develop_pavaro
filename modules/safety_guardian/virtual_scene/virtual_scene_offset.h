/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_OFFSET_H_
#define SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_OFFSET_H_

#include <unordered_map>

#include "common/config/safety_guardian_config.h"
#include "prediction_obstacle.pb.h"
#include "virtual_scene/virtual_scene_engine.h"

namespace deepway {
namespace safety_guardian {

// Copies prediction obstacles whose vehicle-frame position is inside the
// configured ROI, then shifts only vehicle-frame y. Input prediction is
// already in the vehicle frame (same as spawned virtual objects). Original
// obstacles are not modified. Destination is appended (spawned virtual
// objects can coexist).
void AppendLateralOffsetObstacles(
    const VirtualSceneRuntimeConfig& config, const VirtualSceneEgoInput& ego,
    const pnc::PredictionObstacles& input, pnc::PredictionObstacles* dest,
    std::unordered_map<uint32_t, double>* measurement_times = nullptr);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_OFFSET_H_
