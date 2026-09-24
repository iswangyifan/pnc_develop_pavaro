/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_
#define SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_

#include <memory>

#include "perception_em_msgs/proto/PredictionObstacles.pb.h"

#include "virtual_scene/virtual_scene_engine.h"

namespace deepway {
namespace safety_guardian {

void FillVirtualPredictionMsg(
    const VirtualSceneTick& tick, uint32_t sequence_num,
    perception_em_msgs::msg::PredictionObstacles* msg);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_
