/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_
#define SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>

#include "perception_em_msgs/proto/PredictionObstacles.pb.h"

#include "virtual_scene/virtual_scene_engine.h"

namespace deepway {
namespace safety_guardian {

// Obstacles received on /pnc/safety/virtual_scene/prediction get this id
// offset so they never collide with ones made here (99990 shifted lead,
// 99991+ scene, 800000+ lateral-offset copies) or with perception ids.
constexpr int32_t kSubscribedVirtualIdBase = 1000000;

// module_name tags the publisher so a node can drop its own messages.
void FillVirtualPredictionMsg(
    const VirtualSceneTick& tick, uint32_t sequence_num,
    perception_em_msgs::msg::PredictionObstacles* msg,
    const std::string& module_name = "virtual_scene");

// Append obstacles from the subscribed virtual-scene topic to dest: id +
// kSubscribedVirtualIdBase, measurement time from the message header. Skips
// the view-only shifted lead (kDebugLeadObstacleId) and ids that would
// overflow. Returns the number appended.
int AppendSubscribedVirtualObstacles(
    const pnc::PredictionObstacles& input, pnc::PredictionObstacles* dest,
    std::unordered_map<uint32_t, double>* measurement_times);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_PUBLISH_H_
