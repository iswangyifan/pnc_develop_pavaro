/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#pragma once

#include "common/interface/ros/conversion.h"
#include "common/reference_line.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"

// safety
#include "safety_msgs/proto/SafetyOutput.pb.h"
#include "safety_output.pb.h"
#include "empnc_obstacles.pb.h"
#include "perception_em_msgs/proto/EmObstacles.pb.h"

#include "common/logger.h"
#include "common/nn_lanes.h"
#include "perception_nn_msgs/proto/LaneLines.pb.h"
namespace deepway {
namespace pnc {

void ReferenceLinesConversion(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg,
    safety::ReferenceLines* const reference_lines_ptr);

void SafetyOutputConversion(
    const pnc::SafetyOutput& proto,
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);

void SafetyRelatedObstaclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::EmObstacles>& msg_ptr,
    EmpncObstacles* const proto_ptr);

void NnLanesConversion(
    const std::shared_ptr<perception_nn_msgs::msg::LaneLines>& msg_ptr,
    safety::NnLanes* const lanes_ptr);
}  // namespace pnc
}  // namespace deepway