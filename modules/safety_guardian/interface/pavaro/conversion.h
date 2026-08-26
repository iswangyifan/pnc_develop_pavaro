/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_INTERFACE_PAVARO_CONVERSION_H_
#define SAFETY_GUARDIAN_INTERFACE_PAVARO_CONVERSION_H_

#include <memory>

#include "control_msgs/proto/Control.pb.h"
#include "map_info_msgs/proto/MapMarkInfo.pb.h"
#include "planning_msgs/proto/Planning.pb.h"
#include "planning_msgs/proto/ReferenceLines.pb.h"
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"

#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "common/input/input_snapshot.h"
#include "common/interface/ros/conversion.h"

namespace deepway {
namespace safety_guardian {

void PlanningConversion(
    const std::shared_ptr<planning_msgs::msg::Planning>& msg,
    PlanningSnapshot* snapshot);

void ReferenceLinesConversion(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg,
    LaneSnapshot* snapshot);

void ControlConversion(const std::shared_ptr<control_msgs::msg::Control>& msg,
                       ControlSnapshot* snapshot);

void MapMarkInfoConversion(
    const std::shared_ptr<map_info_msgs::msg::MapMarkInfo>& msg,
    MapMarkSnapshot* snapshot);

bool SafetyGuardianConversion(
    const Frame& frame, const GuardianOutput& guardian_output,
    safety_guardian_msgs::msg::SafetyGuardian* msg);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_INTERFACE_PAVARO_CONVERSION_H_
