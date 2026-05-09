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

namespace deepway {
namespace pnc {

void ReferenceLinesConversion(
    const std::shared_ptr<planning_msgs::msg::ReferenceLines>& msg,
    safety::ReferenceLines* const reference_lines_ptr);

void SafetyOutputConversion(
    const pnc::SafetyOutput& proto,
    const std::shared_ptr<safety_msgs::msg::SafetyOutput>& msg);

}  // namespace pnc
}  // namespace deepway