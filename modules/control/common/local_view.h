/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_COMMON_LOCAL_VIEW_H_
#define CONTROL_COMMON_LOCAL_VIEW_H_

#include <memory>

#include "chassis.pb.h"
#include "localization.pb.h"
#include "planning.pb.h"
#include "trailer_detection.pb.h"
#include "hnp_status.pb.h"
// zjc@20260814: Add safety control topic
#include "safety_output.pb.h"
// zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
#include "safety_guardian_msgs/proto/SafetyGuardian.pb.h"

namespace deepway {
namespace control {

struct LocalView {
  std::shared_ptr<pnc::ChassisInfo> chassis_info;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<planning::ADCTrajectory> trajectory;
  std::shared_ptr<pnc::TrailerDetection> trailer_detection;
  std::shared_ptr<pnc::HNPStatus> hnp_status;
  // zjc@20260814: Add safety control topic
  std::shared_ptr<pnc::SafetyOutput> safety_control;
  // zjc@20261014 Receive safety_guardian signal in Controller to replace safety_control
  std::shared_ptr<safety_guardian_msgs::msg::SafetyGuardian> safety_guardian;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_LOCAL_VIEW_H_