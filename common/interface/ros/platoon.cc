/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"
namespace deepway {
namespace pnc {


// void LeadVehicleConversion(
//     const perception_em_msgs::msg::PredictionLeadVehicle::SharedPtr msg_ptr,
//     LeadVehicle* const proto_ptr);

// void FollowVehiclesConversion(
//     FollowVehicle* const proto_ptr);

void PlatoonStateConversion(
    const platoon_control_msgs::msg::PsmState::SharedPtr msg_ptr,
    PlatoonState* proto_ptr) {
  // header
  HeaderConversion(msg_ptr->common_header, proto_ptr->mutable_header());
  if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::OFF) {
    proto_ptr->set_state(PlatoonState::OFF);
  }
}

} // namespace pnc
} // namespace deepway