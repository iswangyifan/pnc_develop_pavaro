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
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::REJECT) {
    proto_ptr->set_state(PlatoonState::REJECT);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::READY) {
    proto_ptr->set_state(PlatoonState::READY);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_INVITATION) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_INVITATION);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMMAND) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_COMMAND);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMPLETE) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_COMPLETE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_PLATOONING) {
    proto_ptr->set_state(PlatoonState::LEADER_PLATOONING);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_FAILURE) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_FAILURE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_MANOEUVRE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_OPERATION) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_OPERATION);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_FAILURE) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_FAILURE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_OPERATION) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_OPERATION);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_MANOEUVRE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_PLATOONING) {
    proto_ptr->set_state(PlatoonState::FOLLOW_PLATOONING);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_FAILURE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_FAILURE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_MANOEUVRE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_OPERATION) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_OPERATION);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_FAILURE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_FAILURE);
  } else if (msg_ptr->psm_state == platoon_control_msgs::msg::PsmState::FAILURE) {
    proto_ptr->set_state(PlatoonState::FAILURE);
  }
}

} // namespace pnc
} // namespace deepway