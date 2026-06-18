/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "lead_vehicle.pb.h"
#include <cmath>

#include "common/logger/logger.h"
namespace deepway {
namespace pnc {

void LeadVehiclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicles>& msg_ptr,
    LeadVehicles* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());

  proto_ptr->mutable_localization_pose()->set_x(msg_ptr->local_localize_state().x());
  proto_ptr->mutable_localization_pose()->set_y(msg_ptr->local_localize_state().y());
  proto_ptr->mutable_localization_pose()->set_theta(msg_ptr->local_localize_state().theta());
  
  proto_ptr->clear_lead_vehicles();
  for (const auto& lv : msg_ptr->prediction_lead_vehicle()) {
    auto itr = proto_ptr->add_lead_vehicles();
    LeadVehicleConversion(lv, itr);
  }
  HmiVehicleConfigConversion(msg_ptr->pred_hmi_veh_conf(), proto_ptr->mutable_vehicle_config());
}

void LeadVehicleConversion(
    const perception_em_msgs::msg::PredictionLeadVehicle& msg,
    LeadVehicle* const proto_ptr) {
  
  proto_ptr->set_id(msg.id());
  proto_ptr->set_perception_id(msg.prediction_obstacle().perception_obstacle().id());

  proto_ptr->mutable_global_localize_state()->set_x(msg.global_localize_state().x());
  proto_ptr->mutable_global_localize_state()->set_y(msg.global_localize_state().y());
  proto_ptr->mutable_global_localize_state()->set_theta(msg.global_localize_state().theta());
  proto_ptr->mutable_global_localize_state()->set_localize_state(msg.global_localize_state().localize_state());

  proto_ptr->mutable_local_localize()->set_x(msg.local_localize_state().x());
  proto_ptr->mutable_local_localize()->set_y(msg.local_localize_state().y());
  proto_ptr->mutable_local_localize()->set_theta(msg.local_localize_state().theta());
  proto_ptr->mutable_local_localize()->set_localize_state(msg.local_localize_state().localize_state());

  proto_ptr->mutable_position()->set_x(msg.prediction_obstacle().perception_obstacle().position().x());
  proto_ptr->mutable_position()->set_y(msg.prediction_obstacle().perception_obstacle().position().y());
  proto_ptr->mutable_position()->set_theta(msg.prediction_obstacle().perception_obstacle().theta());

  ControlConversion(msg.control_command(), proto_ptr->mutable_control_command());

  BrakeInfoConversion(msg.chassis_info(), proto_ptr->mutable_brake_info());
  ThrottleInfoConversion(msg.chassis_info(), proto_ptr->mutable_throttle_info());
  SteerInfoConversion(msg.chassis_info(), proto_ptr->mutable_steer_info());
  VehicleSpeedInfoConversion(msg.chassis_info(), proto_ptr->mutable_vehicle_speed_info());
  VehicleBodyInfoConversion(msg.veh_body_info(), proto_ptr->mutable_vehicle_body_info());
  
  proto_ptr->set_width(msg.prediction_obstacle().perception_obstacle().width());
  proto_ptr->set_length(msg.prediction_obstacle().perception_obstacle().length());

  double speed = std::hypot(msg.prediction_obstacle().perception_obstacle().velocity().x(), 
                            msg.prediction_obstacle().perception_obstacle().velocity().y());
  double acceleration = msg.prediction_obstacle().perception_obstacle().v2v_chassis_acceleration();
  proto_ptr->set_id(msg.id());
  proto_ptr->set_speed(speed);
  proto_ptr->set_accelerate(acceleration);

  proto_ptr->clear_prediction_trajectory();
  
  int i = 0;
  for (const auto& traj : msg.prediction_obstacle().prediction_trajectory()) {
    proto_ptr->set_maneuver_type(traj.maneuver_type());
    for (const auto& pt : traj.trajectory()) {
      auto proto_obj = proto_ptr->add_prediction_trajectory();
      TrajectoryPointConversion(pt, proto_obj);

      if (i == 0) {
        proto_ptr->mutable_global_localize_state()->set_x(pt.path_point().x());
        proto_ptr->mutable_global_localize_state()->set_y(pt.path_point().y());
        proto_ptr->mutable_global_localize_state()->set_theta(pt.path_point().theta());
      }
      ++i;
    }
  }
  HmiVehicleConfigConversion(msg.pred_v2v_hmi_veh_conf(), proto_ptr->mutable_vehicle_config());
  proto_ptr->set_message_source(msg.prediction_obstacle().perception_obstacle().message_source());
  proto_ptr->set_tralier_valid(msg.tralier_valid());
  proto_ptr->set_tralier_angle(msg.tralier_angle());
}


void HmiVehicleConfigConversion(
    const hmi_msgs::msg::HmiVehicleConfig& msg_ptr,
    HmiVehicleConfig* const proto_ptr) {
  proto_ptr->set_towing(msg_ptr.towing());
  proto_ptr->set_weight(msg_ptr.weight());
  proto_ptr->set_vehicle_id(msg_ptr.vehicle_id());
}

// void FollowVehiclesConversion(
//     FollowVehicle* const proto_ptr);

void PlatoonStateConversion(
    const std::shared_ptr<platoon_control_msgs::msg::PlatoonState>& msg_ptr,
    PlatoonState* const proto_ptr) {
  // header
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::OFF) {
    proto_ptr->set_state(PlatoonState::OFF);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::REJECT) {
    proto_ptr->set_state(PlatoonState::REJECT);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::READY) {
    proto_ptr->set_state(PlatoonState::READY);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_INVITATION) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_INVITATION);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMMAND) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_COMMAND);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMPLETE) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_COMPLETE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_PLATOONING) {
    proto_ptr->set_state(PlatoonState::LEADER_PLATOONING);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_JOIN_FAILURE) {
    proto_ptr->set_state(PlatoonState::LEADER_JOIN_FAILURE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_MANOEUVRE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_OPERATION) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_OPERATION);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_FAILURE) {
    proto_ptr->set_state(PlatoonState::LEADER_LEAVE_FAILURE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_OPERATION) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_OPERATION);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_MANOEUVRE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_PLATOONING) {
    proto_ptr->set_state(PlatoonState::FOLLOW_PLATOONING);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_FAILURE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_JOIN_FAILURE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_MANOEUVRE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_MANOEUVRE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_OPERATION) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_OPERATION);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_FAILURE) {
    proto_ptr->set_state(PlatoonState::FOLLOW_LEAVE_FAILURE);
  } else if (msg_ptr->self_state().psm_state() == platoon_control_msgs::msg::PsmState::FAILURE) {
    proto_ptr->set_state(PlatoonState::FAILURE);
  }

  proto_ptr->set_vehicle_pos(msg_ptr->self_state().vehicle_pos());
  proto_ptr->set_vehicle_id(msg_ptr->self_state().vehicle_id());
  proto_ptr->set_target_speed(msg_ptr->target_speed());
  proto_ptr->set_time_headway(msg_ptr->target_time_headway());

  proto_ptr->set_vehicle_weight(msg_ptr->self_state().vehicle_weight() * 1000.0); // convert ton to kg
  proto_ptr->set_vehicle_length(msg_ptr->self_state().vehicle_length());

  if (msg_ptr->platoon_toll_station_control_req() ==
      platoon_control_msgs::msg::PlatoonState::TOLL_STATION_NULL) {
    proto_ptr->set_toll_gate_control_req(
        pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  } else if (msg_ptr->platoon_toll_station_control_req() ==
             platoon_control_msgs::msg::PlatoonState::TOLL_STATION_STOP) {
    proto_ptr->set_toll_gate_control_req(
        pnc::PlatoonState::TOLL_GATE_CONTROL_STOP);
  } else if (msg_ptr->platoon_toll_station_control_req() ==
             platoon_control_msgs::msg::PlatoonState::TOLL_STATION_CREEP) {
    proto_ptr->set_toll_gate_control_req(
        pnc::PlatoonState::TOLL_GATE_CONTROL_CREEP);
  } else {
    proto_ptr->set_toll_gate_control_req(
        pnc::PlatoonState::TOLL_GATE_CONTROL_NONE);
  }

  if (msg_ptr->platoon_toll_station_mode_set() ==
      platoon_control_msgs::msg::PlatoonState::MODE_NULL) {
    proto_ptr->set_platoon_toll_station_mode_set(pnc::PlatoonState::MODE_NULL);
  } else if (msg_ptr->platoon_toll_station_mode_set() ==
             platoon_control_msgs::msg::PlatoonState::MODE_MANUAL) {
    proto_ptr->set_platoon_toll_station_mode_set(
        pnc::PlatoonState::MODE_MANUAL);
  } else if (msg_ptr->platoon_toll_station_mode_set() ==
             platoon_control_msgs::msg::PlatoonState::MODE_CARD) {
    proto_ptr->set_platoon_toll_station_mode_set(pnc::PlatoonState::MODE_CARD);
  } else if (msg_ptr->platoon_toll_station_mode_set() ==
             platoon_control_msgs::msg::PlatoonState::MODE_ETC) {
    proto_ptr->set_platoon_toll_station_mode_set(pnc::PlatoonState::MODE_ETC);
  } else if (msg_ptr->platoon_toll_station_mode_set() ==
             platoon_control_msgs::msg::PlatoonState::MODE_NO) {
    proto_ptr->set_platoon_toll_station_mode_set(pnc::PlatoonState::MODE_NO);
  } else if (msg_ptr->platoon_toll_station_mode_set() ==
             platoon_control_msgs::msg::PlatoonState::MODE_UNKNOWN) {
    proto_ptr->set_platoon_toll_station_mode_set(
        pnc::PlatoonState::MODE_UNKNOWN);
  } else {
    proto_ptr->set_platoon_toll_station_mode_set(pnc::PlatoonState::MODE_NULL);
  }

  if (msg_ptr->platoon_epb_mode_req() ==
      platoon_control_msgs::msg::PlatoonState::EPB_NULL) {
    proto_ptr->set_platoon_epb_mode_req(pnc::PlatoonState::EPB_NULL);
  } else if (msg_ptr->platoon_epb_mode_req() ==
             platoon_control_msgs::msg::PlatoonState::EPB_PARKING) {
    proto_ptr->set_platoon_epb_mode_req(pnc::PlatoonState::EPB_PARKING);
  } else if (msg_ptr->platoon_epb_mode_req() ==
             platoon_control_msgs::msg::PlatoonState::EPB_RELEASE_PARKING) {
    proto_ptr->set_platoon_epb_mode_req(pnc::PlatoonState::EPB_RELEASE_PARKING);
  } else if (msg_ptr->platoon_epb_mode_req() ==
             platoon_control_msgs::msg::PlatoonState::EPB_RESERVED) {
    proto_ptr->set_platoon_epb_mode_req(pnc::PlatoonState::EPB_RESERVED);
  } else {
    proto_ptr->set_platoon_epb_mode_req(pnc::PlatoonState::EPB_NULL);
  }
}

} // namespace pnc
} // namespace deepway