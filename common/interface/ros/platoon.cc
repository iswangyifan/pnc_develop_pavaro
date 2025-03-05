/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"

#include <cmath>

#include "common/logger/logger.h"
namespace deepway {
namespace pnc {

void LeadVehiclesConversion(
    const perception_em_msgs::msg::PredictionLeadVehicles::SharedPtr msg_ptr,
    LeadVehicles* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header, proto_ptr->mutable_header());
  
  proto_ptr->clear_lead_vehicles();
  for (const auto& lv : msg_ptr->prediction_lead_vehicle) {
    auto itr = proto_ptr->add_lead_vehicles();
    LeadVehicleConversion(lv, itr);
  }
  HmiVehicleConfigConversion(msg_ptr->pred_hmi_veh_conf, proto_ptr->mutable_vehicle_config());
}

void LeadVehicleConversion(
    const std::shared_ptr<perception_em_msgs::msg::PredictionLeadVehicle>& msg_ptr,
    LeadVehicle* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_id(msg_ptr->id());

  proto_ptr->mutable_global_localize_state()->set_x(msg_ptr->global_localize_state().x());
  proto_ptr->mutable_global_localize_state()->set_y(msg_ptr->global_localize_state().y());
  proto_ptr->mutable_global_localize_state()->set_theta(msg_ptr->global_localize_state().theta());

  ControlConversion(msg_ptr->control_command(), proto_ptr->mutable_control_command());

  BrakeInfoConversion(msg_ptr->chassis_info(), proto_ptr->mutable_brake_info());
  ThrottleInfoConversion(msg_ptr->chassis_info(), proto_ptr->mutable_throttle_info());
  SteerInfoConversion(msg_ptr->chassis_info(), proto_ptr->mutable_steer_info());
  VehicleSpeedInfoConversion(msg_ptr->chassis_info(), proto_ptr->mutable_vehicle_speed_info());
  VehicleBodyInfoConversion(msg_ptr->veh_body_info(), proto_ptr->mutable_vehicle_body_info());
  
  proto_ptr->set_width(msg_ptr->prediction_obstacle().perception_obstacle().width());
  proto_ptr->set_length(msg_ptr->prediction_obstacle().perception_obstacle().length());
  double speed = std::hypot(msg_ptr->prediction_obstacle().perception_obstacle().velocity().x(), 
                            msg_ptr->prediction_obstacle().perception_obstacle().velocity().y());
  double acceleration = msg_ptr->prediction_obstacle().perception_obstacle().acceleration().x();

  proto_ptr->set_speed(speed);
  proto_ptr->set_accelerate(acceleration);

  proto_ptr->clear_prediction_trajectory();
/*
  for (auto i = 0; i < msg_ptr->prediction_obstacle.prediction_trajectory_size(); ++i) {
    const auto& traj = msg_ptr->prediction_obstacle().prediction_trajectory(i);
    proto_ptr->set_maneuver_type(traj.maneuver_type());
    for (auto j = 0; j < traj.trajectory_size(); ++j) {
      const auto& pt = traj.trajectory(j);
      auto proto_obj = proto_ptr->add_prediction_trajectory();
      TrajectoryPointConversion(pt, proto_obj);
    }
  }
*/
  for (const auto& traj : msg_ptr->prediction_obstacle().prediction_trajectory()) {
    proto_ptr->set_maneuver_type(traj.maneuver_type());
    for (const auto& pt : traj.trajectory()) {
      auto proto_obj = proto_ptr->add_prediction_trajectory();
      TrajectoryPointConversion(pt, proto_obj);

      if (i == 0) {
        proto_ptr->mutable_global_localize_state()->set_x(pt.path_point.x);
        proto_ptr->mutable_global_localize_state()->set_y(pt.path_point.y);
        proto_ptr->mutable_global_localize_state()->set_theta(pt.path_point.theta);
      }
      ++i;
    }
  }


  HmiVehicleConfigConversion(msg_ptr->pred_v2v_hmi_veh_conf(), proto_ptr->mutable_vehicle_config());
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
}

} // namespace pnc
} // namespace deepway