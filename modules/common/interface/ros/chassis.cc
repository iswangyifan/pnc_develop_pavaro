/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/logger/logger.h"
#include "common/interface/ros/conversion.h"

namespace deepway {
namespace pnc {

void BrakeInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    BrakeInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_deceleration_command(msg_ptr->deceleration_command());
  proto_ptr->set_deceleration_actual(msg_ptr->deceleration_actual());
  proto_ptr->set_pedal_command(msg_ptr->brake_pedal_command());
  proto_ptr->set_pedal_actual(msg_ptr->pedal_actual());
  proto_ptr->set_ebs_override(msg_ptr->ebs_override());
  proto_ptr->set_epb_override(msg_ptr->epb_override());
  proto_ptr->set_ebs_fault(msg_ptr->ebs_fault());
  proto_ptr->set_epb_fault(msg_ptr->epb_fault());
  if (msg_ptr->epb_status() < 0 || msg_ptr->epb_status() > 3) {
    AERROR << "msg_ptr->epb_status is out of range!";
  } else {
    proto_ptr->set_epb_status(
        static_cast<BrakeInfo_EpbStatus>(msg_ptr->epb_status()));
  }
}

void ThrottleInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    ThrottleInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_pedal_output(msg_ptr->pedal_output());
  proto_ptr->set_pedal_command(msg_ptr->pedal_command());
  proto_ptr->set_motor_torque_vaild(msg_ptr->motor_torque_vaild());
  proto_ptr->set_motor_torque_command(msg_ptr->motor_torque_command());
  proto_ptr->set_motor_torque_actual(msg_ptr->motor_torque_actual());
  proto_ptr->set_throttle_override(msg_ptr->throttle_override());
  proto_ptr->set_throttle_fault(msg_ptr->throttle_fault());
  proto_ptr->set_motor_speed(msg_ptr->motor_speed());
  proto_ptr->set_veh_max_drv_tq(msg_ptr->veh_max_drv_tq());
  proto_ptr->set_veh_max_rgn_tq(msg_ptr->veh_max_rgn_tq());
}

void SteerInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    SteerInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_steer_angle_isvalid(msg_ptr->steer_angle_isvalid());
  proto_ptr->set_steer_angle_command(msg_ptr->steer_angle_command());
  proto_ptr->set_steer_angle_actual(msg_ptr->steer_angle_actual());
  proto_ptr->set_steer_angle_speed_isvalid(msg_ptr->steer_angle_speed_isvalid());
  proto_ptr->set_steer_angle_speed(msg_ptr->steer_angle_speed());
  proto_ptr->set_steer_torque(msg_ptr->steer_torque());
  proto_ptr->set_steer_override(msg_ptr->steer_override());
  proto_ptr->set_steer_fault(msg_ptr->steer_fault());
}

void VehicleSpeedInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    VehicleSpeedInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_isvalid(msg_ptr->isvalid());
  proto_ptr->set_speed(msg_ptr->speed());
  proto_ptr->set_acceleration(msg_ptr->acceleration());
}

void VehicleBodyInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg_ptr,
    VehicleBodyInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_vehicle_mass(msg_ptr->vehicle_mass());
  proto_ptr->set_is_trailer_jointed(msg_ptr->is_trailer_jointed());

  // trick, 20240718
  // proto_ptr->set_is_trailer_jointed(false);

  proto_ptr->set_hnp_work_status(static_cast<int>(msg_ptr->hnp_work_status()));
  proto_ptr->set_sim_traffic_light(msg_ptr->sim_traffic_light());
  proto_ptr->set_left_turn_signal(msg_ptr->light_info().left_turnlight_status());
  proto_ptr->set_right_turn_signal(msg_ptr->light_info().right_turnlight_status());
  proto_ptr->set_emergency_light_signal(msg_ptr->light_info().emergency_light());

  proto_ptr->set_low_beam_signal(msg_ptr->light_info().low_beam_status());
  proto_ptr->set_high_beam_signal(msg_ptr->light_info().high_beam_status());
  proto_ptr->set_front_fog_light(msg_ptr->light_info().front_foglight_status());
  proto_ptr->set_wiper(msg_ptr->wiper());
  proto_ptr->set_wiper_valid(msg_ptr->wiper_vld());
  proto_ptr->set_horn(msg_ptr->cbcm_horn_work_st());

  proto_ptr->set_vehicle_mass_kg(msg_ptr->vehicle_mass_kg());

  proto_ptr->set_manual_emergency_brake(msg_ptr->manual_emergency_brake());

  proto_ptr->set_black_trst_vld(msg_ptr->black_trst_vld());
  proto_ptr->set_kemi_or_bosch_ebs_config(msg_ptr->kemi_or_bosch_ebs_config());

  if (msg_ptr->leader_vehicle_mode_req() < 1 ||
      msg_ptr->leader_vehicle_mode_req() > 2) {
    proto_ptr->set_ipts_function_mode_req(
        VehicleBodyInfo_IptsFuncModeReq_MODE_NULL);
  } else {
    proto_ptr->set_ipts_function_mode_req(
        static_cast<VehicleBodyInfo_IptsFuncModeReq>(
            msg_ptr->leader_vehicle_mode_req()));
  }

  proto_ptr->set_ipts_leadveh_weight_learn_set(
      msg_ptr->ipts_leadveh_weight_learn_set());
  if (msg_ptr->ipts_flw_vehrnd_set() >= 0 &&
      msg_ptr->ipts_flw_vehrnd_set() <= 4) {
    proto_ptr->set_ipts_flw_vehrnd_set(
        static_cast<GearPosition>(msg_ptr->ipts_flw_vehrnd_set()));
  } else {
    proto_ptr->set_ipts_flw_vehrnd_set(GearPosition::GEAR_UNKNOWN);
  }
  if (msg_ptr->has_leader_veh_safe_stop_req()) {
    proto_ptr->set_leader_veh_safe_stop_req(msg_ptr->leader_veh_safe_stop_req());
  }
}

void GearBoxInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg_ptr,
    GearBoxInfo* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  if (msg_ptr->gearbox_actual() < 0 || msg_ptr->gearbox_actual() > 4) {
    AERROR << "msg_ptr->gearbox_actual is out of range!";
  } else {
    proto_ptr->set_gearbox_actual(
        static_cast<GearPosition>(msg_ptr->gearbox_actual()));
  }

  proto_ptr->set_gearbox_fault(msg_ptr->gearbox_fault());
}

void BrakeInfoConversion(
    chassis_msgs::msg::ChassisInfo msg,
    BrakeInfo* proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());
  proto_ptr->set_deceleration_command(msg.deceleration_command());
  proto_ptr->set_deceleration_actual(msg.deceleration_actual());
  proto_ptr->set_pedal_command(msg.brake_pedal_command());
  proto_ptr->set_pedal_actual(msg.pedal_actual());
  proto_ptr->set_ebs_override(msg.ebs_override());
  proto_ptr->set_epb_override(msg.epb_override());
  proto_ptr->set_ebs_fault(msg.ebs_fault());
  proto_ptr->set_epb_fault(msg.epb_fault());
  if (msg.epb_status() < 0 || msg.epb_status() > 3) {
    AERROR << "msg.epb_status is out of range!";
  } else {
    proto_ptr->set_epb_status(static_cast<BrakeInfo_EpbStatus>(msg.epb_status()));
  }
}

void ThrottleInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    ThrottleInfo* const proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());
  proto_ptr->set_pedal_output(msg.pedal_output());
  proto_ptr->set_pedal_command(msg.pedal_command());
  proto_ptr->set_motor_torque_vaild(msg.motor_torque_vaild());
  proto_ptr->set_motor_torque_command(msg.motor_torque_command());
  proto_ptr->set_motor_torque_actual(msg.motor_torque_actual());
  proto_ptr->set_throttle_override(msg.throttle_override());
  proto_ptr->set_throttle_fault(msg.throttle_fault());
  proto_ptr->set_motor_speed(msg.motor_speed());
  proto_ptr->set_veh_max_drv_tq(msg.veh_max_drv_tq());
  proto_ptr->set_veh_max_rgn_tq(msg.veh_max_rgn_tq());
}

void SteerInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    SteerInfo* const proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());
  proto_ptr->set_steer_angle_isvalid(msg.steer_angle_isvalid());
  proto_ptr->set_steer_angle_command(msg.steer_angle_command());
  proto_ptr->set_steer_angle_actual(msg.steer_angle_actual());
  proto_ptr->set_steer_angle_speed_isvalid(msg.steer_angle_speed_isvalid());
  proto_ptr->set_steer_angle_speed(msg.steer_angle_speed());
  proto_ptr->set_steer_torque(msg.steer_torque());
  proto_ptr->set_steer_override(msg.steer_override());
  proto_ptr->set_steer_fault(msg.steer_fault());
}

void VehicleSpeedInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    VehicleSpeedInfo* const proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());
  proto_ptr->set_isvalid(msg.isvalid());
  proto_ptr->set_speed(msg.speed());
  proto_ptr->set_acceleration(msg.acceleration());
}

void VehicleBodyInfoConversion(
    const chassis_msgs::msg::VehicleBodyInfo& msg,
    VehicleBodyInfo* const proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());
  proto_ptr->set_vehicle_mass(msg.vehicle_mass());
  proto_ptr->set_is_trailer_jointed(msg.is_trailer_jointed());

  // trick, 20240718
  // proto_ptr->set_is_trailer_jointed(false);

  proto_ptr->set_hnp_work_status(static_cast<int>(msg.hnp_work_status()));
  proto_ptr->set_sim_traffic_light(msg.sim_traffic_light());
  proto_ptr->set_left_turn_signal(msg.light_info().left_turnlight_status());
  proto_ptr->set_right_turn_signal(msg.light_info().right_turnlight_status());
  proto_ptr->set_emergency_light_signal(msg.light_info().emergency_light());

  
  proto_ptr->set_low_beam_signal(msg.light_info().low_beam_status());
  proto_ptr->set_high_beam_signal(msg.light_info().high_beam_status());
  proto_ptr->set_front_fog_light(msg.light_info().front_foglight_status());
  proto_ptr->set_wiper(msg.wiper());
  proto_ptr->set_wiper_valid(msg.wiper_vld());
  proto_ptr->set_horn(msg.cbcm_horn_work_st());

  proto_ptr->set_vehicle_mass_kg(msg.vehicle_mass_kg());

  proto_ptr->set_manual_emergency_brake(msg.manual_emergency_brake());

  proto_ptr->set_black_trst_vld(msg.black_trst_vld());
  proto_ptr->set_kemi_or_bosch_ebs_config(msg.kemi_or_bosch_ebs_config());

  if (msg.leader_vehicle_mode_req() < 1 || msg.leader_vehicle_mode_req() > 2) {
    proto_ptr->set_ipts_function_mode_req(
        VehicleBodyInfo_IptsFuncModeReq_MODE_NULL);
  } else {
    proto_ptr->set_ipts_function_mode_req(
        static_cast<VehicleBodyInfo_IptsFuncModeReq>(
            msg.leader_vehicle_mode_req()));
  }

  proto_ptr->set_ipts_leadveh_weight_learn_set(
      msg.ipts_leadveh_weight_learn_set());
  if (msg.ipts_flw_vehrnd_set() >= 0 && msg.ipts_flw_vehrnd_set() <= 4) {
    proto_ptr->set_ipts_flw_vehrnd_set(
        static_cast<GearPosition>(msg.ipts_flw_vehrnd_set()));
  }
  if (msg.has_leader_veh_safe_stop_req()) {
    proto_ptr->set_leader_veh_safe_stop_req(msg.leader_veh_safe_stop_req());
  }
}

void GearBoxInfoConversion(
    const chassis_msgs::msg::ChassisInfo& msg,
    GearBoxInfo* const proto_ptr) {
  HeaderConversion(msg.common_header(), proto_ptr->mutable_header());

  if (msg.gearbox_command() > 4 || msg.gearbox_command() < 0) {
    //AERROR << "msg.gearbox_command is out of range!";
  } else {
    proto_ptr->set_gearbox_command(
        static_cast<GearPosition>(msg.gearbox_command()));
  }

  if (msg.gearbox_actual() < 0 || msg.gearbox_actual() > 4) {
    AERROR << "msg.gearbox_actual is out of range!";
  } else {
    proto_ptr->set_gearbox_actual(
        static_cast<GearPosition>(msg.gearbox_actual()));
  }

  proto_ptr->set_gearbox_fault(msg.gearbox_fault());
}

void WheelSpeedInfoConversion(
    const std::shared_ptr<chassis_msgs::msg::ChassisInfo>& msg,
    WheelSpeedInfo* const proto_ptr) {
  HeaderConversion(msg->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_front_left_valid(msg->front_left_valid());
  proto_ptr->set_front_right_valid(msg->front_right_valid());
  proto_ptr->set_rear_left_valid(msg->rear_left_valid());
  proto_ptr->set_rear_right_valid(msg->rear_right_valid());

  proto_ptr->set_front_left_speed(msg->front_left_speed());
  proto_ptr->set_front_right_speed(msg->front_right_speed());
  proto_ptr->set_rear_left_speed(msg->rear_left_speed());
  proto_ptr->set_rear_right_speed(msg->rear_right_speed());

}

}  // namespace pnc
}  // namespace deepway