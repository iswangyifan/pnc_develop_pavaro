/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "lon_safety.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "cmath"
#include "algorithm"

namespace deepway {
namespace safety {

bool LonSafety::Init(const std::string& proto_config_file_path) {
  if (!pnc::File::GetProtoConfig<SafetyConfig>(proto_config_file_path,
                                               &config_)) {
    AERROR << "lon safety init error. ";
    return false;
  }
  return true;
}

bool LonSafety::Process(const LocalView& local_view,
                        pnc::SafetyOutput* const safety) {
  local_view_ = local_view;
  AINFO << local_view_.safety_related_obstacles->header().ShortDebugString();

  if(!CheckInhibitNum(safety)){
  
    AERROR << "AEB is inhibited." ;
    return true;

  }

  // if (!CheckObsSafety(safety)) {
  //   safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
  //   AERROR << "CheckObsSafety FAILED.";
  // }

  if (!CheckOccSafety(safety)) {
    safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
    AERROR << "CheckOccSafety FAILED.";
  }

  return true;
}
  bool LonSafety::CheckInhibitNum(pnc::SafetyOutput* safety){

    if (safety == nullptr) {
        AERROR << "safety is nullptr!";
        return false;
    }

    LonSafety::InhibitCondInfo_t inhibit ;
    inhibit.vehicle_speed = true;
    inhibit.gear = false;
    inhibit.ebs_normal = false;
    inhibit.door_closed = false;
    inhibit.driver_belt = false;
    inhibit.same_target = false;
    inhibit.rollover_risk = false;
    inhibit.lat_accel = false;
    inhibit.steer_angle = false;
    inhibit.turn_signal = false;
    inhibit.yaw_rate = false;

    double  vehicle_speed_kph = pnc::TruckStateProvider::speed() * 3.6;
    AINFO << "speed is";
    AINFO << vehicle_speed_kph;
    static bool last_veh_inhibit = true;

    if (vehicle_speed_kph < 10.0f) {
        inhibit.vehicle_speed = true;
    } else if (vehicle_speed_kph > 15.0f) {
        inhibit.vehicle_speed = false;
    } else {
        inhibit.vehicle_speed = last_veh_inhibit;
    }
    last_veh_inhibit = inhibit.vehicle_speed;
    inhibit.vehicle_speed = false;

    uint32_t fcw_mask = LonSafety::FCW_CalInhibitMask(inhibit);
    //auto* debug = safety->mutable_safety_control_debug();
    // if (debug == nullptr) {
    //     AERROR << "debug is nullptr!";
    //     return false;
    // }
    // debug->set_aeb_inhibit_mask(fcw_mask);
    AINFO << "fcw inhibit num: " << fcw_mask;
    if(fcw_mask > 0){
      return false;
    }
    else{
      return true;
    }
  }

  uint32_t LonSafety::FCW_CalInhibitMask(const InhibitCondInfo_t &cond)
  {     
    uint32_t mask = 0U;
        if (cond.vehicle_speed)    { mask |= LonSafety::INHIBIT_BIT_VEHICLE_SPEED; }
        if (cond.gear)             { mask |= LonSafety::INHIBIT_BIT_GEAR; }
        if (cond.ebs_normal)       { mask |= LonSafety::INHIBIT_BIT_EBS_NORMAL; }
        if (cond.door_closed)      { mask |= LonSafety::INHIBIT_BIT_DOOR_CLOSED; }
        if (cond.driver_belt)      { mask |= LonSafety::INHIBIT_BIT_DRIVER_BELT; }
        if (cond.same_target)      { mask |= LonSafety::INHIBIT_BIT_SAME_TARGET; }
        if (cond.rollover_risk)    { mask |= LonSafety::INHIBIT_BIT_ROLLOVER_RISK; }
        if (cond.lat_accel)        { mask |= LonSafety::INHIBIT_BIT_LAT_ACCEL; }
        if (cond.steer_angle)      { mask |= LonSafety::INHIBIT_BIT_STEER_ANGLE; }
        if (cond.turn_signal)      { mask |= LonSafety::INHIBIT_BIT_TURN_SIGNAL; }
        if (cond.yaw_rate)         { mask |= LonSafety::INHIBIT_BIT_YAW_RATE; }
    
    // 返回最终合成的掩码
    return mask;
  }
  
  bool LonSafety::CheckObsSafety(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_obs_safety()) {
    AINFO << "skip CheckObsSafety by config.";
    return true;
  }

  if (!local_view_.safety_related_obstacles->has_header()) {
    AERROR << "Input obstacle is not ready!";
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_SAFETY_OBS_ERROR);
    return true;
  }

  double fcw_lon_distance = 1000;
  double fcw_front_vehicle_speed = 0.0;
  int fcw_target_obstacle_id = 9999;
  double aeb_lon_distance = 1000;
  double aeb_front_vehicle_speed = 0.0;
  int aeb_target_obstacle_id = 9999;



    double fcw_min_distance =1000;
    double aeb_min_distance =1000;
  //double aeb_distance = 1000;
  //double fcw_ttc = 100;
  //double aeb_ttc = 100;
  int fcw_cip = 0;
  int aeb_cip = 0;

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "ego speed: " << ego_speed;

  if (!local_view_.safety_related_obstacles->perception_obstacle().empty()) {
    
    //void Select Most Dangerous Obstacle();
    auto fcw_vehicle_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[0];     //0
    auto fcw_vru_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[2];     //2
    auto fcw_ftcb_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[4];     //4

    auto aeb_vehicle_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[1];     //1
    auto aeb_vru_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[3];     //3
    auto aeb_ftcb_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[5];     //5
    
    double fcw_vehicle_ttc = LonSafety::CalculateTTC(fcw_vehicle_obstacle,ego_speed);
    double fcw_vru_ttc = LonSafety::CalculateTTC(fcw_vru_obstacle,ego_speed);
    double fcw_ftcb_ttc = LonSafety::CalculateTTC(fcw_ftcb_obstacle,ego_speed);

    double aeb_vehicle_ttc = LonSafety::CalculateTTC(aeb_vehicle_obstacle,ego_speed);
    double aeb_vru_ttc = LonSafety::CalculateTTC(aeb_vru_obstacle,ego_speed);
    double aeb_ftcb_ttc = LonSafety::CalculateTTC(aeb_ftcb_obstacle,ego_speed);

    double fcw_min_ttc = std::min({fcw_vehicle_ttc,fcw_vru_ttc,fcw_ftcb_ttc});
    
      if (fcw_vehicle_obstacle.id() != 0)   fcw_min_distance = std::min
              (fcw_min_distance, fcw_vehicle_obstacle.position().x());
      if (fcw_vru_obstacle.id() != 0)       fcw_min_distance = std::min
              (fcw_min_distance, fcw_vru_obstacle.position().x());
      if (fcw_ftcb_obstacle.id() != 0)      fcw_min_distance = std::min
              (fcw_min_distance, fcw_ftcb_obstacle.position().x());

    std::min({fcw_vehicle_obstacle.position().x(),
      fcw_vru_obstacle.position().x(),fcw_ftcb_obstacle.position().x()});
     if(fcw_min_ttc == 100)  //fcw obstacles based on the most dangerous target
    {
      fcw_cip = (fcw_min_distance == fcw_vehicle_obstacle.position().x()) ? 
      ( fcw_obstacle = fcw_vehicle_obstacle, 1)
        : (fcw_min_distance == fcw_vru_obstacle.position().x()) ?
         ( fcw_obstacle = fcw_vru_obstacle, 2)
        : (fcw_min_distance == fcw_ftcb_obstacle.position().x()) ? 
        ( fcw_obstacle = fcw_ftcb_obstacle, 3)
        : (fcw_obstacle = fcw_vehicle_obstacle, 0);
    }
      else
      { fcw_cip = (fcw_min_ttc == fcw_vehicle_ttc) ? (fcw_obstacle = fcw_vehicle_obstacle, 1)
        : (fcw_min_ttc == fcw_vru_ttc)  ? (fcw_obstacle = fcw_vru_obstacle,  2)
        : (fcw_min_ttc == fcw_ftcb_ttc) ? (fcw_obstacle = fcw_ftcb_obstacle, 3)
        : (fcw_obstacle = fcw_vehicle_obstacle, 0);
      }
    AINFO << "fcw_cip:" << fcw_cip;
    AINFO << "fcw_obstacle:" << fcw_obstacle.position().x();
    AINFO << "fcw_min_ttc:" << fcw_min_ttc;
    AINFO << "fcw_min_distance:" << fcw_min_distance;

    double aeb_min_ttc = std::min({aeb_vehicle_ttc,aeb_vru_ttc,aeb_ftcb_ttc});
      if (aeb_vehicle_obstacle.id() != 0)   aeb_min_distance = std::min
              (aeb_min_distance, aeb_vehicle_obstacle.position().x());

      if (aeb_vru_obstacle.id() != 0)       aeb_min_distance = std::min
              (aeb_min_distance, aeb_vru_obstacle.position().x());

      if (aeb_ftcb_obstacle.id() != 0)      aeb_min_distance = std::min
              (aeb_min_distance, aeb_ftcb_obstacle.position().x());
    
    std::min({aeb_vehicle_obstacle.position().x(),
    aeb_vru_obstacle.position().x(),aeb_ftcb_obstacle.position().x()});
     if(aeb_min_ttc == 100)  //fcw obstacles based on the most dangerous target
      { aeb_cip = (aeb_min_distance == aeb_vehicle_obstacle.position().x()) ? 
      ( aeb_obstacle = aeb_vehicle_obstacle, 1)
        : (aeb_min_distance == aeb_vru_obstacle.position().x()) ?
         ( aeb_obstacle = aeb_vru_obstacle, 2)
        : (aeb_min_distance == aeb_ftcb_obstacle.position().x()) ? 
        ( aeb_obstacle = aeb_ftcb_obstacle, 3)
        : (aeb_obstacle = aeb_vehicle_obstacle, 0);
      }
      else
      { aeb_cip = (aeb_min_ttc == aeb_vehicle_ttc) ? (aeb_obstacle = aeb_vehicle_obstacle, 1)
        : (aeb_min_ttc == aeb_vru_ttc)  ? (aeb_obstacle = aeb_vru_obstacle,  2)
        : (aeb_min_ttc == aeb_ftcb_ttc) ? (aeb_obstacle = aeb_ftcb_obstacle, 3)
        : (aeb_obstacle = aeb_vehicle_obstacle, 0);
      }
    AINFO << "aeb_cip:" << aeb_cip;
    AINFO << "aeb_obstacle distance:" << aeb_obstacle.position().x();
    AINFO << "aeb_min_ttc:" << aeb_min_ttc;
    AINFO << "aeb_min_distance:" << aeb_min_distance;
    // safety->set_aeb_cip(aeb_cip);
    // safety->set_fcw_cip(fcw_cip);
    // auto front_vehicle =
    //     local_view_.safety_related_obstacles->perception_obstacle()[0];

    fcw_lon_distance = fcw_obstacle.position().x();
    fcw_front_vehicle_speed = fcw_obstacle.velocity().x();
    fcw_target_obstacle_id = fcw_obstacle.id();

    aeb_lon_distance = aeb_obstacle.position().x();
    aeb_front_vehicle_speed = aeb_obstacle.velocity().x();
    aeb_target_obstacle_id = aeb_obstacle.id();

  } else {
    AINFO << "safety_related_obstacles is empty.";
    return true;
  }

  // RSS Model
  double aeb_current_distance = aeb_lon_distance - config_.vehicle_length();
  double fcw_current_distance = fcw_lon_distance - config_.vehicle_length();


  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (2 * config_.ego_max_brake_decel());
  double term4 = (aeb_front_vehicle_speed * aeb_front_vehicle_speed) /
                 (2 * config_.lead_max_brake_decel());

  double d_min = term1 + term2 - term3 + term4 +
                 config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  double term3_soft = (speed_after_reaction * speed_after_reaction) /
                      (2 * config_.ego_soft_brake_decel());
  double d_soft_min = term1 + term2 - term3_soft + term4 +
                      config_.safe_distance_buffer() +
                      FLAGS_longitudinal_distance_buffer_for_test;
  d_soft_min = std::max(d_soft_min, 0.0);

  AINFO << "aeb_current_distance: " << aeb_current_distance
        << " ,d_soft_min: " << d_soft_min << " ,d_min: " << d_min
        << "safe_distance:" << FLAGS_longitudinal_distance_buffer_for_test;

  double relative_speed = ego_speed - fcw_front_vehicle_speed;
  if (relative_speed < 0.01) {
    relative_speed = ego_speed - fcw_front_vehicle_speed;
  }

  double fcw_warning_distance =
      d_min + std::max(relative_speed * config_.warning_time_threshold(), 2.0);

  AINFO << "warning_distance: " << fcw_warning_distance;

  // ttc

  if ((fcw_current_distance - 2.0) <= 0.0) {
    fcw_current_distance = 0.01;
  }

  double ttc = 1000.0;

  if (relative_speed >= 0.01) {
    ttc = fcw_current_distance / relative_speed;
  }

  // if (ttc < config_.warning_ttc()) {
  //   AWARN << "TTC: " << ttc;
  //   safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
  //   safety->set_risk_level(pnc::SafetyOutput::WARNING);
  // } else {
  //   AINFO << "TTC: " << ttc;
  // }
  auto debug = safety->mutable_safety_control_debug();
  debug->set_current_distance(fcw_current_distance);
  debug->set_ttc(ttc);
  debug->set_warning_distance(fcw_warning_distance);
  debug->set_target_obstacle_id(fcw_target_obstacle_id);
  debug->set_d_min(d_min);

  // debug->set_fcw_cip(fcw_cip);
  // debug->set_aeb_cip(aeb_cip)；
  // debug->set_aeb_current_distance(aeb_current_distance);
  // debug->set_aeb_target_obstacle_id(aeb_target_obstacle_id);



  if (fcw_current_distance > fcw_warning_distance) {
    AINFO << "current distance large  soft safe distance";
    safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
  } else {
    AWARN << "current distance less  soft safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }

  if (aeb_current_distance > d_min) {
    AINFO << "current distance large safe distance";
    // safety->set_risk_level(0);
  } else {
    AERROR << "current distance less safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_emergency_brake_required(config_.emergency_brake_required());
    // safety->set_emergency_brake_required(true);
    AERROR << config_.emergency_brake_required();
    AERROR << config_.imminent_brake_cmd();
    safety->set_decelerate(config_.imminent_brake_cmd());
    // safety->set_decelerate(-3.0);
    safety->set_decelerate_isvalid(config_.decelerate_isvalid());
  }
  AINFO << "risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();
  return true;
}
double LonSafety::CalculateTTC(auto& obstacle,double ego_vehspd){

    double relative_distance = obstacle.position().x() - config_.vehicle_length();
    double relative_speed = obstacle.velocity().x() - ego_vehspd;
    double ttc = 100;
    int32_t object_id = 0;
if(std::abs(relative_speed) < 1e-6 ||object_id == 0)
  {
    ttc = 100;
    return ttc;
  }
    ttc = relative_distance / relative_speed;
if(ttc < 0)
  {
    ttc = 100;
    return ttc;
  }
    return ttc;
}

bool LonSafety::CheckOccSafety(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_occ_safety()) {
    AINFO << "skip CheckOccSafety by config.";
    return true;
  }

  if (!local_view_.occ_detection->has_header()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    return true;
  }

  AINFO << local_view_.occ_detection;
  auto occ_polygons = local_view_.occ_detection->polygons();
  // auto occ_polygons = local_view_.occ_detection->occ_obstacles();
  if (occ_polygons.empty()) {
    AINFO << "no occ detection in road.";
    return true;
  }

  double ego_speed = pnc::TruckStateProvider::speed();
  if ((ego_speed * 3.6) > config_.occ_speed_threshold()) {
    AINFO << "vehicle speed too high. ";
    return true;
  }

  bool steer_valid =
      local_view_.chassis_info->steer_info().steer_angle_isvalid();
  double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  AINFO << "steer angle : " << steer;
  
  double front_delta = steer / 1423.9 * (steer_valid ? 1 : 0);

  const double vehicle_heading = pnc::TruckStateProvider::tractor_heading();

  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  const double wheel_base_tractor = truck_config.tractor_config().wheel_base();
  int i = 0;
  // choose nearest points in vehicle ahead
  for (const auto& occ_polygon : occ_polygons) {
    
      AINFO << "occ_polygon count:" << i++;
      AINFO << "occ_polygon length:" << occ_polygons.size();
    for (const auto& occ_point : occ_polygon.points()) {
    // for (const auto& occ_point : occ_polygon.occ_points()) {

      AINFO <<"occ_point x ==" << occ_point.x()
            << "occ_point y ==" << occ_point.y();
      if (occ_point.x() < config_.occ_point_x_threshold() ||
          std::fabs(occ_point.y()) > config_.occ_point_x_threshold()) {
        continue;
      }

      double occ_lat_dis_threshold =
          vehicle_heading * occ_point.x() +
          front_delta / 2.0 / wheel_base_tractor * occ_point.x() * occ_point.x();

      if (std::fabs(occ_point.y() - occ_lat_dis_threshold) > 0.9) {
        AINFO << "lat distance too far .";
        continue;
      }
        AINFO <<"lat_dis_threshold:" << occ_lat_dis_threshold;
      if (occ_point.x() < occ_lon_distance_) {
        occ_lon_distance_ = occ_point.x();
        occ_lat_distance_ = occ_point.y();
      }
    }
  }
  AINFO << "current_distance_raw: " << occ_lon_distance_ ;
  // RSS Model
  double current_distance = occ_lon_distance_ - config_.vehicle_length();

  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (2 * config_.ego_max_brake_decel());

  double d_min = term1 + term2 - term3 + config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  AINFO << "current_distance: " << current_distance << " ,d_min: " << d_min
        <<",lat_distance:"<< occ_lat_distance_;

  double warning_distance =
      d_min + std::max(ego_speed * config_.warning_time_threshold(), 2.0);

  AINFO << "warning_distance: " << warning_distance;

  auto debug = safety->mutable_safety_control_debug();
  debug->set_occ_x(occ_lon_distance_);
  debug->set_occ_y(occ_lat_distance_);
  debug->set_occ_d_min(d_min);
  debug->set_occ_warning_distance(warning_distance);


  
  if (current_distance < warning_distance) {
    occ_warning_seq_++;
  } else {
    occ_warning_seq_ = 0;
  }
  AINFO << "occ_warning_seq_: " << occ_warning_seq_;
  if (occ_warning_seq_ > config_.occ_warning_seq()) {
    AWARN << "current occ distance less than safe distance";
    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
  }



  if (current_distance < d_min) {
    occ_control_seq_++;
  } else {
    occ_control_seq_ = 0;
  }

  if (occ_control_seq_ > config_.occ_control_seq()) {
    AERROR << "current occ distance less than safe distance";

    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    AERROR << "***************";
    AERROR << pnc::SafetyOutput::LON_OCC_RISK;
    AERROR << pnc::SafetyOutput::IMMINENT_BRAKE;
    AERROR << config_.emergency_brake_required();
    AERROR << config_.imminent_brake_cmd();
    AERROR << config_.decelerate_isvalid();
    safety->set_emergency_brake_required(config_.emergency_brake_required());
    safety->set_decelerate(config_.imminent_brake_cmd());
    safety->set_decelerate_isvalid(config_.decelerate_isvalid());
  }

  AINFO << "occ risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();

  return true;
}

}  // namespace safety
}  // namespace deepway
