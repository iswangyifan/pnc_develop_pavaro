/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "lon_safety.h"

#include "common/file/file.h"
#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/time/time.h"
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
  AINFO << "HNP_status: " << local_view_.HNP_status->status() ;

  if(!CheckInhibitNum(safety)){
    AERROR << "AEB is inhibited." ;
    return true;
  }

  if (!CheckObsSafety(safety)) {
    safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
    AERROR << "CheckObsSafety FAILED.";
  }

  if (!CheckOccSafety(safety)) {
    safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
    AERROR << "CheckOccSafety FAILED.";
  }

  return true;
}
  bool LonSafety::CheckInhibitNum(pnc::SafetyOutput* safety){

    //double vehicle_speed_kph = pnc::TruckStateProvider::speed() * 3.6;
    //static bool last_veh_inhibit = true; //add after inhibit mask

    if (safety == nullptr) {
        AERROR << "safety is nullptr!";
        return false;
    }

    InhibitCondInfo_t inhibit = {};
    // if (vehicle_speed_kph < 10.0f) {
    //     inhibit.vehicle_speed = true;
    // } else if (vehicle_speed_kph > 15.0f) {
    //     inhibit.vehicle_speed = false;
    // } else {
    //     inhibit.vehicle_speed = last_veh_inhibit;
    // }
    // last_veh_inhibit = inhibit.vehicle_speed;
    uint32_t fcw_mask = LonSafety::FCW_CalInhibitMask(inhibit);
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

  const double max_distance = 200;
  const double max_spd = 100;
  const int Missing_obstacle_id = 9999;
  double fcw_lon_distance = max_distance;
  double fcw_front_vehicle_speed = max_spd;
  int fcw_target_obstacle_id = Missing_obstacle_id;
  double aeb_lon_distance = max_distance;
  double aeb_front_vehicle_speed = max_spd;
  int aeb_target_obstacle_id = Missing_obstacle_id;
  double fcw_min_distance =max_distance;
  double aeb_min_distance =max_distance;

  int fcw_cip = 0;
  int aeb_cip = 0;

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "in_ego_speed: " << ego_speed;

  if (!local_view_.safety_related_obstacles->perception_obstacle().empty()) {

    if(local_view_.safety_related_obstacles->perception_obstacle().empty() < 6)
    {
      AINFO << "safety_related_obstacles count: " 
            << local_view_.safety_related_obstacles->perception_obstacle().empty();
    }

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

    fcw_min_distance == std::min({fcw_vehicle_obstacle.position().x(),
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
      
      if(fcw_cip == 0)
    {
      fcw_obstacle.mutable_position()->set_x(max_distance);
      fcw_obstacle.set_id(Missing_obstacle_id); 
    }
      fcw_lon_distance = fcw_obstacle.position().x();
      fcw_front_vehicle_speed = fcw_obstacle.velocity().x();
      fcw_target_obstacle_id = fcw_obstacle.id();

    AINFO << "fcw_cip:" << fcw_cip;
    AINFO << "fcw_obstacle_rel_x:" << fcw_lon_distance - config_.vehicle_length();
    AINFO << "fcw_obstacle_rel_y:" << fcw_obstacle.position().y();
    AINFO << "fcw_min_ttc:" << fcw_min_ttc;
    AINFO << "fcw_min_distance:" << fcw_min_distance;
    AINFO << "fcw_id: " << fcw_target_obstacle_id;

    double aeb_min_ttc = std::min({aeb_vehicle_ttc,aeb_vru_ttc,aeb_ftcb_ttc});
      if (aeb_vehicle_obstacle.id() != 0)   aeb_min_distance = std::min
              (aeb_min_distance, aeb_vehicle_obstacle.position().x());

      if (aeb_vru_obstacle.id() != 0)       aeb_min_distance = std::min
              (aeb_min_distance, aeb_vru_obstacle.position().x());

      if (aeb_ftcb_obstacle.id() != 0)      aeb_min_distance = std::min
              (aeb_min_distance, aeb_ftcb_obstacle.position().x());
    
    aeb_min_distance == std::min({aeb_vehicle_obstacle.position().x(),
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
    //AINFO << "aeb_obstacle_distance:" << aeb_obstacle.position().x();
    AINFO << "aeb_min_ttc:" << aeb_min_ttc;
    //AINFO << "aeb_min_distance:" << aeb_min_distance;

    if(aeb_cip == 0)
    {
      aeb_obstacle.mutable_position()->set_x(max_distance);
      aeb_obstacle.set_id(Missing_obstacle_id); 
    }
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
                 (config_.ego_max_brake_decel() * 2 );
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

  AINFO << "aeb_obstacle_rel_x: " << aeb_current_distance;
  AINFO << "safe_distance:" << FLAGS_longitudinal_distance_buffer_for_test;
  AINFO << "aeb_obstacle_rel_y: " << aeb_obstacle.position().y();
  AINFO << "d_soft_min: " << d_soft_min << " ,d_min: " << d_min;
 

  double relative_speed = ego_speed - fcw_front_vehicle_speed;


  double fcw_warning_distance =
      d_min + std::max(relative_speed * config_.warning_time_threshold(), 2.0);

  AINFO << "warning_distance: " << fcw_warning_distance;

  // ttc

  if ((fcw_current_distance - 2.0) <= 0.0) {
    fcw_current_distance = 200;
  }

  double ttc = 100;

  if (relative_speed >= 0.01) {
    ttc = std::fmin(fcw_current_distance / relative_speed,100);
  }

  auto debug = safety->mutable_safety_control_debug();
  debug->set_current_distance(fcw_current_distance);
  debug->set_ttc(ttc);
  debug->set_warning_distance(fcw_warning_distance);
  debug->set_target_obstacle_id(fcw_target_obstacle_id);
  debug->set_d_min(d_min);
  debug->set_aeb_current_distance(aeb_current_distance);
  debug->set_aeb_target_obstacle_id(aeb_target_obstacle_id);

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
    relative_speed = std::clamp(relative_speed, -100.0, 0.0);
    double brake_distance_ = FLAGS_longitudinal_distance_buffer_for_test
                           - aeb_current_distance;
    brake_distance_ = std::clamp(brake_distance_,-100.0,-0.1);
    double aeb_brake_decelerate_ = relative_speed / (2 * brake_distance_);
    aeb_brake_decelerate_ = std::clamp(aeb_brake_decelerate_,-6.0,-1.0);

    safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    //safety->set_emergency_brake_required(config_.emergency_brake_required());
    //safety->set_decelerate(aeb_brake_decelerate_);
    
    // safety->set_decelerate(config_.imminent_brake_cmd());
    // safety->set_decelerate_isvalid(config_.decelerate_isvalid());
  }
  AINFO << "risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();
  return true;
}
template<typename T>
double LonSafety::CalculateTTC(const T& obstacle,double ego_vehspd){

    double relative_distance = obstacle.position().x() - config_.vehicle_length();
    double relative_speed = obstacle.velocity().x() - ego_vehspd;
    
if(std::abs(relative_speed) < 1e-6 || obstacle.id() == 0)
  {
    return 100.0;
  }
  const double ttc = relative_distance / relative_speed;
    return (ttc < 0) ? 100.0 : ttc;
}

bool LonSafety::CheckOccSafety(pnc::SafetyOutput* const safety) {
  if (!config_.enable_check_occ_safety()) {
    AINFO << "skip CheckOccSafety by config.";
    return true;
  }

  // if (!local_view_.occ_obstacles->has_header()) {
  //   safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
  //   return true;
  // }

  if (local_view_.occ_obstacles_targets == nullptr ||
      !local_view_.occ_obstacles_targets->has_header() ||
      local_view_.occ_obstacles_targets->occ_obstacles().empty()) {
    safety->set_error_code(pnc::SafetyOutput::NOT_RECEIVE_OCC_POINTS_ERROR);
    AINFO << "occ obstacles data loss";
    return true;
  }
 
    const double now = pnc::Time::NowInSeconds();
  if (std::fabs(
          now -
          local_view_.occ_obstacles_targets->header().timestamp_sec()) >
      FLAGS_obstacle_msg_delay_threshold) {
    AERROR
        << "Input occ obstacles is delay! delay time: "
        << now - local_view_.occ_obstacles_targets->header().timestamp_sec();
    return true;

  }

  
  double ego_speed = pnc::TruckStateProvider::speed();

  if ((ego_speed * 3.6) > config_.occ_speed_threshold()) {
    AINFO << "vehicle speed too high. ";
    return true;
  }

    ///////////////////////obstacles selection test/////////////
  bool steer_valid =
      local_view_.chassis_info->steer_info().steer_angle_isvalid();
  double steer = local_view_.chassis_info->steer_info().steer_angle_actual();
  AINFO << "steer angle : " << steer;
  
  double front_delta = steer / 1423.9 * (steer_valid ? 1 : 0);

  const double vehicle_heading = pnc::TruckStateProvider::tractor_heading();
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  const double wheel_base_tractor = truck_config.tractor_config().wheel_base();
  //int count = 0;

  double aeb_select_occ_lon_speed_ = 100;
  double aeb_select_occ_lat_speed_ = 100;
  double aeb_select_occ_lon_distance_ = 200.0;
  double aeb_select_occ_lat_distance_ = 10.0;
  int aeb_select_occ_fusn_state = -2;

  auto occ_obstacles = local_view_.occ_obstacles;
  if (occ_obstacles == nullptr) {
    AINFO << "occ_obstacles is null, skip occ safety check";
    return true;
  }

  for (const auto& occ_obstacle : occ_obstacles->occ_obstacles()) {
      // AINFO << "occ_polygon count:" << count++;
      // AINFO << "occ_polygon length:" << occ_obstacles->occ_obstacles_size();
    for (const auto& occ_point : occ_obstacle.points()) {
      if (occ_point.x() < config_.occ_point_x_threshold() ||
          std::fabs(occ_point.y()) > config_.occ_point_x_threshold()) {
        continue;
      }

      double occ_lat_dis_threshold =
          vehicle_heading * occ_point.x() +
          front_delta / 2.0 / wheel_base_tractor * occ_point.x() * occ_point.x();

      if (std::fabs(occ_point.y() - occ_lat_dis_threshold) > 0.9) {
       // AINFO << "lat distance too far .";
        continue;
      }
      if (occ_point.x() < aeb_select_occ_lon_distance_) {
        aeb_select_occ_lon_distance_ = occ_point.x();
        aeb_select_occ_lat_distance_ = occ_point.y();
        aeb_select_occ_lon_speed_ = occ_obstacle.velocity().x();
        aeb_select_occ_lat_speed_ = occ_obstacle.velocity().y();
        aeb_select_occ_fusn_state = occ_obstacle.fusion_state();
      }
    }
  }
    AINFO << "aeb_obs_select_occ_lon_distance_: " << aeb_select_occ_lon_distance_ - config_.vehicle_length();
    AINFO << "aeb_obs_select_occ_lat_distance_: " << aeb_select_occ_lat_distance_ ;
    AINFO << "aeb_obs_select_occ_lon_speed_: " << aeb_select_occ_lon_speed_ ;
    AINFO << "aeb_obs_select_occ_lat_speed: "  << aeb_select_occ_lat_speed_;
    AINFO << "aeb_obs_select_occ_fusn_state: "  << aeb_select_occ_fusn_state;

  /////////////////////////////////////////////////////////////

  occ_lon_speed_ = 100;
  occ_lat_speed_ = 100;
  occ_lon_distance_ = 200;
  occ_lat_distance_ = 10.0;

  const auto& occ_targets = local_view_.occ_obstacles_targets->occ_obstacles();
  if (occ_targets.size() < 2) {
    AINFO << "occ_obstacles_targets size: " << occ_targets.size()
          << ", need at least 2 for AEB target (index 1)";
    return true;
  }

  const auto& aeb_occ_obstacles = occ_targets[1];
  AINFO << "aeb_occ_obstacles_id: " << aeb_occ_obstacles.id()
        << ", points count: " << aeb_occ_obstacles.points().size();

  if(aeb_occ_obstacles.fusion_state() != -2)  
   {
    int count = 0;
    for (const auto& occ_point : aeb_occ_obstacles.points()) {
      if (occ_point.x() < occ_lon_distance_) {
        occ_lon_distance_ = occ_point.x();
        occ_lat_distance_ = occ_point.y();
        occ_lon_speed_ = aeb_occ_obstacles.velocity().x();
        occ_lat_speed_ = aeb_occ_obstacles.velocity().y();
        count++;
    }
  }
    AINFO << "occ_point_channel: " << count;
  }

  AINFO << "occ_lon_distance_raw: " << occ_lon_distance_ 
        <<",occ_lat_distance_raw: " << occ_lat_distance_;
  // RSS Model
  occ_lon_speed_ =std::clamp(occ_lon_speed_, 0.0, 100.0);
  double occ_current_distance = occ_lon_distance_ - config_.vehicle_length();

  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (2 * config_.ego_max_brake_decel());
 
  double term4 = (occ_lon_speed_ * occ_lon_speed_) /
                 (2 * config_.lead_max_brake_decel());

  double d_min = term1 + term2 - term3 + term4 + config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  AINFO << "occ_current_distance: " << occ_current_distance ;
  AINFO << "occ_lat_distance: " << occ_lat_distance_;
  AINFO << "occ_lon_speed_: " << occ_lon_speed_ ;
  AINFO << "occ_lat_speed_: "<< occ_lat_speed_;
  AINFO << "occ_d_min: " << d_min;

  double occ_relative_speed = ego_speed - occ_lon_speed_;
  
  if (occ_relative_speed < 0.01) {
    occ_relative_speed = ego_speed - occ_lon_speed_;
  }

  double occ_warning_distance =
      d_min + std::max(occ_relative_speed * config_.warning_time_threshold(), 0.5);
  
   if ((occ_current_distance - 2.0) <= 0.0) {
    occ_current_distance = 200;
  }

  double ttc = 100;

  if (occ_relative_speed >= 0.01) {
    ttc = std::fmin(occ_current_distance / occ_relative_speed,100);
  }

  AINFO << "occ_ttc: " << ttc;
  AINFO << "occ_warning_distance: " << occ_warning_distance;

  auto debug = safety->mutable_safety_control_debug();
  debug->set_occ_x(occ_lon_distance_);
  debug->set_occ_y(occ_lat_distance_);
  debug->set_occ_d_min(d_min);
  debug->set_occ_warning_distance(occ_warning_distance);

  if (occ_current_distance < occ_warning_distance) {
    occ_warning_seq_++;
  } else {
    occ_warning_seq_ = 0;
  }
  AINFO << "occ_warning_seq_: " << occ_warning_seq_;

  if (occ_warning_seq_ > config_.occ_warning_seq()) {
    AWARN << "current occ distance less than safe distance";
    if(!occ_warning_latch_)
    { occ_warning_latch_= true;
      AERROR << "occ_warning_latch_: " << occ_warning_latch_;
    }
  }
  if(occ_warning_latch_)
  {
    warning_time_ ++;
    AERROR << "warning_time_: " << warning_time_;
    bool min_warning_time = (warning_time_ > 50);
    bool warning_stop = (occ_current_distance > occ_warning_distance );
    bool warning_exit = min_warning_time && warning_stop ;
    AERROR << ",warning_stop: " << warning_stop
           << ",warning_exit: " << warning_exit;

    if(!warning_exit)
    {     
    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::WARNING);
    AERROR << "current occ distance less than FCW safe distance" ;
    }
    else{   
     occ_warning_latch_ =false;
     warning_time_ = 0;
     safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
     safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
     AERROR << "occ_fcw_exit";
    }
  }

  if (occ_current_distance < d_min) {
    occ_control_seq_++;
  } else {
    occ_control_seq_ = 0;
  }

  if (occ_control_seq_ > config_.occ_control_seq()) {
    if(!occ_brake_latch_)
    { occ_brake_latch_= true;
      AERROR << "occ_brake_latch_ " << occ_brake_latch_;
    }
  }
  if(occ_brake_latch_)
  {
    brake_time_ ++;
    AERROR << "brake_time_: " << brake_time_;
    //bool front_vehilce_leave = (aeb_obstacle.velocity().x() - ego_speed > 2/3.6);
    //bool ego_speed_stop = (ego_speed < 1); 
    bool front_vehilce_leave = (occ_current_distance > d_min);
    bool min_brake_time = (brake_time_ > 6);
    bool brake_exit = min_brake_time && front_vehilce_leave ;
    AERROR << "ego_speed: " << ego_speed <<",brake_exit: " << brake_exit;
                                                                                                                                                                                                                                                                                                                                                                                                                                      
    if(!brake_exit)
    {     
    safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
    safety->set_emergency_brake_required(config_.emergency_brake_required());
    safety->set_decelerate(config_.imminent_brake_cmd());
    safety->set_decelerate_isvalid(config_.decelerate_isvalid());
     AERROR << "current occ distance less than AEB safe distance" ;
    }
    else{   
     occ_brake_latch_ =false;
     brake_time_ = 0;
     safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
     safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
     AERROR << "  occ_aeb_exit" ;
    }
  }
  AINFO << "occ risk_level: " << safety->risk_level()
        << ",emergency_brake_required: " << safety->emergency_brake_required();

  return true;
}

}  // namespace safety
}  // namespace deepway
