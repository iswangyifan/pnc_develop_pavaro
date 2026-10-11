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
  
  safe_dist_buffer_table_.Init({
      {0.0, 1.0}, {10.0, 1.0}, {20.0, 1.0},
      {40.0, 2.0}, {60.0, 2.5}, {80.0, 3.0}
  }, LookupTable1D::ExtrapolationMode::kClamp);

  max_ego_brake_decel_table_.Init({
    {0.0, -5.0}, {10.0/3.6, -5.0}, {20.0/3.6, -5.0}, {30.0/3.6, -5.0},
    {40.0/3.6, -5.0}, {50.0/3.6, -5.0}, {60.0/3.6, -5.5},
    {70.0/3.6, -5.6}, {80.0/3.6, -5.8}, {90.0/3.6, -5.9}
  }, LookupTable1D::ExtrapolationMode::kClamp);
  return true;
}

double LonSafety::GetSafeDistanceBuffer(double relative_speed_kph) const {
  return safe_dist_buffer_table_.Lookup(relative_speed_kph);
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
  double ego_max_brake_deceleration = -6.0;

  int fcw_cip = 0;
  int aeb_cip = 0;

  double ego_speed = pnc::TruckStateProvider::speed();
  AINFO << "in_ego_speed: " << ego_speed;

  if (!local_view_.safety_related_obstacles->perception_obstacle().empty()) {

    // if(local_view_.safety_related_obstacles->perception_obstacle().size() < 6)
    // {
    //   AERROR << "safety_related_obstacles size insufficient: " 
//         << local_view_.safety_related_obstacles->perception_obstacle().size()
//         << ", need at least 6";
//   return true;
// }
    AINFO << "safety_related_obstacles count: " 
          << local_view_.safety_related_obstacles->perception_obstacle().size();
    //void Select Most Dangerous Obstacle();
    auto fcw_vehicle_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[0];     //0

    auto fcw_vru_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[2];     //2
    auto fcw_ftcb_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[4];     //4

    auto aeb_vehicle_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[1];     //1
        AINFO << " ,aeb_reldisX= " << aeb_vehicle_obstacle.position().x() - 6.5
              << " ,aeb_reldisY= " << aeb_vehicle_obstacle.position().y()
              << " ,aeb_objspdX= " << aeb_vehicle_obstacle.velocity().x()
              << " ,aeb_relspdY= " << aeb_vehicle_obstacle.velocity().y();

    auto aeb_vru_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[3];     //3
    auto aeb_ftcb_obstacle =  
        local_view_.safety_related_obstacles->perception_obstacle()[5];     //5

    // Override position/velocity with Frenet coordinates (s, l, s_dot, l_dot)
    // safety_related_obstacle_frenet_states is index-aligned with perception_obstacle()
    const auto& frenet_states = local_view_.safety_related_obstacle_frenet_states;
    AINFO << "LonSafety Frenet input: state_count=" << frenet_states.size()
          << ", obstacle_count="
          << local_view_.safety_related_obstacles->perception_obstacle().size();
    if (frenet_states.size() >= 6) {
      AINFO << "LonSafety Frenet input[1]: sl_valid="
            << frenet_states[1].sl_valid << ", velocity_valid="
            << frenet_states[1].velocity_valid << ", s="
            << frenet_states[1].s << ", l=" << frenet_states[1].l
            << ", s_dot=" << frenet_states[1].s_dot
            << ", l_dot=" << frenet_states[1].l_dot;
      // fcw_vehicle [0], aeb_vehicle [1], fcw_vru [2],
      // aeb_vru [3], fcw_ftcb [4], aeb_ftcb [5]
      decltype(&fcw_vehicle_obstacle) obs_list[] = {
          &fcw_vehicle_obstacle, &aeb_vehicle_obstacle,
          &fcw_vru_obstacle,     &aeb_vru_obstacle,
          &fcw_ftcb_obstacle,    &aeb_ftcb_obstacle};
      for (int i = 0; i < 6; ++i) {
        if (frenet_states[i].sl_valid) {
          obs_list[i]->mutable_position()->set_x(frenet_states[i].s);
          obs_list[i]->mutable_position()->set_y(frenet_states[i].l);
        }
        if (frenet_states[i].velocity_valid) {
          obs_list[i]->mutable_velocity()->set_x(frenet_states[i].s_dot);
          obs_list[i]->mutable_velocity()->set_y(frenet_states[i].l_dot);
        }
      }
      AINFO << "Frenet override applied: aeb_vehicle s=" << frenet_states[1].s - 6.5
            << " ,l=" << frenet_states[1].l
            << " ,s_dot=" << frenet_states[1].s_dot
            << " ,l_dot=" << frenet_states[1].l_dot;
    } else {
      AWARN << "Frenet override skipped: state_count=" << frenet_states.size()
            << " < 6; LonSafety keeps Cartesian obstacle coordinates.";
    }

    double fcw_vehicle_ttc = LonSafety::CalculateTTC(fcw_vehicle_obstacle,ego_speed);
    double fcw_vru_ttc = LonSafety::CalculateTTC(fcw_vru_obstacle,ego_speed);
    double fcw_ftcb_ttc = LonSafety::CalculateTTC(fcw_ftcb_obstacle,ego_speed);
    
    double aeb_vehicle_ttc = LonSafety::CalculateTTC(aeb_vehicle_obstacle,ego_speed);
    double aeb_vru_ttc = LonSafety::CalculateTTC(aeb_vru_obstacle,ego_speed);
    double aeb_ftcb_ttc = LonSafety::CalculateTTC(aeb_ftcb_obstacle,ego_speed);

    AINFO << "aeb_vehicle_ttc:" << aeb_vehicle_ttc 
          << " aeb_vehicle_distance:" << aeb_vehicle_obstacle.position().x();
    AINFO << "aeb_vru_ttc:" << aeb_vru_ttc 
          << " aeb_vru_distance:" << aeb_vru_obstacle.position().x();
    AINFO << "aeb_ftcb_ttc:" << aeb_ftcb_ttc 
          << " aeb_ftcb_distance:" << aeb_ftcb_obstacle.position().x();


    double fcw_min_ttc = std::min({fcw_vehicle_ttc,fcw_vru_ttc,fcw_ftcb_ttc});

    fcw_min_distance = max_distance;
    if (fcw_vehicle_obstacle.id() != 0 && fcw_vehicle_obstacle.position().x() != 0)
      fcw_min_distance = std::min(fcw_min_distance, fcw_vehicle_obstacle.position().x());
    if (fcw_vru_obstacle.id() != 0 && fcw_vru_obstacle.position().x() != 0)
      fcw_min_distance = std::min(fcw_min_distance, fcw_vru_obstacle.position().x());
    if (fcw_ftcb_obstacle.id() != 0 && fcw_ftcb_obstacle.position().x() != 0)
      fcw_min_distance = std::min(fcw_min_distance, fcw_ftcb_obstacle.position().x());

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
      // Distance guard: if a TTC=100 (non-closing) candidate is much closer
      // than the TTC-picked target, prefer the closer one. Prevents a close
      // FTCB/VRU from being silently ignored just because its gap is not
      // shrinking in the longitudinal frame.
      {
        constexpr double kDistGuardMargin = 5.0;  // metres
        auto consider_closer = [&](const pnc::PerceptionObstacle& cand, int idx, double ttc_val) {
          if (ttc_val == 100.0 && fcw_cip != idx && fcw_cip != 0
              && cand.id() != 0 && cand.position().x() > 0.0
              && cand.position().x() < fcw_obstacle.position().x() - kDistGuardMargin) {
            fcw_obstacle = cand;
            fcw_cip = idx;
          }
        };
        consider_closer(fcw_vehicle_obstacle, 1, fcw_vehicle_ttc);
        consider_closer(fcw_vru_obstacle,     2, fcw_vru_ttc);
        consider_closer(fcw_ftcb_obstacle,    3, fcw_ftcb_ttc);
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

    aeb_min_distance = max_distance;
    if (aeb_vehicle_obstacle.type() != 0 && aeb_vehicle_obstacle.position().x() != 0)
      aeb_min_distance = std::min(aeb_min_distance, aeb_vehicle_obstacle.position().x());
    if (aeb_vru_obstacle.type() != 0 && aeb_vru_obstacle.position().x() != 0)
      aeb_min_distance = std::min(aeb_min_distance, aeb_vru_obstacle.position().x());
    if (aeb_ftcb_obstacle.type() != 0 && aeb_ftcb_obstacle.position().x() != 0)
      aeb_min_distance = std::min(aeb_min_distance, aeb_ftcb_obstacle.position().x());
      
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
    // Distance guard: if a TTC=100 (non-closing) candidate is much closer
    // than the TTC-picked target, prefer the closer one. Prevents a close
    // FTCB/VRU from being silently ignored just because its gap is not
    // shrinking in the longitudinal frame.
    {
      constexpr double kDistGuardMargin = 5.0;  // metres
      auto consider_closer = [&](const pnc::PerceptionObstacle& cand, int idx, double ttc_val) {
        if (ttc_val == 100.0 && aeb_cip != idx && aeb_cip != 0
            && cand.id() != 0 && cand.position().x() > 0.0
            && cand.position().x() < aeb_obstacle.position().x() - kDistGuardMargin) {
          aeb_obstacle = cand;
          aeb_cip = idx;
        }
      };
      consider_closer(aeb_vehicle_obstacle, 1, aeb_vehicle_ttc);
      consider_closer(aeb_vru_obstacle,     2, aeb_vru_ttc);
      consider_closer(aeb_ftcb_obstacle,    3, aeb_ftcb_ttc);
    }

    AINFO << "aeb_cip:" << aeb_cip;
    //AINFO << "aeb_obstacle_distance:" << aeb_obstacle.position().x();
    AINFO << "aeb_min_ttc:" << aeb_min_ttc;
    //AINFO << "aeb_min_distance:" << aeb_min_distance;

    if(aeb_cip == 0)
      { aeb_obstacle.mutable_position()->set_x(max_distance);
        aeb_obstacle.set_id(Missing_obstacle_id); 
      }
    aeb_lon_distance = aeb_obstacle.position().x();
    if (aeb_cip == 3)
      { aeb_front_vehicle_speed = 0.0;
      }else{
        aeb_front_vehicle_speed = std::max(aeb_obstacle.velocity().x(), 0.0);
    }
    
    aeb_target_obstacle_id = aeb_obstacle.id();

  } else {
    AINFO << "safety_related_obstacles is empty.";
    return true;
  }

  // RSS Model
  double aeb_current_distance = aeb_lon_distance - config_.vehicle_length();
  double fcw_current_distance = fcw_lon_distance - config_.vehicle_length();

  // 根据 ego_speed 一维查表获取最大制动减速度
  ego_max_brake_deceleration = max_ego_brake_decel_table_.Lookup(ego_speed);

  double term1 = ego_speed * config_.system_response_time();
  double term2 = 0.5 * config_.ego_max_acc_limit() *
                 config_.system_response_time() *
                 config_.system_response_time();
  double speed_after_reaction =
      ego_speed + config_.system_response_time() * config_.ego_max_acc_limit();

  double term3 = (speed_after_reaction * speed_after_reaction) /
                 (ego_max_brake_deceleration * 2 );

  constexpr double kV2vLeadDecelHoldThreshold = -6.0;
  constexpr double kV2vLeadDecelHoldDuration = 5.0;
  constexpr double kV2vLeadAccelerationMin = -2.0;
  constexpr double kV2vLeadAccelerationMax = -12.0;
  const double term4_time = pnc::Time::NowInSeconds();
  const double v2v_lead_acceleration =
      aeb_obstacle.v2v_chassis_acceleration();
  const bool has_valid_v2v_lead_accel =
      aeb_obstacle.has_v2v_chassis_acceleration() &&
      std::isfinite(v2v_lead_acceleration) &&
      v2v_lead_acceleration <= kV2vLeadAccelerationMin &&
      v2v_lead_acceleration >= kV2vLeadAccelerationMax;

  if (!has_valid_v2v_lead_accel && v2v_lead_decel_hold_active_) {
    AINFO << "Clear invalid V2V lead deceleration hold: value="
          << v2v_lead_acceleration;
    v2v_lead_decel_hold_active_ = false;
    v2v_lead_decel_hold_value_ = 0.0;
    v2v_lead_decel_hold_start_time_ = 0.0;
  }

  // Keep the minimum V2V chassis deceleration observed below -6 m/s^2 for
  // five seconds. This prevents a transient V2V acceleration recovery from
  // immediately changing term4 after a severe lead-vehicle brake event.
  if (aeb_target_obstacle_id != v2v_lead_decel_hold_target_id_) {
    v2v_lead_decel_hold_active_ = false;
    v2v_lead_decel_hold_value_ = 0.0;
    v2v_lead_decel_hold_start_time_ = 0.0;
    v2v_lead_decel_hold_target_id_ = aeb_target_obstacle_id;
  }
  if (v2v_lead_decel_hold_active_ &&
      term4_time - v2v_lead_decel_hold_start_time_ >=
          kV2vLeadDecelHoldDuration) {
    AINFO << "V2V lead deceleration hold expired: value="
          << v2v_lead_decel_hold_value_ << ", elapsed="
          << term4_time - v2v_lead_decel_hold_start_time_ << "s";
    v2v_lead_decel_hold_active_ = false;
    v2v_lead_decel_hold_value_ = 0.0;
    v2v_lead_decel_hold_start_time_ = 0.0;
  }
  if (has_valid_v2v_lead_accel &&
      v2v_lead_acceleration < kV2vLeadDecelHoldThreshold) {
    if (!v2v_lead_decel_hold_active_) {
      v2v_lead_decel_hold_active_ = true;
      v2v_lead_decel_hold_value_ = v2v_lead_acceleration;
      v2v_lead_decel_hold_start_time_ = term4_time;
      AINFO << "V2V lead deceleration hold started: value="
            << v2v_lead_decel_hold_value_ << ", duration="
            << kV2vLeadDecelHoldDuration << "s";
    } else {
      v2v_lead_decel_hold_value_ =
          std::min(v2v_lead_decel_hold_value_, v2v_lead_acceleration);
    }
  }

  // Both values use a negative sign. Normally use the smaller braking
  // capability magnitude. During the severe-deceleration hold window, use
  // the most negative held V2V value directly.
  const double configured_lead_brake_decel =
      std::fabs(config_.lead_max_brake_decel());
  const bool has_valid_v2v_lead_decel = has_valid_v2v_lead_accel &&
                                        v2v_lead_acceleration < 0.0;
  const double effective_lead_brake_decel =
      v2v_lead_decel_hold_active_
          ? v2v_lead_decel_hold_value_
          : -std::max(0.1, has_valid_v2v_lead_decel
                                 ? std::min(configured_lead_brake_decel,
                                            std::fabs(v2v_lead_acceleration))
                                 : configured_lead_brake_decel);
  double term4 = (aeb_front_vehicle_speed * aeb_front_vehicle_speed) /
                 (2 * effective_lead_brake_decel);

  // 相对速度(m/s) -> km/h，取绝对值用于查表
  double relative_speed = ego_speed - aeb_front_vehicle_speed;
  double fcw_relative_speed = std::clamp(ego_speed - fcw_front_vehicle_speed, 0.1, 100.0);
  double aeb_rel_speed_kph = std::fabs(relative_speed) * 3.6;
  double aeb_safe_dist_buf = GetSafeDistanceBuffer(aeb_rel_speed_kph);

  double d_min = term1 + term2 - term3 + term4 +
                 aeb_safe_dist_buf +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  double term3_soft = (speed_after_reaction * speed_after_reaction) /
                      (2 * config_.ego_soft_brake_decel());
  double d_soft_min = term1 + term2 - term3_soft + term4 +
                      aeb_safe_dist_buf +
                      FLAGS_longitudinal_distance_buffer_for_test;
  d_soft_min = std::max(d_soft_min, 0.0);

  struct SpeedRecord {
    double timestamp;
    double speed;
    double filtered_speed;
    int obstacle_id;
  };
  static std::deque<SpeedRecord> fcw_speed_history;
  static std::deque<double> accspd_buffer;

  const double current_time = pnc::Time::NowInSeconds();

  // Clear history when target switches. The prediction model below is only
  // enabled during the first two seconds after a new target is selected.
  if (aeb_target_obstacle_id != previous_aeb_target_id_) {
    AINFO << "aeb target switched: " << previous_aeb_target_id_
          << " -> " << aeb_target_obstacle_id << ", clearing history";
    fcw_speed_history.clear();
    accspd_buffer.clear();
    previous_aeb_target_id_ = aeb_target_obstacle_id;
    aeb_target_start_time_ = current_time;
    filtered_front_vehicle_speed_ = 0.0;
    front_vehicle_accspd_ = 0.0;
    stable_deceleration_count_ = 0;
    invalid_acceleration_count_ = 0;
    front_vehicle_decel_compensation_count_ = 0;
    front_vehicle_decel_compensation_enabled_ = false;
    filtered_front_vehicle_speed_initialized_ = false;
  }

  constexpr double kNewTargetPredictionDuration = 5.0;
  const bool use_new_target_prediction =
      current_time - aeb_target_start_time_ < kNewTargetPredictionDuration;

  // Predict the relative motion for the next 0.6 seconds. The front vehicle is
  // assumed to brake at -6 m/s^2, while the ego vehicle keeps its current
  // speed during this prediction horizon.
  constexpr double kPredictionTime = 0.6;
  constexpr double kPredictedFrontVehicleDeceleration = -6.0;
  // Use the low-pass speed estimate when available. This prevents low-speed
  // target-velocity noise from directly causing AEB command oscillation. The
  // first valid frame uses the raw speed to initialize the estimate below.
  const double front_speed_for_prediction =
      use_new_target_prediction
          ? std::max(filtered_front_vehicle_speed_initialized_
                         ? filtered_front_vehicle_speed_
                         : aeb_front_vehicle_speed,
                     0.0)
          : std::max(aeb_front_vehicle_speed, 0.0);
  const double predicted_front_speed = use_new_target_prediction
                                           ? std::max(
                                                 0.0, front_speed_for_prediction +
                                                          kPredictedFrontVehicleDeceleration *
                                                              kPredictionTime)
                                           : front_speed_for_prediction;

  double front_displacement = front_speed_for_prediction * kPredictionTime;
  if (use_new_target_prediction) {
    front_displacement =
        front_speed_for_prediction * kPredictionTime +
        0.5 * kPredictedFrontVehicleDeceleration * kPredictionTime *
            kPredictionTime;
  }
  if (use_new_target_prediction && predicted_front_speed <= 0.0) {
    // The front vehicle stops before the end of the prediction horizon.
    front_displacement =
        front_speed_for_prediction * front_speed_for_prediction /
        (2.0 * std::fabs(kPredictedFrontVehicleDeceleration));
  }

  double ego_displacement = 0.0;
  double relative_displacement = 0.0;
  double predicted_relative_distance = aeb_current_distance;
  double predicted_relative_speed =
      std::max(0.0, ego_speed - aeb_front_vehicle_speed);
  if (use_new_target_prediction) {
    ego_displacement = std::max(ego_speed, 0.0) * kPredictionTime;
    relative_displacement = ego_displacement - front_displacement;
    predicted_relative_distance =
        aeb_current_distance - relative_displacement;
    predicted_relative_speed = std::max(0.0, ego_speed - predicted_front_speed);
  }

  AINFO << "AEB prediction enabled=" << use_new_target_prediction
        << ", front_speed=" << front_speed_for_prediction
        << " predicted_front_speed=" << predicted_front_speed
        << " ego_displacement=" << ego_displacement
        << " front_displacement=" << front_displacement
        << " relative_displacement=" << relative_displacement
        << " predicted_relative_distance=" << predicted_relative_distance
        << " predicted_relative_speed=" << predicted_relative_speed;

    AINFO << "aeb_obstacle_rel_x: " << aeb_current_distance;
    AINFO << "safe_distance:" << FLAGS_longitudinal_distance_buffer_for_test;
    AINFO << "aeb_obstacle_rel_y: " << aeb_obstacle.position().y();
    AINFO << "d_soft_min: " << d_soft_min << " ,d_min: " << d_min ;
    AINFO << "aeb_obstacle_speed: " << aeb_front_vehicle_speed;

    AINFO << "term1: " << term1 << " ,term2: " << term2 << " ,term3: " << term3
            << " ,term4: " << term4
            << " ,configured_lead_brake_decel: "
            << config_.lead_max_brake_decel()
            << " ,v2v_lead_acceleration: " << v2v_lead_acceleration
            << " ,v2v_lead_acceleration_valid: "
            << has_valid_v2v_lead_accel
            << " ,v2v_lead_acceleration_range: ["
            << kV2vLeadAccelerationMin << ", "
            << kV2vLeadAccelerationMax << "]"
            << " ,has_valid_v2v_lead_decel: " << has_valid_v2v_lead_decel
            << " ,v2v_lead_decel_hold_active: "
            << v2v_lead_decel_hold_active_
            << " ,v2v_lead_decel_hold_value: "
            << v2v_lead_decel_hold_value_
            << " ,effective_lead_brake_decel: "
            << effective_lead_brake_decel;

    AINFO << "aeb_rel_speed_kph: " << aeb_rel_speed_kph
          << " ,aeb_safe_dist_buf: " << aeb_safe_dist_buf;

  // Calculate front vehicle deceleration: (current_speed - speed_0.4s_ago) / 0.4
  // with 10-point moving average filter and target ID tracking
  const double kDeltaTime = 0.4;  // 0.4s lookback
  const int kFilterSize = 10;     // 10-point moving average
  constexpr double kLowSpeedFilterAlpha = 0.25;
  constexpr double kAccelerationDeadband = 0.3;
  constexpr int kStableDecelerationFrames = 3;
  constexpr int kMaxInvalidAccelerationFrames = 3;

  double front_vehicle_accspd_raw = 0.0;
  bool has_valid_acceleration_sample = false;

  // Keep estimating while the target is valid, including when its speed is
  // below 4 m/s. Low-speed noise is handled by filtering and stability checks
  // below instead of by dropping the sample entirely.
  if (aeb_cip != 0) {
    if (!filtered_front_vehicle_speed_initialized_) {
      filtered_front_vehicle_speed_ =
          std::max(aeb_front_vehicle_speed, 0.0);
      filtered_front_vehicle_speed_initialized_ = true;
    } else {
      filtered_front_vehicle_speed_ =
          kLowSpeedFilterAlpha * std::max(aeb_front_vehicle_speed, 0.0) +
          (1.0 - kLowSpeedFilterAlpha) * filtered_front_vehicle_speed_;
    }

    fcw_speed_history.push_back({current_time,
                                 aeb_front_vehicle_speed,
                                 filtered_front_vehicle_speed_,
                                 aeb_target_obstacle_id});

    // Remove entries older than 0.5s (keep some margin)
    while (!fcw_speed_history.empty() &&
           (current_time - fcw_speed_history.front().timestamp) > 0.5) {
      fcw_speed_history.pop_front();
    }

    // Find speed closest to 0.4s ago
    for (auto it = fcw_speed_history.begin(); it != fcw_speed_history.end(); ++it) {
      double dt = current_time - it->timestamp;
      if (dt >= kDeltaTime - 0.05 && dt <= kDeltaTime + 0.05 &&
          it->obstacle_id == aeb_target_obstacle_id) {
        front_vehicle_accspd_raw =
            (filtered_front_vehicle_speed_ - it->filtered_speed) /
            kDeltaTime;
        has_valid_acceleration_sample = true;
        break;
      }
    }

    if (has_valid_acceleration_sample) {
      if (std::fabs(front_vehicle_accspd_raw) < kAccelerationDeadband) {
        front_vehicle_accspd_raw = 0.0;
      }

      accspd_buffer.push_back(front_vehicle_accspd_raw);
      if (static_cast<int>(accspd_buffer.size()) > kFilterSize) {
        accspd_buffer.pop_front();
      }

      double filtered_acceleration = 0.0;
      for (const auto& value : accspd_buffer) {
        filtered_acceleration += value;
      }
      filtered_acceleration /=
          static_cast<double>(accspd_buffer.size());
      filtered_acceleration =
          std::clamp(filtered_acceleration, -7.0, 0.0);

      if (filtered_acceleration < -kAccelerationDeadband) {
        ++stable_deceleration_count_;
        invalid_acceleration_count_ = 0;
        if (stable_deceleration_count_ >= kStableDecelerationFrames) {
          front_vehicle_accspd_ = filtered_acceleration;
        }
      } else {
        stable_deceleration_count_ = 0;
        ++invalid_acceleration_count_;
      }
    } else {
      ++invalid_acceleration_count_;
    }

    if (invalid_acceleration_count_ > kMaxInvalidAccelerationFrames) {
      front_vehicle_accspd_ = 0.0;
    }
  }

  const double front_vehicle_accspd = front_vehicle_accspd_;

  constexpr double kFrontDecelerationCompensationOn = -2.5;
  constexpr double kFrontDecelerationCompensationOff = -2.2;
  constexpr int kFrontDecelerationCompensationFrames = 3;
  constexpr double kFrontDecelerationCompensationRatio = 0.2;
  constexpr double kMaxFrontDecelerationCompensation = 0.5;

  if (aeb_cip == 0) {
    front_vehicle_decel_compensation_count_ = 0;
    front_vehicle_decel_compensation_enabled_ = false;
  } else if (!front_vehicle_decel_compensation_enabled_) {
    if (front_vehicle_accspd <= kFrontDecelerationCompensationOn) {
      ++front_vehicle_decel_compensation_count_;
      if (front_vehicle_decel_compensation_count_ >=
          kFrontDecelerationCompensationFrames) {
        front_vehicle_decel_compensation_enabled_ = true;
        AINFO << "Front vehicle deceleration compensation enabled after "
              << front_vehicle_decel_compensation_count_ << " frames.";
      }
    } else {
      front_vehicle_decel_compensation_count_ = 0;
    }
  } else if (front_vehicle_accspd > kFrontDecelerationCompensationOff) {
    front_vehicle_decel_compensation_count_ = 0;
    front_vehicle_decel_compensation_enabled_ = false;
    AINFO << "Front vehicle deceleration compensation disabled: "
          << "front_vehicle_accspd=" << front_vehicle_accspd;
  }

  double front_vehicle_accspd_for_braking = front_vehicle_accspd;
  double front_vehicle_decel_compensation = 0.0;
  if (front_vehicle_decel_compensation_enabled_) {
    front_vehicle_decel_compensation = std::min(
        kMaxFrontDecelerationCompensation,
        kFrontDecelerationCompensationRatio *
            std::fabs(front_vehicle_accspd));
    front_vehicle_accspd_for_braking -= front_vehicle_decel_compensation;
  }

  AINFO << "front_vehicle_accspd_raw: " << front_vehicle_accspd_raw
        << ", front_vehicle_accspd_filtered: " << front_vehicle_accspd
        << ", front_vehicle_chassis_accel:"
        << aeb_obstacle.v2v_chassis_acceleration()
        << ", compensation_enabled: "
        << front_vehicle_decel_compensation_enabled_
        << ", compensation: " << front_vehicle_decel_compensation
        << ", front_vehicle_accspd_for_braking: "
        << front_vehicle_accspd_for_braking;

  double fcw_warning_distance =
      d_min + std::max(relative_speed * config_.warning_time_threshold(), 1.0);
  //double fcw_warning_distance_ttc = fcw_relative_speed * 2.7 ;
  
  AINFO << "warning_distance: " << fcw_warning_distance;

  // ttc

  if (aeb_current_distance < -0.5) {
    aeb_current_distance = 200;
  }

  double ttc = 100;

  if (fcw_relative_speed >= 0.01) {
    ttc = std::fmin(aeb_current_distance / fcw_relative_speed, 100);
  }

  auto debug = safety->mutable_safety_control_debug();
  debug->set_current_distance(aeb_current_distance);
  debug->set_ttc(ttc);
  debug->set_warning_distance(fcw_warning_distance);
  debug->set_target_obstacle_id(aeb_target_obstacle_id);
  debug->set_d_min(d_min);
  debug->set_aeb_cip(aeb_cip);

  debug->set_aeb_current_distance(aeb_current_distance);
  debug->set_aeb_target_obstacle_id(aeb_target_obstacle_id);

  double od_fcw_current_time = pnc::Time::NowInSeconds();
  const double kMinFcwWarningDuration = 2.0;

  if (aeb_current_distance <= fcw_warning_distance) {
    if (!od_fcw_warning_latch_) {
      od_fcw_warning_latch_ = true;
      od_fcw_warning_start_time_ = od_fcw_current_time;
    }
  }

  if (od_fcw_warning_latch_) {
    double elapsed_warning_time = od_fcw_current_time - od_fcw_warning_start_time_;
    AINFO << "FCW warning active, elapsed: " << elapsed_warning_time << "s";

    if (aeb_current_distance > fcw_warning_distance && 
        elapsed_warning_time >= kMinFcwWarningDuration) {

          AINFO << "FCW warning exit: duration " 
            << elapsed_warning_time << "s >= "
            << kMinFcwWarningDuration << "s";
      od_fcw_warning_latch_ = false;
      od_fcw_warning_start_time_ = 0.0;
      safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
    } else {
      // Keep warning (either condition still met or minimum duration not reached)
        if (aeb_current_distance > fcw_warning_distance) {
        AINFO << "FCW warning: minimum duration not reached, keep warning";
      } else {
        AINFO << "current distance less soft safe distance";
      }
        safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
        safety->set_risk_level(pnc::SafetyOutput::WARNING);
    }
  } 
  // AEB minimum braking duration: 0.6s
  double aeb_current_time = pnc::Time::NowInSeconds();
  const double kMinAebBrakeDuration = 0.6;
  double aeb_brake_decelerate_ = 0.0;

  if (aeb_current_distance <= d_min) {
    // Trigger AEB braking, latch the start time
    if (!od_aeb_brake_latch_) {
      od_aeb_brake_latch_ = true;
      od_aeb_brake_start_time_ = aeb_current_time;
      last_aeb_brake_decelerate_ = 0.0;
      last_aeb_brake_update_time_ = aeb_current_time;
    }
  }

  if (od_aeb_brake_latch_) {
    double elapsed_brake_time = aeb_current_time - od_aeb_brake_start_time_;
    AINFO << "AEB braking active, elapsed: " << elapsed_brake_time << "s";

    // Calculate braking deceleration
    const double braking_relative_speed =
        std::clamp(predicted_relative_speed, 0.0, 100.0);
    double brake_distance_ = std::max(predicted_relative_distance -
                            FLAGS_longitudinal_distance_buffer_for_test - 
                            d_min -
                            config_.system_response_time() *
                                braking_relative_speed,
                        0.1);

    brake_distance_ = std::clamp(brake_distance_, 0.1, 100.0);
    if (brake_distance_ <= 0.1 && ego_speed > 1.0) {
      // The minimum braking distance has been reached. Use the configured
      // maximum braking deceleration instead of dividing by the minimum
      // distance and producing an excessively large value.
      aeb_brake_decelerate_ = config_.imminent_brake_cmd();
    } else {
      aeb_brake_decelerate_ =
          -(braking_relative_speed * braking_relative_speed) /
          (2 * brake_distance_) + front_vehicle_accspd_for_braking;
    }
    AINFO << "aeb_brake_decelerate_:" << aeb_brake_decelerate_
          << " ,brake_distance_:" << brake_distance_
          << " ,relative_speed:" << braking_relative_speed
          << " ,front_vehicle_accspd:" << front_vehicle_accspd_for_braking
          << " , in_ego_speed:" << ego_speed
          << " ,aeb_front_vehicle_speed:" << aeb_front_vehicle_speed;

    // Negative values represent braking. Keep the command within the
    // configured braking range and prevent a positive command.
    aeb_brake_decelerate_ = std::clamp(
        aeb_brake_decelerate_, config_.imminent_brake_cmd(), -1.0) ;

    constexpr double kAebDecelerationIncreaseRate = 20.0;  // m/s^3, more braking
    constexpr double kAebDecelerationDecreaseRate = 10.0;  // m/s^3, less braking
    const double dt = std::max(
        0.0, aeb_current_time - last_aeb_brake_update_time_);
    const double min_allowed_decelerate =
        last_aeb_brake_decelerate_ - kAebDecelerationIncreaseRate * dt;
    const double max_allowed_decelerate =
        last_aeb_brake_decelerate_ + kAebDecelerationDecreaseRate * dt;
    const double requested_before_rate_limit = aeb_brake_decelerate_;
    aeb_brake_decelerate_ = std::clamp(
        aeb_brake_decelerate_, min_allowed_decelerate,
        max_allowed_decelerate);
    last_aeb_brake_decelerate_ = aeb_brake_decelerate_;
    last_aeb_brake_update_time_ = aeb_current_time;
    AINFO << "aeb_brake_decelerate_rate_limit: requested="
          << requested_before_rate_limit << " limited="
          << aeb_brake_decelerate_ << " dt=" << dt
          << " min_allowed=" << min_allowed_decelerate
          << " max_allowed=" << max_allowed_decelerate;
    AINFO << "aeb_brake_decelerate_limit_:" << aeb_brake_decelerate_;
    
    if(aeb_current_distance > d_min + 2.0) {
        aeb_brake_stop_allow_++;
      } else {
        aeb_brake_stop_allow_ = 0;
      }
    AINFO << "aeb_brake_stop_allow_: " << aeb_brake_stop_allow_;

    if (elapsed_brake_time > kMinAebBrakeDuration && aeb_brake_stop_allow_ > 5 ) {
      // Condition recovered and minimum braking duration met, exit
      AINFO << "AEB braking exit: duration " 
            << elapsed_brake_time << "s >= " 
            << kMinAebBrakeDuration << "s"
            << ", aeb_brake_stop_allow_: " << aeb_brake_stop_allow_;
            od_aeb_brake_latch_ = false;
            od_aeb_brake_start_time_ = 0.0;
            last_aeb_brake_decelerate_ = 0.0;
            last_aeb_brake_update_time_ = 0.0;
            aeb_brake_stop_allow_ = 0;
      if(!od_fcw_warning_latch_ )
        { 
            safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
            safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
        }
      else{
            safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
            safety->set_risk_level(pnc::SafetyOutput::WARNING);
        }

    } else {
      // Continue braking (condition still met or minimum duration not reached)
        safety->set_risk_type(pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK);
        safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
        AINFO << "aeb_obstacle.type: " << aeb_obstacle.type()
              << " aeb_obstacle.is_debug_obstacle(): " << aeb_obstacle.is_debug_obstacle();
        const bool is_vru = aeb_obstacle.type() == 3 || aeb_obstacle.type() == 4;
        const double ego_speed_kph = std::fabs(pnc::TruckStateProvider::speed()) * 3.6;
        const bool allow_vru_deceleration = config_.occ_control_seq() > 0.5 &&
                     ego_speed_kph < 30.0;             
        // Temporary VRU AEB enable signal; remove after dedicated config is available.
        const bool allow_deceleration =!config_.enable_check_occ_safety() &&
                    aeb_obstacle.is_debug_obstacle() != 2 &&
                   (!is_vru || allow_vru_deceleration);

      if(allow_deceleration){
        safety->set_emergency_brake_required(config_.emergency_brake_required());
        safety->set_decelerate_isvalid(config_.decelerate_isvalid());
        safety->set_decelerate(aeb_brake_decelerate_);
        AINFO << "AEB_braking_decelerate_required: " << aeb_brake_decelerate_;

      }
    }
  }
  AINFO << "risk_level: " << safety->risk_level()
        << " ,emergency_brake_required: " << safety->emergency_brake_required();
  return true;
}
template<typename T>
double LonSafety::CalculateTTC(const T& obstacle,double ego_vehspd){

    const double relative_distance = obstacle.position().x() - config_.vehicle_length();
    // Positive when ego is closing on the target (ego faster / target slower).
    const double closing_speed = ego_vehspd - obstacle.velocity().x();

    // Empty slot -> no threat.
    if (obstacle.id() == 0) {
      return 100.0;
    }
    // Already at/behind the bumper line (or passed through) -> immediate risk.
    if (relative_distance <= 0.0) {
      return 0.0;
    }
    // Non-closing (target moving away or equal speed) -> not a longitudinal threat
    // in the TTC sense; the distance-guard in CheckObsSafety still picks it up
    // if it is very close.
    if (closing_speed < 1e-6) {
      return 100.0;
    }
    return relative_distance / closing_speed;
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
      0.5) {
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
    AINFO << "aeb_obs_select_occ_lon_distance_: " 
          << aeb_select_occ_lon_distance_ - config_.vehicle_length();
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
    // Per-point Frenet states for occ_targets[1]
    const auto& frenet_all = local_view_.occ_target_frenet_states;
    bool has_frenet = (frenet_all.size() > 1 && !frenet_all[1].empty());

    // Step 1: find the point with minimum valid s (closest in Frenet)
    double min_s = 200.0;
    double min_l = 10.0;
    int min_idx = -1;
    int count = 0;

    if (has_frenet) {
      const auto& point_frenets = frenet_all[1];
      for (int j = 0; j < static_cast<int>(point_frenets.size()); ++j) {
        if (point_frenets[j].sl_valid && point_frenets[j].s < min_s) {
          min_s = point_frenets[j].s;
          min_l = point_frenets[j].l;
          min_idx = j;
        }
        count++;
      }
    }

    // Step 2: assign distance and velocity
    if (min_idx >= 0) {
      // Frenet path: use closest point's SL
      occ_lon_distance_ = min_s;
      occ_lat_distance_ = min_l;
      const auto& closest_fs = frenet_all[1][min_idx];
      AINFO << "Frenet per-point: min_s=" << min_s
            << " min_l=" << min_l
            << " s_dot=" << closest_fs.s_dot
            << " l_dot=" << closest_fs.l_dot;

      // Velocity from closest point's Frenet state
      if (closest_fs.velocity_valid) {
        occ_lon_speed_ = closest_fs.s_dot;
        occ_lat_speed_ = closest_fs.l_dot;
      } else {
        occ_lon_speed_ = aeb_occ_obstacles.velocity().x();
        occ_lat_speed_ = aeb_occ_obstacles.velocity().y();
      }
    } else {
      // Fallback: find closest Cartesian point
      for (const auto& occ_point : aeb_occ_obstacles.points()) {
        if (occ_point.x() < min_s) {
          min_s = occ_point.x();
          min_l = occ_point.y();
        }
        count++;
      }
      occ_lon_distance_ = min_s;
      occ_lat_distance_ = min_l;
      occ_lon_speed_ = aeb_occ_obstacles.velocity().x();
      occ_lat_speed_ = aeb_occ_obstacles.velocity().y();
      AINFO << "Cartesian fallback: min_x=" << min_s
            << " min_y=" << min_l;
    }

    AINFO << "occ_point_count: " << count;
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

  // OCC 相对速度(m/s) -> km/h，取绝对值用于查表
  double occ_relative_speed = ego_speed - occ_lon_speed_;
  double occ_rel_speed_kph = std::fabs(occ_relative_speed) * 3.6;
  //double occ_safe_dist_buf = GetSafeDistanceBuffer(occ_rel_speed_kph);

  double d_min = term1 + term2 - term3 + term4 + config_.safe_distance_buffer() +
                 FLAGS_longitudinal_distance_buffer_for_test;

  d_min = std::fmax(d_min, 0.0);

  AINFO << "occ_current_distance: " << occ_current_distance ;
  AINFO << "occ_lat_distance: " << occ_lat_distance_;
  AINFO << "occ_lon_speed_: " << occ_lon_speed_ ;
  AINFO << "occ_lat_speed_: "<< occ_lat_speed_;
  AINFO << "occ_d_min: " << d_min;
  // AINFO << "occ_rel_speed_kph: " << occ_rel_speed_kph
  //       << " ,occ_safe_dist_buf: " << occ_safe_dist_buf;
  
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
  debug->set_occ_x(occ_current_distance);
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
  bool od_warning_exit = false;
  if(occ_warning_latch_)
  {
    warning_time_ ++;
    AERROR << "warning_time_: " << warning_time_;
    bool min_warning_time = (warning_time_ > 20);
    bool warning_stop = (occ_current_distance > occ_warning_distance );
    od_warning_exit = min_warning_time && warning_stop && (ego_speed > 0.1);
    AERROR << ",warning_stop: " << warning_stop
           << ",warning_exit: " << od_warning_exit;

    if(!od_warning_exit)
    {     
    // safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
    // safety->set_risk_level(pnc::SafetyOutput::WARNING);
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
      // safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
      // safety->set_risk_level(pnc::SafetyOutput::IMMINENT_BRAKE);
      // safety->set_emergency_brake_required(config_.emergency_brake_required());
      // safety->set_decelerate(config_.imminent_brake_cmd());
      // safety->set_decelerate_isvalid(config_.decelerate_isvalid());
     AERROR << "current occ distance less than AEB safe distance" ;
    }else{   
      occ_brake_latch_ =false;
      brake_time_ = 0;
      if(!od_warning_exit)
        {   
          // safety->set_risk_type(pnc::SafetyOutput::LON_OCC_RISK);
          // safety->set_risk_level(pnc::SafetyOutput::WARNING);
          AERROR << "current occ distance less than FCW safe distance" ;
        } else
        {
          safety->set_risk_type(pnc::SafetyOutput::NO_RISK_TYPE);
          safety->set_risk_level(pnc::SafetyOutput::NO_RISK);
          AERROR << "  occ_aeb_exit" ;
        }
    }
  }
  AINFO << "occ risk_level: " << safety->risk_level()
        << ",emergency_brake_required: " << safety->emergency_brake_required();

  return true;
}

}  // namespace safety
}  // namespace deepway
