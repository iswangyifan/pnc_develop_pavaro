/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_LON_SAFETY_H_
#define SAFETY_LON_SAFETY_H_

#include <memory>
#include <deque>
#include <string>
#include <vector>

#include "common/local_view.h"
#include "safety/common/lookup_table_1d.h"
#include "perception_obstacle.pb.h"
#include "safety_config.pb.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

class LonSafety {
 public:
  LonSafety() = default;
  ~LonSafety() = default;


 public:
  bool Init(const std::string& proto_config_file_path);
  bool Process(const LocalView& local_view, pnc::SafetyOutput* const safety);
  typedef enum {
    INHIBIT_BIT_VEHICLE_SPEED    = (1U << 0U),
    INHIBIT_BIT_GEAR             = (1U << 1U),
    INHIBIT_BIT_EBS_NORMAL       = (1U << 2U),
    INHIBIT_BIT_DOOR_CLOSED      = (1U << 3U),
    INHIBIT_BIT_DRIVER_BELT      = (1U << 4U),
    INHIBIT_BIT_SAME_TARGET      = (1U << 5U),
    INHIBIT_BIT_ROLLOVER_RISK    = (1U << 6U),
    INHIBIT_BIT_LAT_ACCEL        = (1U << 7U),
    INHIBIT_BIT_STEER_ANGLE      = (1U << 8U),
    INHIBIT_BIT_TURN_SIGNAL      = (1U << 9U),
    INHIBIT_BIT_YAW_RATE         = (1U << 10U)
} InhibitBitDef_e;
  typedef struct {
    bool vehicle_speed;
    bool gear;
    bool ebs_normal;
    bool door_closed;
    bool driver_belt;
    bool same_target;
    bool rollover_risk;
    bool lat_accel;
    bool steer_angle;
    bool turn_signal;
    bool yaw_rate;
} InhibitCondInfo_t;


 private:
  bool CheckObsSafety(pnc::SafetyOutput* const safety);
  bool CheckOccSafety(pnc::SafetyOutput* const safety);
  template<typename T>
  double CalculateTTC(const T& obstacle, double ego_speed);
  bool CheckInhibitNum(pnc::SafetyOutput* safety);
  uint32_t FCW_CalInhibitMask(const InhibitCondInfo_t &inhibit);  
  //uint32_t AEB_CalcInhibitMask(const InhibitCondInfo_t *pstCond);

  // 根据相对速度(km/h)查表获取安全距离buffer(线性插值)
  // 相对速度表: [0, 10, 20, 40, 60, 80] km/h
  // 安全距离表: [1,  1,  1,  2,  2.5, 3] m
  double GetSafeDistanceBuffer(double relative_speed_kph) const;

  // 相对速度-安全距离buffer 一维查表
  LookupTable1D safe_dist_buffer_table_;
  LookupTable1D max_ego_brake_decel_table_;

 private:
  SafetyConfig config_;
  LocalView local_view_;
  pnc::PerceptionObstacle fcw_obstacle;
  pnc::PerceptionObstacle aeb_obstacle;

  double occ_lon_distance_ = 200.0;
  double occ_lat_distance_ = 10.0;
  double occ_lon_speed_ = 100;
  double occ_lat_speed_ = 100;

  uint32_t occ_warning_seq_ = 0;
  uint32_t occ_control_seq_ = 0;
  bool occ_brake_latch_ = false;
  uint32_t brake_time_ = 0;
  bool occ_warning_latch_ = false;
  uint32_t warning_time_ = 0;
  uint32_t aeb_brake_stop_allow_ = 0;


  // AEB obs minimum braking duration
  bool od_aeb_brake_latch_ = false;
  double od_aeb_brake_start_time_ = 0.0;
  double last_aeb_brake_decelerate_ = 0.0;
  double last_aeb_brake_update_time_ = 0.0;

  // FCW minimum warning duration
  bool od_fcw_warning_latch_ = false;
  double od_fcw_warning_start_time_ = 0.0;

  // Low-speed front-vehicle deceleration estimation state.
  double filtered_front_vehicle_speed_ = 0.0;
  double front_vehicle_accspd_ = 0.0;
  int stable_deceleration_count_ = 0;
  int invalid_acceleration_count_ = 0;
  int front_vehicle_decel_compensation_count_ = 0;
  bool front_vehicle_decel_compensation_enabled_ = false;
  bool v2v_lead_decel_hold_active_ = false;
  double v2v_lead_decel_hold_value_ = 0.0;
  double v2v_lead_decel_hold_start_time_ = 0.0;
  int v2v_lead_decel_hold_target_id_ = 9999;
  int previous_aeb_target_id_ = 9999;
  double aeb_target_start_time_ = 0.0;
  bool filtered_front_vehicle_speed_initialized_ = false;

 public:
  void Reset() {
    od_aeb_brake_latch_ = false;
    od_aeb_brake_start_time_ = 0.0;
    last_aeb_brake_decelerate_ = 0.0;
    last_aeb_brake_update_time_ = 0.0;
    od_fcw_warning_latch_ = false;
    od_fcw_warning_start_time_ = 0.0;
    aeb_brake_stop_allow_ = 0;
    occ_brake_latch_ = false;
    occ_warning_latch_ = false;
    brake_time_ = 0;
    warning_time_ = 0;
    occ_warning_seq_ = 0;
    occ_control_seq_ = 0;
    filtered_front_vehicle_speed_ = 0.0;
    front_vehicle_accspd_ = 0.0;
    stable_deceleration_count_ = 0;
    invalid_acceleration_count_ = 0;
    front_vehicle_decel_compensation_count_ = 0;
    front_vehicle_decel_compensation_enabled_ = false;
    v2v_lead_decel_hold_active_ = false;
    v2v_lead_decel_hold_value_ = 0.0;
    v2v_lead_decel_hold_start_time_ = 0.0;
    v2v_lead_decel_hold_target_id_ = 9999;
    previous_aeb_target_id_ = 9999;
    aeb_target_start_time_ = 0.0;
    filtered_front_vehicle_speed_initialized_ = false;
  }
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_LON_SAFETY_H_
