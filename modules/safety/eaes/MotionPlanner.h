/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// MotionPlanner.h
#ifndef SAFETY_EAES_MOTION_PLANNER_H
#define SAFETY_EAES_MOTION_PLANNER_H

#include "eaes/AES_Context.h"
#include "safety_config.pb.h"

namespace deepway {
namespace safety {

struct FreeSpacePoint {
  float x;
  float y;
};

class MotionPlanner {
 public:
  MotionPlanner() = default;
  ~MotionPlanner() = default;

  void Init(const SafetyConfig& config);

  void Plan(const AES_LineElement_T& lane_marker, float latdistlimit,
            float host_speed_mps,
            float host_curve_rad, float host_length, float host_width,
            float host_distance_to_fb, const AES_ObjElement_T& target_info,
            uint8_t direction_idx, AES_ObjElement_T* objects_info,
            uint8_t objects_num, const FreeSpacePoint* free_space_points,
            uint8_t fs_points_num, float task_period_s, float link_poly[6],
            bool& no_collision, float& transition_time,
            float& end_lat_offset_real, float& base_ttc);

 private:

  bool CheckCollision(uint16_t num_points, 
      float task_period_s, float transition_time, float cv_time, 
      const AES_LineElement_T& lane_marker, const float link_poly[6], 
      float end_state_lat_offset, float host_speed_mps,
      float host_distance_to_fb, float host_length,
      float host_width, const AES_ObjElement_T& target_info,
      bool Target_check, float safety_x, float safety_y);

  // Ego-frame lateral clearance at the planned end offset. Independent of the
  // time-series CheckCollision X-overlap, so kaes_pp_col_check_safety_dis_y
  // still rejects a too-narrow dodge when the long-horizon sample misses Y.
  bool HasEndStateLateralClearance(float end_lat_offset_ego, float host_width,
                                   const AES_ObjElement_T& target_info,
                                   float safety_y);

  void ThreatAssessment(AES_ObjElement_T& obj, float host_speed_mps,
      float host_length, float host_width,
      float lat_bias_dist, float lat_steer_time);

  void CheckStationary(AES_ObjElement_T& obj,
      float host_speed_mps, float host_length,
      float rear_buffer, float host_cv_dist,
      float host_brake_accel);

  void CheckSameDirectionOrCutIn(
      AES_ObjElement_T& obj,
      float host_speed_mps, float host_length,
      float host_cv_dist, float lat_steer_time,
      float host_brake_accel, float target_brake_accel,
      float rear_range_close, float rear_low_relvel_safe,
      float rear_relvel_up_thred, float front_relvel_up_thred);

  bool CheckRearFastVehicle(
      AES_ObjElement_T& obj,
      float host_speed_mps, float host_length,
      float lat_steer_time, float host_cv_dist,
      float rear_range_close, float rear_low_relvel_safe,
      float rear_relvel_up_thred);

  bool CheckFastDeceleration(const AES_ObjElement_T& obj,
      float host_length, bool is_fast);

  bool CheckFrontWithinSteerDist(
      AES_ObjElement_T& obj,
      float host_speed_mps,
      float host_cv_dist, float lat_steer_time,
      float host_brake_accel, float target_brake_accel) ;

  void CheckFrontBeyondSteerDist(
      AES_ObjElement_T& obj,
      float host_speed_mps,
      float host_cv_dist, float lat_steer_time,
      float host_brake_accel) ;

  float Poly(float t, const float p[6]);

  float PolyDerivative(float t, const float p[6]);

  SafetyConfig config_;
  MathUtils math_utils_; 
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_MOTION_PLANNER_H