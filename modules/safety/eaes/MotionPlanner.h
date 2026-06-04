/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// MotionPlanner.h
#ifndef SAFETY_EAES_MOTION_PLANNER_H
#define SAFETY_EAES_MOTION_PLANNER_H

#include "eaes/AES_Context.h"
#include "eaes/BusDefines.h"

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

  void Plan(const AES_LineElement_T& lane_marker, float latdistlimit,
            const CalibrationParams& cal, float host_speed_mps,
            float host_curve_rad, float host_length, float host_width,
            float host_distance_to_fb, const AES_ObjElement_T& target_info,
            uint8_t direction_idx, AES_ObjElement_T* objects_info,
            uint8_t objects_num, const FreeSpacePoint* free_space_points,
            uint8_t fs_points_num, float task_period_s, float link_poly[6],
            bool& no_collision, float& transition_time,
            float& end_state_lat_offset, float& base_ttc);

 private:

  bool CheckCollision(uint16_t num_points, float task_period_s,
                      float lat_dist_to_lane, float cv_time,
                      const AES_LineElement_T& lane_marker,
                      const float link_poly[6], float host_speed_mps,
                      float host_distance_to_fb, float host_length,
                      float host_width, const AES_ObjElement_T& target_info,
                      float safety_x, float safety_y);

  void ThreatAssessment(AES_ObjElement_T& obj, float host_speed_mps,
                        float host_length, float host_width,
                        float lat_bias_dist, float lat_steer_time);
  MathUtils math_utils_; 
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_MOTION_PLANNER_H