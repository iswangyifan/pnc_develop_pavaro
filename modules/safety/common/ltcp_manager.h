/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LTCP_MANAGER_H_
#define SAFETY_COMMON_LTCP_MANAGER_H_

#include "empnc_obstacles.pb.h"

namespace deepway {
namespace safety {

// Lateral Tail Collision Prevention (LTCP) obstacle indices in
// safety_related_obstacles (perception_em_msgs::msg::EmObstacles):
//   [8]  front-left  warning target
//   [9]  front-left  braking  target
//   [10] front-right warning target
//   [11] front-right braking  target
//   [12] rear-left  warning target
//   [13] rear-left  braking  target
//   [14] rear-right warning target
//   [15] rear-right braking  target
// An entry is considered valid when id != 0.

enum class LtcpState {
  NONE    = 0,  // no rear lateral threat
  WARNING = 1,  // warning-class target present on at least one side
  ACTIVE  = 2,  // braking-class target present on at least one side
  BILATERAL_ACTIVE = 3,  // braking-class targets present on both sides
};

struct LtcpObstacleInfo {
  bool   valid = false;
  int    id    = 0;
  double x_m   = 0.0;  // longitudinal distance in vehicle frame (positive forward)
  double y_m   = 0.0;  // lateral distance in vehicle frame (positive left)
  double vx_mps = 0.0;  // relative longitudinal speed in vehicle frame
  double ax_mps = 0.0;  // longitudinal acceleration in vehicle frame
  double half_width  = 0.5;  // half width for bounding box
  double half_length = 0.5;  // half length for bounding box
};

struct LtcpOutput {
  LtcpState        state                = LtcpState::NONE;
  double           intervention_direction = 0.0;  // +1.0=steer left, -1.0=steer right
  bool             allow_steering       = false;
  bool             both_sides_active    = false;
  bool             ttc_based_suppression = false;
  double           min_rear_ttc_sec     = 100.0;
  int              hmi_alert_type       = 0;      // 0=none, 1=warning, 2=active, 3=bilateral_active
  LtcpObstacleInfo dominant_obstacle;
  // Front LTCP fields (indices 8-11 for active triggering)
  bool             front_triggered            = false;
  double           front_intervention_direction = 0.0;
  double           front_min_ttc_sec          = 100.0;
  LtcpObstacleInfo front_dominant;
};

// LtcpManager parses safety_related_obstacles from LocalView and computes
// a threat level and steer-away direction for rear lateral objects.
// It does NOT write into SafetyOutput — callers use output() for logging
// and future actuation integration.
class LtcpManager {
 public:
  LtcpManager() = default;
  ~LtcpManager() = default;

  // Update with the latest safety_related_obstacles proto.
  // ego_speed_mps, ego_accel_mpss, ego_front_offset_m are used for
  // front-target TTC calculation.
  void Update(const pnc::EmpncObstacles& safety_related_obstacles,
              double ego_speed_mps, double ego_accel_mpss,
              double ego_front_offset_m,
              double front_ttc_max_sec);

  // Access the result of the most recent Update() call.
  const LtcpOutput& output() const { return output_; }

 private:
  // Extract obstacle info from a specific index in the repeated field.
  // Returns invalid LtcpObstacleInfo if index is out of range or id == 0.
  static LtcpObstacleInfo ExtractObstacle(
      const pnc::EmpncObstacles& obs, int index);

  LtcpOutput output_{};
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LTCP_MANAGER_H_
