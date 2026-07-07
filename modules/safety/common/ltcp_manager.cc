/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ltcp_manager.h"

#include <cmath>

#include "common/logger.h"

namespace deepway {
namespace safety {

namespace {

constexpr double kRearTtcSuppressThresholdSec = 5.0;
constexpr double kRearMinClosingSpeedMps = 0.1;
constexpr double kRearMinPositionXM = -0.5;
constexpr double kRearTtcNoThreatSec = 100.0;

const char* LtcpStateName(LtcpState state) {
  switch (state) {
    case LtcpState::NONE:    return "NONE";
    case LtcpState::WARNING: return "WARNING";
    case LtcpState::ACTIVE:  return "ACTIVE";
    case LtcpState::BILATERAL_ACTIVE: return "BILATERAL_ACTIVE";
  }
  return "UNKNOWN";
}

double ComputeRearTtcSec(const LtcpObstacleInfo& obs) {
  // Rear TTC uses relative motion in ego frame.
  // Only consider true rear objects that are closing on ego.
  if (!obs.valid || obs.x_m >= kRearMinPositionXM ||
      obs.vx_mps <= kRearMinClosingSpeedMps) {
    return kRearTtcNoThreatSec;
  }
  return -obs.x_m / obs.vx_mps;
}

}  // namespace

// static
LtcpObstacleInfo LtcpManager::ExtractObstacle(
    const pnc::EmpncObstacles& obs, int index) {
  LtcpObstacleInfo info;
  if (index < 0 || index >= obs.perception_obstacle_size()) {
    return info;  // valid=false
  }
  const auto& o = obs.perception_obstacle(index);
  if (o.id() == 0) {
    return info;  // valid=false, id==0 means no object
  }
  info.valid = true;
  info.id    = o.id();
  info.x_m   = o.position().x();
  info.y_m   = o.position().y();
  info.vx_mps = o.velocity().x();
  return info;
}

void LtcpManager::Update(const pnc::EmpncObstacles& safety_related_obstacles) {
  // Safety related obstacle index mapping:
  //   [12] rear-left  warning target
  //   [13] rear-left  braking  target
  //   [14] rear-right warning target
  //   [15] rear-right braking  target
  constexpr int kIdxRearLeftWarn  = 12;
  constexpr int kIdxRearLeftBrake = 13;
  constexpr int kIdxRearRightWarn  = 14;
  constexpr int kIdxRearRightBrake = 15;

  const auto rear_left_warn  = ExtractObstacle(safety_related_obstacles, kIdxRearLeftWarn);
  const auto rear_left_brake = ExtractObstacle(safety_related_obstacles, kIdxRearLeftBrake);
  const auto rear_right_warn  = ExtractObstacle(safety_related_obstacles, kIdxRearRightWarn);
  const auto rear_right_brake = ExtractObstacle(safety_related_obstacles, kIdxRearRightBrake);

    const LtcpObstacleInfo left_rep =
      rear_left_brake.valid ? rear_left_brake : rear_left_warn;
    const LtcpObstacleInfo right_rep =
      rear_right_brake.valid ? rear_right_brake : rear_right_warn;

    const double left_rear_ttc_sec = ComputeRearTtcSec(left_rep);
    const double right_rear_ttc_sec = ComputeRearTtcSec(right_rep);
    output_.min_rear_ttc_sec = std::fmin(left_rear_ttc_sec, right_rear_ttc_sec);
    output_.ttc_based_suppression =
      (left_rear_ttc_sec < kRearTtcSuppressThresholdSec) ||
      (right_rear_ttc_sec < kRearTtcSuppressThresholdSec);

  // Determine per-side threat level: braking-class (ACTIVE) > warning-class (WARNING)
  const LtcpState left_threat =
      rear_left_brake.valid ? LtcpState::ACTIVE :
      rear_left_warn.valid  ? LtcpState::WARNING :
                              LtcpState::NONE;

  const LtcpState right_threat =
      rear_right_brake.valid ? LtcpState::ACTIVE :
      rear_right_warn.valid  ? LtcpState::WARNING :
                               LtcpState::NONE;

  // Select the dominant side: higher threat wins.
  // On a tie, pick the laterally closer obstacle (smaller |y_m|).
  bool dominant_is_left = false;
  if (left_threat == LtcpState::ACTIVE && right_threat == LtcpState::ACTIVE) {
    // Bilateral rear braking threat: suppress steering direction selection.
    if (rear_left_brake.valid && rear_right_brake.valid) {
      dominant_is_left =
          (std::fabs(rear_left_brake.y_m) < std::fabs(rear_right_brake.y_m));
    } else {
      dominant_is_left = rear_left_brake.valid;
    }

    output_.state = LtcpState::BILATERAL_ACTIVE;
    output_.dominant_obstacle = dominant_is_left ? rear_left_brake : rear_right_brake;
    output_.intervention_direction = 0.0;
    output_.allow_steering = false;
    output_.both_sides_active = true;
    output_.hmi_alert_type = 3;

    AINFO << "ltcp summary:"
          << " left_threat=" << LtcpStateName(left_threat)
          << " right_threat=" << LtcpStateName(right_threat)
          << " dominant=" << (dominant_is_left ? "left" : "right")
          << " state=" << LtcpStateName(output_.state)
          << " intervention_direction=" << output_.intervention_direction
          << " allow_steering=" << output_.allow_steering
          << " both_sides_active=" << output_.both_sides_active
          << " min_rear_ttc_sec=" << output_.min_rear_ttc_sec
          << " ttc_based_suppression=" << output_.ttc_based_suppression
          << " dominant_id=" << output_.dominant_obstacle.id
          << " dominant_x=" << output_.dominant_obstacle.x_m
          << " dominant_y=" << output_.dominant_obstacle.y_m;
    return;
  } else if (left_threat > right_threat) {
    dominant_is_left = true;
  } else if (left_threat < right_threat) {
    dominant_is_left = false;
  } else {
    // Equal threat: compare lateral proximity.
    // For rear-left the representative obstacle is the braking one if valid,
    // else the warning one; same logic for rear-right.
    if (left_rep.valid && right_rep.valid) {
      dominant_is_left = (std::fabs(left_rep.y_m) < std::fabs(right_rep.y_m));
    } else if (left_rep.valid) {
      dominant_is_left = true;
    } else {
      dominant_is_left = false;
    }
  }

  output_.state = (left_threat > right_threat)
                      ? left_threat
                      : (right_threat > left_threat ? right_threat : left_threat);
  output_.both_sides_active = false;

  // Select dominant obstacle info for logging / future use.
  if (output_.state == LtcpState::NONE) {
    output_.dominant_obstacle = LtcpObstacleInfo{};
    output_.intervention_direction = 0.0;
    output_.allow_steering  = false;
    output_.hmi_alert_type  = 0;
  } else {
    if (dominant_is_left) {
      output_.dominant_obstacle =
          rear_left_brake.valid ? rear_left_brake : rear_left_warn;
      // Rear-left threat: steer RIGHT to increase clearance.
      output_.intervention_direction = -1.0;
    } else {
      output_.dominant_obstacle =
          rear_right_brake.valid ? rear_right_brake : rear_right_warn;
      // Rear-right threat: steer LEFT to increase clearance.
      output_.intervention_direction = 1.0;
    }
    output_.allow_steering  = (output_.state == LtcpState::ACTIVE);
    output_.hmi_alert_type  = static_cast<int>(output_.state);
  }

  AINFO << "ltcp summary:"
        << " left_threat=" << LtcpStateName(left_threat)
        << " right_threat=" << LtcpStateName(right_threat)
        << " dominant=" << (dominant_is_left ? "left" : "right")
        << " state=" << LtcpStateName(output_.state)
        << " intervention_direction=" << output_.intervention_direction
        << " allow_steering=" << output_.allow_steering
      << " both_sides_active=" << output_.both_sides_active
        << " min_rear_ttc_sec=" << output_.min_rear_ttc_sec
        << " ttc_based_suppression=" << output_.ttc_based_suppression
        << " dominant_id=" << output_.dominant_obstacle.id
        << " dominant_x=" << output_.dominant_obstacle.x_m
        << " dominant_y=" << output_.dominant_obstacle.y_m;
}

}  // namespace safety
}  // namespace deepway
