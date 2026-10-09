/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_COMMON_RISK_LON_BRAKE_DECEL_H_
#define SAFETY_GUARDIAN_COMMON_RISK_LON_BRAKE_DECEL_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "common/risk/risk_evidence.h"
#include "common/world/world_model.h"

namespace deepway {
namespace safety_guardian {

constexpr double kLonBrakeResponseTimeSec = 0.4;
constexpr double kLonBrakeMinBrakeDistanceM = 0.1;
constexpr double kLonBrakeMaxBrakeDistanceM = 100.0;
constexpr double kLonBrakeMinLeadSpeedMps = -2.0;
constexpr double kLonBrakeMinLeadAccelMps2 = -7.0;
constexpr double kLonBrakeAccelDeadbandMps2 = 0.3;
constexpr double kLonBrakeUnsetGapSentinel = 1.0e8;

// Unclamped avoidance decel. Command clamp is applied later via capability.
struct LonBrakeKinematics {
  bool valid = false;
  double gap_m = 0.0;
  double v_lead_mps = 0.0;
  double v_rel_mps = 0.0;
  double safety_dist_m = 0.0;
  double s_brake_m = 0.0;
  double a_kin_mps2 = 0.0;
  double a_lead_mps2 = 0.0;
  double a_req_mps2 = 0.0;
  bool s_brake_at_min = false;
};

inline double LeadSpeedAlongEgoHeadingMps(double vx, double vy,
                                          double heading) {
  const double lead = vx * std::cos(heading) + vy * std::sin(heading);
  if (!std::isfinite(lead)) {
    return 0.0;
  }
  return std::max(kLonBrakeMinLeadSpeedMps, lead);
}

// Signed lead accel along ego heading. Only braking (negative) is used.
inline double LeadAccelAlongEgoHeadingMps(double ax, double ay, double heading,
                                          bool has_acceleration) {
  if (!has_acceleration) {
    return 0.0;
  }
  const double a_lead = ax * std::cos(heading) + ay * std::sin(heading);
  if (!std::isfinite(a_lead)) {
    return 0.0;
  }
  const double clamped =
      std::max(kLonBrakeMinLeadAccelMps2, std::min(0.0, a_lead));
  if (std::fabs(clamped) < kLonBrakeAccelDeadbandMps2) {
    return 0.0;
  }
  return clamped;
}

// Half-size of the obstacle AABB along the path tangent. Same formula as
// enrichment soft TTC (`ObstacleLongitudinalHalfExtent`).
inline double ObstacleLongitudinalHalfExtentM(double heading_rel_rad,
                                              double length, double width) {
  const double half_l = std::max(0.0, length) * 0.5;
  const double half_w = std::max(0.0, width) * 0.5;
  return std::abs(half_l * std::cos(heading_rel_rad)) +
         std::abs(half_w * std::sin(heading_rel_rad));
}

// Current bumper-to-bumper gap: ego front bumper to the near (rear) face of
// the obstacle box. `SL_s` / `x` are the obstacle center. Do not use future
// overlap `path_s`.
inline double FrontHardBrakeGapM(const WorldModelObstacle& obstacle,
                                 double ego_front_offset_m) {
  const double front = std::max(0.0, ego_front_offset_m);
  if (std::isfinite(obstacle.sl_coordinate.SL_s)) {
    const double heading_rel =
        obstacle.heading - obstacle.sl_coordinate.path_heading;
    const double half = ObstacleLongitudinalHalfExtentM(
        heading_rel, obstacle.length, obstacle.width);
    return obstacle.sl_coordinate.SL_s - front - half;
  }
  if (!std::isfinite(obstacle.x)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double half = ObstacleLongitudinalHalfExtentM(
      obstacle.heading, obstacle.length, obstacle.width);
  return obstacle.x - front - half;
}

// Stop residual d_s from the configured relative-speed table. Empty or
// mismatched tables fall back to RssSafeDistanceBufferM (same default).
inline double LonBrakeSafetyDistM(double v_rel_mps,
                                  const std::vector<double>& speed_kph,
                                  const std::vector<double>& dist_m) {
  if (speed_kph.size() != dist_m.size() || speed_kph.empty()) {
    return RssSafeDistanceBufferM(v_rel_mps * 3.6);
  }
  return std::max(0.0, PiecewiseClampLookup(
                           speed_kph.data(), dist_m.data(),
                           static_cast<int>(speed_kph.size()), v_rel_mps * 3.6));
}

inline LonBrakeKinematics ComputeLonBrakeKinematics(
    double ego_speed_mps, double heading, double vx, double vy, double ax,
    double ay, bool has_acceleration, double gap_m,
    const std::vector<double>& safety_dist_speed_kph = {},
    const std::vector<double>& safety_dist_m = {},
    double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec) {
  LonBrakeKinematics out;
  const bool gap_valid =
      std::isfinite(gap_m) && gap_m >= 0.0 && gap_m < kLonBrakeUnsetGapSentinel;
  if (!gap_valid) {
    return out;
  }
  const double ego_speed = std::max(0.0, ego_speed_mps);
  out.gap_m = gap_m;
  out.v_lead_mps = LeadSpeedAlongEgoHeadingMps(vx, vy, heading);
  out.v_rel_mps = std::max(0.0, ego_speed - out.v_lead_mps);
  out.safety_dist_m =
      LonBrakeSafetyDistM(out.v_rel_mps, safety_dist_speed_kph, safety_dist_m);
  const double response_time =
      (std::isfinite(response_time_sec) && response_time_sec >= 0.0)
          ? response_time_sec
          : kLonBrakeResponseTimeSec;
  double brake_distance =
      gap_m - out.safety_dist_m - response_time * out.v_rel_mps;
  brake_distance = std::min(kLonBrakeMaxBrakeDistanceM,
                            std::max(kLonBrakeMinBrakeDistanceM, brake_distance));
  out.s_brake_m = brake_distance;
  out.s_brake_at_min =
      brake_distance <= kLonBrakeMinBrakeDistanceM + 1.0e-9;
  out.a_kin_mps2 = (out.v_rel_mps * out.v_rel_mps) / (2.0 * brake_distance);
  out.a_lead_mps2 =
      LeadAccelAlongEgoHeadingMps(ax, ay, heading, has_acceleration);
  out.a_req_mps2 = out.a_kin_mps2 - out.a_lead_mps2;
  const double gain =
      (std::isfinite(decel_gain) && decel_gain > 0.0) ? decel_gain : 1.0;
  out.a_req_mps2 *= gain;
  out.valid = std::isfinite(out.a_req_mps2);
  return out;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_LON_BRAKE_DECEL_H_
