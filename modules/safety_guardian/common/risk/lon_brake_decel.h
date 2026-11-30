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
#include "common/types/ego_state.h"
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
// Leave room for the primary driver's lead-following stop target.
constexpr double kPlatoonLeadSafetyDistReductionM = 0.5;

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
  // A braking lead that stops before the relative closest approach: a_req
  // comes from both stopping distances (a_stop) instead of a_kin - a_lead.
  bool lead_stop_bound = false;
  double s_stop_m = 0.0;
  double a_stop_mps2 = 0.0;
};

// Ego and obstacle use the reference tangent at their respective positions.
inline double EgoLongitudinalSpeedMps(
    const EgoState& ego, double speed_mps,
    const WorldModelObstacle::SL_Coordinate& sl) {
  const double heading = sl.valid ? sl.ego_path_heading : ego.loc_heading;
  const double delta = ego.loc_heading - heading;
  return speed_mps * std::cos(delta) - ego.lateral_speed_mps * std::sin(delta);
}

inline double EgoLongitudinalAccelMps2(
    const EgoState& ego, const WorldModelObstacle::SL_Coordinate& sl) {
  const double heading = sl.valid ? sl.ego_path_heading : ego.loc_heading;
  const double delta = ego.loc_heading - heading;
  return ego.acceleration_mps2 * std::cos(delta) -
      ego.lateral_acceleration_mps2 * std::sin(delta);
}

inline double ObstacleLongitudinalSpeedMps(
    const WorldModelObstacle& obstacle, double fallback_heading) {
  if (obstacle.sl_coordinate.valid) return obstacle.sl_coordinate.SL_s_dot;
  return obstacle.vx * std::cos(fallback_heading) +
      obstacle.vy * std::sin(fallback_heading);
}

inline double ObstacleLongitudinalAccelMps2(
    const WorldModelObstacle& obstacle, double fallback_heading) {
  const double heading = obstacle.sl_coordinate.valid
      ? obstacle.sl_coordinate.path_heading : fallback_heading;
  if (obstacle.speed_accel_filter.valid) {
    return obstacle.speed_accel_filter.accel_mps2 *
        std::cos(std::atan2(obstacle.vy, obstacle.vx) - heading);
  }
  if (!obstacle.has_acceleration) return 0.0;
  return obstacle.ax * std::cos(heading) + obstacle.ay * std::sin(heading);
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

// Signed longitudinal gap of the contour point closest to the path origin.
// Closeness is sqrt(s^2 + l^2); gap_m itself is that point's station minus
// the front bumper station. No future overlap path_s is used. The legacy
// approximation is only for inputs that have not been enriched.
inline double FrontHardBrakeGapM(const WorldModelObstacle& obstacle,
                                 double ego_front_offset_m) {
  if (obstacle.front_gap.evaluated) {
    return obstacle.front_gap.valid
               ? obstacle.front_gap.gap_m
               : std::numeric_limits<double>::quiet_NaN();
  }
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

// Frenet gap from the active rear bumper to the obstacle's forward face.
// ego_rear_x is that bumper in the ego frame (negative; trailer rear when
// jointed). SL_s is the obstacle center, s = 0 at the ego origin.
inline double RearApproachGapM(const WorldModelObstacle& obstacle,
                               double ego_rear_x) {
  if (!std::isfinite(obstacle.sl_coordinate.SL_s) ||
      !std::isfinite(ego_rear_x)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double heading_rel =
      obstacle.heading - obstacle.sl_coordinate.path_heading;
  const double half = ObstacleLongitudinalHalfExtentM(
      heading_rel, obstacle.length, obstacle.width);
  return ego_rear_x - (obstacle.sl_coordinate.SL_s + half);
}

// Absolute near-point station, for lead-bound comparisons; this is not a gap.
inline double FrontObstacleNearSM(const WorldModelObstacle& obstacle) {
  if (obstacle.front_gap.evaluated) {
    return obstacle.front_gap.valid
               ? obstacle.front_gap.near_s
               : std::numeric_limits<double>::quiet_NaN();
  }
  return FrontHardBrakeGapM(obstacle, 0.0);
}

// Stop residual d_s from the configured relative-speed table. Empty or
// mismatched tables fall back to RssSafeDistanceBufferM (same default).
// Only the designated platoon lead uses d_s - 0.5m, clamped at zero.
inline double LonBrakeSafetyDistM(double v_rel_mps,
                                  const std::vector<double>& speed_kph,
                                  const std::vector<double>& dist_m,
                                  bool is_platoon_lead = false) {
  double safety_dist_m = 0.0;
  if (speed_kph.size() != dist_m.size() || speed_kph.empty()) {
    safety_dist_m = RssSafeDistanceBufferM(v_rel_mps * 3.6);
  } else {
    safety_dist_m = PiecewiseClampLookup(speed_kph.data(), dist_m.data(),
                                         static_cast<int>(speed_kph.size()),
                                         v_rel_mps * 3.6);
  }
  return std::max(
      0.0, safety_dist_m -
               (is_platoon_lead ? kPlatoonLeadSafetyDistReductionM : 0.0));
}

inline LonBrakeKinematics ComputeLonBrakeKinematics(
    double ego_speed_mps, double lead_speed_mps, double lead_accel_mps2,
    bool has_acceleration, double gap_m,
    const std::vector<double>& safety_dist_speed_kph = {},
    const std::vector<double>& safety_dist_m = {}, double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec,
    bool is_platoon_lead = false, double ego_accel_mps2 = 0.0,
    double response_decel_credit_cap_mps2 = 4.0) {
  LonBrakeKinematics out;
  const bool gap_valid =
      std::isfinite(gap_m) && gap_m >= 0.0 && gap_m < kLonBrakeUnsetGapSentinel;
  if (!gap_valid) {
    return out;
  }
  const double ego_speed = std::max(0.0, ego_speed_mps);
  out.gap_m = gap_m;
  out.v_lead_mps = std::isfinite(lead_speed_mps)
                       ? std::max(kLonBrakeMinLeadSpeedMps, lead_speed_mps)
                       : 0.0;
  out.v_rel_mps = std::max(0.0, ego_speed - out.v_lead_mps);
  out.safety_dist_m = LonBrakeSafetyDistM(out.v_rel_mps, safety_dist_speed_kph,
                                          safety_dist_m, is_platoon_lead);
  const double response_time =
      (std::isfinite(response_time_sec) && response_time_sec >= 0.0)
          ? response_time_sec
          : kLonBrakeResponseTimeSec;
  if (has_acceleration && std::isfinite(lead_accel_mps2)) {
    out.a_lead_mps2 = std::clamp(lead_accel_mps2, kLonBrakeMinLeadAccelMps2, 0.0);
    if (std::abs(out.a_lead_mps2) < kLonBrakeAccelDeadbandMps2) {
      out.a_lead_mps2 = 0.0;
    }
  }
  const double lead_decel = -out.a_lead_mps2;
  const bool lead_braking = lead_decel > 0.0 && out.v_lead_mps > 0.0;
  const double lead_stop_time =
      lead_braking ? out.v_lead_mps / lead_decel : 0.0;
  // Evaluate pure kinematics for a given response delay `rt` (0 for no-delay
  // baseline, `response_time` for build-up delay).
  auto eval_with_delay = [&](double rt, double ego_accel_used) {
    LonBrakeKinematics res = out;
    const double ego_rt = ego_accel_used < 0.0
        ? std::min(rt, ego_speed / -ego_accel_used) : rt;
    const double ego_resp_dist = ego_speed * ego_rt +
        0.5 * ego_accel_used * ego_rt * ego_rt;
    const double ego_speed_after =
        std::max(0.0, ego_speed + ego_accel_used * ego_rt);
    const double lead_rt = lead_braking
        ? std::min(rt, lead_stop_time) : rt;
    const double lead_resp_dist = res.v_lead_mps * lead_rt -
        (lead_braking ? 0.5 * lead_decel * lead_rt * lead_rt : 0.0);
    const double lead_speed_after = lead_braking
        ? std::max(0.0, res.v_lead_mps - lead_decel * lead_rt)
        : res.v_lead_mps;
    const double v_rel_after = ego_speed_after - lead_speed_after;
    // Preserve the existing non-braking opening policy: do not credit extra
    // space from a faster target pulling away during the response time.
    const double response_closing = ego_resp_dist - lead_resp_dist;
    const double room = gap_m - res.safety_dist_m -
        (lead_braking ? response_closing : std::max(0.0, response_closing));
    // Relative motion closes to zero speed after 2 * room / v_rel; if the lead
    // stops first (or the gap is opening), the closest approach is at rest.
    // Exhausted room keeps the relative branch and its s_brake floor.
    res.lead_stop_bound =
        lead_braking &&
        (lead_stop_time <= rt || v_rel_after <= 0.0 ||
         (room > kLonBrakeMinBrakeDistanceM &&
          2.0 * room / v_rel_after > lead_stop_time - rt));
    const double brake_distance =
        std::min(kLonBrakeMaxBrakeDistanceM,
                 std::max(kLonBrakeMinBrakeDistanceM, room));
    res.s_brake_m = brake_distance;
    // The near-distance floor uses the same response displacement as a_req.
    // TrajectorySearch never uses that floor to reduce a larger formula demand.
    res.s_brake_at_min = room <= kLonBrakeMinBrakeDistanceM + 1.0e-9;
    const double v_close = std::max(0.0, v_rel_after);
    res.a_kin_mps2 = (v_close * v_close) / (2.0 * brake_distance);
    res.a_req_mps2 = res.a_kin_mps2 + lead_decel;
    if (res.lead_stop_bound) {
      // gap + lead stop distance >= ego response travel + ego stop + d_s.
      res.s_stop_m = std::max(
          kLonBrakeMinBrakeDistanceM,
          gap_m + res.v_lead_mps * res.v_lead_mps / (2.0 * lead_decel) -
              res.safety_dist_m - ego_resp_dist);
      res.a_stop_mps2 = ego_speed_after * ego_speed_after / (2.0 * res.s_stop_m);
      res.a_req_mps2 = res.a_stop_mps2;
    }
    return res;
  };

  // Actuator build-up delay applies only when braking must INCREASE above the
  // current deceleration (a_no_delay > ego_decel_cur). When current braking
  // already meets or exceeds the zero-delay kinematic requirement, no build-up
  // delay is needed, preventing self-confounding demand collapse while already
  // braking hard. Continuous at a_no_delay == ego_decel_cur.
  const double credit_cap = std::isfinite(response_decel_credit_cap_mps2) &&
          response_decel_credit_cap_mps2 > 0.0
      ? response_decel_credit_cap_mps2 : 4.0;
  const double ego_accel = std::isfinite(ego_accel_mps2)
      ? std::clamp(ego_accel_mps2, -credit_cap, 0.0) : 0.0;
  const double ego_decel_cur = -ego_accel;

  const LonBrakeKinematics no_delay = eval_with_delay(0.0, 0.0);
  if (response_time > 0.0 && no_delay.a_req_mps2 > ego_decel_cur) {
    const LonBrakeKinematics delayed = eval_with_delay(response_time, ego_accel);
    // Clamping exhausted room to the 0.1m floor must never make the delayed
    // demand smaller than the zero-delay kinematic requirement.
    out = delayed.a_req_mps2 >= no_delay.a_req_mps2 ? delayed : no_delay;
  } else {
    out = no_delay;
  }

  const double gain =
      (std::isfinite(decel_gain) && decel_gain > 0.0) ? decel_gain : 1.0;
  out.a_req_mps2 *= gain;
  out.valid = std::isfinite(out.a_req_mps2);
  return out;
}

// Shared input contract for classified forward risk and intelligent braking.
inline LonBrakeKinematics ComputeObstacleLonBrakeKinematics(
    const EgoState& ego, double ego_speed_mps,
    const WorldModelObstacle& obstacle, double gap_m,
    const std::vector<double>& safety_dist_speed_kph,
    const std::vector<double>& safety_dist_m, double decel_gain,
    double response_time_sec, double response_decel_credit_cap_mps2 = 4.0) {
  return ComputeLonBrakeKinematics(
      EgoLongitudinalSpeedMps(ego, ego_speed_mps, obstacle.sl_coordinate),
      ObstacleLongitudinalSpeedMps(obstacle, ego.loc_heading),
      ObstacleLongitudinalAccelMps2(obstacle, ego.loc_heading),
      obstacle.speed_accel_filter.valid || obstacle.has_acceleration, gap_m,
      safety_dist_speed_kph, safety_dist_m, decel_gain, response_time_sec,
      obstacle.is_platoon_lead,
      EgoLongitudinalAccelMps2(ego, obstacle.sl_coordinate),
      response_decel_credit_cap_mps2);
}

inline bool IsOncomingObstacleForLonBrake(const WorldModelObstacle& obstacle,
                               const EgoState& ego) {
  if (!ego.valid || !std::isfinite(obstacle.vx) ||
      !std::isfinite(obstacle.vy) || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.loc_heading)) {
    return false;
  }
  const double speed = obstacle.vx * std::cos(ego.loc_heading) +
                       obstacle.vy * std::sin(ego.loc_heading);
  const double angle = obstacle.heading - ego.loc_heading;
  const double diff = std::abs(std::atan2(std::sin(angle), std::cos(angle)));
  return speed < -0.2 && diff >= 150.0 * M_PI / 180.0;
}

// Same a_req as TrajectorySearch intelligent brake (includes -a_lead, no cmd
// clamp).
inline bool ComputeForwardRequiredDecelMps2(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, double* req_decel_mps2,
    const std::vector<double>* safety_dist_speed_kph = nullptr,
    const std::vector<double>* safety_dist_m = nullptr,
    double decel_gain = 1.0,
    double response_time_sec = kLonBrakeResponseTimeSec,
    double response_decel_credit_cap_mps2 = 4.0) {
  if (req_decel_mps2 == nullptr || !ego.valid ||
      IsOncomingObstacleForLonBrake(obstacle, ego)) {
    return false;
  }
  static const std::vector<double> kEmpty;
  const double gap = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  const LonBrakeKinematics kin = ComputeObstacleLonBrakeKinematics(
      ego, ego.speed_mps, obstacle, gap,
      safety_dist_speed_kph != nullptr ? *safety_dist_speed_kph : kEmpty,
      safety_dist_m != nullptr ? *safety_dist_m : kEmpty, decel_gain,
      response_time_sec, response_decel_credit_cap_mps2);
  if (!kin.valid || !std::isfinite(kin.a_req_mps2) || kin.a_req_mps2 <= 0.0) {
    return false;
  }
  *req_decel_mps2 = kin.a_req_mps2;
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_COMMON_RISK_LON_BRAKE_DECEL_H_
