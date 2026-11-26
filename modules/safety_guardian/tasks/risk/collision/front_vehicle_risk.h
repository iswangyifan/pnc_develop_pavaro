/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VEHICLE_RISK_H_
#define SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VEHICLE_RISK_H_

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {

// Both perception vehicles and the designated lead use these entry gates.
// Lead-bound gates apply to other targets only when configured; a lead cannot
// occlude itself.
struct FrontVehicleRiskAssessment {
  bool in_corridor = false;
  bool in_crossing = false;
  bool front_contact = false;
  bool collision_ttc_ok = false;
  bool corridor_ds = false;
  bool rear_origin = false;
  bool side_origin = false;
  bool corridor_lead_ok = true;
  bool crossing_lead_ok = true;
  bool crossing_heading_ok = false;
  bool driving_hit = false;
  bool crossing_hit = false;
  bool overlap_hit = false;
  bool corridor_required_decel = false;
  bool crossing_required_decel = false;
  bool hit = false;
  RiskSeverity severity = RiskSeverity::NONE;
  // Unclamped a_req from grading. Evidence copies this instead of recomputing.
  std::optional<double> req_decel_mps2;
  const char* gate = "fail_gates";
  // Set only after a hit is graded. All three false keeps WARNING.
  bool has_grade_arms = false;
  classified_alarm::ForwardGradeArms grade_arms;
};

// Finite gap limit when the target's longitudinal speed exceeds ego by more
// than corridor_ds_opening_speed_mps. Infinity keeps the d_s × ratio compare.
inline double CorridorDsOpeningGapLimitM(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const FrontVehicleCollisionAlarmConfig& config) {
  if (!(config.corridor_ds_opening_speed_mps > 0.0) ||
      !(config.corridor_ds_opening_gap_m >= 0.0) || !ego.valid ||
      !std::isfinite(ego.speed_mps)) {
    return std::numeric_limits<double>::infinity();
  }
  const double target_speed =
      ObstacleLongitudinalSpeedMps(obstacle, ego.loc_heading);
  if (!std::isfinite(target_speed) ||
      target_speed - ego.speed_mps <= config.corridor_ds_opening_speed_mps) {
    return std::numeric_limits<double>::infinity();
  }
  return config.corridor_ds_opening_gap_m;
}

inline FrontVehicleRiskAssessment AssessFrontVehicleRisk(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const InputSnapshot& input,
    const std::vector<WorldModelTrajectoryPoint>& ego_path,
    const SafetyGuardianConfig& root,
    const FrontVehicleCollisionAlarmConfig& config,
    const classified_alarm::TtcAndDecelProximityParams& grade) {
  FrontVehicleRiskAssessment result;
  const bool designated_lead = obstacle.is_platoon_lead;
  if (!classified_alarm::IsVehicle(obstacle) ||
      classified_alarm::IsOncomingVehicle(
          obstacle, ego, root.classified_risk.wrong_way_vehicle)) {
    return result;
  }
  const auto contact = obstacle.collision_info.contact_region;
  result.front_contact = obstacle.collision_info.has_collision &&
                         (contact == CollisionContactRegion::FRONT ||
                          contact == CollisionContactRegion::FRONT_LEFT ||
                          contact == CollisionContactRegion::FRONT_RIGHT);
  const bool side_or_rear_contact =
      obstacle.collision_info.has_collision &&
      (contact == CollisionContactRegion::LEFT ||
       contact == CollisionContactRegion::RIGHT ||
       contact == CollisionContactRegion::REAR ||
       contact == CollisionContactRegion::REAR_LEFT ||
       contact == CollisionContactRegion::REAR_RIGHT);
  result.in_corridor =
      obstacle.region.front_driving_area && !side_or_rear_contact;
  result.in_crossing =
      obstacle.collision_info.has_collision &&
      (result.front_contact || contact == CollisionContactRegion::LEFT ||
       contact == CollisionContactRegion::RIGHT) &&
      (obstacle.region.left_crossing_area ||
       obstacle.region.right_crossing_area);
  const double ttc = obstacle.collision_info.ttc_sec;
  result.collision_ttc_ok = obstacle.collision_info.has_collision &&
                            std::isfinite(ttc) && ttc >= 0.0 && ttc < 1.0e8 &&
                            ttc < config.ttc_sec;
  // Near-distance brake entry inside the driving corridor. A target pulling
  // away faster than corridor_ds_opening_speed_mps uses the fixed opening gap
  // instead of d_s × ratio. Grade still uses the table.
  result.corridor_ds =
      result.in_corridor &&
      classified_alarm::BumperGapInsideSafetyDist(
          obstacle, ego, root.ego_geometry.ego_front_offset_m, grade,
          root.risk.imminent_safety_distance_ratio,
          CorridorDsOpeningGapLimitM(obstacle, ego, config));
  const bool independent_decel = classified_alarm::HasIndependentForwardDecelRisk(
      obstacle, ego, root.ego_geometry.ego_front_offset_m, grade);
  if (!result.in_corridor && !result.in_crossing) {
    result.rear_origin =
        !obstacle.region.front_driving_area && obstacle.region.ego_rear_area;
    result.side_origin =
        !obstacle.region.front_driving_area &&
        (obstacle.region.ego_left_area || obstacle.region.ego_right_area);
    if (result.rear_origin || result.side_origin ||
        (!(result.front_contact && result.collision_ttc_ok) &&
         !result.corridor_ds)) {
      return result;
    }
  }
  const bool enforce_lead_bound =
      root.ego_region_map.front_driving_clamp_to_lead;
  const double margin = root.ego_region_map.front_driving_lead_bound_margin_m;
  result.corridor_lead_ok = !enforce_lead_bound || designated_lead ||
                            classified_alarm::CrossingCollisionWithinLeadRear(
                                obstacle, ego, input, ego_path, margin);
  result.crossing_lead_ok =
      !enforce_lead_bound || designated_lead ||
      classified_alarm::CrossingCollisionWithinLeadRearAtTtc(
          obstacle, ego, input, ego_path, margin);
  result.driving_hit =
      result.in_corridor && result.collision_ttc_ok && result.corridor_lead_ok;
  const double min_heading = config.crossing_heading_min_deg;
  const double max_heading = config.crossing_heading_max_deg;
  const double heading = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
  result.crossing_heading_ok = !std::isfinite(min_heading) ||
                               !std::isfinite(max_heading) ||
                               min_heading >= max_heading ||
                               (heading > min_heading && heading < max_heading);
  result.crossing_hit = result.in_crossing && result.collision_ttc_ok &&
                        result.crossing_heading_ok && result.crossing_lead_ok;
  result.overlap_hit = !result.in_corridor && !result.in_crossing &&
                       result.collision_ttc_ok && result.corridor_lead_ok;
  const bool decel_lead_ok =
      !enforce_lead_bound || designated_lead ||
      classified_alarm::CurrentForwardTargetWithinLeadRear(
          obstacle, ego, input, ego_path, margin);
  result.corridor_required_decel =
      result.in_corridor && independent_decel && decel_lead_ok;
  result.crossing_required_decel = result.in_crossing &&
                                   result.collision_ttc_ok &&
                                   independent_decel && decel_lead_ok;
  result.hit = result.driving_hit || result.crossing_hit ||
               result.overlap_hit || result.corridor_ds ||
               result.corridor_required_decel ||
               result.crossing_required_decel;
  // Stamp priority: corridor_ds > corridor_coll_ttc > corridor_required_decel >
  // crossing_coll_ttc > crossing_required_decel > overlap_coll_ttc.
  if (result.corridor_ds) {
    result.gate = "corridor_ds";
  } else if (result.driving_hit) {
    result.gate = "corridor_coll_ttc";
  } else if (result.corridor_required_decel) {
    result.gate = "corridor_required_decel";
  } else if (result.crossing_hit) {
    result.gate = "crossing_coll_ttc";
  } else if (result.crossing_required_decel) {
    result.gate = "crossing_required_decel";
  } else if (result.overlap_hit) {
    result.gate = "overlap_coll_ttc";
  } else if (!result.corridor_lead_ok) {
    result.gate = "past_lead";
  } else if (result.in_crossing && !result.crossing_lead_ok) {
    result.gate = "past_lead_ttc";
  } else if (result.in_crossing && !result.crossing_heading_ok) {
    result.gate = "crossing_heading";
  } else if (!result.collision_ttc_ok) {
    result.gate = "coll_ttc";
  }
  if (result.hit) {
    const auto severity_grade = classified_alarm::WithPastLeadDecelThreshold(
        grade, obstacle, ego, input, ego_path, root.ego_region_map);
    double graded_req = 0.0;
    result.severity = classified_alarm::GradeTtcAndDecelProximity(
        obstacle, ego, root.ego_geometry.ego_front_offset_m, severity_grade,
        false, &graded_req, &result.grade_arms);
    result.has_grade_arms = true;
    if (graded_req > 0.0) result.req_decel_mps2 = graded_req;
  }
  return result;
}

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_TASKS_RISK_COLLISION_FRONT_VEHICLE_RISK_H_
