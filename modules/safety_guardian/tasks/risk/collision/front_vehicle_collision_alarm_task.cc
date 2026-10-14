/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "common/logger.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kCollisionUnsetSentinel = 1.0e8;

const char* ObstacleTypeName(WorldModelObstacle::ObstacleType type) {
  switch (type) {
    case WorldModelObstacle::ObstacleType::PEDESTRIAN:
      return "PEDESTRIAN";
    case WorldModelObstacle::ObstacleType::BICYCLE:
      return "BICYCLE";
    case WorldModelObstacle::ObstacleType::VEHICLE:
      return "VEHICLE";
    default:
      return "OTHER";
  }
}

using classified_alarm::Yn;

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vehicle_n, std::size_t region_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vehicle_n == 0) {
    return "no_vehicle";
  }
  if (region_n == 0) {
    return "not_front";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

bool CollisionValueSet(double value) {
  return std::isfinite(value) && value < kCollisionUnsetSentinel;
}

bool PassesCollisionTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision || !CollisionValueSet(collision.ttc_sec)) {
    return false;
  }
  return collision.ttc_sec >= 0.0 && collision.ttc_sec < ttc_sec;
}

bool CurrentlyRearOrigin(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return false;
  }
  return obstacle.region.ego_rear_area;
}

bool CurrentlySideOrigin(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return false;
  }
  return obstacle.region.ego_left_area || obstacle.region.ego_right_area;
}

bool IsFrontContactRegion(CollisionContactRegion region) {
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

bool IsCrossingContactRegion(CollisionContactRegion region) {
  // Crossing FCW also accepts pure side first-entry (LEFT/RIGHT): lateral
  // cut-through often hits the flank before the front bumper corner.
  return IsFrontContactRegion(region) ||
         region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::RIGHT;
}

bool InDrivingCorridor(const WorldModelObstacle& obstacle) {
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    if (IsFrontContactRegion(region)) {
      // FRONT_* contact enters the corridor only together with the
      // front-driving polygon. Contact alone is not enough.
      return obstacle.region.front_driving_area;
    }
    if (region == CollisionContactRegion::REAR ||
        region == CollisionContactRegion::REAR_LEFT ||
        region == CollisionContactRegion::REAR_RIGHT ||
        region == CollisionContactRegion::LEFT ||
        region == CollisionContactRegion::RIGHT) {
      return false;
    }
  }
  return obstacle.region.front_driving_area;
}

bool InCrossingArea(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision ||
      !IsCrossingContactRegion(obstacle.collision_info.contact_region)) {
    return false;
  }
  // Crossing polygon + front/side contact (not REAR_*) are both required.
  return obstacle.region.left_crossing_area ||
         obstacle.region.right_crossing_area;
}

// True when |heading_diff| is in (min, max). Invalid range disables the gate.
bool PassesCrossingHeading(const WorldModelObstacle& obstacle,
                           const EgoState& ego,
                           const FrontVehicleCollisionAlarmConfig& config) {
  const double min_deg = config.crossing_heading_min_deg;
  const double max_deg = config.crossing_heading_max_deg;
  if (!std::isfinite(min_deg) || !std::isfinite(max_deg) || min_deg >= max_deg) {
    return true;
  }
  const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
  return hd_deg > min_deg && hd_deg < max_deg;
}

bool PassesCloseLongitudinal(const WorldModelObstacle& obstacle,
                              double ego_front_offset_m,
                              const FrontVehicleCollisionAlarmConfig& config) {
  if (!(config.warning_longitudinal_distance_m > 0.0)) {
    return false;
  }
  const double gap = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  return std::isfinite(gap) && gap >= 0.0 &&
         gap < config.warning_longitudinal_distance_m;
}

}  // namespace

FrontVehicleCollisionAlarmTask::FrontVehicleCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVehicleCollisionAlarmTask";
}

bool FrontVehicleCollisionAlarmTask::Init() { return true; }

void FrontVehicleCollisionAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool FrontVehicleCollisionAlarmTask::EvaluateDrivingCorridor(
    const WorldModelObstacle& obstacle,
    const FrontVehicleCollisionAlarmConfig& config,
    double ego_front_offset_m) const {
  return PassesCollisionTtc(obstacle, config.ttc_sec) ||
         PassesCloseLongitudinal(obstacle, ego_front_offset_m, config);
}

bool FrontVehicleCollisionAlarmTask::EvaluateCrossing(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const FrontVehicleCollisionAlarmConfig& config) const {
  return PassesCollisionTtc(obstacle, config.ttc_sec) &&
         PassesCrossingHeading(obstacle, ego, config);
}

bool FrontVehicleCollisionAlarmTask::Execute(Frame* frame,
                                             GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVehicleCollisionAlarmConfig config;
  double ego_front_offset_m = 6.521;
  double lead_bound_margin_m = 0.0;
  const std::vector<double>* safety_dist_speed_kph = nullptr;
  const std::vector<double>* safety_dist_m = nullptr;
  double decel_gain = 1.0;
  double response_time_sec = kLonBrakeResponseTimeSec;
  static const SafetyGuardianConfig default_root;
  const auto& root_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config()
          : default_root;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.front_vehicle_collision;
    ego_front_offset_m = root.ego_geometry.ego_front_offset_m;
    lead_bound_margin_m = root.ego_region_map.front_driving_lead_bound_margin_m;
    safety_dist_speed_kph = &root.lon_brake.safety_dist_speed_kph;
    safety_dist_m = &root.lon_brake.safety_dist_m;
    decel_gain = root.lon_brake.decel_gain;
    response_time_sec = root.lon_brake.response_time_sec;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_veh_collision_warn;
  alarm->active = false;

  if (!config.enabled) {
    Reset();
    ADEBUG << "front vehicle collision enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "front vehicle collision miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const std::vector<WorldModelTrajectoryPoint> ego_path =
      frame->ego_model().HasPathGeometry()
          ? frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory()
          : std::vector<WorldModelTrajectoryPoint>{};
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  auto grade_params = classified_alarm::MakeTtcAndDecelProximityParams(
      config, config.ttc_sec, safety_dist_speed_kph, safety_dist_m, decel_gain,
      response_time_sec);
  classified_alarm::ConfigureForwardGrade(root_config, &grade_params);
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           root_config.risk.confirmation_max_gap_sec);
  RiskSeverity best_severity = RiskSeverity::NONE;
  const WorldModelObstacle* best_obstacle = nullptr;
  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t vehicle_n = 0;
  std::size_t region_n = 0;
  std::size_t skipped_rear_n = 0;
  std::size_t skipped_side_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    ++vehicle_n;
    const bool in_corridor = InDrivingCorridor(obstacle);
    const bool in_crossing = InCrossingArea(obstacle);
    const bool front_contact =
        obstacle.collision_info.has_collision &&
        IsFrontContactRegion(obstacle.collision_info.contact_region);
    const bool collision_ttc_ok =
        PassesCollisionTtc(obstacle, config.ttc_sec);
    const bool inside_ds = classified_alarm::BumperGapInsideSafetyDist(
        obstacle, ego, ego_front_offset_m, safety_dist_speed_kph, safety_dist_m,
        root_config.ego_geometry.ego_half_width_m,
        root_config.risk.imminent_safety_distance_ratio);
    if (in_corridor || in_crossing || (front_contact && collision_ttc_ok) ||
        inside_ds) {
      ++region_n;
    }
    if (!in_corridor && !in_crossing) {
      if (CurrentlyRearOrigin(obstacle)) {
        if (front_contact || inside_ds) {
          ++skipped_rear_n;
          ADEBUG << "front vehicle skip rear-origin FRONT contact id="
                 << obstacle.id << " contact="
                 << classified_alarm::ContactRegionName(
                        obstacle.collision_info.contact_region)
                 << " ttc=" << obstacle.collision_info.ttc_sec;
        }
        continue;
      }
      if (CurrentlySideOrigin(obstacle)) {
        if (front_contact || inside_ds) {
          ++skipped_side_n;
          ADEBUG << "front vehicle skip side-origin FRONT contact id="
                 << obstacle.id << " contact="
                 << classified_alarm::ContactRegionName(
                        obstacle.collision_info.contact_region)
                 << " ttc=" << obstacle.collision_info.ttc_sec;
        }
        continue;
      }
      if (!(front_contact && collision_ttc_ok) && !inside_ds) {
        continue;
      }
    }

    const bool close_ok =
        PassesCloseLongitudinal(obstacle, ego_front_offset_m, config);
    const bool corridor_lead_ok =
        classified_alarm::CrossingCollisionWithinLeadRear(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool crossing_lead_ok =
        classified_alarm::CrossingCollisionWithinLeadRearAtTtc(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool driving_hit =
        in_corridor &&
        EvaluateDrivingCorridor(obstacle, config, ego_front_offset_m) &&
        corridor_lead_ok;
    const bool crossing_heading_ok =
        PassesCrossingHeading(obstacle, ego, config);
    const bool crossing_hit =
        in_crossing && EvaluateCrossing(obstacle, ego, config) &&
        crossing_lead_ok;
    // Oncoming (|hd|≥wrong_way.min_heading_diff_deg) is WrongWay's job.
    const bool opposite = classified_alarm::IsOppositeDirection(
        obstacle, ego,
        root_config.classified_risk.wrong_way_vehicle.min_heading_diff_deg);
    const bool overlap_hit = !in_corridor && !in_crossing &&
                             collision_ttc_ok && corridor_lead_ok && !opposite;
    const bool decel_hit =
        in_corridor &&
        classified_alarm::HasIndependentForwardDecelRisk(
            obstacle, ego, ego_front_offset_m, grade_params) &&
        classified_alarm::CurrentForwardTargetWithinLeadRear(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool hit =
        driving_hit || crossing_hit || overlap_hit || inside_ds || decel_hit;

    const char* gate = "none";
    if (inside_ds) {
      gate = "inside_ds";
    } else if (decel_hit) {
      gate = "required_decel";
    } else if (driving_hit) {
      gate = collision_ttc_ok ? "corridor_coll_ttc" : "corridor_near";
    } else if (crossing_hit) {
      gate = "crossing_coll_ttc";
    } else if (overlap_hit) {
      gate = "overlap_coll_ttc";
    } else if (!in_corridor && !in_crossing && collision_ttc_ok &&
               corridor_lead_ok && opposite) {
      gate = "overlap_opposite";
    } else if (!corridor_lead_ok) {
      gate = "past_lead";
    } else if (in_crossing && !crossing_lead_ok) {
      gate = "past_lead_ttc";
    } else if (in_crossing && !crossing_heading_ok) {
      gate = "crossing_heading";
    } else if (!collision_ttc_ok) {
      gate = "coll_ttc";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "front vehicle cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " static=" << Yn(obstacle.is_static)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " l_dot=" << obstacle.sl_coordinate.SL_l_dot
          << " corridor=" << Yn(in_corridor)
          << " cross_L=" << Yn(obstacle.region.left_crossing_area)
          << " cross_R=" << Yn(obstacle.region.right_crossing_area)
          << " hd_deg=" << classified_alarm::HeadingAbsDiffDeg(obstacle, ego)
          << "/" << config.crossing_heading_min_deg << "~"
          << config.crossing_heading_max_deg
          << " cross_hd_ok=" << Yn(crossing_heading_ok)
          << " coll=" << Yn(obstacle.collision_info.has_collision)
          << " ev=" << Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " coll_ttc=" << obstacle.collision_info.ttc_sec << "/"
          << config.ttc_sec << " coll_ttc_ok=" << Yn(collision_ttc_ok)
          << " gap=" << (obstacle.sl_coordinate.SL_s -
                         std::max(0.0, ego_front_offset_m))
          << "/" << config.warning_longitudinal_distance_m
          << " close_ok=" << Yn(close_ok)
          << " path_s=" << obstacle.collision_info.path_s
          << " vx_rel=" << obstacle.vel_x_rel
          << " driving_hit=" << Yn(driving_hit)
          << " crossing_hit=" << Yn(crossing_hit)
          << " overlap_hit=" << Yn(overlap_hit)
          << " inside_ds=" << Yn(inside_ds)
          << " corridor_lead_ok=" << Yn(corridor_lead_ok)
          << " crossing_lead_ok=" << Yn(crossing_lead_ok)
          << " gate=" << gate << " hit=" << Yn(hit);
    if (hit) {
      raw_hit = true;
      const RiskSeverity severity =
          classified_alarm::CapObstacleEvidenceSeverity(
              classified_alarm::GradeTtcAndDecelProximity(
                  obstacle, ego, ego_front_offset_m, grade_params),
              &obstacle);
      const bool critical =
          classified_alarm::HasEvaluatedFrontCollision(obstacle) &&
          classified_alarm::IsCriticalCollision(severity, obstacle,
                                                config.ttc_sec) &&
          obstacle.collision_info.ttc_sec < config.ttc_sec;
      const bool confirmed = confirmation_.Observe(
          obstacle.id, required_frames, critical,
          root_config.risk.critical_confirm_frames);
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           severity, obstacle, best_severity, best_obstacle)) {
        best_obstacle = &obstacle;
        best_severity = severity;
        hit_id = obstacle.id;
      }
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_obstacle != nullptr;
  if (alarm->active) {
    alarms->front_warn.active = true;
    const WorldModelObstacle* hit_obs = best_obstacle;
    const RiskSeverity severity = best_severity;
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::FRONT_VEHICLE, severity, "front_vehicle_collision",
        RiskDirection::FRONT, false, false, true, hit_obs, &ego,
        hit_obs == nullptr
            ? std::nullopt
            : classified_alarm::OptionalRequiredEgoDecel(
                  *hit_obs, ego, ego_front_offset_m, &grade_params),
        ego_front_offset_m, hit_obs == nullptr ? nullptr : &grade_params);
  }
  {
    std::ostringstream info;
    info << "front vehicle collision: active=" << Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " vehicle=" << vehicle_n << " region=" << region_n
         << " skip_rear=" << skipped_rear_n
         << " skip_side=" << skipped_side_n << " hit_id=" << hit_id
         << " consecutive=" << consecutive_hit_frames_ << "/"
         << required_frames << " raw_hit=" << Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, vehicle_n, region_n, raw_hit,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
