/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

#include "common/logger.h"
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

double EffectiveTtcSec(const WorldModelObstacle& obstacle) {
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && CollisionValueSet(collision.ttc_sec)) {
    return collision.ttc_sec;
  }
  return obstacle.ttc_sec;
}

bool PassesTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const double ttc = EffectiveTtcSec(obstacle);
  return std::isfinite(ttc) && ttc >= 0.0 && ttc < ttc_sec;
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
  return obstacle.region.ego_left_area || obstacle.region.ego_right_area ||
         obstacle.region.left_front_cut_in_area ||
         obstacle.region.right_front_cut_in_area;
}

bool CurrentlyNonCorridorOrigin(const WorldModelObstacle& obstacle) {
  return CurrentlyRearOrigin(obstacle) || CurrentlySideOrigin(obstacle);
}

bool IsFrontContactRegion(CollisionContactRegion region) {
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

bool InDrivingCorridor(const WorldModelObstacle& obstacle) {
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    if (IsFrontContactRegion(region)) {
      // Future FRONT_* overlap is not enough: a rear overtake or adjacent-lane
      // graze can still contact the tractor nose. FCW needs a currently-front
      // origin. Side / cut-in objects stay with side-squeeze and potential
      // cut-in. Unknown-region FRONT contact still classifies as corridor.
      if (CurrentlyNonCorridorOrigin(obstacle)) {
        return false;
      }
      return true;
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
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    // LEFT/RIGHT body overlap is side squeeze / overtake, not a front crossing.
    // Crossing uses the forward funnel polygons only.
    if (region == CollisionContactRegion::FRONT ||
        region == CollisionContactRegion::FRONT_LEFT ||
        region == CollisionContactRegion::FRONT_RIGHT ||
        region == CollisionContactRegion::REAR ||
        region == CollisionContactRegion::REAR_LEFT ||
        region == CollisionContactRegion::REAR_RIGHT) {
      return false;
    }
  }
  return obstacle.region.left_crossing_area ||
         obstacle.region.right_crossing_area;
}

bool PassesHardBrakeProximity(const WorldModelObstacle& obstacle,
                              const FrontVehicleCollisionAlarmConfig& config) {
  const double s = obstacle.sl_coordinate.SL_s;
  bool distance_ok =
      std::isfinite(s) && s > 0.0 && s <= config.hard_brake_distance_m;
  const auto& collision = obstacle.collision_info;
  if (collision.has_collision && CollisionValueSet(collision.path_s)) {
    distance_ok = distance_ok || (collision.path_s >= 0.0 &&
                                  collision.path_s <= config.hard_brake_distance_m);
  }
  return distance_ok;
}

bool PassesHardBrake(const WorldModelObstacle& obstacle, const EgoState& ego,
                     const FrontVehicleCollisionAlarmConfig& config,
                     double ego_front_offset_m,
                     classified_alarm::RequiredEgoDecelDetail* detail) {
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (!PassesHardBrakeProximity(obstacle, config)) {
    return false;
  }
  return classified_alarm::PassesRequiredEgoDecel(
      obstacle, ego, ego_front_offset_m, config.hard_brake_decel_mps2, detail);
}

}  // namespace

FrontVehicleCollisionAlarmTask::FrontVehicleCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVehicleCollisionAlarmTask";
}

bool FrontVehicleCollisionAlarmTask::Init() { return true; }

void FrontVehicleCollisionAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool FrontVehicleCollisionAlarmTask::EvaluateDrivingCorridor(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const FrontVehicleCollisionAlarmConfig& config,
    double ego_front_offset_m, double ego_half_width_m) const {
  if (!obstacle.is_static) {
    // Moving corridor targets need a predicted intercept, same as crossing.
    return EvaluateCrossing(obstacle, config, ego_half_width_m);
  }
  return PassesTtc(obstacle, config.ttc_sec) ||
         PassesHardBrake(obstacle, ego, config, ego_front_offset_m, nullptr);
}

bool FrontVehicleCollisionAlarmTask::EvaluateCrossing(
    const WorldModelObstacle& obstacle,
    const FrontVehicleCollisionAlarmConfig& config,
    double ego_half_width_m) const {
  // Body-overlap TTC already encodes collision risk; no soft gates.
  if (PassesCollisionTtc(obstacle, config.ttc_sec)) {
    return true;
  }
  // Soft path: obstacle.ttc_sec AND predicted lateral arrival inside ego width.
  // (Sector occupancy is required by the caller via InCrossingArea.)
  return classified_alarm::PassesObstacleSoftTtc(obstacle, config.ttc_sec) &&
         classified_alarm::PassesCrossingLateralArrival(obstacle,
                                                        ego_half_width_m);
}

bool FrontVehicleCollisionAlarmTask::Execute(Frame* frame,
                                             GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVehicleCollisionAlarmConfig config;
  double ego_half_width_m = 1.3;
  double ego_front_offset_m = 6.521;
  double lead_bound_margin_m = 0.0;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.front_vehicle_collision;
    ego_half_width_m = root.ego_region_map.ego_half_width_m;
    ego_front_offset_m = root.ego_region_map.ego_front_offset_m;
    lead_bound_margin_m = root.ego_region_map.front_driving_lead_bound_margin_m;
    if (ego_front_offset_m <= 0.0) {
      ego_front_offset_m =
          root.prediction_obstacle_collision.ego_front_offset_m;
    }
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_veh_collision_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "front vehicle collision enabled=N miss=disabled";
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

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
    if (in_corridor || in_crossing) {
      ++region_n;
    }
    if (!in_corridor && !in_crossing) {
      if (obstacle.collision_info.has_collision &&
          IsFrontContactRegion(obstacle.collision_info.contact_region)) {
        if (CurrentlyRearOrigin(obstacle)) {
          ++skipped_rear_n;
          ADEBUG << "front vehicle skip rear-origin FRONT contact id="
                 << obstacle.id << " contact="
                 << classified_alarm::ContactRegionName(
                        obstacle.collision_info.contact_region)
                 << " ttc=" << obstacle.collision_info.ttc_sec;
        } else if (CurrentlySideOrigin(obstacle)) {
          ++skipped_side_n;
          ADEBUG << "front vehicle skip side-origin FRONT contact id="
                 << obstacle.id << " contact="
                 << classified_alarm::ContactRegionName(
                        obstacle.collision_info.contact_region)
                 << " ttc=" << obstacle.collision_info.ttc_sec;
        }
      }
      continue;
    }

    const bool ttc_ok = PassesTtc(obstacle, config.ttc_sec);
    const bool collision_ttc_ok =
        PassesCollisionTtc(obstacle, config.ttc_sec);
    const bool soft_ttc_ok =
        classified_alarm::PassesObstacleSoftTtc(obstacle, config.ttc_sec);
    const bool lat_arrival_ok =
        classified_alarm::PassesCrossingLateralArrival(obstacle,
                                                       ego_half_width_m);
    const bool same_dir = classified_alarm::IsSameDirection(
        obstacle, ego, config.same_direction_heading_deg);
    const bool proximity_ok = PassesHardBrakeProximity(obstacle, config);
    classified_alarm::RequiredEgoDecelDetail req_decel;
    const bool req_decel_ok = classified_alarm::PassesRequiredEgoDecel(
        obstacle, ego, ego_front_offset_m, config.hard_brake_decel_mps2,
        &req_decel);
    const bool hard_brake_ok =
        PassesHardBrake(obstacle, ego, config, ego_front_offset_m, nullptr);
    const bool driving_hit =
        in_corridor && EvaluateDrivingCorridor(obstacle, ego, config,
                                               ego_front_offset_m,
                                               ego_half_width_m);
    const bool crossing_lead_ok =
        !in_crossing || classified_alarm::CrossingCollisionWithinLeadRear(
                            obstacle, ego, frame->input_snapshot(),
                            ego_front_offset_m, lead_bound_margin_m);
    const bool crossing_hit =
        in_crossing && EvaluateCrossing(obstacle, config, ego_half_width_m) &&
        crossing_lead_ok;
    const bool hit = driving_hit || crossing_hit;

    const char* gate = "none";
    if (driving_hit) {
      if (!obstacle.is_static) {
        gate = collision_ttc_ok ? "corridor_coll_ttc" : "corridor_soft";
      } else {
        gate = ttc_ok ? "corridor_ttc" : "corridor_brake";
      }
    } else if (crossing_hit) {
      gate = collision_ttc_ok ? "crossing_coll_ttc" : "crossing_soft";
    } else if (in_corridor && !obstacle.is_static && !collision_ttc_ok &&
               !soft_ttc_ok) {
      gate = "corridor_soft_ttc";
    } else if (in_corridor && !obstacle.is_static && !collision_ttc_ok &&
               !lat_arrival_ok) {
      gate = "corridor_lat_miss";
    } else if (in_crossing && !collision_ttc_ok && !soft_ttc_ok) {
      gate = "cross_soft_ttc";
    } else if (in_crossing && !collision_ttc_ok && !lat_arrival_ok) {
      gate = "cross_lat_miss";
    } else if (in_crossing && !crossing_lead_ok) {
      gate = "cross_past_lead";
    } else if (!same_dir) {
      gate = "not_same_dir";
    } else if (!proximity_ok) {
      gate = "far";
    } else if (!req_decel_ok) {
      gate = "req_decel";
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
          << " coll=" << Yn(obstacle.collision_info.has_collision)
          << " ev=" << Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " body=" << obstacle.collision_info.contact_body
          << " ttc=" << EffectiveTtcSec(obstacle) << "/" << config.ttc_sec
          << " soft_ttc=" << obstacle.ttc_sec
          << " soft_ok=" << Yn(soft_ttc_ok)
          << " lat_ok=" << Yn(lat_arrival_ok)
          << " ttc_ok=" << Yn(ttc_ok)
          << " path_s=" << obstacle.collision_info.path_s
          << " gap=" << classified_alarm::FrontHardBrakeGapM(
                 obstacle, ego_front_offset_m)
          << "/" << config.hard_brake_distance_m
          << " vx_rel=" << obstacle.vel_x_rel
          << " req_decel=" << req_decel.primary_decel_mps2 << "/"
          << config.hard_brake_decel_mps2
          << " req_ok=" << Yn(req_decel_ok)
          << " same_dir=" << Yn(same_dir)
          << " near=" << Yn(proximity_ok)
          << " hard_brake=" << Yn(hard_brake_ok)
          << " driving_hit=" << Yn(driving_hit)
          << " crossing_hit=" << Yn(crossing_hit)
          << " lead_ok=" << Yn(crossing_lead_ok)
          << " gate=" << gate << " hit=" << Yn(hit);
    if (hit && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
    }
  }

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (alarm->active) {
    alarms->front_warn.active = true;
    const WorldModelObstacle* hit_obs =
        classified_alarm::FindProcessedObstacle(processed, hit_id);
    const RiskSeverity severity =
        hit_obs == nullptr
            ? RiskSeverity::WARNING
            : classified_alarm::GradeTtcAndDecelProximity(
                  *hit_obs, ego, ego_front_offset_m,
                  classified_alarm::MakeTtcAndDecelProximityParams(config));
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::FRONT_VEHICLE, severity, "front_vehicle_collision",
        RiskDirection::FRONT, false, false, true, hit_obs, &ego,
        hit_obs == nullptr
            ? std::nullopt
            : classified_alarm::OptionalRequiredEgoDecel(
                  *hit_obs, ego, ego_front_offset_m));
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
