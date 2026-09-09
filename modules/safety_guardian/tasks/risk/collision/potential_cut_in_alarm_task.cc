/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/potential_cut_in_alarm_task.h"

#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyAbsLM = 8.0;
constexpr double kNearbySMinM = -2.0;
constexpr double kNearbySMaxM = 30.0;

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

bool NearbyFrontSide(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySMinM &&
         s < kNearbySMaxM && std::fabs(l) < kNearbyAbsLM;
}

bool HasFrontLeftCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         obstacle.collision_info.contact_region ==
             CollisionContactRegion::FRONT_LEFT;
}

bool HasFrontRightCollision(const WorldModelObstacle& obstacle) {
  return obstacle.collision_info.has_collision &&
         obstacle.collision_info.contact_region ==
             CollisionContactRegion::FRONT_RIGHT;
}

bool PassesCutInKinematics(bool left_side, const WorldModelObstacle& obstacle,
                           const EgoState& ego,
                           const PotentialCutInAlarmConfig& config) {
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (!std::isfinite(obstacle.vel_y_rel)) {
    return false;
  }
  return classified_alarm::LateralClosingTowardEgo(left_side,
                                                   obstacle.vel_y_rel) >=
         config.min_lat_closing_mps;
}

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vehicle_n, bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vehicle_n == 0) {
    return "no_vehicle";
  }
  if (!raw_hit) {
    return "no_cut_in";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

PotentialCutInAlarmTask::PotentialCutInAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PotentialCutInAlarmTask";
}

bool PotentialCutInAlarmTask::Init() { return true; }

void PotentialCutInAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool PotentialCutInAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const PotentialCutInAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !PassesCutInKinematics(true, obstacle, ego, config)) {
    return false;
  }
  if (classified_alarm::InCutInArea(obstacle, true)) {
    return true;
  }
  // Future FRONT_LEFT overlap is only a cut-in when the object is already
  // beside/ahead nearby. Far crossing traffic that later clips the tractor
  // front-left corner is a front collision, not a merge.
  return HasFrontLeftCollision(obstacle) && NearbyFrontSide(obstacle);
}

bool PotentialCutInAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const PotentialCutInAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle) ||
      !PassesCutInKinematics(false, obstacle, ego, config)) {
    return false;
  }
  if (classified_alarm::InCutInArea(obstacle, false)) {
    return true;
  }
  return HasFrontRightCollision(obstacle) && NearbyFrontSide(obstacle);
}

bool PotentialCutInAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  PotentialCutInAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.potential_cut_in;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->potential_cut_in_warn;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "cut-in enabled=N miss=disabled";
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  bool raw_hit = false;
  bool hit_left = false;
  bool hit_right = false;
  uint32_t hit_id = 0;
  std::size_t vehicle_n = 0;
  std::size_t nearby_n = 0;
  std::size_t cut_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    ++vehicle_n;
    const bool ci_L = classified_alarm::InCutInArea(obstacle, true);
    const bool ci_R = classified_alarm::InCutInArea(obstacle, false);
    const bool fl_coll = HasFrontLeftCollision(obstacle);
    const bool fr_coll = HasFrontRightCollision(obstacle);
    const bool nearby = NearbyFrontSide(obstacle);
    const bool left_hit = EvaluateLeft(obstacle, ego, config);
    const bool right_hit = EvaluateRight(obstacle, ego, config);
    if (nearby) {
      ++nearby_n;
    }
    if (left_hit || right_hit) {
      ++cut_n;
    }
    if (!left_hit && !right_hit && !nearby) {
      continue;
    }

    const char* gate = "none";
    if (left_hit || right_hit) {
      if (fl_coll || fr_coll) {
        gate = left_hit ? "front_left_coll" : "front_right_coll";
      } else {
        gate = left_hit ? "cut_in_L" : "cut_in_R";
      }
    } else {
      gate = "nearby_only";
    }

    ADEBUG << "cut-in cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " vx=" << obstacle.vx << " vy=" << obstacle.vy
          << " vy_rel=" << obstacle.vel_y_rel
          << " hd_deg=" << classified_alarm::HeadingAbsDiffDeg(obstacle, ego)
          << " same_dir="
          << classified_alarm::Yn(classified_alarm::IsSameDirection(
                 obstacle, ego, config.same_direction_heading_deg))
          << " close_L="
          << classified_alarm::LateralClosingTowardEgo(true,
                                                       obstacle.vel_y_rel)
          << " close_R="
          << classified_alarm::LateralClosingTowardEgo(false,
                                                       obstacle.vel_y_rel)
          << " ciL=" << classified_alarm::Yn(ci_L)
          << " ciR=" << classified_alarm::Yn(ci_R)
          << " L=" << classified_alarm::Yn(obstacle.region.ego_left_area)
          << " R=" << classified_alarm::Yn(obstacle.region.ego_right_area)
          << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
          << " coll="
          << classified_alarm::Yn(obstacle.collision_info.has_collision)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " gate=" << gate
          << " hit=" << classified_alarm::Yn(left_hit || right_hit);
    if ((left_hit || right_hit) && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
    }
    if (left_hit) {
      hit_left = true;
    }
    if (right_hit) {
      hit_right = true;
    }
  }

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (alarm->active) {
    alarms->front_warn.active = true;
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::POTENTIAL_CUT_IN, "potential_cut_in",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  AINFO << "cut-in: active=" << classified_alarm::Yn(alarm->active)
        << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " vehicle=" << vehicle_n
        << " nearby=" << nearby_n << " cut=" << cut_n << " hit_id=" << hit_id
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << classified_alarm::Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, vehicle_n, raw_hit, alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
