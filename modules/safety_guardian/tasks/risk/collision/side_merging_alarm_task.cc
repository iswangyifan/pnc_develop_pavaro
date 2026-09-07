/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_merging_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kNearbySideAbsLM = 6.0;
constexpr double kNearbySideSMinM = -15.0;
constexpr double kNearbySideSMaxM = 20.0;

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

bool IsVehicle(const WorldModelObstacle& obstacle) {
  return classified_alarm::IsVehicle(obstacle);
}

double ObstacleSpeedMps(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

bool IsSameDirection(const WorldModelObstacle& obstacle, const EgoState& ego,
                     double max_heading_diff_deg) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.loc_heading)) {
    return false;
  }
  const double max_diff_rad =
      std::max(0.0, max_heading_diff_deg) * kDegToRad;
  const double heading_diff = std::fabs(
      geometry::NormalizeAngle(obstacle.heading - ego.loc_heading));
  return heading_diff <= max_diff_rad;
}

double LateralClosingTowardEgo(bool left_side, double vel_y_rel) {
  return left_side ? -vel_y_rel : vel_y_rel;
}

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::FRONT_RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

bool PassesMergingKinematics(bool left_side, const WorldModelObstacle& obstacle,
                             const EgoState& ego,
                             const SideMergingAlarmConfig& config) {
  if (!IsVehicle(obstacle) ||
      !IsSameDirection(obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (!std::isfinite(obstacle.vel_y_rel) ||
      ObstacleSpeedMps(obstacle) < config.min_speed_mps) {
    return false;
  }
  return LateralClosingTowardEgo(left_side, obstacle.vel_y_rel) >=
         config.min_lat_closing_mps;
}

bool NearbySide(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySideSMinM &&
         s < kNearbySideSMaxM && std::fabs(l) < kNearbySideAbsLM;
}

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t side_n, bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (side_n == 0) {
    return "no_side_vehicle";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

SideMergingAlarmTask::SideMergingAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideMergingAlarmTask";
}

bool SideMergingAlarmTask::Init() { return true; }

void SideMergingAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideMergingAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const SideMergingAlarmConfig& config) const {
  return (obstacle.region.ego_left_area || HasLeftBodyCollision(obstacle)) &&
         PassesMergingKinematics(true, obstacle, ego, config);
}

bool SideMergingAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const SideMergingAlarmConfig& config) const {
  return (obstacle.region.ego_right_area || HasRightBodyCollision(obstacle)) &&
         PassesMergingKinematics(false, obstacle, ego, config);
}

bool SideMergingAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideMergingAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.side_merging;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_merging_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "side merging enabled=N miss=disabled";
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
  std::size_t nearby_n = 0;
  std::size_t side_n = 0;
  for (const auto& obstacle : processed) {
    const bool is_vehicle = IsVehicle(obstacle);
    const bool left_area = obstacle.region.ego_left_area;
    const bool right_area = obstacle.region.ego_right_area;
    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);
    const bool in_side = left_area || right_area || left_coll || right_coll;
    const bool nearby = NearbySide(obstacle);
    if (is_vehicle && in_side) {
      ++side_n;
    }
    if (is_vehicle && nearby) {
      ++nearby_n;
    }
    if (!(is_vehicle && (in_side || nearby))) {
      continue;
    }

    const bool same_dir =
        IsSameDirection(obstacle, ego, config.same_direction_heading_deg);
    const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
    const double speed = ObstacleSpeedMps(obstacle);
    const bool speed_ok = std::isfinite(speed) && speed >= config.min_speed_mps;
    const double close_L =
        LateralClosingTowardEgo(true, obstacle.vel_y_rel);
    const double close_R =
        LateralClosingTowardEgo(false, obstacle.vel_y_rel);
    const bool kin_L = PassesMergingKinematics(true, obstacle, ego, config);
    const bool kin_R = PassesMergingKinematics(false, obstacle, ego, config);
    const bool left_hit = EvaluateLeft(obstacle, ego, config);
    const bool right_hit = EvaluateRight(obstacle, ego, config);
    const bool hit = left_hit || right_hit;

    const char* gate = "none";
    if (hit) {
      gate = left_hit ? "merge_L" : "merge_R";
    } else if (!in_side) {
      gate = "not_side";
    } else if (!same_dir) {
      gate = "not_same_dir";
    } else if (!speed_ok) {
      gate = "slow";
    } else if (close_L < config.min_lat_closing_mps &&
               close_R < config.min_lat_closing_mps) {
      gate = "not_closing";
    } else {
      gate = "kin_fail";
    }

    ADEBUG << "side merging cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " v=" << speed << "/" << config.min_speed_mps
          << " vy_rel=" << obstacle.vel_y_rel
          << " close_L=" << close_L << "/" << config.min_lat_closing_mps
          << " close_R=" << close_R << "/" << config.min_lat_closing_mps
          << " hd=" << hd_deg << "/" << config.same_direction_heading_deg
          << " same_dir=" << classified_alarm::Yn(same_dir)
          << " L=" << classified_alarm::Yn(left_area)
          << " R=" << classified_alarm::Yn(right_area)
          << " L_coll=" << classified_alarm::Yn(left_coll)
          << " R_coll=" << classified_alarm::Yn(right_coll)
          << " coll="
          << classified_alarm::Yn(obstacle.collision_info.has_collision)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " kin_L=" << classified_alarm::Yn(kin_L)
          << " kin_R=" << classified_alarm::Yn(kin_R)
          << " gate=" << gate << " hit=" << classified_alarm::Yn(hit);
    if (hit && !raw_hit) {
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

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (alarm->active) {
    if (hit_left) {
      alarms->left_warn.active = true;
    }
    if (hit_right) {
      alarms->right_warn.active = true;
    }
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::SIDE_MERGING, "side_merging",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  AINFO << "side merging: active="
        << classified_alarm::Yn(alarm->active) << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " nearby=" << nearby_n
        << " side=" << side_n << " hit_id=" << hit_id
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << classified_alarm::Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, side_n, raw_hit, alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
