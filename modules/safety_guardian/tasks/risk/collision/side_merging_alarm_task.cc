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

bool IsVehicle(const WorldModelObstacle& obstacle) {
  return obstacle.type == WorldModelObstacle::ObstacleType::VEHICLE;
}

double ObstacleSpeedMps(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

bool IsSameDirection(const WorldModelObstacle& obstacle, const EgoState& ego,
                     double max_heading_diff_deg) {
  if (!ego.valid || !std::isfinite(obstacle.heading) ||
      !std::isfinite(ego.heading)) {
    return false;
  }
  const double max_diff_rad =
      std::max(0.0, max_heading_diff_deg) * kDegToRad;
  const double heading_diff = std::fabs(
      geometry::NormalizeAngle(obstacle.heading - ego.heading));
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

  auto* alarm = &frame->mutable_safety_codriver_model()
                     ->alarms.side_merging_object_warning;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    return true;
  }

  const EgoState& ego = frame->ego_model().PlanningFrameState();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  const WorldModelObstacle* hit = nullptr;
  bool left_hit = false;
  bool right_hit = false;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    left_hit = EvaluateLeft(obstacle, ego, config);
    right_hit = EvaluateRight(obstacle, ego, config);
    if (!left_hit && !right_hit) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
    hit = &obstacle;
    break;
  }

  if (raw_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  alarm->active = consecutive_hit_frames_ >= required_frames;
  if (hit != nullptr) {
    AINFO << "side merging id=" << hit_id
          << " L=" << classified_alarm::Yn(left_hit)
          << " R=" << classified_alarm::Yn(right_hit)
          << " vy_rel=" << hit->vel_y_rel << " v=" << ObstacleSpeedMps(*hit)
          << " coll="
          << classified_alarm::Yn(hit->collision_info.has_collision)
          << " contact="
          << classified_alarm::ContactRegionName(
                 hit->collision_info.contact_region)
          << " consecutive=" << consecutive_hit_frames_ << "/"
          << required_frames
          << " active=" << classified_alarm::Yn(alarm->active);
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
