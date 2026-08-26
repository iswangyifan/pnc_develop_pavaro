/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_merging_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/geometry/geometry2d.h"
#include "common/logger.h"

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
  return obstacle.region.ego_left_area &&
         PassesMergingKinematics(true, obstacle, ego, config);
}

bool SideMergingAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const SideMergingAlarmConfig& config) const {
  return obstacle.region.ego_right_area &&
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

  const EgoState& ego = frame->ego_model().State();
  bool raw_hit = false;
  uint32_t hit_id = 0;
  for (const auto& obstacle :
       frame->world_model().QueryProcessedPredictionObstacles()) {
    if (!EvaluateLeft(obstacle, ego, config) &&
        !EvaluateRight(obstacle, ego, config)) {
      continue;
    }
    raw_hit = true;
    hit_id = obstacle.id;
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
  if (alarm->active && consecutive_hit_frames_ == required_frames) {
    AINFO << "side merging object warning active target_id=" << hit_id
          << " consecutive_frames=" << consecutive_hit_frames_;
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
