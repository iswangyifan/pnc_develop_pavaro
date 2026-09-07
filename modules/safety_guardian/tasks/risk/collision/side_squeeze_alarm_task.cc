/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/side_squeeze_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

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

bool HasLeftBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  // FRONT_LEFT is a frontal corner clip (front collision / cut-in), not a
  // side squeeze. Crossing traffic that later touches the tractor nose must
  // not be treated as squeezing from the left.
  return region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::REAR_LEFT;
}

bool HasRightBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::RIGHT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

bool NearbySide(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > kNearbySideSMinM &&
         s < kNearbySideSMaxM && std::fabs(l) < kNearbySideAbsLM;
}

const char* MissReason(bool enabled, std::size_t processed_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (!raw_hit) {
    return "no_high_risk";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

SideSqueezeAlarmTask::SideSqueezeAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "SideSqueezeAlarmTask";
}

bool SideSqueezeAlarmTask::Init() { return true; }

void SideSqueezeAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool SideSqueezeAlarmTask::EvaluateLeft(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return obstacle.region.ego_left_high_risk_area ||
         HasLeftBodyCollision(obstacle);
}

bool SideSqueezeAlarmTask::EvaluateRight(
    const WorldModelObstacle& obstacle) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  return obstacle.region.ego_right_high_risk_area ||
         HasRightBodyCollision(obstacle);
}

bool SideSqueezeAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  SideSqueezeAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.side_squeeze;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->side_squeeze_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "side squeeze enabled=N miss=disabled";
    return true;
  }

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
  std::size_t hr_n = 0;
  for (const auto& obstacle : processed) {
    const bool left_hr = obstacle.region.ego_left_high_risk_area;
    const bool right_hr = obstacle.region.ego_right_high_risk_area;
    const bool left_area = obstacle.region.ego_left_area;
    const bool right_area = obstacle.region.ego_right_area;
    const bool left_coll = HasLeftBodyCollision(obstacle);
    const bool right_coll = HasRightBodyCollision(obstacle);
    const bool left_hit = EvaluateLeft(obstacle);
    const bool right_hit = EvaluateRight(obstacle);
    const bool nearby = NearbySide(obstacle);
    if (nearby) {
      ++nearby_n;
    }
    if (left_hit || right_hit) {
      ++hr_n;
    }
    if (!left_hit && !right_hit && !nearby && !left_area && !right_area) {
      continue;
    }

    const char* gate = "none";
    if (left_hit || right_hit) {
      if (left_coll || right_coll) {
        gate = "side_coll";
      } else {
        gate = "high_risk";
      }
    } else if (left_area || right_area) {
      gate = "side_not_hr";
    } else {
      gate = "nearby_only";
    }

    ADEBUG << "side squeeze cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " L=" << classified_alarm::Yn(left_area)
          << " R=" << classified_alarm::Yn(right_area)
          << " L_hr=" << classified_alarm::Yn(left_hr)
          << " R_hr=" << classified_alarm::Yn(right_hr)
          << " L_coll=" << classified_alarm::Yn(left_coll)
          << " R_coll=" << classified_alarm::Yn(right_coll)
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
        RiskHazardClass::SIDE_SQUEEZE, "side_squeeze",
        classified_alarm::DirectionFromSides(hit_left, hit_right), hit_left,
        hit_right, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  AINFO << "side squeeze: active="
        << classified_alarm::Yn(alarm->active) << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " nearby=" << nearby_n
        << " hr=" << hr_n << " hit_id=" << hit_id
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << classified_alarm::Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, raw_hit, alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
