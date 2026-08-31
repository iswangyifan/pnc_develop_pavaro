/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/multiple_vru_alarm_task.h"

#include <algorithm>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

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

const char* MissReason(bool enabled, std::size_t processed_n, std::size_t vru_n,
                       bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vru_n == 0) {
    return "no_vru";
  }
  if (!raw_hit) {
    return "count_below_min";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

MultipleVruAlarmTask::MultipleVruAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "MultipleVruAlarmTask";
}

bool MultipleVruAlarmTask::Init() { return true; }

void MultipleVruAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool MultipleVruAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  MultipleVruAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.multiple_vru;
  }

  auto* alarm =
      &frame->mutable_safety_codriver_model()->alarms.multiple_vru_warning;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "multiple vru enabled=N miss=disabled";
    return true;
  }

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  std::size_t vru_n = 0;
  std::size_t counted = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    ++vru_n;
    const bool in_hood = classified_alarm::InVruNeighborhood(obstacle);
    const bool has_coll = obstacle.collision_info.has_collision;
    const bool counted_this = in_hood || has_coll;
    if (counted_this) {
      ++counted;
    }
    ADEBUG << "multiple vru cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " vx=" << obstacle.vx << " vy=" << obstacle.vy
          << " hood=" << classified_alarm::Yn(in_hood)
          << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
          << " fb=" << classified_alarm::Yn(obstacle.region.front_blind_area)
          << " L=" << classified_alarm::Yn(obstacle.region.ego_left_area)
          << " R=" << classified_alarm::Yn(obstacle.region.ego_right_area)
          << " Lhr="
          << classified_alarm::Yn(obstacle.region.ego_left_high_risk_area)
          << " Rhr="
          << classified_alarm::Yn(obstacle.region.ego_right_high_risk_area)
          << " xL=" << classified_alarm::Yn(obstacle.region.left_crossing_area)
          << " xR=" << classified_alarm::Yn(obstacle.region.right_crossing_area)
          << " ciL="
          << classified_alarm::Yn(obstacle.region.left_front_cut_in_area)
          << " ciR="
          << classified_alarm::Yn(obstacle.region.right_front_cut_in_area)
          << " coll=" << classified_alarm::Yn(has_coll)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " counted=" << classified_alarm::Yn(counted_this);
  }

  const std::size_t min_count = std::max<std::size_t>(1, config.min_count);
  const bool raw_hit = counted >= min_count;
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);

  AINFO << "multiple vru summary active=" << classified_alarm::Yn(alarm->active)
        << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " vru=" << vru_n
        << " counted=" << counted << "/" << min_count
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << classified_alarm::Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, vru_n, raw_hit, alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
