/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_blind_zone_alarm_task.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyFrontSMaxM = 8.0;
constexpr double kNearbyFrontAbsLM = 5.0;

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

bool NearbyFront(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s > -1.0 &&
         s < kNearbyFrontSMaxM && std::fabs(l) < kNearbyFrontAbsLM;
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
    return "no_in_blind";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

}  // namespace

FrontBlindZoneAlarmTask::FrontBlindZoneAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontBlindZoneAlarmTask";
}

bool FrontBlindZoneAlarmTask::Init() { return true; }

void FrontBlindZoneAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool FrontBlindZoneAlarmTask::EvaluateBlindZone(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.front_blind_area;
}

bool FrontBlindZoneAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontBlindZoneAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config = injector_->internal()->config().classified_risk.front_blind_zone;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_blind_zone_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    AINFO << "front blind zone enabled=N miss=disabled";
    return true;
  }

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t blind_n = 0;
  std::size_t nearby_n = 0;
  for (const auto& obstacle : processed) {
    const bool in_blind = EvaluateBlindZone(obstacle);
    const bool nearby = NearbyFront(obstacle);
    if (in_blind) {
      ++blind_n;
    }
    if (nearby) {
      ++nearby_n;
    }
    if (!in_blind && !nearby) {
      continue;
    }
    ADEBUG << "front blind zone cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " vx=" << obstacle.vx << " vy=" << obstacle.vy
          << " fb=" << classified_alarm::Yn(obstacle.region.front_blind_area)
          << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
          << " body=" << classified_alarm::Yn(obstacle.region.ego_body_area)
          << " coll="
          << classified_alarm::Yn(obstacle.collision_info.has_collision)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " hit=" << classified_alarm::Yn(in_blind);
    if (in_blind && !raw_hit) {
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
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::FRONT_BLIND_ZONE, "front_blind_zone",
        RiskDirection::FRONT, false, false, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  AINFO << "front blind zone: active="
        << classified_alarm::Yn(alarm->active) << " raw_pred=" << raw_pred_n
        << " processed=" << processed_n << " nearby=" << nearby_n
        << " blind=" << blind_n << " hit_id=" << hit_id
        << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
        << " raw_hit=" << classified_alarm::Yn(raw_hit) << " miss="
        << MissReason(true, processed_n, raw_hit, alarm->active);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
