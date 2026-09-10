/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"

#include <cmath>
#include <sstream>
#include <string>

#include "common/logger.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kMinClosingForTtcMps = 0.5;
constexpr double kCollisionUnsetSentinel = 1.0e8;
constexpr double kNearbyRearSMinM = -80.0;
constexpr double kNearbyRearAbsLM = 6.0;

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

bool HasRearBodyCollision(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision) {
    return false;
  }
  const CollisionContactRegion region =
      obstacle.collision_info.contact_region;
  return region == CollisionContactRegion::REAR ||
         region == CollisionContactRegion::REAR_LEFT ||
         region == CollisionContactRegion::REAR_RIGHT;
}

bool PassesCollisionTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const double ttc = obstacle.collision_info.ttc_sec;
  return std::isfinite(ttc) && ttc >= 0.0 && ttc < kCollisionUnsetSentinel &&
         ttc < ttc_sec;
}

bool NearbyRear(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s < 0.0 &&
         s > kNearbyRearSMinM && std::fabs(l) < kNearbyRearAbsLM;
}

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t rear_n, bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (rear_n == 0) {
    return "no_rear_vehicle";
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

RearFastApproachingAlarmTask::RearFastApproachingAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "RearFastApproachingAlarmTask";
}

bool RearFastApproachingAlarmTask::Init() { return true; }

void RearFastApproachingAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool RearFastApproachingAlarmTask::EvaluateRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const RearFastApproachingAlarmConfig& config) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  const bool in_rear =
      obstacle.region.ego_rear_area || HasRearBodyCollision(obstacle);
  if (!in_rear) {
    return false;
  }
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (HasRearBodyCollision(obstacle) &&
      PassesCollisionTtc(obstacle, config.ttc_sec)) {
    return true;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || obstacle.vel_x_rel <= 0.0) {
    return false;
  }
  if (obstacle.vel_x_rel >= config.min_closing_speed_mps) {
    return true;
  }
  const double gap_m = -obstacle.sl_coordinate.SL_s;
  if (!(std::isfinite(gap_m) && gap_m > 0.0 &&
        obstacle.vel_x_rel >= kMinClosingForTtcMps)) {
    return false;
  }
  return (gap_m / obstacle.vel_x_rel) < config.ttc_sec;
}

bool RearFastApproachingAlarmTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  RearFastApproachingAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config =
        injector_->internal()->config().classified_risk.rear_fast_approaching;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->rear_fast_approach_veh_warn;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "rear approaching enabled=N miss=disabled";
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
  std::size_t rear_n = 0;
  std::size_t nearby_n = 0;
  for (const auto& obstacle : processed) {
    const bool is_vehicle = classified_alarm::IsVehicle(obstacle);
    const bool rear_coll = HasRearBodyCollision(obstacle);
    const bool in_rear = obstacle.region.ego_rear_area || rear_coll;
    const bool nearby = NearbyRear(obstacle);
    if (is_vehicle && in_rear) {
      ++rear_n;
    }
    if (is_vehicle && nearby) {
      ++nearby_n;
    }
    if (!(is_vehicle && (in_rear || nearby))) {
      continue;
    }

    const bool same_dir = classified_alarm::IsSameDirection(
        obstacle, ego, config.same_direction_heading_deg);
    const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);
    const bool coll_ttc_ok =
        rear_coll && PassesCollisionTtc(obstacle, config.ttc_sec);
    const bool closing = std::isfinite(obstacle.vel_x_rel) &&
                         obstacle.vel_x_rel > 0.0;
    const bool speed_ok =
        closing && obstacle.vel_x_rel >= config.min_closing_speed_mps;
    const double gap_m = -obstacle.sl_coordinate.SL_s;
    double gap_ttc = 1.0e9;
    bool gap_ttc_ok = false;
    if (closing && std::isfinite(gap_m) && gap_m > 0.0 &&
        obstacle.vel_x_rel >= kMinClosingForTtcMps) {
      gap_ttc = gap_m / obstacle.vel_x_rel;
      gap_ttc_ok = gap_ttc < config.ttc_sec;
    }
    const bool hit = EvaluateRear(obstacle, ego, config);
    const char* gate = "none";
    if (hit) {
      if (coll_ttc_ok) {
        gate = "coll_ttc";
      } else if (speed_ok) {
        gate = "vx_rel";
      } else if (gap_ttc_ok) {
        gate = "gap_ttc";
      }
    } else if (!in_rear) {
      gate = "not_rear";
    } else if (!same_dir) {
      gate = "not_same_dir";
    } else if (!closing) {
      gate = "not_closing";
    } else if (!speed_ok && !gap_ttc_ok && !coll_ttc_ok) {
      gate = "slow_or_far";
    }

    ADEBUG << "rear approaching cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " vx_rel=" << obstacle.vel_x_rel << "/"
          << config.min_closing_speed_mps
          << " rear=" << classified_alarm::Yn(obstacle.region.ego_rear_area)
          << " hd=" << hd_deg << "/" << config.same_direction_heading_deg
          << " same_dir=" << classified_alarm::Yn(same_dir)
          << " coll="
          << classified_alarm::Yn(obstacle.collision_info.has_collision)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " ttc_c=" << obstacle.collision_info.ttc_sec << "/"
          << config.ttc_sec << " gap_ttc=" << gap_ttc << "/" << config.ttc_sec
          << " gate=" << gate << " hit=" << classified_alarm::Yn(hit);
    if (hit && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
    }
  }

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (alarm->active) {
    // TODO(safety_guardian): 暂不点 rear 方位灯，避免 HMI 后向灯过频；
    // 功能告警通道 rear_fast_approach_veh_warn 与账本约束仍保留。恢复时取消下行注释。
    // alarms->rear_warn.active = true;
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::REAR_FAST_APPROACH, "rear_fast_approach",
        RiskDirection::REAR, true, true, false,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  {
    std::ostringstream info;
    info << "rear approaching: active=" << classified_alarm::Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " nearby=" << nearby_n << " rear=" << rear_n
         << " hit_id=" << hit_id
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, rear_n, raw_hit, alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
