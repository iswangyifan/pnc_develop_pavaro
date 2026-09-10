/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_blind_zone_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyFrontSMaxM = 8.0;
constexpr double kNearbyFrontAbsLM = 5.0;
constexpr double kKphPerMps = 3.6;

const char* ObstacleTypeName(WorldModelObstacle::ObstacleType type) {
  switch (type) {
    case WorldModelObstacle::ObstacleType::PEDESTRIAN:
      return "PEDESTRIAN";
    case WorldModelObstacle::ObstacleType::BICYCLE:
      return "BICYCLE";
    case WorldModelObstacle::ObstacleType::VEHICLE:
      return "VEHICLE";
    case WorldModelObstacle::ObstacleType::UNKNOWN:
      return "UNKNOWN";
    case WorldModelObstacle::ObstacleType::UNKNOWN_MOVABLE:
      return "UNKNOWN_MOVABLE";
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

const char* MissReason(bool enabled, bool speed_ok, std::size_t processed_n,
                       bool raw_hit, bool suppressed, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (!speed_ok) {
    return "ego_speed";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (!raw_hit) {
    return "no_in_blind";
  }
  if (suppressed) {
    return "suppressed_fcw";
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

bool FrontBlindZoneAlarmTask::IsEligibleTarget(
    const WorldModelObstacle& obstacle,
    const FrontBlindZoneAlarmConfig& config) const {
  // Vehicles belong to front_veh_collision, not blind-zone presence.
  if (classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  if (classified_alarm::IsVru(obstacle)) {
    return true;
  }
  if (!config.allow_unknown) {
    return false;
  }
  return obstacle.type == WorldModelObstacle::ObstacleType::UNKNOWN ||
         obstacle.type == WorldModelObstacle::ObstacleType::UNKNOWN_MOVABLE;
}

bool FrontBlindZoneAlarmTask::EvaluateBlindZone(
    const WorldModelObstacle& obstacle) const {
  return obstacle.region.front_blind_area;
}

bool FrontBlindZoneAlarmTask::HasFrontCollisionForTarget(
    const RiskLedger& ledger, uint32_t obstacle_id) const {
  const std::string target_id = std::to_string(obstacle_id);
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.source != RiskSource::CLASSIFIED) {
      continue;
    }
    if (evidence.hazard_class != RiskHazardClass::FRONT_VEHICLE &&
        evidence.hazard_class != RiskHazardClass::FRONT_VRU) {
      continue;
    }
    if (evidence.target_id == target_id) {
      return true;
    }
  }
  return false;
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
    ADEBUG << "front blind zone enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const double ego_speed_kph = ego_speed_mps * kKphPerMps;
  const bool speed_ok =
      std::isfinite(ego_speed_kph) &&
      ego_speed_kph < std::max(0.0, config.max_ego_speed_kph);
  if (!speed_ok) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "front blind zone: active=N ego_kph=" << ego_speed_kph
           << " max_kph=" << config.max_ego_speed_kph << " miss=ego_speed";
    return true;
  }

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();
  const RiskLedger& ledger =
      frame->safety_codriver_model().risk_ledger;

  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t blind_n = 0;
  std::size_t nearby_n = 0;
  std::size_t eligible_n = 0;
  for (const auto& obstacle : processed) {
    const bool in_blind = EvaluateBlindZone(obstacle);
    const bool nearby = NearbyFront(obstacle);
    const bool eligible = IsEligibleTarget(obstacle, config);
    if (in_blind) {
      ++blind_n;
    }
    if (nearby) {
      ++nearby_n;
    }
    if (eligible) {
      ++eligible_n;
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
          << " elig=" << classified_alarm::Yn(eligible)
          << " hit=" << classified_alarm::Yn(in_blind && eligible);
    if (in_blind && eligible && !raw_hit) {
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
  const bool consecutive_ok = consecutive_hit_frames_ >= required_frames;
  const bool suppressed =
      consecutive_ok && config.suppress_when_front_collision &&
      HasFrontCollisionForTarget(ledger, hit_id);
  alarm->active = consecutive_ok && !suppressed;
  if (alarm->active) {
    alarms->front_warn.active = true;
    // WARNING HMI-only: allow_brake=true so this vote is skipped in SearchSpace
    // AND and does not veto COLLISION/OCC braking. Severity stays WARNING so
    // blind zone cannot become the search primary.
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskHazardClass::FRONT_BLIND_ZONE, "front_blind_zone",
        RiskDirection::FRONT, false, false, true,
        classified_alarm::FindProcessedObstacle(processed, hit_id));
  }

  {
    std::ostringstream info;
    info << "front blind zone: active=" << classified_alarm::Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " nearby=" << nearby_n << " blind=" << blind_n
         << " eligible=" << eligible_n << " hit_id=" << hit_id
         << " ego_kph=" << ego_speed_kph
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit)
         << " suppressed=" << classified_alarm::Yn(suppressed);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, speed_ok, processed_n, raw_hit, suppressed,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
