/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_blind_zone_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>

#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kKphPerMps = 3.6;
// EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标.
constexpr uint32_t kPrimaryDebugObstacle = 1;
constexpr uint32_t kFilteredDebugObstacle = 2;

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

const char* MissReason(bool enabled, bool speed_ok, bool stay_hit,
                       bool consecutive_ok, bool vanish_hit, bool suppressed,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (!speed_ok) {
    return "ego_speed";
  }
  if (suppressed) {
    return "suppressed_fcw";
  }
  if (stay_hit && !consecutive_ok) {
    return "consecutive_hold";
  }
  if (!stay_hit && !vanish_hit) {
    return "no_stay_or_vanish";
  }
  if (!active) {
    return "hold";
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

void FrontBlindZoneAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  prev_debug1_in_blind_ids_.clear();
}

bool FrontBlindZoneAlarmTask::HasFrontCollisionForTarget(
    const RiskLedger& ledger, uint32_t obstacle_id) const {
  const std::string target_id = std::to_string(obstacle_id);
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type != RiskType::FRONT_VEHICLE &&
        evidence.type != RiskType::FRONT_VRU &&
        evidence.type != RiskType::PLATOON_LEAD_FCW) {
      continue;
    }
    if (EvidenceTargetId(evidence) == target_id) {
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
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& classified = injector_->internal()->config().classified_risk;
    config = classified.front_blind_zone;
    allow_non_primary_imminent_control =
        classified.allow_non_primary_imminent_control;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_blind_zone_warn;
  alarm->active = false;

  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    prev_debug1_in_blind_ids_.clear();
    ADEBUG << "front blind zone: active=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const double ego_speed_kph = ego_speed_mps * kKphPerMps;
  const bool speed_ok =
      std::isfinite(ego_speed_kph) &&
      ego_speed_kph < std::max(0.0, config.max_ego_speed_kph);
  if (!speed_ok) {
    consecutive_hit_frames_ = 0;
    prev_debug1_in_blind_ids_.clear();
    ADEBUG << "front blind zone: active=N ego_kph=" << ego_speed_kph
           << " max_kph=" << config.max_ego_speed_kph << " miss=ego_speed";
    return true;
  }

  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const RiskLedger& ledger = frame->safety_codriver_model().risk_ledger;

  std::unordered_set<uint32_t> current_ids;
  std::unordered_set<uint32_t> debug1_in_blind_ids;
  bool stay_hit = false;
  uint32_t stay_id = 0;
  std::size_t debug1_n = 0;
  std::size_t debug2_n = 0;
  std::size_t blind_n = 0;
  for (const auto& obstacle : processed) {
    current_ids.insert(obstacle.id);
    const bool in_blind = obstacle.region.front_blind_area;
    if (in_blind) {
      ++blind_n;
    }
    ADEBUG << "front blind zone cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " is_debug=" << obstacle.is_debug_obstacle
           << " fb=" << classified_alarm::Yn(in_blind)
           << " body=" << classified_alarm::Yn(obstacle.region.ego_body_area);
    if (!in_blind) {
      continue;
    }
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    const bool is_debug1 =
        obstacle.is_debug_obstacle == kPrimaryDebugObstacle;
    const bool is_debug2 =
        obstacle.is_debug_obstacle == kFilteredDebugObstacle;
    if (is_debug1) {
      ++debug1_n;
      debug1_in_blind_ids.insert(obstacle.id);
    } else if (is_debug2) {
      ++debug2_n;
    }
    if ((is_debug1 || is_debug2) && !stay_hit) {
      stay_hit = true;
      stay_id = obstacle.id;
    }
  }

  bool vanish_hit = false;
  uint32_t vanish_id = 0;
  for (uint32_t id : prev_debug1_in_blind_ids_) {
    if (current_ids.find(id) != current_ids.end()) {
      continue;
    }
    vanish_hit = true;
    vanish_id = id;
    break;
  }
  prev_debug1_in_blind_ids_ = std::move(debug1_in_blind_ids);

  if (stay_hit) {
    ++consecutive_hit_frames_;
  } else {
    consecutive_hit_frames_ = 0;
  }

  const std::size_t required_frames =
      std::max<std::size_t>(1, config.consecutive_frames);
  const bool consecutive_ok = consecutive_hit_frames_ >= required_frames;
  const bool suppress_stay =
      consecutive_ok && config.suppress_when_front_collision &&
      HasFrontCollisionForTarget(ledger, stay_id);
  const bool suppress_vanish =
      vanish_hit && config.suppress_when_front_collision &&
      HasFrontCollisionForTarget(ledger, vanish_id);
  const bool suppressed = suppress_stay || suppress_vanish;
  alarm->active =
      (consecutive_ok && !suppress_stay) || (vanish_hit && !suppress_vanish);
  if (alarm->active) {
    alarms->front_warn.active = true;
    const bool use_stay = consecutive_ok && !suppress_stay;
    const uint32_t ledger_id = use_stay ? stay_id : vanish_id;
    const char* gate = use_stay ? "stay" : "vanish";
    const WorldModelObstacle* hit_obs =
        classified_alarm::FindProcessedObstacle(processed, ledger_id);
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::FRONT_BLIND_ZONE, "front_blind_zone", RiskDirection::FRONT,
        false, false, true, hit_obs, &frame->ego_model().State(),
        allow_non_primary_imminent_control,
        classified_alarm::MakeCollisionExtra(gate, hit_obs, 1.0e9));
  }

  {
    const char* hit = "none";
    if (consecutive_ok && !suppress_stay && vanish_hit && !suppress_vanish) {
      hit = "stay+vanish";
    } else if (consecutive_ok && !suppress_stay) {
      hit = "stay";
    } else if (vanish_hit && !suppress_vanish) {
      hit = "vanish";
    }
    std::ostringstream info;
    info << "front blind zone: active=" << classified_alarm::Yn(alarm->active)
         << " hit=" << hit << " processed=" << processed_n
         << " debug1=" << debug1_n << " debug2=" << debug2_n
         << " blind=" << blind_n << " stay_id=" << stay_id
         << " vanish_id=" << vanish_id << " ego_kph=" << ego_speed_kph
         << " consecutive=" << consecutive_hit_frames_ << "/"
         << required_frames
         << " stay_hit=" << classified_alarm::Yn(stay_hit)
         << " vanish=" << classified_alarm::Yn(vanish_hit)
         << " suppressed=" << classified_alarm::Yn(suppressed)
         << " ledger=" << classified_alarm::Yn(alarm->active);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, speed_ok, stay_hit, consecutive_ok, vanish_hit,
                         suppressed, alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
