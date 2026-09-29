/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/vru_abnormal_behavior_alarm_task.h"

#include <cmath>
#include <sstream>
#include <string>

#include "common/logger.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/safety_codriver/alarm_output.h"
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
                       std::size_t hood_n, bool raw_hit, bool active,
                       std::size_t skipped_front_vru_n) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vru_n == 0) {
    return "no_vru";
  }
  if (skipped_front_vru_n >= vru_n) {
    return "front_vru";
  }
  if (hood_n == 0) {
    return "not_in_hood";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

// Same-sign lateral position and vel_y_rel means the VRU is leaving the ego
// centerline. Side regions use DirectionFromRegion; otherwise SL_l / y.
bool IsLaterallyOutward(const WorldModelObstacle& obstacle) {
  if (!std::isfinite(obstacle.vel_y_rel)) {
    return false;
  }
  const RiskDirection dir = classified_alarm::DirectionFromRegion(obstacle);
  if (dir == RiskDirection::LEFT) {
    return classified_alarm::LateralClosingTowardEgo(true, obstacle.vel_y_rel) <
           0.0;
  }
  if (dir == RiskDirection::RIGHT) {
    return classified_alarm::LateralClosingTowardEgo(false,
                                                     obstacle.vel_y_rel) < 0.0;
  }
  const double lat = std::isfinite(obstacle.sl_coordinate.SL_l)
                         ? obstacle.sl_coordinate.SL_l
                         : obstacle.y;
  if (!std::isfinite(lat) || lat == 0.0) {
    return false;
  }
  return lat * obstacle.vel_y_rel > 0.0;
}

bool IsDarting(const WorldModelObstacle& obstacle,
               const VruAbnormalBehaviorAlarmConfig& config) {
  return std::isfinite(obstacle.vel_y_rel) &&
         std::fabs(obstacle.vel_y_rel) >= config.min_lat_speed_mps &&
         !IsLaterallyOutward(obstacle);
}

bool HasFrontVruForTarget(const RiskLedger& ledger, uint32_t obstacle_id) {
  const std::string target_id = std::to_string(obstacle_id);
  for (const auto& evidence : ledger.evidences()) {
    if (evidence.type == RiskType::FRONT_VRU &&
        EvidenceTargetId(evidence) == target_id) {
      return true;
    }
  }
  return false;
}

void SetOneDirectionFromRegion(AlarmOutput* alarms,
                              const WorldModelObstacle& obstacle) {
  if (alarms == nullptr) {
    return;
  }
  const auto& region = obstacle.region;
  const bool left = region.ego_left_high_risk_area || region.ego_left_area ||
                    region.left_crossing_area || region.left_front_cut_in_area;
  const bool right = region.ego_right_high_risk_area || region.ego_right_area ||
                     region.right_crossing_area ||
                     region.right_front_cut_in_area;
  if (left && !right) {
    alarms->left_warn.active = true;
    return;
  }
  if (right && !left) {
    alarms->right_warn.active = true;
    return;
  }
  if (left && right) {
    if (std::isfinite(obstacle.sl_coordinate.SL_l) &&
        obstacle.sl_coordinate.SL_l < 0.0) {
      alarms->right_warn.active = true;
    } else {
      alarms->left_warn.active = true;
    }
    return;
  }
  alarms->front_warn.active = true;
}

}  // namespace

VruAbnormalBehaviorAlarmTask::VruAbnormalBehaviorAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "VruAbnormalBehaviorAlarmTask";
}

bool VruAbnormalBehaviorAlarmTask::Init() { return true; }

void VruAbnormalBehaviorAlarmTask::Reset() { consecutive_hit_frames_ = 0; }

bool VruAbnormalBehaviorAlarmTask::EvaluateAbnormal(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const VruAbnormalBehaviorAlarmConfig& config) const {
  if (!classified_alarm::IsVru(obstacle) ||
      !classified_alarm::InVruAlarmScope(obstacle)) {
    return false;
  }
  const bool darting = IsDarting(obstacle, config);
  const bool against_traffic =
      obstacle.region.front_driving_area &&
      classified_alarm::IsOppositeDirection(obstacle, ego,
                                            config.opposite_heading_deg);
  return darting || against_traffic;
}

bool VruAbnormalBehaviorAlarmTask::Execute(Frame* frame,
                                           GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  VruAbnormalBehaviorAlarmConfig config;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    config =
        injector_->internal()->config().classified_risk.vru_abnormal_behavior;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->vru_abnormal_behavior_warn;
  alarm->active = false;
  if (!config.enabled) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "vru abnormal enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    consecutive_hit_frames_ = 0;
    ADEBUG << "vru abnormal miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  bool raw_hit = false;
  const WorldModelObstacle* hit_obstacle = nullptr;
  uint32_t hit_id = 0;
  std::size_t vru_n = 0;
  std::size_t hood_n = 0;
  std::size_t skipped_front_vru_n = 0;
  const RiskLedger& ledger = frame->safety_codriver_model().risk_ledger;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    ++vru_n;
    if (config.suppress_when_front_vru &&
        HasFrontVruForTarget(ledger, obstacle.id)) {
      ++skipped_front_vru_n;
      ADEBUG << "vru abnormal cand id=" << obstacle.id
             << " type=" << ObstacleTypeName(obstacle.type)
             << " gate=front_vru hit=N";
      continue;
    }
    const bool in_hood = classified_alarm::InVruNeighborhood(obstacle);
    const bool has_coll = obstacle.collision_info.has_collision;
    const bool in_scope = classified_alarm::InVruAlarmScope(obstacle);
    if (in_scope) {
      ++hood_n;
    }
    const bool fast_lat =
        std::isfinite(obstacle.vel_y_rel) &&
        std::fabs(obstacle.vel_y_rel) >= config.min_lat_speed_mps;
    const bool outward = IsLaterallyOutward(obstacle);
    const bool darting = IsDarting(obstacle, config);
    const bool opposite = classified_alarm::IsOppositeDirection(
        obstacle, ego, config.opposite_heading_deg);
    const bool against_traffic =
        obstacle.region.front_driving_area && opposite;
    const bool hit = EvaluateAbnormal(obstacle, ego, config);
    const double hd_deg = classified_alarm::HeadingAbsDiffDeg(obstacle, ego);

    const char* gate = "none";
    if (hit) {
      if (darting && against_traffic) {
        gate = "dart+against";
      } else if (darting) {
        gate = "dart";
      } else {
        gate = "against";
      }
    } else if (!in_scope) {
      gate = "not_in_hood";
    } else if (fast_lat && outward) {
      gate = "outward";
    } else if (!darting && !obstacle.region.front_driving_area) {
      gate = "no_dart_no_fd";
    } else if (!darting && !opposite) {
      gate = "no_dart_not_opp";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "vru abnormal cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " vy_rel=" << obstacle.vel_y_rel << "/" << config.min_lat_speed_mps
          << " hd=" << hd_deg << "/" << config.opposite_heading_deg
          << " hood=" << classified_alarm::Yn(in_hood)
          << " fd=" << classified_alarm::Yn(obstacle.region.front_driving_area)
          << " L=" << classified_alarm::Yn(obstacle.region.ego_left_area)
          << " R=" << classified_alarm::Yn(obstacle.region.ego_right_area)
          << " xL=" << classified_alarm::Yn(obstacle.region.left_crossing_area)
          << " xR=" << classified_alarm::Yn(obstacle.region.right_crossing_area)
          << " coll=" << classified_alarm::Yn(has_coll)
          << " ev=" << classified_alarm::Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " dart=" << classified_alarm::Yn(darting)
          << " outward=" << classified_alarm::Yn(outward)
          << " opp=" << classified_alarm::Yn(opposite)
          << " against=" << classified_alarm::Yn(against_traffic)
          << " scope=" << classified_alarm::Yn(in_scope)
          << " gate=" << gate << " hit=" << classified_alarm::Yn(hit);
    if (hit && !raw_hit) {
      raw_hit = true;
      hit_id = obstacle.id;
      hit_obstacle = &obstacle;
    }
  }

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  alarm->active = classified_alarm::UpdateConsecutive(
      raw_hit, required_frames, &consecutive_hit_frames_);
  if (alarm->active && hit_obstacle != nullptr) {
    SetOneDirectionFromRegion(alarms, *hit_obstacle);
    classified_alarm::AppendClassifiedEvidence(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::VRU_ABNORMAL, "vru_abnormal",
        classified_alarm::DirectionFromRegion(*hit_obstacle), false, false,
        true, hit_obstacle, &ego);
  }

  {
    std::ostringstream info;
    info << "vru abnormal: active=" << classified_alarm::Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " vru=" << vru_n << " skip_fv=" << skipped_front_vru_n
         << " hood=" << hood_n << " hit_id=" << hit_id
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, vru_n, hood_n, raw_hit,
                         alarm->active, skipped_front_vru_n);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
