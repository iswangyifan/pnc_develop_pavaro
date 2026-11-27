/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vru_collision_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "common/logger.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kCollisionUnsetSentinel = 1.0e8;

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

using classified_alarm::Yn;

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vru_n, std::size_t region_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vru_n == 0) {
    return "no_vru";
  }
  if (region_n == 0) {
    return "not_front";
  }
  if (!raw_hit) {
    return "fail_gates";
  }
  if (!active) {
    return "consecutive_hold";
  }
  return "ok";
}

bool CollisionValueSet(double value) {
  return std::isfinite(value) && value < kCollisionUnsetSentinel;
}

bool PassesCollisionTtc(const WorldModelObstacle& obstacle, double ttc_sec) {
  const auto& collision = obstacle.collision_info;
  if (!collision.has_collision || !CollisionValueSet(collision.ttc_sec)) {
    return false;
  }
  return collision.ttc_sec >= 0.0 && collision.ttc_sec < ttc_sec;
}

bool CurrentlyRearOrigin(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return false;
  }
  return obstacle.region.ego_rear_area;
}

bool CurrentlySideOrigin(const WorldModelObstacle& obstacle) {
  if (obstacle.region.front_driving_area) {
    return false;
  }
  return obstacle.region.ego_left_area || obstacle.region.ego_right_area;
}

bool IsFrontContactRegion(CollisionContactRegion region) {
  return region == CollisionContactRegion::FRONT ||
         region == CollisionContactRegion::FRONT_LEFT ||
         region == CollisionContactRegion::FRONT_RIGHT;
}

bool IsCrossingContactRegion(CollisionContactRegion region) {
  // Crossing FCW also accepts pure side first-entry (LEFT/RIGHT): lateral
  // cut-through often hits the flank before the front bumper corner.
  return IsFrontContactRegion(region) ||
         region == CollisionContactRegion::LEFT ||
         region == CollisionContactRegion::RIGHT;
}

bool InDrivingCorridor(const WorldModelObstacle& obstacle) {
  if (obstacle.collision_info.has_collision) {
    const CollisionContactRegion region =
        obstacle.collision_info.contact_region;
    if (IsFrontContactRegion(region)) {
      return obstacle.region.front_driving_area;
    }
    if (region == CollisionContactRegion::REAR ||
        region == CollisionContactRegion::REAR_LEFT ||
        region == CollisionContactRegion::REAR_RIGHT ||
        region == CollisionContactRegion::LEFT ||
        region == CollisionContactRegion::RIGHT) {
      return false;
    }
  }
  return obstacle.region.front_driving_area;
}

bool InCrossingArea(const WorldModelObstacle& obstacle) {
  if (!obstacle.collision_info.has_collision ||
      !IsCrossingContactRegion(obstacle.collision_info.contact_region)) {
    return false;
  }
  return obstacle.region.left_crossing_area ||
         obstacle.region.right_crossing_area;
}

}  // namespace

FrontVruCollisionAlarmTask::FrontVruCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVruCollisionAlarmTask";
}

bool FrontVruCollisionAlarmTask::Init() { return true; }

void FrontVruCollisionAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
  imminent_confirmation_.Reset();
  opening_exempt_ids_.clear();
  next_opening_exempt_ids_.clear();
}

FrontVruCollisionAlarmTask::OpeningExemptResult
FrontVruCollisionAlarmTask::EvaluateOpeningExempt(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    double ego_front_offset_m, const FrontVruCollisionAlarmConfig& config,
    double response_time_sec, double ego_stop_decel_mps2) {
  OpeningExemptResult result;
  result.gap_th_m = std::numeric_limits<double>::infinity();
  if (!(config.opening_exempt_min_rel_speed_mps > 0.0) || !ego.valid) {
    return result;
  }
  const double v_ego = EgoLongitudinalSpeedMps(
      ego, std::max(0.0, ego.speed_mps), obstacle.sl_coordinate);
  const double v_obs = ObstacleLongitudinalSpeedMps(obstacle, ego.loc_heading);
  result.v_open_mps = v_obs - v_ego;
  result.a_lon_mps2 = ObstacleLongitudinalAccelMps2(obstacle, ego.loc_heading);
  const bool accel_valid =
      obstacle.speed_accel_filter.valid || obstacle.has_acceleration;

  // Ego stops from v_ego after the response delay; the target cannot stop
  // faster than obs_max_decel, so its stop distance extends the gap.
  const double t_resp =
      std::isfinite(response_time_sec) && response_time_sec > 0.0
          ? response_time_sec
          : 0.0;
  if (std::isfinite(v_ego) && ego_stop_decel_mps2 > 0.0) {
    const double ego_stop = v_ego * t_resp +
                            v_ego * v_ego / (2.0 * ego_stop_decel_mps2);
    const double obs_v = std::max(0.0, v_obs);
    const double obs_stop =
        config.opening_exempt_obs_max_decel_mps2 > 0.0
            ? obs_v * obs_v / (2.0 * config.opening_exempt_obs_max_decel_mps2)
            : 0.0;
    result.gap_th_m =
        std::max(config.opening_exempt_min_gap_m, ego_stop - obs_stop);
  }

  const double gap = FrontHardBrakeGapM(obstacle, ego_front_offset_m);
  const bool gate =
      std::isfinite(v_ego) &&
      v_ego < config.opening_exempt_max_ego_speed_kph / 3.6 && accel_valid &&
      std::isfinite(result.a_lon_mps2) &&
      result.a_lon_mps2 > -config.opening_exempt_max_target_decel_mps2 &&
      std::isfinite(gap) && gap < kLonBrakeUnsetGapSentinel &&
      gap > result.gap_th_m;
  const bool was_exempt = opening_exempt_ids_.count(obstacle.id) > 0;
  const double rel_speed_th =
      was_exempt ? std::min(config.opening_exempt_exit_rel_speed_mps,
                            config.opening_exempt_min_rel_speed_mps)
                 : config.opening_exempt_min_rel_speed_mps;
  result.exempt = gate && std::isfinite(result.v_open_mps) &&
                  result.v_open_mps > rel_speed_th;
  if (result.exempt) {
    next_opening_exempt_ids_.insert(obstacle.id);
  }
  return result;
}

bool FrontVruCollisionAlarmTask::EvaluateDrivingCorridor(
    const WorldModelObstacle& obstacle,
    const FrontVruCollisionAlarmConfig& config) const {
  return PassesCollisionTtc(obstacle, config.ttc_sec);
}

bool FrontVruCollisionAlarmTask::EvaluateCrossing(
    const WorldModelObstacle& obstacle,
    const FrontVruCollisionAlarmConfig& config) const {
  return PassesCollisionTtc(obstacle, config.ttc_sec);
}

bool FrontVruCollisionAlarmTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVruCollisionAlarmConfig config;
  double ego_front_offset_m = 6.521;
  double lead_bound_margin_m = 0.0;
  const std::vector<double>* safety_dist_speed_kph = nullptr;
  const std::vector<double>* safety_dist_m = nullptr;
  double decel_gain = 1.0;
  double response_time_sec = kLonBrakeResponseTimeSec;
  double ego_stop_decel_mps2 = 3.0;
  static const SafetyGuardianConfig default_root;
  const auto& root_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config()
          : default_root;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.front_vru_collision;
    allow_non_primary_imminent_control =
        root.risk.allow_non_primary_imminent_control;
    ego_front_offset_m = root.ego_geometry.ego_front_offset_m;
    lead_bound_margin_m = root.ego_region_map.front_driving_lead_bound_margin_m;
    safety_dist_speed_kph = &root.lon_brake.safety_dist_speed_kph;
    safety_dist_m = &root.lon_brake.safety_dist_m;
    decel_gain = root.lon_brake.decel_gain;
    response_time_sec = root.lon_brake.response_time_sec;
    ego_stop_decel_mps2 = root.lon_brake.inside_safety_dist_min_decel_mps2;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_vru_collision_warn;
  alarm->active = false;

  if (!config.enabled) {
    Reset();
    ADEBUG << "front vru collision enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "front vru collision miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  const std::vector<WorldModelTrajectoryPoint> ego_path =
      frame->ego_model().HasPathGeometry()
          ? frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory()
          : std::vector<WorldModelTrajectoryPoint>{};
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  auto grade_params = classified_alarm::MakeTtcAndDecelProximityParams(
      config, config.ttc_sec, safety_dist_speed_kph, safety_dist_m, decel_gain,
      response_time_sec);
  classified_alarm::ConfigureForwardGrade(root_config, frame->ego_model(),
                                          frame->world_model(), &grade_params);
  grade_params.side_upgrade_max_ttc_sec = config.side_upgrade_max_ttc_sec;
  grade_params.required_decel_use_current_lateral_overlap =
      config.required_decel_use_current_lateral_overlap;
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           root_config.risk.confirmation_max_gap_sec);
  imminent_confirmation_.BeginFrame(
      frame->timestamp_sec(), root_config.risk.confirmation_max_gap_sec);
  next_opening_exempt_ids_.clear();
  RiskSeverity best_severity = RiskSeverity::NONE;
  const WorldModelObstacle* best_obstacle = nullptr;
  const char* best_gate = nullptr;
  bool best_opening_exempt = false;
  bool best_has_grade_arms = false;
  classified_alarm::ForwardGradeArms best_grade_arms;
  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t vru_n = 0;
  std::size_t region_n = 0;
  std::size_t skipped_rear_n = 0;
  std::size_t skipped_side_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVru(obstacle)) {
      continue;
    }
    ++vru_n;
    const bool in_corridor = InDrivingCorridor(obstacle);
    const bool in_crossing = InCrossingArea(obstacle);
    const bool front_contact =
        obstacle.collision_info.has_collision &&
        IsFrontContactRegion(obstacle.collision_info.contact_region);
    const bool collision_ttc_ok =
        PassesCollisionTtc(obstacle, config.ttc_sec);
    // Near-distance brake entry: gap < d_s only counts inside the driving
    // corridor (same product intent as the removed fixed 2 m corridor near).
    const bool corridor_ds =
        in_corridor &&
        classified_alarm::BumperGapInsideSafetyDist(
            obstacle, ego, ego_front_offset_m, grade_params);
    const bool independent_decel =
        classified_alarm::HasIndependentForwardDecelRisk(
            obstacle, ego, ego_front_offset_m, grade_params);
    if (in_corridor || in_crossing || (front_contact && collision_ttc_ok) ||
        corridor_ds) {
      ++region_n;
    }
    if (!in_corridor && !in_crossing) {
      if (CurrentlyRearOrigin(obstacle)) {
        if (front_contact || corridor_ds) {
          ++skipped_rear_n;
        }
        continue;
      }
      if (CurrentlySideOrigin(obstacle)) {
        if (front_contact || corridor_ds) {
          ++skipped_side_n;
        }
        continue;
      }
      if (!(front_contact && collision_ttc_ok) && !corridor_ds) {
        continue;
      }
    }

    const bool enforce_lead_bound =
        root_config.ego_region_map.front_driving_clamp_to_lead;
    const bool corridor_lead_ok =
        !enforce_lead_bound ||
        classified_alarm::CrossingCollisionWithinLeadRear(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool crossing_lead_ok =
        !enforce_lead_bound ||
        classified_alarm::CrossingCollisionWithinLeadRearAtTtc(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool driving_hit = in_corridor &&
                             EvaluateDrivingCorridor(obstacle, config) &&
                             corridor_lead_ok;
    const bool crossing_hit =
        in_crossing && EvaluateCrossing(obstacle, config) && crossing_lead_ok;
    const bool overlap_hit =
        !in_corridor && !in_crossing && collision_ttc_ok && corridor_lead_ok;
    const bool decel_lead_ok =
        !enforce_lead_bound ||
        classified_alarm::CurrentForwardTargetWithinLeadRear(
            obstacle, ego, frame->input_snapshot(), ego_path,
            lead_bound_margin_m);
    const bool corridor_required_decel =
        in_corridor && independent_decel && decel_lead_ok;
    const bool crossing_required_decel =
        in_crossing && collision_ttc_ok && independent_decel && decel_lead_ok;
    const bool hit = driving_hit || crossing_hit || overlap_hit || corridor_ds ||
                     corridor_required_decel || crossing_required_decel;

    const char* gate = "none";
    if (corridor_ds) {
      gate = "corridor_ds";
    } else if (driving_hit) {
      gate = "corridor_coll_ttc";
    } else if (corridor_required_decel) {
      gate = "corridor_required_decel";
    } else if (crossing_hit) {
      gate = "crossing_coll_ttc";
    } else if (crossing_required_decel) {
      gate = "crossing_required_decel";
    } else if (overlap_hit) {
      gate = "overlap_coll_ttc";
    } else if (!corridor_lead_ok) {
      gate = "past_lead";
    } else if (in_crossing && !crossing_lead_ok) {
      gate = "past_lead_ttc";
    } else if (!collision_ttc_ok) {
      gate = "coll_ttc";
    } else {
      gate = "fail_gates";
    }

    ADEBUG << "front vru cand id=" << obstacle.id
          << " type=" << ObstacleTypeName(obstacle.type)
          << " static=" << Yn(obstacle.is_static)
          << " s=" << obstacle.sl_coordinate.SL_s
          << " l=" << obstacle.sl_coordinate.SL_l
          << " l_dot=" << obstacle.sl_coordinate.SL_l_dot
          << " corridor=" << Yn(in_corridor)
          << " cross_L=" << Yn(obstacle.region.left_crossing_area)
          << " cross_R=" << Yn(obstacle.region.right_crossing_area)
          << " coll=" << Yn(obstacle.collision_info.has_collision)
          << " ev=" << Yn(obstacle.collision_info.evaluated)
          << " contact="
          << classified_alarm::ContactRegionName(
                 obstacle.collision_info.contact_region)
          << " coll_ttc=" << obstacle.collision_info.ttc_sec << "/"
          << config.ttc_sec << " coll_ttc_ok=" << Yn(collision_ttc_ok)
          << " gap=" << FrontHardBrakeGapM(obstacle, ego_front_offset_m)
          << " path_s=" << obstacle.collision_info.path_s
          << " vx_rel=" << obstacle.vel_x_rel
          << " driving_hit=" << Yn(driving_hit)
          << " crossing_hit=" << Yn(crossing_hit)
          << " overlap_hit=" << Yn(overlap_hit)
          << " corridor_ds=" << Yn(corridor_ds)
          << " corridor_req=" << Yn(corridor_required_decel)
          << " crossing_req=" << Yn(crossing_required_decel)
          << " corridor_lead_ok=" << Yn(corridor_lead_ok)
          << " crossing_lead_ok=" << Yn(crossing_lead_ok)
          << " gate=" << gate << " hit=" << Yn(hit);
    if (hit) {
      raw_hit = true;
      const OpeningExemptResult opening = EvaluateOpeningExempt(
          obstacle, ego, ego_front_offset_m, config, response_time_sec,
          ego_stop_decel_mps2);
      if (config.opening_exempt_min_rel_speed_mps > 0.0) {
        ADEBUG << "front vru opening id=" << obstacle.id
               << " v_open=" << opening.v_open_mps
               << " a_lon=" << opening.a_lon_mps2
               << " acc_valid="
               << Yn(obstacle.speed_accel_filter.valid ||
                     obstacle.has_acceleration)
               << " gap=" << FrontHardBrakeGapM(obstacle, ego_front_offset_m)
               << " gap_th=" << opening.gap_th_m
               << " open_exempt=" << Yn(opening.exempt);
      }
      const auto severity_grade = classified_alarm::WithPastLeadDecelThreshold(
          grade_params, obstacle, ego, frame->input_snapshot(), ego_path,
          root_config.ego_region_map, config.past_lead_decel_mps2);
      classified_alarm::ForwardGradeArms grade_arms;
      RiskSeverity severity =
          classified_alarm::GradeTtcAndDecelProximity(
              obstacle, ego, ego_front_offset_m, severity_grade,
              opening.exempt, nullptr, &grade_arms);
      if (!config.upgrade_enabled) {
        severity = RiskSeverity::WARNING;
      }
      const bool confirmed =
          confirmation_.Observe(obstacle.id, required_frames);
      if (severity >= RiskSeverity::IMMINENT &&
          !imminent_confirmation_.Observe(obstacle.id, required_frames)) {
        AINFO << "front vru imminent pending id=" << obstacle.id
              << " consecutive=" << imminent_confirmation_.Count(obstacle.id)
              << "/" << required_frames;
        severity = RiskSeverity::WARNING;
      }
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           severity, obstacle, best_severity, best_obstacle)) {
        best_obstacle = &obstacle;
        best_severity = severity;
        best_gate = gate;
        best_opening_exempt = opening.exempt;
        best_has_grade_arms = true;
        best_grade_arms = grade_arms;
        hit_id = obstacle.id;
      }
    }
  }

  confirmation_.EndFrame();
  imminent_confirmation_.EndFrame();
  opening_exempt_ids_.swap(next_opening_exempt_ids_);
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_obstacle != nullptr;
  if (alarm->active) {
    alarms->front_warn.active = true;
    const WorldModelObstacle* hit_obs = best_obstacle;
    const RiskSeverity severity = best_severity;
    const double gap =
        hit_obs == nullptr
            ? 1.0e9
            : FrontHardBrakeGapM(*hit_obs, ego_front_offset_m);
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::FRONT_VRU, severity, "front_vru_collision",
        RiskDirection::FRONT, false, false, true, hit_obs, &ego,
        hit_obs == nullptr
            ? std::nullopt
            : classified_alarm::OptionalRequiredEgoDecel(
                  *hit_obs, ego, ego_front_offset_m, &grade_params),
        ego_front_offset_m, hit_obs == nullptr ? nullptr : &grade_params,
        allow_non_primary_imminent_control,
        classified_alarm::MakeCollisionExtra(
            best_gate, hit_obs, gap,
            /*has_opening_exempt=*/true, best_opening_exempt,
            best_has_grade_arms ? &best_grade_arms : nullptr));
  }
  {
    std::ostringstream info;
    info << "front vru collision: active=" << Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " vru=" << vru_n << " region=" << region_n
         << " skip_rear=" << skipped_rear_n
         << " skip_side=" << skipped_side_n << " hit_id=" << hit_id
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, vru_n, region_n, raw_hit,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
