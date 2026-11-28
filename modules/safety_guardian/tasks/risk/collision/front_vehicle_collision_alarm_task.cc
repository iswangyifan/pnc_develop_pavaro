/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "common/logger.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/front_vehicle_risk.h"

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

using classified_alarm::Yn;

const char* MissReason(bool enabled, std::size_t processed_n,
                       std::size_t vehicle_n, std::size_t region_n,
                       bool raw_hit, bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (processed_n == 0) {
    return "no_processed_obs";
  }
  if (vehicle_n == 0) {
    return "no_vehicle";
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

}  // namespace

FrontVehicleCollisionAlarmTask::FrontVehicleCollisionAlarmTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "FrontVehicleCollisionAlarmTask";
}

bool FrontVehicleCollisionAlarmTask::Init() { return true; }

void FrontVehicleCollisionAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
  imminent_confirmation_.Reset();
}

bool FrontVehicleCollisionAlarmTask::Execute(Frame* frame,
                                             GuardianOutput* output) {
  (void)output;
  if (frame == nullptr) {
    return false;
  }

  FrontVehicleCollisionAlarmConfig config;
  double ego_front_offset_m = 6.521;
  const std::vector<double>* safety_dist_speed_kph = nullptr;
  const std::vector<double>* safety_dist_m = nullptr;
  double decel_gain = 1.0;
  double response_time_sec = kLonBrakeResponseTimeSec;
  static const SafetyGuardianConfig default_root;
  const auto& root_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config()
          : default_root;
  bool allow_non_primary_imminent_control = false;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    const auto& root = injector_->internal()->config();
    config = root.classified_risk.front_vehicle_collision;
    allow_non_primary_imminent_control =
        root.risk.allow_non_primary_imminent_control;
    ego_front_offset_m = root.ego_geometry.ego_front_offset_m;
    safety_dist_speed_kph = &root.lon_brake.safety_dist_speed_kph;
    safety_dist_m = &root.lon_brake.safety_dist_m;
    decel_gain = root.lon_brake.decel_gain;
    response_time_sec = root.lon_brake.response_time_sec;
  }

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->front_veh_collision_warn;
  alarm->active = false;

  if (!config.enabled) {
    Reset();
    ADEBUG << "front vehicle collision enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "front vehicle collision miss=ego_speed " << ego_speed_mps << "/"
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
  struct ConfirmedFrontTarget {
    const WorldModelObstacle* obstacle = nullptr;
    RiskSeverity severity = RiskSeverity::NONE;
    std::optional<double> req_decel_mps2;
    const char* gate = nullptr;
    bool has_grade_arms = false;
    classified_alarm::ForwardGradeArms grade_arms;
  };
  RiskSeverity best_severity = RiskSeverity::NONE;
  const WorldModelObstacle* best_obstacle = nullptr;
  std::optional<double> best_req;
  std::vector<ConfirmedFrontTarget> confirmed_targets;
  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t vehicle_n = 0;
  std::size_t region_n = 0;
  std::size_t skipped_rear_n = 0;
  std::size_t skipped_side_n = 0;
  for (const auto& obstacle : processed) {
    if (!classified_alarm::IsVehicle(obstacle)) {
      continue;
    }
    ++vehicle_n;
    // All FCW branches defer oncoming vehicles to WrongWay, including driving
    // corridor, crossing, close-gap and required-deceleration triggers.
    if (classified_alarm::IsOncomingVehicle(
            obstacle, ego, root_config.classified_risk.wrong_way_vehicle)) {
      ADEBUG << "front vehicle skip oncoming id=" << obstacle.id;
      continue;
    }
    const auto assessment =
        AssessFrontVehicleRisk(obstacle, ego, frame->input_snapshot(), ego_path,
                               root_config, config, grade_params);
    if (assessment.in_corridor || assessment.in_crossing ||
        (assessment.front_contact && assessment.collision_ttc_ok) ||
        assessment.corridor_ds) {
      ++region_n;
    }
    if (assessment.rear_origin || assessment.side_origin) {
      if (assessment.front_contact || assessment.corridor_ds) {
        skipped_rear_n += assessment.rear_origin ? 1 : 0;
        skipped_side_n += assessment.side_origin ? 1 : 0;
      }
      continue;
    }

    ADEBUG << "front vehicle cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " static=" << Yn(obstacle.is_static)
           << " s=" << obstacle.sl_coordinate.SL_s
           << " l=" << obstacle.sl_coordinate.SL_l
           << " l_dot=" << obstacle.sl_coordinate.SL_l_dot
           << " corridor=" << Yn(assessment.in_corridor)
           << " cross_L=" << Yn(obstacle.region.left_crossing_area)
           << " cross_R=" << Yn(obstacle.region.right_crossing_area)
           << " hd_deg=" << classified_alarm::HeadingAbsDiffDeg(obstacle, ego)
           << "/" << config.crossing_heading_min_deg << "~"
           << config.crossing_heading_max_deg
           << " cross_hd_ok=" << Yn(assessment.crossing_heading_ok)
           << " coll=" << Yn(obstacle.collision_info.has_collision)
           << " ev=" << Yn(obstacle.collision_info.evaluated) << " contact="
           << classified_alarm::ContactRegionName(
                  obstacle.collision_info.contact_region)
           << " coll_ttc=" << obstacle.collision_info.ttc_sec << "/"
           << config.ttc_sec
           << " coll_ttc_ok=" << Yn(assessment.collision_ttc_ok) << " gap="
           << FrontHardBrakeGapM(obstacle, ego_front_offset_m)
           << " path_s=" << obstacle.collision_info.path_s
           << " vx_rel=" << obstacle.vel_x_rel
           << " driving_hit=" << Yn(assessment.driving_hit)
           << " crossing_hit=" << Yn(assessment.crossing_hit)
           << " overlap_hit=" << Yn(assessment.overlap_hit)
           << " corridor_ds=" << Yn(assessment.corridor_ds)
           << " corridor_req=" << Yn(assessment.corridor_required_decel)
           << " crossing_req=" << Yn(assessment.crossing_required_decel)
           << " corridor_lead_ok=" << Yn(assessment.corridor_lead_ok)
           << " crossing_lead_ok=" << Yn(assessment.crossing_lead_ok)
           << " gate=" << assessment.gate << " hit=" << Yn(assessment.hit);
    if (assessment.hit) {
      raw_hit = true;
      // Severity after imminent-confirm, before CapObstacle — Append Caps and
      // stamps non_primary. Ranking uses the Cap'd value so OCC-only IMM
      // cannot beat a primary IMM candidate.
      RiskSeverity severity = assessment.severity;
      const bool confirmed =
          confirmation_.Observe(obstacle.id, required_frames);
      if (severity >= RiskSeverity::IMMINENT &&
          !imminent_confirmation_.Observe(obstacle.id, required_frames)) {
        AINFO << "front vehicle imminent pending id=" << obstacle.id
              << " consecutive=" << imminent_confirmation_.Count(obstacle.id)
              << "/" << required_frames;
        severity = RiskSeverity::WARNING;
      }
      const RiskSeverity ranked = classified_alarm::CapObstacleEvidenceSeverity(
          severity, &obstacle, allow_non_primary_imminent_control);
      if (confirmed) {
        confirmed_targets.push_back(
            {&obstacle, severity, assessment.req_decel_mps2, assessment.gate,
             assessment.has_grade_arms, assessment.grade_arms});
      }
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           ranked, obstacle, best_severity, best_obstacle)) {
        best_obstacle = &obstacle;
        best_severity = ranked;
        best_req = assessment.req_decel_mps2;
        hit_id = obstacle.id;
      }
    }
  }

  confirmation_.EndFrame();
  imminent_confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_obstacle != nullptr;
  if (alarm->active) {
    alarms->front_warn.active = true;
    const auto append_evidence = [&](const ConfirmedFrontTarget& target) {
      const WorldModelObstacle* obstacle = target.obstacle;
      const double gap =
          obstacle == nullptr
              ? 1.0e9
              : FrontHardBrakeGapM(*obstacle, ego_front_offset_m);
      classified_alarm::AppendClassifiedEvidenceWithSeverity(
          &frame->mutable_safety_codriver_model()->risk_ledger,
          RiskType::FRONT_VEHICLE, target.severity, "front_vehicle_collision",
          RiskDirection::FRONT, false, false, true, obstacle, &ego,
          target.req_decel_mps2, 0.0, nullptr,
          allow_non_primary_imminent_control,
          classified_alarm::MakeCollisionExtra(
              target.gate, obstacle, gap, false, false,
              target.has_grade_arms ? &target.grade_arms : nullptr));
    };
    // Preserve the representative alarm first, but retain every confirmed
    // target so response aggregation cannot lose a stronger brake request.
    // Pass pre-Cap severity so Append can stamp capped=non_primary.
    for (const auto& target : confirmed_targets) {
      if (target.obstacle == best_obstacle) {
        append_evidence(target);
        break;
      }
    }
    for (const auto& target : confirmed_targets) {
      if (target.obstacle != best_obstacle) {
        append_evidence(target);
      }
    }
  }
  {
    std::ostringstream info;
    info << "front vehicle collision: active=" << Yn(alarm->active)
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " vehicle=" << vehicle_n << " region=" << region_n
         << " skip_rear=" << skipped_rear_n << " skip_side=" << skipped_side_n
         << " hit_id=" << hit_id << " consecutive=" << consecutive_hit_frames_
         << "/" << required_frames << " raw_hit=" << Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, processed_n, vehicle_n, region_n, raw_hit,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
