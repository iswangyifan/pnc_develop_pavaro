/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/rear_fast_approaching_alarm_task.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>

#include "common/ego/ego_model.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/frame/frame.h"
#include "common/logger.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/util/coordinate.h"
#include "lead_vehicle.pb.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kNearbyRearSMinM = -80.0;
constexpr double kNearbyRearAbsLM = 6.0;

// Vehicle-frame lateral gate (Planning: +y = left). Ignore near-zero noise.
// Path mean-|y| uses RearFastApproachingAlarmConfig.path_lateral_eps_m and
// path_sample_s_{min,max}_m.
constexpr double kLaneChangeLateralEpsM = 0.2;
constexpr double kLanePressMaxAbsXM = 5.0;
constexpr double kLanePressMaxAbsLM = 5.0;
constexpr uint32_t kTurnSignalLeft = 1;
constexpr uint32_t kTurnSignalRight = 2;
constexpr uint32_t kManeuverLeftChange = 3;
constexpr uint32_t kManeuverRightChange = 5;
// RearFastApproachingAlarmConfig.deviation_source_mask.
// Priority / bits: signal=1, lead=2, path=4, lane=8.
constexpr uint32_t kDeviationSourceSignal = 1u;
constexpr uint32_t kDeviationSourceLead = 2u;
constexpr uint32_t kDeviationSourcePath = 4u;
constexpr uint32_t kDeviationSourceLane = 8u;

enum class LaneChangeSide { kNone = 0, kLeft = 1, kRight = 2 };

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

bool NearbyRear(const WorldModelObstacle& obstacle) {
  const double s = obstacle.sl_coordinate.SL_s;
  const double l = obstacle.sl_coordinate.SL_l;
  return std::isfinite(s) && std::isfinite(l) && s < 0.0 &&
         s > kNearbyRearSMinM && std::fabs(l) < kNearbyRearAbsLM;
}

double RearGapTtcSec(const WorldModelObstacle& obstacle, double gap_m) {
  return classified_alarm::SolveClosingTtcSec(gap_m, obstacle.vel_x_rel, 0.0);
}

// Infer LC side from path-relative lateral in the sample window (+y = left
// in the frame of the path start). Do NOT use ego world pose: planning and
// localization may sit in different frames. Measuring offset relative to
// the path's own start heading works for map-frame planning, vehicle-frame
// motion prediction, and unit-test ego-frame stubs alike.
LaneChangeSide SideFromPathRelativeLateral(
    const std::vector<WorldModelTrajectoryPoint>& traj,
    double path_lateral_eps_m, double path_sample_s_min_m,
    double path_sample_s_max_m) {
  constexpr double kPathLateralMaxAbsM = 8.0;
  const double eps = std::max(0.0, path_lateral_eps_m);
  if (traj.size() < 2U || !std::isfinite(path_sample_s_min_m) ||
      !std::isfinite(path_sample_s_max_m) ||
      path_sample_s_max_m < path_sample_s_min_m) {
    return LaneChangeSide::kNone;
  }

  const WorldModelTrajectoryPoint* ref = nullptr;
  for (const auto& point : traj) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    ref = &point;
    break;
  }
  if (ref == nullptr) {
    return LaneChangeSide::kNone;
  }
  double ref_heading = ref->theta;
  if (!std::isfinite(ref_heading)) {
    // Fall back to chord heading from the first two finite points.
    const WorldModelTrajectoryPoint* second = nullptr;
    for (const auto& point : traj) {
      if (&point == ref || !std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      second = &point;
      break;
    }
    if (second == nullptr) {
      return LaneChangeSide::kNone;
    }
    ref_heading = std::atan2(second->y - ref->y, second->x - ref->x);
  }

  double sum_y = 0.0;
  std::size_t count = 0;
  for (const auto& point : traj) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.s) || point.s < path_sample_s_min_m ||
        point.s > path_sample_s_max_m) {
      continue;
    }
    double x = point.x;
    double y = point.y;
    pnc::TransformLocalToVehicleCoord(ref->x, ref->y, ref_heading, &x, &y);
    if (!std::isfinite(y)) {
      continue;
    }
    sum_y += y;
    ++count;
  }
  if (count == 0) {
    return LaneChangeSide::kNone;
  }
  const double lateral_m = sum_y / static_cast<double>(count);
  if (!std::isfinite(lateral_m) || std::fabs(lateral_m) > kPathLateralMaxAbsM) {
    return LaneChangeSide::kNone;
  }
  if (lateral_m > eps) {
    return LaneChangeSide::kLeft;
  }
  if (lateral_m < -eps) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide InferPathLaneChangeSide(const Frame& frame,
                                       double path_lateral_eps_m,
                                       double path_sample_s_min_m,
                                       double path_sample_s_max_m) {
  // Single-vehicle / non-HNP: active ego predicted path is already in the
  // ego vehicle frame (motion/yaw-rate). Prefer it so lateral comes from
  // actual vehicle motion rather than a stale map-frame planning path.
  const auto& predicted = frame.ego_model().PredictedTrajectory();
  if (predicted.HasPathGeometry()) {
    const auto predicted_traj = predicted.PathPointsAsTrajectory();
    const LaneChangeSide predicted_side = SideFromPathRelativeLateral(
        predicted_traj, path_lateral_eps_m, path_sample_s_min_m,
        path_sample_s_max_m);
    if (predicted_side != LaneChangeSide::kNone) {
      return predicted_side;
    }
    // Motion path with no LC offset: do not fall through to a mismatched
    // planning polyline that would invent a fake side.
    if (predicted.source == EgoPredictedTrajectorySource::SAFETY_GUARDIAN) {
      return LaneChangeSide::kNone;
    }
  }

  return SideFromPathRelativeLateral(
      frame.primary_driver_model().QueryPlanningTrajectory(),
      path_lateral_eps_m, path_sample_s_min_m, path_sample_s_max_m);
}

LaneChangeSide SideFromLateralM(double lateral_m) {
  if (!std::isfinite(lateral_m)) {
    return LaneChangeSide::kNone;
  }
  if (lateral_m > kLaneChangeLateralEpsM) {
    return LaneChangeSide::kLeft;
  }
  if (lateral_m < -kLaneChangeLateralEpsM) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

// Target side: Planning +y / +SL_l = left. Prefer Frenet l; fall back to y.
// |lateral| ≤ 0.2 m stays unknown and does not match a deviation side.
LaneChangeSide InferObstacleHmiSide(const WorldModelObstacle& obstacle) {
  const LaneChangeSide from_l = SideFromLateralM(obstacle.sl_coordinate.SL_l);
  if (from_l != LaneChangeSide::kNone) {
    return from_l;
  }
  return SideFromLateralM(obstacle.y);
}

LaneChangeSide SideFromExclusiveTurnLights(bool left_on, bool right_on) {
  if (left_on && !right_on) {
    return LaneChangeSide::kLeft;
  }
  if (right_on && !left_on) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

LaneChangeSide InferTurnSignalSide(const Frame& frame) {
  const auto& chassis = frame.input_snapshot().chassis_snapshot;
  if (chassis.has_vehicle_body_info()) {
    const auto& body = chassis.vehicle_body_info();
    const LaneChangeSide chassis_side = SideFromExclusiveTurnLights(
        body.left_turn_signal(), body.right_turn_signal());
    if (chassis_side != LaneChangeSide::kNone) {
      return chassis_side;
    }
  }
  const uint32_t signal = frame.primary_driver_model().Planning().turn_signal;
  if (signal == kTurnSignalLeft) {
    return LaneChangeSide::kLeft;
  }
  if (signal == kTurnSignalRight) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

bool ParseLeadId(const std::string& text, int32_t* id) {
  if (id == nullptr || text.empty() || text == "-1") {
    return false;
  }
  char* end = nullptr;
  const long parsed = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || end == nullptr || *end != '\0') {
    return false;
  }
  *id = static_cast<int32_t>(parsed);
  return true;
}

const pnc::LeadVehicle* SelectLeadVehicle(const Frame& frame) {
  const auto& input = frame.input_snapshot();
  if (!input.lead_vehicles.received ||
      input.lead_vehicles_snapshot.lead_vehicles_size() == 0) {
    return nullptr;
  }
  const auto& leads = input.lead_vehicles_snapshot.lead_vehicles();
  const std::string& follow_id =
      frame.primary_driver_model().Planning().follow_vehicle_id;
  if (!follow_id.empty() && follow_id != "-1") {
    for (const auto& vehicle : leads) {
      if (std::to_string(vehicle.id()) == follow_id) {
        return &vehicle;
      }
    }
    int32_t parsed_id = 0;
    if (ParseLeadId(follow_id, &parsed_id)) {
      for (const auto& vehicle : leads) {
        if (vehicle.id() == parsed_id) {
          return &vehicle;
        }
      }
    }
  }
  if (leads.size() == 1) {
    return &leads.Get(0);
  }
  return nullptr;
}

LaneChangeSide InferLeadLaneChangeSide(const Frame& frame) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(frame);
  if (lead == nullptr) {
    return LaneChangeSide::kNone;
  }
  if (lead->has_vehicle_body_info()) {
    const auto& body = lead->vehicle_body_info();
    const LaneChangeSide signal_side = SideFromExclusiveTurnLights(
        body.left_turn_signal(), body.right_turn_signal());
    if (signal_side != LaneChangeSide::kNone) {
      return signal_side;
    }
  }
  if (lead->maneuver_type() == kManeuverLeftChange) {
    return LaneChangeSide::kLeft;
  }
  if (lead->maneuver_type() == kManeuverRightChange) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

bool Contains(const std::string& value, const std::string& pattern) {
  return value.find(pattern) != std::string::npos;
}

bool InterpolateLaneYAtX(const WorldModelLaneLine& line, double target_x,
                         double max_abs_x_m, double* y_at_x) {
  if (y_at_x == nullptr || line.points.size() < 2U) {
    return false;
  }
  double best_abs_x = std::numeric_limits<double>::infinity();
  double best_y = 0.0;
  bool found = false;
  for (std::size_t i = 1; i < line.points.size(); ++i) {
    const auto& previous = line.points[i - 1];
    const auto& current = line.points[i];
    if (!std::isfinite(previous.x) || !std::isfinite(previous.y) ||
        !std::isfinite(current.x) || !std::isfinite(current.y)) {
      continue;
    }
    const double min_x = std::min(previous.x, current.x);
    const double max_x = std::max(previous.x, current.x);
    if (target_x >= min_x && target_x <= max_x &&
        std::fabs(current.x - previous.x) > 1.0e-6) {
      const double ratio = (target_x - previous.x) / (current.x - previous.x);
      *y_at_x = previous.y + ratio * (current.y - previous.y);
      return true;
    }
    const double previous_abs_x = std::fabs(previous.x - target_x);
    if (previous_abs_x < best_abs_x) {
      best_abs_x = previous_abs_x;
      best_y = previous.y;
      found = true;
    }
    const double current_abs_x = std::fabs(current.x - target_x);
    if (current_abs_x < best_abs_x) {
      best_abs_x = current_abs_x;
      best_y = current.y;
      found = true;
    }
  }
  if (found && best_abs_x <= max_abs_x_m) {
    *y_at_x = best_y;
    return true;
  }
  return false;
}

LaneChangeSide InferLanePressSide(const WorldModel& world_model,
                                  double ego_half_width_m) {
  if (!world_model.has_lane_lines) {
    return LaneChangeSide::kNone;
  }
  double left_y = 0.0;
  double right_y = 0.0;
  bool has_left = false;
  bool has_right = false;
  for (const auto& line : world_model.lane_lines) {
    if (!Contains(line.type, "LANE_MARK") || Contains(line.type, "VIRTUAL") ||
        Contains(line.type, "UNKNOWN")) {
      continue;
    }
    double y_at_ego = 0.0;
    if (!InterpolateLaneYAtX(line, 0.0, kLanePressMaxAbsXM, &y_at_ego)) {
      continue;
    }
    if (std::fabs(y_at_ego) > kLanePressMaxAbsLM) {
      continue;
    }
    if (y_at_ego > 0.0 && (!has_left || y_at_ego < left_y)) {
      has_left = true;
      left_y = y_at_ego;
    } else if (y_at_ego < 0.0 && (!has_right || y_at_ego > right_y)) {
      has_right = true;
      right_y = y_at_ego;
    }
  }
  const double half_w = std::max(0.0, ego_half_width_m);
  const bool press_left = has_left && left_y <= half_w;
  const bool press_right = has_right && right_y >= -half_w;
  if (press_left && !press_right) {
    return LaneChangeSide::kLeft;
  }
  if (press_right && !press_left) {
    return LaneChangeSide::kRight;
  }
  return LaneChangeSide::kNone;
}

// Deviation = enabled cues OR. First non-none cue wins
// (signal, lead, path, lane). Bits cleared in source_mask are skipped.
LaneChangeSide ResolveDeviationSide(const Frame& frame, double ego_half_width_m,
                                    double path_lateral_eps_m,
                                    double path_sample_s_min_m,
                                    double path_sample_s_max_m,
                                    uint32_t source_mask,
                                    const char** source_out) {
  const struct Cue {
    uint32_t bit;
    LaneChangeSide side;
    const char* name;
  } cues[] = {
      {kDeviationSourceSignal, InferTurnSignalSide(frame), "signal"},
      {kDeviationSourceLead, InferLeadLaneChangeSide(frame), "lead"},
      {kDeviationSourcePath,
       InferPathLaneChangeSide(frame, path_lateral_eps_m, path_sample_s_min_m,
                               path_sample_s_max_m),
       "path"},
      {kDeviationSourceLane,
       InferLanePressSide(frame.world_model(), ego_half_width_m), "lane"},
  };
  LaneChangeSide side = LaneChangeSide::kNone;
  const char* source = "none";
  for (const auto& cue : cues) {
    if ((source_mask & cue.bit) == 0 || cue.side == LaneChangeSide::kNone) {
      continue;
    }
    if (side == LaneChangeSide::kNone) {
      side = cue.side;
      source = cue.name;
    }
  }
  if (source_out != nullptr) {
    *source_out = source;
  }
  return side;
}

const char* MissReason(bool enabled, LaneChangeSide side,
                       std::size_t processed_n, std::size_t rear_n, bool raw_hit,
                       bool active) {
  if (!enabled) {
    return "disabled";
  }
  if (side == LaneChangeSide::kNone) {
    return "no_deviation_side";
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

void RearFastApproachingAlarmTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
}

bool RearFastApproachingAlarmTask::EvaluateRear(
    const WorldModelObstacle& obstacle, const EgoState& ego,
    const RearFastApproachingAlarmConfig& config, double ego_rear_x) const {
  if (!classified_alarm::IsVehicle(obstacle)) {
    return false;
  }
  if (!obstacle.region.ego_rear_area) {
    return false;
  }
  if (!classified_alarm::IsSameDirection(
          obstacle, ego, config.same_direction_heading_deg)) {
    return false;
  }
  if (!std::isfinite(obstacle.vel_x_rel) || obstacle.vel_x_rel <= 0.0) {
    return false;
  }
  if (obstacle.vel_x_rel < std::max(0.0, config.min_closing_speed_mps)) {
    return false;
  }
  const double gap_m = RearApproachGapM(obstacle, ego_rear_x);
  if (!(std::isfinite(gap_m) && gap_m > 0.0)) {
    return false;
  }
  const double gap_ttc = RearGapTtcSec(obstacle, gap_m);
  return std::isfinite(gap_ttc) && gap_ttc < config.ttc_sec;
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

  static const SafetyGuardianConfig default_root;
  const auto& root_config =
      injector_ != nullptr && injector_->internal() != nullptr
          ? injector_->internal()->config()
          : default_root;
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->rear_fast_approach_veh_warn;
  alarm->active = false;
  if (!config.enabled) {
    Reset();
    ADEBUG << "rear approaching enabled=N miss=disabled";
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "rear approaching miss=ego_speed " << ego_speed_mps << "/"
           << config.min_ego_speed_mps;
    return true;
  }

  const auto& planning = frame->primary_driver_model().Planning();
  double ego_half_width_m = 1.3;
  if (injector_ != nullptr && injector_->internal() != nullptr) {
    ego_half_width_m = injector_->internal()
                           ->config()
                           .ego_geometry.ego_half_width_m;
  }
  const char* lc_source = "none";
  const LaneChangeSide lc_side = ResolveDeviationSide(
      *frame, ego_half_width_m, config.path_lateral_eps_m,
      config.path_sample_s_min_m, config.path_sample_s_max_m,
      config.deviation_source_mask, &lc_source);
  if (lc_side == LaneChangeSide::kNone) {
    Reset();
    ADEBUG << "rear approaching miss=no_deviation_side lc_status="
           << planning.lane_change_status;
    return true;
  }
  const bool change_left = lc_side == LaneChangeSide::kLeft;

  const EgoState& ego = frame->ego_model().State();
  const bool trailer_jointed = frame->ego_model().HasChassis() &&
                               frame->ego_model().Chassis().trailer_jointed;
  const double ego_rear_x = collision_rear_filter::ActiveRearLongitudinalX(
      trailer_jointed, root_config.ego_geometry.trailer,
      root_config.ego_geometry.ego_rear_offset_m);
  const auto& processed =
      frame->world_model().QueryProcessedPredictionObstacles();
  const std::size_t processed_n = processed.size();
  const std::size_t raw_pred_n =
      frame->world_model().QueryPredictionObstacles().size();

  const std::size_t required_frames =
      classified_alarm::RequiredFrames(config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           root_config.risk.confirmation_max_gap_sec);
  RiskSeverity best_severity = RiskSeverity::NONE;
  const WorldModelObstacle* best_obstacle = nullptr;
  bool raw_hit = false;
  uint32_t hit_id = 0;
  std::size_t rear_n = 0;
  std::size_t nearby_n = 0;
  for (const auto& obstacle : processed) {
    const bool is_vehicle = classified_alarm::IsVehicle(obstacle);
    const bool in_rear = obstacle.region.ego_rear_area;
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
    const bool closing = std::isfinite(obstacle.vel_x_rel) &&
                         obstacle.vel_x_rel > 0.0;
    const bool min_closing_ok =
        closing &&
        obstacle.vel_x_rel >= std::max(0.0, config.min_closing_speed_mps);
    const double gap_m = RearApproachGapM(obstacle, ego_rear_x);
    double gap_ttc = 1.0e9;
    if (min_closing_ok && std::isfinite(gap_m) && gap_m > 0.0) {
      gap_ttc = RearGapTtcSec(obstacle, gap_m);
    }
    const LaneChangeSide obs_side = InferObstacleHmiSide(obstacle);
    const bool side_match = obs_side == lc_side;
    const bool rear_ok = EvaluateRear(obstacle, ego, config, ego_rear_x);
    const bool hit = rear_ok && side_match;
    const char* gate = "none";
    if (hit) {
      gate = "gap_ttc";
    } else if (!in_rear) {
      gate = "not_rear";
    } else if (!same_dir) {
      gate = "not_same_dir";
    } else if (!closing) {
      gate = "not_closing";
    } else if (!rear_ok) {
      gate = "slow_or_far";
    } else {
      gate = "side_mismatch";
    }

    ADEBUG << "rear approaching cand id=" << obstacle.id
           << " type=" << ObstacleTypeName(obstacle.type)
           << " s=" << obstacle.sl_coordinate.SL_s
           << " l=" << obstacle.sl_coordinate.SL_l
           << " vx_rel=" << obstacle.vel_x_rel << "/"
           << config.min_closing_speed_mps
           << " ax_rel=" << obstacle.accel_x_rel
           << " rear=" << classified_alarm::Yn(obstacle.region.ego_rear_area)
           << " hd=" << hd_deg << "/" << config.same_direction_heading_deg
           << " same_dir=" << classified_alarm::Yn(same_dir)
           << " obs_side="
           << (obs_side == LaneChangeSide::kLeft
                   ? "L"
                   : (obs_side == LaneChangeSide::kRight ? "R" : "-"))
           << " lc=" << (change_left ? "L" : "R")
           << " side_match=" << classified_alarm::Yn(side_match)
           << " gap_ttc=" << gap_ttc << "/" << config.ttc_sec
           << " gate=" << gate << " hit=" << classified_alarm::Yn(hit);
    if (hit) {
      raw_hit = true;
      // Temporarily keep rear approach evidence warning-only, even when the
      // predicted collision TTC falls in an imminent or critical band.
      const RiskSeverity severity =
          classified_alarm::CapLateralObstacleEvidenceSeverity(
              RiskSeverity::WARNING, obstacle,
              root_config.ego_geometry,
              frame->ego_model().HasChassis() &&
                  frame->ego_model().Chassis().trailer_jointed);
      const bool critical =
          classified_alarm::IsCriticalCollision(severity, obstacle, config.critical_ttc_coll_sec);
      const bool confirmed = confirmation_.Observe(
          obstacle.id, required_frames, critical,
          root_config.risk.critical_confirm_frames);
      if (confirmed && classified_alarm::BetterCollisionCandidate(
                           severity, obstacle, best_severity, best_obstacle)) {
        best_obstacle = &obstacle;
        best_severity = severity;
        hit_id = obstacle.id;
      }
    }
  }

  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(hit_id);
  alarm->active = best_obstacle != nullptr;
  const WorldModelObstacle* hit_obstacle = best_obstacle;
  const LaneChangeSide hmi_side = hit_obstacle != nullptr
                                      ? InferObstacleHmiSide(*hit_obstacle)
                                      : LaneChangeSide::kNone;
  const bool light_left = hmi_side == LaneChangeSide::kLeft ||
                          (hmi_side == LaneChangeSide::kNone && change_left);
  const RiskSeverity severity =
      alarm->active ? best_severity : RiskSeverity::NONE;
  if (alarm->active) {
    // Same-ID class-lamp priority vs side_squeeze is applied once in
    // ClassifiedRiskTask (SuppressSameIdClassifiedHmiAlarms); keep lamp+ledger.
    alarms->rear_warn.active = true;
    if (light_left) {
      alarms->left_warn.active = true;
    } else {
      alarms->right_warn.active = true;
    }
    classified_alarm::AppendClassifiedEvidenceWithSeverity(
        &frame->mutable_safety_codriver_model()->risk_ledger,
        RiskType::REAR_FAST_APPROACH, severity, "rear_fast_approach",
        RiskDirection::REAR, change_left /*forbid_left*/,
        !change_left /*forbid_right*/, true /*allow_brake*/, hit_obstacle);
  }

  {
    std::ostringstream info;
    info << "rear approaching: active=" << classified_alarm::Yn(alarm->active)
         << " sev=" << classified_alarm::SeverityName(severity)
         << " lc=" << (change_left ? "L" : "R")
         << " hmi=" << (light_left ? "L" : "R")
         << " lc_src=" << lc_source
         << " lc_status=" << planning.lane_change_status
         << " raw_pred=" << raw_pred_n << " processed=" << processed_n
         << " nearby=" << nearby_n << " rear=" << rear_n
         << " hit_id=" << hit_id;
    if (hit_obstacle != nullptr &&
        hit_obstacle->collision_info.has_collision &&
        classified_alarm::HasMeaningfulTtc(
            hit_obstacle->collision_info.ttc_sec)) {
      info << " ttc_coll=" << hit_obstacle->collision_info.ttc_sec;
    }
    info << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    if (!alarm->active) {
      info << " miss="
           << MissReason(true, lc_side, processed_n, rear_n, raw_hit,
                         alarm->active);
    }
    classified_alarm::LogClassifiedStatus(alarm->active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
