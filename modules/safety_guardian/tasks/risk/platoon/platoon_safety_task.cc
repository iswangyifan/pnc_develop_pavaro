/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/platoon/platoon_safety_task.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_model.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/prediction_obstacle_collision_evaluator.h"
#include "common/input/input_snapshot.h"
#include "common/logger.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/prediction_obstacle_utils.h"
#include "common/world/world_model.h"
#include "lead_vehicle.pb.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
#include "tasks/risk/collision/classified_alarm_utils.h"
#include "tasks/risk/collision/front_vehicle_risk.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr uint32_t kIptsPlatoonFollowMode = 2;
constexpr uint32_t kIptsVehicleFollowMode = 3;
constexpr double kDefaultLeadLengthM = 12.0;
constexpr double kDefaultLeadWidthM = 2.5;
constexpr double kMinLeadLengthM = 0.1;
constexpr double kMinLeadWidthM = 0.1;

bool IsFresh(const TopicState& topic_state, double now_sec,
             double timeout_sec) {
  return topic_state.received &&
         now_sec - topic_state.last_receive_time_sec <= timeout_sec;
}

bool IsFinite(double value) { return std::isfinite(value); }

bool HasFollowVehicleId(const std::string& follow_vehicle_id) {
  return !follow_vehicle_id.empty() && follow_vehicle_id != "-1";
}

bool ParseLeadId(const std::string& text, int32_t* id) {
  if (id == nullptr || !HasFollowVehicleId(text)) {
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

bool InFollowContext(uint32_t ipts_function_mode) {
  return ipts_function_mode == kIptsPlatoonFollowMode ||
         ipts_function_mode == kIptsVehicleFollowMode;
}

const pnc::LeadVehicle* SelectDesignatedLead(
    const pnc::LeadVehicles& lead_vehicles,
    const std::string& follow_vehicle_id) {
  if (lead_vehicles.lead_vehicles_size() == 0 ||
      !HasFollowVehicleId(follow_vehicle_id)) {
    return nullptr;
  }
  for (const auto& vehicle : lead_vehicles.lead_vehicles()) {
    if (std::to_string(vehicle.id()) == follow_vehicle_id) {
      return &vehicle;
    }
  }
  int32_t follow_id = 0;
  if (!ParseLeadId(follow_vehicle_id, &follow_id)) {
    return nullptr;
  }
  for (const auto& vehicle : lead_vehicles.lead_vehicles()) {
    if (vehicle.id() == follow_id) {
      return &vehicle;
    }
  }
  return nullptr;
}

double SanitizeLeadAccelerate(double accelerate) {
  if (!IsFinite(accelerate) || accelerate < -10.0 || accelerate > 5.0 ||
      accelerate == -99.0) {
    return 0.0;
  }
  return accelerate;
}

double LeadLengthM(const pnc::LeadVehicle& lead) {
  if (lead.has_length() && lead.length() > kMinLeadLengthM) {
    return lead.length();
  }
  return kDefaultLeadLengthM;
}

double LeadWidthM(const pnc::LeadVehicle& lead) {
  if (lead.has_width() && lead.width() > kMinLeadWidthM) {
    return lead.width();
  }
  return kDefaultLeadWidthM;
}

double LeadHeading(const pnc::LeadVehicle& lead, const EgoState& ego) {
  if (lead.has_position() && IsFinite(lead.position().theta())) {
    return lead.position().theta();
  }
  if (ego.valid && IsFinite(ego.loc_heading)) {
    return ego.loc_heading;
  }
  return 0.0;
}

double LeadConfidence(const pnc::LeadVehicle& lead) {
  const uint32_t source =
      lead.has_message_source() ? lead.message_source() : 0U;
  return (source == 1U || source == 2U) ? 1.0 : 0.8;
}

bool ResolveLeadGap(const pnc::LeadVehicle& lead,
                    const PlanningSnapshot& planning, double ego_front_offset_m,
                    double* gap_m, bool* lead_ahead) {
  if (gap_m == nullptr || lead_ahead == nullptr) {
    return false;
  }
  *gap_m = std::numeric_limits<double>::quiet_NaN();
  *lead_ahead = false;
  if (lead.has_position() && IsFinite(lead.position().x()) &&
      IsFinite(lead.position().y())) {
    const double lead_x = lead.position().x();
    *lead_ahead = lead_x > 0.0;
    if (*lead_ahead) {
      *gap_m = lead_x - ego_front_offset_m - 0.5 * LeadLengthM(lead);
    }
  } else if (planning.front_bumper_distance_m > 0.0 &&
             IsFinite(planning.front_bumper_distance_m)) {
    *gap_m = planning.front_bumper_distance_m;
    *lead_ahead = true;
  }
  return *lead_ahead && IsFinite(*gap_m);
}

WorldModelObstacle BuildLeadObstacle(const pnc::LeadVehicle& lead,
                                     const EgoState& ego, double gap_m,
                                     double ego_front_offset_m,
                                     const std::string& target_id) {
  WorldModelObstacle obstacle;
  obstacle.id = lead.id() >= 0 ? static_cast<uint32_t>(lead.id()) : 0U;
  obstacle.source = TargetSource::FUSION;
  obstacle.is_platoon_lead = true;
  obstacle.platoon_target_id = target_id;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.length = LeadLengthM(lead);
  obstacle.width = LeadWidthM(lead);
  obstacle.heading = LeadHeading(lead, ego);
  const bool has_position = lead.has_position() &&
                            IsFinite(lead.position().x()) &&
                            IsFinite(lead.position().y());
  obstacle.x = has_position ? lead.position().x()
                            : gap_m + std::max(0.0, ego_front_offset_m) +
                                  0.5 * obstacle.length;
  obstacle.y = has_position ? lead.position().y() : 0.0;
  const double speed = lead.has_speed() && IsFinite(lead.speed())
                           ? std::max(0.0, lead.speed())
                           : 0.0;
  const double accel =
      lead.has_accelerate() ? SanitizeLeadAccelerate(lead.accelerate()) : 0.0;
  obstacle.has_acceleration =
      lead.has_accelerate() && IsFinite(lead.accelerate()) &&
      lead.accelerate() >= -10.0 && lead.accelerate() <= 5.0;
  obstacle.vx = speed * std::cos(obstacle.heading);
  obstacle.vy = speed * std::sin(obstacle.heading);
  obstacle.ax = accel * std::cos(obstacle.heading);
  obstacle.ay = accel * std::sin(obstacle.heading);
  obstacle.sl_coordinate.SL_s = obstacle.x;
  obstacle.sl_coordinate.SL_l = obstacle.y;
  obstacle.sl_coordinate.path_heading = ego.loc_heading;
  obstacle.sl_coordinate.ego_path_heading = ego.loc_heading;
  obstacle.is_static = speed <= geom::kEpsilon && accel <= 0.0;
  // Use the common longitudinal-CA predictor with the measured lead braking,
  // bypassing ordinary speed-difference / Kalman acceleration confirmation.
  obstacle.lon_ca_active =
      obstacle.has_acceleration && accel < 0.0 && speed > geom::kEpsilon;
  obstacle.lon_ca_v0_mps = speed;
  obstacle.lon_ca_a_mps2 = accel;
  obstacle.lon_ca_heading = obstacle.heading;
  return obstacle;
}

FrontVehicleCollisionAlarmConfig LeadRiskConfig(
    const SafetyGuardianConfig& root) {
  auto config = root.classified_risk.front_vehicle_collision;
  const auto& lead = root.platoon_safety;
  config.enabled = lead.enabled;
  config.min_ego_speed_mps = lead.min_ego_speed_mps;
  config.ttc_sec = lead.warning_ttc_sec;
  config.hard_brake_decel_mps2 = lead.hard_brake_decel_mps2;
  config.imminent_ttc_sec = lead.imminent_ttc_sec;
  config.consecutive_frames = lead.consecutive_frames;
  config.required_decel_use_current_lateral_overlap = false;
  return config;
}

}  // namespace

PlatoonSafetyTask::PlatoonSafetyTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlatoonSafetyTask";
}

bool PlatoonSafetyTask::Init() { return true; }

void PlatoonSafetyTask::Reset() {
  consecutive_hit_frames_ = 0;
  confirmation_.Reset();
  imminent_confirmation_.Reset();
}

bool PlatoonSafetyTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  auto* world = frame->mutable_world_model();
  auto& processed = world->processed_prediction_obstacles;
  processed.erase(std::remove_if(processed.begin(), processed.end(),
                                 [](const WorldModelObstacle& obstacle) {
                                   return obstacle.is_platoon_lead;
                                 }),
                  processed.end());
  world->has_processed_prediction_obstacles = !processed.empty();

  const auto& config = injector_->internal()->config();
  const auto& platoon_config = config.platoon_safety;

  if (!platoon_config.enabled) {
    Reset();
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  const auto& input = frame->input_snapshot();
  const auto& planning = input.planning_snapshot;
  const auto& primary = frame->primary_driver_model();
  const bool use_platoon = primary.HasPlatoonBehavior();
  const std::string& follow_vehicle_id =
      use_platoon ? primary.Platoon().follow_vehicle_id
                  : planning.follow_vehicle_id;
  const uint32_t ipts_function_mode = use_platoon
                                          ? primary.Platoon().ipts_function_mode
                                          : planning.ipts_function_mode;

  if (platoon_config.require_follow_ipts_mode) {
    if (!HasFollowVehicleId(follow_vehicle_id) ||
        !InFollowContext(ipts_function_mode)) {
      Reset();
      return true;
    }
  }

  const double timeout_sec = config.world_model.topic_timeout_sec;
  if (!IsFresh(input.lead_vehicles, frame->timestamp_sec(), timeout_sec)) {
    Reset();
    return true;
  }

  const pnc::LeadVehicles& lead_vehicles = frame->lead_vehicles_snapshot();
  const pnc::LeadVehicle* lead = nullptr;
  if (HasFollowVehicleId(follow_vehicle_id)) {
    lead = SelectDesignatedLead(lead_vehicles, follow_vehicle_id);
  }
  if (lead == nullptr && !platoon_config.require_follow_ipts_mode &&
      lead_vehicles.lead_vehicles_size() == 1) {
    lead = &lead_vehicles.lead_vehicles(0);
  }
  if (lead == nullptr) {
    Reset();
    return true;
  }

  const EgoState& ego = frame->ego_model().State();
  WorldModelObstacle heading_stub;
  heading_stub.heading = LeadHeading(*lead, ego);
  if (!classified_alarm::IsSameDirection(
          heading_stub, ego, platoon_config.same_direction_heading_deg)) {
    Reset();
    std::ostringstream info;
    info.setf(std::ios::fixed);
    info.precision(1);
    info << "platoon lead FCW: active=N miss=not_same_dir lead_id="
         << lead->id()
         << " hd=" << classified_alarm::HeadingAbsDiffDeg(heading_stub, ego)
         << "/" << platoon_config.same_direction_heading_deg;
    classified_alarm::LogClassifiedStatus(false, info.str());
    return true;
  }

  double ego_front_offset_m = config.ego_geometry.ego_front_offset_m;
  const double tractor_half_m = config.ego_geometry.ego_half_width_m;

  double gap_m = std::numeric_limits<double>::quiet_NaN();
  bool lead_ahead = false;
  if (!ResolveLeadGap(*lead, planning, ego_front_offset_m, &gap_m,
                      &lead_ahead)) {
    Reset();
    return true;
  }

  const std::string target_id = HasFollowVehicleId(follow_vehicle_id)
                                    ? follow_vehicle_id
                                    : std::to_string(lead->id());
  WorldModelObstacle proxy =
      BuildLeadObstacle(*lead, ego, gap_m, ego_front_offset_m, target_id);
  const auto ego_path =
      frame->ego_model().HasPathGeometry()
          ? frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory()
          : std::vector<WorldModelTrajectoryPoint>{};
  const auto frenet_path =
      BuildEgoFrenetReferencePath(ego, world->QueryEgoHistoryPath(), ego_path);
  PredictionObstacleEnrichmentOptions options;
  options.use_provided_kinematics = true;
  options.ego_front_offset_m = ego_front_offset_m;
  options.ego_half_width_m = tractor_half_m;
  EnrichPredictionObstacle(
      ego, ego_speed_mps, frame->timestamp_sec(), frenet_path,
      world->HasEgoRegionMap() ? &world->QueryEgoRegionMap() : nullptr, options,
      nullptr, nullptr, &proxy);
  proxy.confidence = LeadConfidence(*lead);
  // Without a region map (e.g. degraded inputs), use the current body overlap
  // band. TTC/deceleration still go through the same front-vehicle gates.
  if (!world->HasEgoRegionMap()) {
    proxy.region.front_driving_area =
        proxy.x > 0.0 &&
        classified_alarm::HasCurrentLateralOverlap(
            proxy, tractor_half_m, config.ego_geometry.collision_buffer_m,
            &config.prediction_obstacle_collision);
  }
  proxy.collision_prediction_trajectories = SelectCollisionTrajectories(
      proxy, config.prediction_obstacle_collision,
      &proxy.collision_prediction_source, &proxy.collision_prediction_reason);
  proxy.collision_prediction_cached = true;
  if (config.prediction_obstacle_collision.collision_enabled) {
    proxy.collision_info =
        EvaluatePredictionObstacleCollision(proxy, frame->ego_model(), config)
            .info;
  }
  const auto risk_config = LeadRiskConfig(config);
  auto grade_params = classified_alarm::MakeTtcAndDecelProximityParams(
      platoon_config, platoon_config.warning_ttc_sec,
      &config.lon_brake.safety_dist_speed_kph, &config.lon_brake.safety_dist_m,
      config.lon_brake.decel_gain, config.lon_brake.response_time_sec);
  classified_alarm::ConfigureForwardGrade(config, frame->ego_model(),
                                          frame->world_model(), &grade_params);
  grade_params.required_decel_use_current_lateral_overlap =
      risk_config.required_decel_use_current_lateral_overlap;
  const auto assessment = AssessFrontVehicleRisk(
      proxy, ego, input, ego_path, config, risk_config, grade_params);
  const bool raw_hit = assessment.hit;
  RiskSeverity severity = assessment.severity;
  // Keep the normalized lead available to the same response-path collision,
  // braking and stop-hold queries as ordinary processed obstacles.
  auto existing = std::find_if(processed.begin(), processed.end(),
                               [&proxy](const WorldModelObstacle& obstacle) {
                                 return obstacle.id == proxy.id;
                               });
  if (existing == processed.end()) {
    processed.push_back(proxy);
  } else {
    *existing = proxy;
  }
  world->has_processed_prediction_obstacles = true;
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= platoon_config.min_ego_speed_mps) {
    Reset();
    return true;
  }
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(platoon_config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           config.risk.confirmation_max_gap_sec);
  imminent_confirmation_.BeginFrame(frame->timestamp_sec(),
                                    config.risk.confirmation_max_gap_sec);
  const bool platoon_alarm_active =
      raw_hit && confirmation_.Observe(proxy.id, required_frames);
  if (raw_hit && severity >= RiskSeverity::IMMINENT &&
      !imminent_confirmation_.Observe(proxy.id, required_frames)) {
    AINFO << "platoon lead imminent pending id=" << proxy.id
          << " consecutive=" << imminent_confirmation_.Count(proxy.id) << "/"
          << required_frames;
    severity = RiskSeverity::WARNING;
  }
  confirmation_.EndFrame();
  imminent_confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(proxy.id);

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  // OR into the same FCW HMI bits; never clear an alarm already set this frame
  // by FrontVehicleCollisionAlarmTask.
  if (platoon_alarm_active) {
    alarms->front_veh_collision_warn.active = true;
    alarms->front_warn.active = true;

    SuggestedAction action;
    action.target_deceleration_mps2 =
        classified_alarm::OptionalRequiredEgoDecel(
            proxy, ego, ego_front_offset_m, &grade_params);
    std::ostringstream reason;
    reason.setf(std::ios::fixed);
    reason.precision(2);
    reason << "platoon_lead_collision gate=" << assessment.gate
           << " gap=" << FrontHardBrakeGapM(proxy, ego_front_offset_m)
           << "m collision="
           << classified_alarm::Yn(proxy.collision_info.has_collision)
           << " ttc=" << proxy.collision_info.ttc_sec;
    RiskEvidence evidence = BuildObstacleCollisionEvidence(
        RiskType::PLATOON_LEAD_FCW, severity, reason.str().c_str(),
        RiskDirection::FRONT, action, &proxy, &ego);
    auto* collision = std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (collision != nullptr) {
      collision->target_id = target_id;
      collision->ttc_sec = proxy.collision_info.has_collision
                               ? proxy.collision_info.ttc_sec
                               : std::numeric_limits<double>::infinity();
      collision->time_to_overlap_sec = collision->ttc_sec;
      classified_alarm::StampForwardCollisionGrade(
          collision, proxy, ego, ego_front_offset_m, grade_params);
      collision->center_distance_m =
          lead->has_position()
              ? std::hypot(lead->position().x(), lead->position().y())
              : std::fabs(gap_m);
      classified_alarm::ApplyObstacleCollisionExtraFields(
          classified_alarm::MakeCollisionExtra(
              assessment.gate, &proxy, gap_m, false, false,
              assessment.has_grade_arms ? &assessment.grade_arms : nullptr),
          collision);
    }
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  }

  {
    std::ostringstream info;
    info.setf(std::ios::fixed);
    info.precision(2);
    info << "platoon lead FCW: active="
         << classified_alarm::Yn(platoon_alarm_active)
         << " lead_id=" << lead->id() << " follow_id=" << follow_vehicle_id
         << " gap=" << gap_m << " gate=" << assessment.gate << " collision="
         << classified_alarm::Yn(proxy.collision_info.has_collision)
         << " ttc=" << proxy.collision_info.ttc_sec
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    classified_alarm::LogClassifiedStatus(platoon_alarm_active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
