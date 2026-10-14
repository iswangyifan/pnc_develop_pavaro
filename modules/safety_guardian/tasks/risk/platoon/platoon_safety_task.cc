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
#include "common/geometry/trailer_kinematics.h"
#include "common/input/input_snapshot.h"
#include "common/logger.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/world_model.h"
#include "lead_vehicle.pb.h"
#include "tasks/risk/collision/classified_alarm_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

namespace geom = geometry;

constexpr uint32_t kIptsPlatoonFollowMode = 2;
constexpr uint32_t kIptsVehicleFollowMode = 3;
constexpr double kDefaultLeadLengthM = 12.0;
constexpr double kDefaultLeadWidthM = 2.5;
// Cartesian |y| gate for treating a lead as on-path (not adjacent-lane).
constexpr double kLongitudinalLatGateM = 2.5;
constexpr double kMinLeadLengthM = 0.1;
constexpr double kMinLeadWidthM = 0.1;
// Body-overlap samples along the planning trajectory. Same interval as
// ego_predicted_trajectory.sample_dt_sec.
constexpr double kPathCollisionSampleDtSec = 0.2;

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
    const double lead_y = lead.position().y();
    *lead_ahead = lead_x > 0.0;
    if (*lead_ahead && std::fabs(lead_y) <= kLongitudinalLatGateM) {
      *gap_m = lead_x - ego_front_offset_m - 0.5 * LeadLengthM(lead);
    }
  } else if (planning.front_bumper_distance_m > 0.0 &&
             IsFinite(planning.front_bumper_distance_m)) {
    *gap_m = planning.front_bumper_distance_m;
    *lead_ahead = true;
  }
  return *lead_ahead && IsFinite(*gap_m);
}

struct LeadPoseSample {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

bool LeadPoseAtTime(const pnc::LeadVehicle& lead, const EgoState& ego,
                    double time_sec, LeadPoseSample* sample) {
  if (sample == nullptr || time_sec < 0.0) {
    return false;
  }

  if (lead.prediction_trajectory_size() > 0) {
    const auto& traj = lead.prediction_trajectory();
    auto point_pose = [](const pnc::TrajectoryPoint& tp, LeadPoseSample* out) {
      if (!tp.has_path_point()) {
        return false;
      }
      const auto& pp = tp.path_point();
      if (!IsFinite(pp.x()) || !IsFinite(pp.y())) {
        return false;
      }
      out->x = pp.x();
      out->y = pp.y();
      out->theta = pp.has_theta() && IsFinite(pp.theta()) ? pp.theta() : 0.0;
      return true;
    };

    LeadPoseSample first;
    if (!point_pose(traj.Get(0), &first)) {
      return false;
    }
    const double t0 =
        traj.Get(0).has_relative_time() ? traj.Get(0).relative_time() : 0.0;
    if (time_sec <= t0 + geom::kEpsilon) {
      *sample = first;
      return true;
    }
    for (int i = 1; i < traj.size(); ++i) {
      const auto& end_tp = traj.Get(i);
      const double t_end =
          end_tp.has_relative_time() ? end_tp.relative_time() : t0;
      LeadPoseSample end;
      if (!point_pose(end_tp, &end)) {
        continue;
      }
      if (time_sec <= t_end + geom::kEpsilon) {
        const auto& start_tp = traj.Get(i - 1);
        LeadPoseSample start;
        if (!point_pose(start_tp, &start)) {
          *sample = end;
          return true;
        }
        const double t_start = start_tp.has_relative_time()
                                   ? start_tp.relative_time()
                                   : t0;
        const double span = t_end - t_start;
        const double ratio =
            span > geom::kEpsilon ? (time_sec - t_start) / span : 1.0;
        sample->x = start.x + (end.x - start.x) * ratio;
        sample->y = start.y + (end.y - start.y) * ratio;
        const double dtheta = std::atan2(std::sin(end.theta - start.theta),
                                         std::cos(end.theta - start.theta));
        sample->theta = start.theta + dtheta * ratio;
        return true;
      }
    }
    // Past last prediction sample: hold terminal pose (no free extrapolation).
    return point_pose(traj.Get(traj.size() - 1), sample);
  }

  if (!lead.has_position() || !IsFinite(lead.position().x()) ||
      !IsFinite(lead.position().y())) {
    return false;
  }
  const double heading =
      (lead.position().has_theta() && IsFinite(lead.position().theta()))
          ? lead.position().theta()
          : (ego.valid && IsFinite(ego.loc_heading) ? ego.loc_heading : 0.0);
  const double speed =
      lead.has_speed() && IsFinite(lead.speed()) ? std::max(0.0, lead.speed())
                                                 : 0.0;
  const double accel =
      SanitizeLeadAccelerate(lead.has_accelerate() ? lead.accelerate() : 0.0);
  const double ds = speed * time_sec + 0.5 * accel * time_sec * time_sec;
  sample->x = lead.position().x() + ds * std::cos(heading);
  sample->y = lead.position().y() + ds * std::sin(heading);
  sample->theta = heading;
  return true;
}

geom::Polygon2D BuildLeadPolygon(const LeadPoseSample& pose, double length_m,
                                 double width_m) {
  return geom::BuildOrientedBox({pose.x, pose.y}, pose.theta, 0.5 * length_m,
                                0.5 * width_m);
}

struct PathCollisionHit {
  bool valid = false;
  double ttc_sec = std::numeric_limits<double>::infinity();
  double path_s = std::numeric_limits<double>::quiet_NaN();
  double lead_x = 0.0;
  double lead_y = 0.0;
};

geom::Polygon2D BuildTractorBoxAt(const WorldModelTrajectoryPoint& point,
                                  double front_m, double rear_m,
                                  double half_width_m) {
  return geom::BuildVehicleBoxFromReference(
      {point.x, point.y}, point.theta, std::max(0.0, front_m),
      std::max(0.0, rear_m), std::max(0.0, half_width_m));
}

geom::Polygon2D BuildTrailerBoxAt(const WorldModelTrajectoryPoint& point,
                                 const TrailerCollisionConfig& trailer_config) {
  if (!point.theta_sub_valid) {
    return {};
  }
  const double rear_axle_to_hitch =
      std::max(0.0, trailer_config.tractor_rear_axle_to_hitch_m);
  const double hitch_to_axle =
      trailer_config.hitch_to_trailer_axle_m > geom::kEpsilon
          ? trailer_config.hitch_to_trailer_axle_m
          : 9.0;
  const geom::Point2D hitch = geom::HitchFromTractorRearAxle(
      point.x, point.y, point.theta, rear_axle_to_hitch);
  const geom::Point2D axle{
      hitch.x - hitch_to_axle * std::cos(point.theta_sub),
      hitch.y - hitch_to_axle * std::sin(point.theta_sub)};
  return geom::BuildVehicleBoxFromReference(
      axle, point.theta_sub,
      std::max(0.0, trailer_config.trailer_front_offset_m),
      std::max(0.0, trailer_config.trailer_rear_offset_m),
      std::max(0.0, trailer_config.trailer_half_width_m));
}

double LerpAngle(double from, double to, double ratio) {
  const double dtheta = std::atan2(std::sin(to - from), std::cos(to - from));
  return from + dtheta * ratio;
}

// Pose on the annotated planning trajectory at time_sec. No extrapolation
// past the last finite sample.
bool PlanningPoseAtTime(const std::vector<WorldModelTrajectoryPoint>& traj,
                        double time_sec, WorldModelTrajectoryPoint* sample) {
  if (sample == nullptr || traj.empty() || !IsFinite(time_sec)) {
    return false;
  }
  const WorldModelTrajectoryPoint* prev = nullptr;
  for (const auto& point : traj) {
    if (!IsFinite(point.relative_time) || !IsFinite(point.x) ||
        !IsFinite(point.y) || !IsFinite(point.theta)) {
      continue;
    }
    if (point.relative_time + geom::kEpsilon < time_sec) {
      prev = &point;
      continue;
    }
    if (prev == nullptr ||
        std::fabs(point.relative_time - time_sec) <= geom::kEpsilon ||
        std::fabs(point.relative_time - prev->relative_time) <=
            geom::kEpsilon) {
      *sample = point;
      sample->relative_time = time_sec;
      return true;
    }
    const double span = point.relative_time - prev->relative_time;
    const double ratio = (time_sec - prev->relative_time) / span;
    *sample = *prev;
    sample->relative_time = time_sec;
    sample->x = prev->x + (point.x - prev->x) * ratio;
    sample->y = prev->y + (point.y - prev->y) * ratio;
    sample->s = prev->s + (point.s - prev->s) * ratio;
    sample->v = prev->v + (point.v - prev->v) * ratio;
    sample->theta = LerpAngle(prev->theta, point.theta, ratio);
    if (prev->theta_sub_valid && point.theta_sub_valid) {
      sample->theta_sub = LerpAngle(prev->theta_sub, point.theta_sub, ratio);
      sample->theta_sub_valid = true;
      sample->articulation_angle_rad =
          geom::NormalizeAngle(sample->theta - sample->theta_sub);
      sample->articulation_angle_valid = true;
    }
    return true;
  }
  return false;
}

// Body-overlap along the control-adjusted planning trajectory (planning
// x/y/theta and v/relative_time) vs lead (prediction or CV), sampled every
// kPathCollisionSampleDtSec. Coasting ego_predicted_trajectory is not used.
// Lateral diversion that clears the lead ⇒ no hit; planning that stops short
// of the lead ⇒ no hit.
PathCollisionHit EvaluateLeadPathCollision(
    const pnc::LeadVehicle& lead, const EgoState& ego,
    const EgoModel& ego_model,
    const std::vector<WorldModelTrajectoryPoint>& planning_traj,
    double tractor_front_m, double tractor_rear_m, double tractor_half_m,
    const TrailerCollisionConfig& trailer_config, double horizon_sec) {
  PathCollisionHit hit;
  if (planning_traj.empty() || horizon_sec <= 0.0) {
    return hit;
  }
  std::vector<WorldModelTrajectoryPoint> annotated = planning_traj;
  geom::AnnotateTrajectoryTrailerFromEgo(ego_model, trailer_config, &annotated);

  const double length = LeadLengthM(lead);
  const double width = LeadWidthM(lead);
  const double sample_dt = kPathCollisionSampleDtSec;
  const int sample_count = static_cast<int>(
      std::floor((horizon_sec + 1.0e-6) / sample_dt));

  for (int i = 0; i <= sample_count; ++i) {
    const double time_sec = std::min(horizon_sec, i * sample_dt);
    WorldModelTrajectoryPoint point;
    if (!PlanningPoseAtTime(annotated, time_sec, &point)) {
      break;
    }
    LeadPoseSample lead_pose;
    if (!LeadPoseAtTime(lead, ego, time_sec, &lead_pose)) {
      continue;
    }
    const geom::Polygon2D lead_poly =
        BuildLeadPolygon(lead_pose, length, width);

    auto overlaps = [&](const geom::Polygon2D& poly) {
      if (poly.size() < 3) {
        return false;
      }
      return geom::DistancePolygonToPolygonWithBroadPhase(poly, lead_poly,
                                                         0.0) <= geom::kEpsilon;
    };

    bool body_hit =
        overlaps(BuildTractorBoxAt(point, tractor_front_m, tractor_rear_m,
                                   tractor_half_m));
    if (!body_hit && trailer_config.enabled && point.theta_sub_valid) {
      body_hit = overlaps(BuildTrailerBoxAt(point, trailer_config));
    }
    if (!body_hit) {
      continue;
    }
    hit.valid = true;
    hit.ttc_sec = time_sec;
    hit.path_s = point.s;
    hit.lead_x = lead_pose.x;
    hit.lead_y = lead_pose.y;
    return hit;
  }
  return hit;
}

WorldModelObstacle BuildLeadProxy(const pnc::LeadVehicle& lead,
                                  const EgoState& ego, double gap_m,
                                  double ego_front_offset_m,
                                  const PathCollisionHit& path_hit) {
  WorldModelObstacle obstacle;
  obstacle.id = lead.id() >= 0 ? static_cast<uint32_t>(lead.id()) : 0U;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.confidence = LeadConfidence(lead);
  obstacle.length = LeadLengthM(lead);
  obstacle.width = LeadWidthM(lead);

  const double heading = LeadHeading(lead, ego);
  obstacle.heading = heading;
  const double half_length = 0.5 * obstacle.length;
  if (lead.has_position()) {
    obstacle.x = lead.position().x();
    obstacle.y = lead.position().y();
  } else {
    obstacle.x = gap_m + std::max(0.0, ego_front_offset_m) + half_length;
    obstacle.y = 0.0;
  }

  const double lead_speed =
      lead.has_speed() && IsFinite(lead.speed()) ? std::max(0.0, lead.speed())
                                                 : 0.0;
  const double lead_accel =
      SanitizeLeadAccelerate(lead.has_accelerate() ? lead.accelerate() : 0.0);
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  obstacle.vx = lead_speed * cos_h;
  obstacle.vy = lead_speed * sin_h;
  obstacle.ax = lead_accel * cos_h;
  obstacle.ay = lead_accel * sin_h;

  const double ego_speed = ego.valid ? std::max(0.0, ego.speed_mps) : 0.0;
  obstacle.vel_x_rel = lead_speed - ego_speed;
  // Center along the path, same convention as prediction enrichment.
  obstacle.sl_coordinate.SL_s =
      gap_m + std::max(0.0, ego_front_offset_m) + half_length;
  obstacle.sl_coordinate.SL_l = obstacle.y;

  if (path_hit.valid) {
    obstacle.ttc_sec = path_hit.ttc_sec;
    obstacle.collision_info.evaluated = true;
    obstacle.collision_info.has_collision = true;
    obstacle.collision_info.contact_region = CollisionContactRegion::FRONT;
    obstacle.collision_info.ttc_sec = path_hit.ttc_sec;
    obstacle.collision_info.path_s = path_hit.path_s;
  } else {
    obstacle.ttc_sec = std::numeric_limits<double>::infinity();
  }
  return obstacle;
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
}

bool PlatoonSafetyTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& config = injector_->internal()->config();
  const auto& platoon_config = config.platoon_safety;

  if (!platoon_config.enabled) {
    Reset();
    return true;
  }

  const double ego_speed_mps = frame->ego_model().SpeedMpsOr(0.0);
  if (!std::isfinite(ego_speed_mps) ||
      ego_speed_mps <= platoon_config.min_ego_speed_mps) {
    Reset();
    ADEBUG << "platoon lead FCW miss=ego_speed " << ego_speed_mps << "/"
           << platoon_config.min_ego_speed_mps;
    return true;
  }

  const auto& input = frame->input_snapshot();
  const auto& planning = input.planning_snapshot;
  const auto& primary = frame->primary_driver_model();
  const bool use_platoon = primary.HasPlatoonBehavior();
  const std::string& follow_vehicle_id = use_platoon
      ? primary.Platoon().follow_vehicle_id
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

  const pnc::LeadVehicles& lead_vehicles = input.lead_vehicles_snapshot;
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
         << lead->id() << " hd="
         << classified_alarm::HeadingAbsDiffDeg(heading_stub, ego) << "/"
         << platoon_config.same_direction_heading_deg;
    classified_alarm::LogClassifiedStatus(false, info.str());
    return true;
  }

  double ego_front_offset_m = config.ego_geometry.ego_front_offset_m;
  const double tractor_rear_m = config.ego_geometry.ego_rear_offset_m;
  const double tractor_half_m = config.ego_geometry.ego_half_width_m;

  double gap_m = std::numeric_limits<double>::quiet_NaN();
  bool lead_ahead = false;
  if (!ResolveLeadGap(*lead, planning, ego_front_offset_m, &gap_m,
                      &lead_ahead)) {
    Reset();
    return true;
  }

  const auto& planning_traj = primary.QueryPlanningTrajectory();
  const PathCollisionHit path_hit = EvaluateLeadPathCollision(
      *lead, ego, frame->ego_model(), planning_traj, ego_front_offset_m,
      tractor_rear_m, tractor_half_m, config.ego_geometry.trailer,
      platoon_config.warning_ttc_sec);
  // Same OR as front FCW corridor: path TTC hit OR bumper gap in [0, d).
  const bool close_gap_ok =
      platoon_config.warning_longitudinal_distance_m > 0.0 &&
      std::isfinite(gap_m) && gap_m >= 0.0 &&
      gap_m < platoon_config.warning_longitudinal_distance_m;
  const bool raw_hit = path_hit.valid || close_gap_ok;

  const WorldModelObstacle proxy =
      BuildLeadProxy(*lead, ego, gap_m, ego_front_offset_m, path_hit);
  auto grade_params = classified_alarm::MakeTtcAndDecelProximityParams(
      platoon_config, platoon_config.warning_ttc_sec,
      &config.lon_brake.safety_dist_speed_kph, &config.lon_brake.safety_dist_m,
      config.lon_brake.decel_gain, config.lon_brake.response_time_sec);
  classified_alarm::ConfigureForwardGrade(config, &grade_params);
  const RiskSeverity severity =
      raw_hit ? classified_alarm::GradeTtcAndDecelProximity(
                    proxy, ego, ego_front_offset_m, grade_params)
              : RiskSeverity::NONE;
  const bool critical = severity == RiskSeverity::CRITICAL &&
                        classified_alarm::HasEvaluatedFrontCollision(proxy);
  const std::size_t required_frames =
      classified_alarm::RequiredFrames(platoon_config.consecutive_frames);
  confirmation_.BeginFrame(frame->timestamp_sec(),
                           config.risk.confirmation_max_gap_sec);
  const bool platoon_alarm_active =
      raw_hit &&
      confirmation_.Observe(
          proxy.id, required_frames, critical,
          config.risk.critical_confirm_frames);
  confirmation_.EndFrame();
  consecutive_hit_frames_ = confirmation_.Count(proxy.id);

  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  // OR into the same FCW HMI bits; never clear an alarm already set this frame
  // by FrontVehicleCollisionAlarmTask.
  if (platoon_alarm_active) {
    alarms->front_veh_collision_warn.active = true;
    alarms->front_warn.active = true;

    SuggestedAction action;
    action.target_deceleration_mps2 =
        classified_alarm::OptionalRequiredEgoDecel(proxy, ego,
                                                   ego_front_offset_m,
                                                   &grade_params);
    const std::string evidence_target_id =
        HasFollowVehicleId(follow_vehicle_id) ? follow_vehicle_id
                                              : std::to_string(lead->id());
    std::ostringstream reason;
    reason.setf(std::ios::fixed);
    reason.precision(2);
    reason << (path_hit.valid ? "platoon_lead_path_collision"
                              : "platoon_lead_close_gap")
           << " gap=" << gap_m << "m close_ok="
           << classified_alarm::Yn(close_gap_ok) << " path_hit="
           << classified_alarm::Yn(path_hit.valid) << " path_ttc="
           << (path_hit.valid ? path_hit.ttc_sec
                              : std::numeric_limits<double>::infinity())
           << "s path_s="
           << (path_hit.valid ? path_hit.path_s
                              : std::numeric_limits<double>::quiet_NaN())
           << "m";
    RiskEvidence evidence = BuildObstacleCollisionEvidence(
        RiskType::PLATOON_LEAD_FCW, severity, reason.str().c_str(),
        RiskDirection::FRONT, action, &proxy, &ego);
    auto* collision =
        std::get_if<ObstacleCollisionDetails>(&evidence.details);
    if (collision != nullptr) {
      collision->target_id = evidence_target_id;
      collision->ttc_sec = path_hit.valid
                               ? path_hit.ttc_sec
                               : std::numeric_limits<double>::infinity();
      collision->time_to_overlap_sec = collision->ttc_sec;
      collision->longitudinal_distance_m = gap_m;
      classified_alarm::StampForwardCollisionGrade(
          collision, proxy, ego, ego_front_offset_m, grade_params);
      collision->center_distance_m =
          lead->has_position()
              ? std::hypot(lead->position().x(), lead->position().y())
              : std::fabs(gap_m);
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
         << " gap=" << gap_m << "/"
         << platoon_config.warning_longitudinal_distance_m
         << " close_ok=" << classified_alarm::Yn(close_gap_ok)
         << " path_hit=" << classified_alarm::Yn(path_hit.valid)
         << " path_ttc="
         << (path_hit.valid ? path_hit.ttc_sec
                            : std::numeric_limits<double>::infinity())
         << " planning_traj="
         << classified_alarm::Yn(!planning_traj.empty())
         << " n=" << planning_traj.size()
         << " consecutive=" << consecutive_hit_frames_ << "/" << required_frames
         << " raw_hit=" << classified_alarm::Yn(raw_hit);
    classified_alarm::LogClassifiedStatus(platoon_alarm_active, info.str());
  }
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
