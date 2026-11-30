/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/debug/debug_frame_builder.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <variant>

#include "common/ego/trailer_signal_resolver.h"
#include "common/geometry/collision_query_engine.h"
#include "common/geometry/geometry2d.h"
#include "common/input/hnp_status.h"
#include "common/permission/control_permission.h"
#include "common/risk/risk_evidence.h"
#include "common/risk/lon_brake_decel.h"
#include "common/risk/risk_ordering.h"
#include "common/safety_codriver/alarm_output.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/risk/lane_deviation_side.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDefaultPlatoonObjectHalfLengthM = 2.4;
constexpr double kDefaultPlatoonObjectHalfWidthM = 1.1;
constexpr double kLeadTractorLengthM = 7.975;
constexpr double kLeadTractorWidthM = 2.55;
constexpr double kLeadFrontEdgeToCenterM = 3.9875;
constexpr double kLeadRearAxleToCenterM = 2.5335;
constexpr double kLeadRearAxleToHitchM = 0.3;
// Residual EM length must look like a real trailer body, not a bobtail stub.
constexpr double kMinLeadTrailerBodyLengthM = 5.0;
constexpr double kEgoTrailerFreshnessSec = 1.0;
constexpr double kRadToDeg = 180.0 / M_PI;

double Nan() { return std::numeric_limits<double>::quiet_NaN(); }

double ToMillis(double sec) { return sec * 1000.0; }

double TopicAgeMs(const TopicState& topic, double now_sec) {
  if (!topic.received) {
    return Nan();
  }
  return ToMillis(now_sec - topic.last_receive_time_sec);
}

bool IsTopicStale(const TopicState& topic, double now_sec,
                  double timeout_sec) {
  return !topic.received || now_sec - topic.last_receive_time_sec > timeout_sec;
}

double MessageDelayMs(double frame_time_sec, double message_time_sec,
                      const TopicState& topic) {
  if (std::isfinite(message_time_sec) && message_time_sec > 0.0) {
    return ToMillis(frame_time_sec - message_time_sec);
  }
  return TopicAgeMs(topic, frame_time_sec);
}

void AppendDebugTopicState(const std::string& name,
                           const std::string& category,
                           const TopicState& topic,
                           double message_timestamp_sec,
                           uint64_t element_count,
                           double frame_time_sec,
                           double timeout_sec,
                           std::vector<DebugTopicState>* topic_states) {
  if (topic_states == nullptr) {
    return;
  }
  DebugTopicState debug_topic;
  debug_topic.name = name;
  debug_topic.category = category;
  debug_topic.received = topic.received;
  debug_topic.stale = IsTopicStale(topic, frame_time_sec, timeout_sec);
  debug_topic.last_receive_time_sec = topic.last_receive_time_sec;
  debug_topic.message_timestamp_sec = message_timestamp_sec;
  debug_topic.delay_ms =
      MessageDelayMs(frame_time_sec, message_timestamp_sec, topic);
  debug_topic.element_count = element_count;
  topic_states->emplace_back(debug_topic);
}

std::string UintToString(uint64_t value) {
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

std::string IntToString(int64_t value) {
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

std::string ScenarioTypeToString(uint32_t value) {
  switch (value) {
    case 0:
      return "LANE_FOLLOW";
    case 1:
      return "EMERGENCY_PULL_OVER";
    case 2:
      return "EMERGENCY_STOP";
    case 3:
      return "RAMP";
    case 4:
      return "PLATOON";
    case 5:
      return "VEHICLE_FOLLOW";
    case 6:
      return "PLATOON_TOLL_GATE";
    default:
      return "SCENARIO_" + UintToString(value);
  }
}

std::string StageTypeToString(uint32_t value) {
  switch (value) {
    case 0:
      return "NO_STAGE";
    case 1:
      return "LANE_FOLLOW_DEFAULT_STAGE";
    case 2:
      return "RAMP_DEFAULT_STAGE";
    case 3:
      return "PLATOON_FOLLOW_STAGE";
    case 4:
      return "PLATOON_AUTONOMOUS_FOLLOW_STAGE";
    case 5:
      return "VEHICLE_FOLLOW_STAGE";
    case 20:
      return "EMERGENCY_PULL_OVER_LANE_CHANGE";
    case 21:
      return "EMERGENCY_PULL_OVER_SLOW_DOWN";
    case 22:
      return "EMERGENCY_PULL_OVER_APPROACH";
    case 23:
      return "EMERGENCY_PULL_OVER_STANDBY";
    case 30:
      return "EMERGENCY_STOP_RECENTER";
    case 31:
      return "EMERGENCY_STOP_APPROACH";
    case 32:
      return "EMERGENCY_STOP_STANDBY";
    case 33:
      return "TOLL_GATE_CREEP_STAGE";
    case 34:
      return "TOLL_GATE_STOP_STAGE";
    default:
      return "STAGE_" + UintToString(value);
  }
}

std::string TrajectoryTypeToString(uint32_t value) {
  switch (value) {
    case 0:
      return "NORMAL";
    case 1:
      return "PATH_FALLBACK";
    case 2:
      return "SPEED_FALLBACK";
    case 3:
      return "TRAJECTORY_FALLBACK";
    default:
      return "TRAJECTORY_" + UintToString(value);
  }
}

std::string IptsFunctionModeToString(uint32_t value) {
  switch (value) {
    case 0:
      return "IPTS_NULL_MODE";
    case 1:
      return "IPTS_LANE_CRUISE_MODE";
    case 2:
      return "IPTS_PLATOON_FOLLOW_MODE";
    case 3:
      return "IPTS_VEHICLE_FOLLOW_MODE";
    case 4:
      return "IPTS_MRC_MODE";
    default:
      return "IPTS_MODE_" + UintToString(value);
  }
}

std::string GlobalLocalizeStateToString(int value) {
  switch (value) {
    case 0:
      return "AHRS_NOT_READY_FOR_INIT";
    case 1:
      return "AHRS_INITIALIZING";
    case 2:
      return "AHRS_WAIT_IMU";
    case 3:
      return "AHRS_WAIT_VEHICLE_SPEED";
    case 4:
      return "AHRS_WAIT_GPS";
    case 5:
      return "AHRS_WAIT_GPS_FIX";
    case 6:
      return "AHRS_SENSOR_READY";
    case 7:
      return "AHRS_FUSE_GPS_POS_CONVERGED";
    case 8:
      return "AHRS_FUSE_MATCH_POS_CONVERGED";
    case 9:
      return "AHRS_FUSE_MATCH_HEADING_CONVERGED";
    case 10:
      return "AHRS_FUSE_ALL_GOOD";
    default:
      return "GLOBAL_STATE_" + IntToString(value);
  }
}

std::string HnpWorkStatusToString(int value) {
  switch (value) {
    case 0:
      return "HNP_OFF";
    case 1:
      return "HNP_REJECT";
    case 2:
      return "HNP_READY";
    case 3:
      return "HNP_CONTROL";
    case 4:
      return "HNP_MRM_1";
    case 5:
      return "HNP_MRM_2";
    case 6:
      return "HNP_MRM_3";
    case 7:
      return "HNP_FAILURE";
    default:
      return "HNP_STATUS_" + IntToString(value);
  }
}

// Chassis VehicleBodyInfo.IptsFuncModeReq names (overlay: TRAJECTORY_FOLLOW).
std::string ChassisIptsFuncModeReqToString(int value) {
  switch (value) {
    case 0:
      return "MODE_NULL";
    case 1:
      return "LANE_CRUISE";
    case 2:
      return "TRAJECTORY_FOLLOW";
    case 3:
      return "RESERVED_0";
    case 4:
      return "RESERVED_1";
    case 5:
      return "RESERVED_2";
    case 6:
      return "RESERVED_3";
    case 7:
      return "RESERVED_4";
    case 8:
      return "RESERVED_5";
    default:
      return "IPTS_FUNC_MODE_REQ_" + IntToString(value);
  }
}

std::string PlatooningModeToString(uint32_t value) {
  switch (value) {
    case 0:
      return "FOLLOW_MODE";
    case 1:
      return "AUTONOMY_MODE";
    case 2:
      return "EMERGENCY_MODE";
    case 3:
      return "TAIL_JOINING";
    case 4:
      return "MID_JOINING";
    case 5:
      return "EXTERNAL_JOINING";
    case 6:
      return "TAIL_DEPARTURE";
    case 7:
      return "MID_DEPARTURE";
    default:
      return "PLATOONING_MODE_" + UintToString(value);
  }
}

std::string RiskTypeName(RiskType type) {
  switch (type) {
    case RiskType::EGO_TRAJECTORY_SANITY:
      return "EGO_TRAJECTORY_SANITY";
    case RiskType::EGO_SWAY:
      return "EGO_SWAY";
    case RiskType::EGO_CROSSLANE:
      return "EGO_CROSSLANE";
    case RiskType::EGO_HARD_STEERING:
      return "EGO_HARD_STEERING";
    case RiskType::EGO_ROAD_DEPARTURE:
      return "EGO_ROAD_DEPARTURE";
    case RiskType::EGO_SLIPPERY_ROAD:
      return "EGO_SLIPPERY_ROAD";
    case RiskType::EGO_ROLLOVER:
      return "EGO_ROLLOVER";
    case RiskType::EGO_DRIFTING:
      return "EGO_DRIFTING";
    case RiskType::EGO_INSUFFICIENT_BRAKING:
      return "EGO_INSUFFICIENT_BRAKING";
    case RiskType::FRONT_VEHICLE:
      return "FRONT_VEHICLE";
    case RiskType::FRONT_VRU:
      return "FRONT_VRU";
    case RiskType::FRONT_BLIND_ZONE:
      return "FRONT_BLIND_ZONE";
    case RiskType::SIDE_SQUEEZE:
      return "SIDE_SQUEEZE";
    case RiskType::SIDE_VRU:
      return "SIDE_VRU";
    case RiskType::REAR_FAST_APPROACH:
      return "REAR_FAST_APPROACH";
    case RiskType::WRONG_WAY:
      return "WRONG_WAY";
    case RiskType::PLATOON_LEAD_FCW:
      return "PLATOON_LEAD_FCW";
    case RiskType::OCC_BODY_COLLISION:
      return "OCC_BODY_COLLISION";
    case RiskType::UNKNOWN:
    default:
      return "UNKNOWN";
  }
}

std::string RiskSeverityName(RiskSeverity severity) {
  switch (severity) {
    case RiskSeverity::WARNING:
      return "WARNING";
    case RiskSeverity::IMMINENT:
      return "IMMINENT";
    case RiskSeverity::CRITICAL:
      return "CRITICAL";
    case RiskSeverity::NONE:
    default:
      return "NONE";
  }
}

DebugPoint2D ToDebugPoint(const geometry::Point2D& point) {
  DebugPoint2D debug_point;
  debug_point.x = point.x;
  debug_point.y = point.y;
  return debug_point;
}

std::vector<DebugPoint2D> ToDebugPoints(
    const geometry::Polygon2D& polygon) {
  std::vector<DebugPoint2D> debug_points;
  debug_points.reserve(polygon.size());
  for (const auto& point : polygon) {
    debug_points.emplace_back(ToDebugPoint(point));
  }
  return debug_points;
}

void AppendLaneLine(const std::string& id, const std::string& type,
                    const std::string& source,
                    const std::vector<DebugPoint2D>& points,
                    SafetyGuardianDebugFrame* debug_frame,
                    const std::vector<std::string>& boundary_types = {}) {
  if (debug_frame == nullptr || points.size() < 2) {
    return;
  }
  DebugLaneLine lane_line;
  lane_line.id = id;
  lane_line.type = type;
  lane_line.source = source;
  lane_line.points = points;
  if (!boundary_types.empty()) {
    lane_line.boundary_types = boundary_types;
  }
  debug_frame->lane_lines.emplace_back(lane_line);
}

std::vector<DebugPoint2D> ToDebugPoints(
    const std::vector<LanePointSnapshot>& lane_points) {
  std::vector<DebugPoint2D> debug_points;
  debug_points.reserve(lane_points.size());
  for (const auto& point : lane_points) {
    if (!geometry::IsFinite(point.x) || !geometry::IsFinite(point.y)) {
      continue;
    }
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_points.emplace_back(debug_point);
  }
  return debug_points;
}

void AppendLaneSnapshot(const LaneSnapshot& lane_snapshot,
                        SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr || !lane_snapshot.has_message) {
    return;
  }
  for (const auto& line : lane_snapshot.lines) {
    AppendLaneLine(line.id, line.type, line.source,
                   ToDebugPoints(line.points), debug_frame);
  }
}

std::string RoadBoundaryPointTypeToString(int type) {
  switch (type) {
    case 0:
      return "none";
    case 1:
      return "curb";
    case 2:
      return "barrier";
    case 3:
      return "natural";
    case 4:
      return "virtual";
    case 5:
      return "ditch";
    default:
      return "unknown";
  }
}

void AppendWorldLaneLines(const WorldModel& world_model,
                          SafetyGuardianDebugFrame* debug_frame) {
  // Use the exact geometry consumed by risk checks/search, including EM pose
  // correction and optional debug offsets. Re-reading the input snapshot here
  // would display stale observation-frame lanes at the current ego pose.
  for (const auto& line : world_model.QueryLaneLines()) {
    std::vector<DebugPoint2D> points;
    std::vector<std::string> boundary_types;
    points.reserve(line.points.size());
    boundary_types.reserve(line.points.size());
    bool has_boundary_types = false;
    for (const auto& point : line.points) {
      if (!geometry::IsFinite(point.x) || !geometry::IsFinite(point.y)) {
        continue;
      }
      points.push_back({point.x, point.y});
      has_boundary_types = has_boundary_types || point.has_boundary_type;
      const int boundary_type =
          point.has_boundary_type ? point.boundary_type : -1;
      boundary_types.push_back(RoadBoundaryPointTypeToString(boundary_type));
    }
    if (!has_boundary_types) {
      boundary_types.clear();
    }
    AppendLaneLine(line.id, line.type, line.source, points, debug_frame,
                   boundary_types);
  }
}

void AppendLaneLines(const InputSnapshot& input,
                     const WorldModel& world_model,
                     const LaneSnapshot& reference_lines,
                     double now_sec, double topic_timeout_sec,
                     SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  AppendWorldLaneLines(world_model, debug_frame);
  // Match WorldModelTask's reference-line freshness gate. A retained raw
  // snapshot must not reappear in JSONL after the algorithm stopped using it.
  if (input.reference_lines.received &&
      now_sec - input.reference_lines.last_receive_time_sec <=
          topic_timeout_sec) {
    AppendLaneSnapshot(reference_lines, debug_frame);
  }
  for (auto& lane_line : debug_frame->lane_lines) {
    constexpr char kLaneCenterPrefix[] = "lane_center_";
    if (lane_line.id.compare(0, sizeof(kLaneCenterPrefix) - 1,
                             kLaneCenterPrefix) != 0) {
      continue;
    }
    const std::string lane_id_text =
        lane_line.id.substr(sizeof(kLaneCenterPrefix) - 1);
    char* end = nullptr;
    const long lane_id = std::strtol(lane_id_text.c_str(), &end, 10);
    if (end == lane_id_text.c_str() || *end != '\0') {
      continue;
    }
    bool has_lane_topology = false;
    for (const auto& topology : world_model.QueryLaneTopology().infos) {
      if (topology.lane_id == lane_id) {
        lane_line.lane_topology.emplace_back(topology);
        has_lane_topology = true;
      }
    }
    if (!has_lane_topology) {
      WorldModelLaneTopology no_overlap;
      no_overlap.lane_id = static_cast<int32_t>(lane_id);
      no_overlap.type = LaneTopologyType::kNoOverlap;
      no_overlap.valid = false;
      lane_line.lane_topology.emplace_back(no_overlap);
    }
  }
}

bool ParseUint32(const std::string& text, uint32_t* value) {
  if (value == nullptr || text.empty()) {
    return false;
  }
  char* end = nullptr;
  const unsigned long parsed = std::strtoul(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0') {
    return false;
  }
  *value = static_cast<uint32_t>(parsed);
  return true;
}

std::vector<DebugPoint2D> BuildDebugBox(double x, double y, double heading,
                                        double half_length,
                                        double half_width) {
  geometry::Point2D center;
  center.x = x;
  center.y = y;
  return ToDebugPoints(geometry::BuildOrientedBox(
      center, heading, half_length, half_width));
}

void AppendPredictionTrajectories(
    const std::vector<WorldModelObstacle::PredictionTrajectory>& trajectories,
    DebugPlatoonObject* object) {
  if (object == nullptr) {
    return;
  }
  object->prediction_trajectories.reserve(
      object->prediction_trajectories.size() + trajectories.size());
  for (const auto& trajectory : trajectories) {
    DebugPlatoonObject::PredictionTrajectory debug_trajectory;
    debug_trajectory.maneuver_type = trajectory.maneuver_type;
    debug_trajectory.probability = trajectory.probability;
    debug_trajectory.points.reserve(trajectory.points.size());
    for (const auto& point : trajectory.points) {
      DebugPlatoonObject::PredictionTrajectoryPoint debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_point.theta = point.theta;
      debug_point.v = point.v;
      debug_point.relative_time = point.relative_time;
      debug_trajectory.points.emplace_back(debug_point);
    }
    if (!debug_trajectory.points.empty()) {
      object->prediction_trajectories.emplace_back(debug_trajectory);
    }
  }
}

void AppendLeadVehiclePredictionTrajectory(const pnc::LeadVehicle& vehicle,
                                           DebugPlatoonObject* object) {
  if (object == nullptr || vehicle.prediction_trajectory().empty()) {
    return;
  }
  DebugPlatoonObject::PredictionTrajectory debug_trajectory;
  debug_trajectory.maneuver_type = vehicle.maneuver_type();
  debug_trajectory.probability = Nan();
  debug_trajectory.points.reserve(vehicle.prediction_trajectory_size());
  for (const auto& point : vehicle.prediction_trajectory()) {
    DebugPlatoonObject::PredictionTrajectoryPoint debug_point;
    debug_point.x = point.path_point().x();
    debug_point.y = point.path_point().y();
    debug_point.theta = point.path_point().theta();
    debug_point.v = point.v();
    debug_point.relative_time = point.relative_time();
    debug_trajectory.points.emplace_back(debug_point);
  }
  object->prediction_trajectories.emplace_back(std::move(debug_trajectory));
}

DebugPlatoonObject BuildPlatoonObjectFromObstacle(
    const WorldModelObstacle& obstacle, const std::string& role) {
  DebugPlatoonObject object;
  object.id = UintToString(obstacle.id);
  object.role = role;
  object.source = "prediction_obstacle";
  object.valid = true;
  object.x = obstacle.x;
  object.y = obstacle.y;
  object.heading = obstacle.heading;
  object.speed_mps = std::hypot(obstacle.vx, obstacle.vy);
  if (obstacle.speed_accel_filter.valid) {
    object.acceleration_mps2 = obstacle.speed_accel_filter.accel_mps2;
  } else if (obstacle.has_acceleration) {
    object.acceleration_mps2 =
        obstacle.ax * std::cos(obstacle.heading) +
        obstacle.ay * std::sin(obstacle.heading);
  }
  if (geometry::IsFinite(obstacle.length) &&
      geometry::IsFinite(obstacle.width) && obstacle.length > 1.0e-3 &&
      obstacle.width > 1.0e-3) {
    object.polygon = BuildDebugBox(
        object.x, object.y, object.heading, obstacle.length * 0.5,
        obstacle.width * 0.5);
  }
  AppendPredictionTrajectories(obstacle.prediction_trajectories, &object);
  return object;
}

DebugPlatoonObject BuildPlatoonObjectFromLeadVehicle(
    const pnc::LeadVehicle& vehicle, const std::string& role) {
  DebugPlatoonObject object;
  object.id = IntToString(vehicle.id());
  object.role = role;
  object.source = "/perception/em/predictionleadervehicle";
  object.valid = true;
  object.x = vehicle.position().x();
  object.y = vehicle.position().y();
  object.heading = vehicle.position().theta();
  object.speed_mps = vehicle.speed();
  if (vehicle.has_accelerate()) {
    object.acceleration_mps2 = vehicle.accelerate();
  }
  const double half_length =
      vehicle.length() > 1.0e-3 ? vehicle.length() * 0.5
                              : kDefaultPlatoonObjectHalfLengthM;
  const double half_width =
      vehicle.width() > 1.0e-3 ? vehicle.width() * 0.5
                             : kDefaultPlatoonObjectHalfWidthM;
  object.polygon = BuildDebugBox(object.x, object.y, object.heading,
                                 half_length, half_width);
  AppendLeadVehiclePredictionTrajectory(vehicle, &object);

  if (!geometry::IsFinite(vehicle.position().x()) ||
      !geometry::IsFinite(vehicle.position().y()) ||
      !geometry::IsFinite(vehicle.position().theta()) ||
      !geometry::IsFinite(vehicle.length()) || vehicle.length() <= 1.0e-3) {
    return object;
  }

  // Match planning LeadVehicle gate (tralier_valid / tralier_angle), but only
  // emit articulated tractor+trailer when EM length implies a real trailer.
  // Otherwise keep the single EM polygon so visual bumpers match planning gap.
  if (!vehicle.tralier_valid()) {
    return object;
  }
  const double trailer_body_length =
      vehicle.length() - (kLeadFrontEdgeToCenterM +
                        kLeadRearAxleToCenterM + kLeadRearAxleToHitchM);
  if (trailer_body_length < kMinLeadTrailerBodyLengthM) {
    return object;
  }

  const double cos_heading = std::cos(vehicle.position().theta());
  const double sin_heading = std::sin(vehicle.position().theta());
  const double lead_shift = vehicle.length() * 0.5 -
      (kLeadFrontEdgeToCenterM + kLeadRearAxleToCenterM);
  const double tractor_x = vehicle.position().x() + lead_shift * cos_heading;
  const double tractor_y = vehicle.position().y() + lead_shift * sin_heading;
  object.tractor_polygon = BuildDebugBox(
      tractor_x, tractor_y, vehicle.position().theta(),
      kLeadTractorLengthM * 0.5,
      kLeadTractorWidthM * 0.5);
  object.hitch_point.x = tractor_x - kLeadRearAxleToHitchM * cos_heading;
  object.hitch_point.y = tractor_y - kLeadRearAxleToHitchM * sin_heading;
  object.hitch_point_valid = true;

  const double trailer_width =
      vehicle.width() > 1.0e-3 ? vehicle.width() : kLeadTractorWidthM;
  object.trailer_heading = geometry::NormalizeAngle(
      vehicle.position().theta() + vehicle.tralier_angle());
  const double trailer_x = object.hitch_point.x -
      trailer_body_length * 0.5 * std::cos(object.trailer_heading);
  const double trailer_y = object.hitch_point.y -
      trailer_body_length * 0.5 * std::sin(object.trailer_heading);
  object.trailer_polygon = BuildDebugBox(
      trailer_x, trailer_y, object.trailer_heading,
      trailer_body_length * 0.5, trailer_width * 0.5);
  object.trailer_valid = object.trailer_polygon.size() == 4U;
  return object;
}

void AppendPlatoonObjects(const InputSnapshot& input,
                          const WorldModel& world_model,
                          const pnc::LeadVehicles& lead_vehicles,
                          double /*frame_time_sec*/,
                          SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& planning = input.planning_snapshot;
  const bool has_follow_id =
      !planning.follow_vehicle_id.empty() &&
      planning.follow_vehicle_id != "-1";

  if (input.lead_vehicles.received) {
    const pnc::LeadVehicle* matched_lead = nullptr;
    if (has_follow_id) {
      for (const auto& vehicle : lead_vehicles.lead_vehicles()) {
        if (IntToString(vehicle.id()) == planning.follow_vehicle_id) {
          matched_lead = &vehicle;
          break;
        }
      }
    }
    // Even when planning.follow_vehicle_id is "-1"/empty (common in some
    // platoon follow stages), still show the only perceived lead vehicle so
    // the visualizer can draw it.
    if (matched_lead == nullptr &&
        lead_vehicles.lead_vehicles_size() == 1) {
      matched_lead = &lead_vehicles.lead_vehicles(0);
    }
    if (matched_lead != nullptr) {
      debug_frame->platoon_objects.emplace_back(
          BuildPlatoonObjectFromLeadVehicle(*matched_lead, "TARGET_LEAD"));
      return;
    }
  }

  if (!has_follow_id) {
    return;
  }

  uint32_t target_id = 0;
  if (ParseUint32(planning.follow_vehicle_id, &target_id)) {
    for (const auto& obstacle : world_model.prediction_obstacles) {
      if (obstacle.id == target_id) {
        debug_frame->platoon_objects.emplace_back(
            BuildPlatoonObjectFromObstacle(obstacle, "TARGET_LEAD"));
        return;
      }
    }
  }

  if (!planning.find_valid_leading_vehicle ||
      !geometry::IsFinite(planning.leading_vehicle_x) ||
      !geometry::IsFinite(planning.leading_vehicle_y)) {
    return;
  }

  DebugPlatoonObject object;
  object.id = planning.follow_vehicle_id;
  object.role = "TARGET_LEAD";
  object.source = "planning_join_platoon_status";
  object.valid = true;
  object.x = planning.leading_vehicle_x;
  object.y = planning.leading_vehicle_y;
  object.heading = -planning.heading_difference_deg * M_PI / 180.0;
  object.speed_mps =
      input.chassis.received
          ? input.chassis_snapshot.vehicle_speed_info().speed() +
                planning.speed_difference_kph / 3.6
          : Nan();
  object.polygon = BuildDebugBox(object.x, object.y, object.heading,
                                 kDefaultPlatoonObjectHalfLengthM,
                                 kDefaultPlatoonObjectHalfWidthM);
  debug_frame->platoon_objects.emplace_back(object);
}

bool FindObstacleCenter(const std::vector<WorldModelObstacle>& obstacles,
                        const std::string& target_id, DebugPoint2D* center) {
  uint32_t obstacle_id = 0;
  if (center == nullptr || !ParseUint32(target_id, &obstacle_id)) {
    return false;
  }
  for (const auto& obstacle : obstacles) {
    if (obstacle.id == obstacle_id) {
      center->x = obstacle.x;
      center->y = obstacle.y;
      return true;
    }
  }
  return false;
}

std::string BuildRiskTriggerLabel(const RiskEvidence& evidence) {
  std::ostringstream stream;
  stream << RiskTypeName(evidence.type);
  stream << " " << RiskSeverityName(evidence.severity);
  const double distance_m = RiskEvidenceOrderingMetric(evidence);
  if (std::isfinite(distance_m) && distance_m < 1.0e8) {
    stream << " d=" << std::fixed << std::setprecision(1)
           << distance_m << "m";
  }
  const double ttc_sec = EvidenceTtcSec(evidence);
  if (std::isfinite(ttc_sec) && ttc_sec < 1.0e8) {
    stream << " TTC=" << std::fixed << std::setprecision(1)
           << ttc_sec << "s";
  }
  return stream.str();
}

void AppendRiskTriggers(const Frame& processing_frame,
                        SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& world_model = processing_frame.world_model();
  for (const auto& evidence : processing_frame.safety_codriver_model().risk_ledger.evidences()) {
    DebugPoint2D center;
    bool has_center = false;
    const std::string target_id = EvidenceTargetId(evidence);
    if (!target_id.empty()) {
      has_center = FindObstacleCenter(world_model.prediction_obstacles,
                                      target_id, &center);
    }
    if (!has_center) {
      continue;
    }

    DebugRiskTrigger trigger;
    trigger.source = RiskTypeName(evidence.type);
    trigger.severity = RiskSeverityName(evidence.severity);
    trigger.target_id = target_id;
    trigger.label = BuildRiskTriggerLabel(evidence);
    trigger.x = center.x;
    trigger.y = center.y;
    debug_frame->risk_triggers.emplace_back(trigger);
  }
}

DebugRiskEvidence BuildDebugRiskEvidence(const RiskEvidence& evidence) {
  DebugRiskEvidence debug_evidence;
  debug_evidence.evidence_id = evidence.evidence_id;
  debug_evidence.evidence_key = evidence.evidence_key;
  debug_evidence.type = evidence.type;
  debug_evidence.severity = evidence.severity;
  debug_evidence.reason = evidence.reason;
  debug_evidence.upgraded_by_observer_emergency =
      evidence.upgraded_by_observer_emergency;

  debug_evidence.suggested_action.lateral_not_action =
      evidence.suggested_action.lateral_not_action;
  debug_evidence.suggested_action.lon_not_action =
      evidence.suggested_action.lon_not_action;
  if (evidence.suggested_action.min_lateral_offset_m.has_value()) {
    debug_evidence.suggested_action.has_min_lateral_offset_m = true;
    debug_evidence.suggested_action.min_lateral_offset_m =
        *evidence.suggested_action.min_lateral_offset_m;
  }
  if (evidence.suggested_action.target_deceleration_mps2.has_value()) {
    debug_evidence.suggested_action.has_target_deceleration_mps2 = true;
    debug_evidence.suggested_action.target_deceleration_mps2 =
        *evidence.suggested_action.target_deceleration_mps2;
  }

  if (const auto* collision =
          std::get_if<ObstacleCollisionDetails>(&evidence.details)) {
    debug_evidence.details.kind = "ObstacleCollisionDetails";
    debug_evidence.details.obstacle_id = collision->obstacle_id;
    debug_evidence.details.target_id = collision->target_id;
    debug_evidence.details.obstacle_type = collision->obstacle_type;
    debug_evidence.details.direction = collision->direction;
    debug_evidence.details.ttc_sec = collision->ttc_sec;
    debug_evidence.details.time_to_overlap_sec = collision->time_to_overlap_sec;
    debug_evidence.details.longitudinal_distance_m =
        collision->longitudinal_distance_m;
    debug_evidence.details.lateral_distance_m = collision->lateral_distance_m;
    debug_evidence.details.center_distance_m = collision->center_distance_m;
    debug_evidence.details.d_rss_m = collision->d_rss_m;
    debug_evidence.details.req_decel_mps2 = collision->req_decel_mps2;
    debug_evidence.details.confidence = collision->confidence;
    debug_evidence.details.capped = collision->capped;
    debug_evidence.details.cap_reason = collision->cap_reason;
    debug_evidence.details.gate = collision->gate;
    debug_evidence.details.contact = collision->contact;
    debug_evidence.details.gap_m = collision->gap_m;
    debug_evidence.details.has_opening_exempt = collision->has_opening_exempt;
    debug_evidence.details.opening_exempt = collision->opening_exempt;
    debug_evidence.details.has_grade_arms = collision->has_grade_arms;
    debug_evidence.details.ttc_hit = collision->ttc_hit;
    debug_evidence.details.gap_hit = collision->gap_hit;
    debug_evidence.details.decel_hit = collision->decel_hit;
  } else if (const auto* near =
                 std::get_if<ObstacleNearDetails>(&evidence.details)) {
    debug_evidence.details.kind = "ObstacleNearDetails";
    debug_evidence.details.obstacle_id = near->obstacle_id;
    // Side risks leave target_id empty; Inspector uses obstacle_id.
    debug_evidence.details.target_id = near->target_id;
    debug_evidence.details.obstacle_type = near->obstacle_type;
    debug_evidence.details.hit_left = near->hit_left;
    debug_evidence.details.hit_right = near->hit_right;
    debug_evidence.details.gap_m = near->gap_m;
    debug_evidence.details.ttc_lat_sec = near->ttc_lat_sec;
    debug_evidence.details.ttc_coll_sec = near->ttc_coll_sec;
    debug_evidence.details.v_close_mps = near->v_close_mps;
    debug_evidence.details.gate = near->gate;
    debug_evidence.details.contact = near->contact;
    debug_evidence.details.body_gap_m = near->body_gap_m;
    debug_evidence.details.has_cutout = near->has_cutout;
    debug_evidence.details.cutout = near->cutout;
    debug_evidence.details.imm_rear_mode = near->imm_rear_mode;
    debug_evidence.details.lon_departing = near->lon_departing;
    debug_evidence.details.has_lon_gap_rate = near->has_lon_gap_rate;
    debug_evidence.details.lon_gap_rate_mps = near->lon_gap_rate_mps;
    debug_evidence.details.has_behind_imm_rear = near->has_behind_imm_rear;
    debug_evidence.details.behind_imm_rear = near->behind_imm_rear;
    debug_evidence.details.capped = near->capped;
    debug_evidence.details.cap_reason = near->cap_reason;
    debug_evidence.details.confidence = near->confidence;
    debug_evidence.details.direction =
        DirectionFromSides(near->hit_left, near->hit_right);
    debug_evidence.details.ttc_sec = near->ttc_lat_sec;
  } else if (const auto* planning =
                 std::get_if<EgoPlanningDetails>(&evidence.details)) {
    debug_evidence.details.kind = "EgoPlanningDetails";
    debug_evidence.details.side = planning->side;
    debug_evidence.details.metric_name = planning->metric_name;
    debug_evidence.details.metric_value = planning->metric_value;
    debug_evidence.details.metric_unit = planning->metric_unit;
    debug_evidence.details.duration_sec = planning->duration_sec;
    debug_evidence.details.oscillation_count = planning->oscillation_count;
  } else if (const auto* dynamics =
                 std::get_if<EgoDynamicsDetails>(&evidence.details)) {
    debug_evidence.details.kind = "EgoDynamicsDetails";
    debug_evidence.details.metric_name = dynamics->metric_name;
    debug_evidence.details.metric_value = dynamics->metric_value;
    debug_evidence.details.metric_unit = dynamics->metric_unit;
    debug_evidence.details.duration_sec = dynamics->duration_sec;
  } else {
    debug_evidence.details.kind = "Unknown";
  }
  return debug_evidence;
}

std::string DebugGuardianStateName(GuardianState state) {
  switch (state) {
    case GuardianState::OBSERVE:
      return "OBSERVE";
    case GuardianState::WARN:
      return "WARN";
    case GuardianState::REQUEST_MAIN_FUNCTION:
      return "REQUEST_MAIN_FUNCTION";
    case GuardianState::CONSTRAIN:
      return "CONSTRAIN";
    case GuardianState::OVERRIDE:
      return "OVERRIDE";
    case GuardianState::RECOVER:
      return "RECOVER";
    case GuardianState::FAILSAFE:
      return "FAILSAFE";
    default:
      return "UNKNOWN";
  }
}

DebugAlarms BuildDebugAlarms(const AlarmOutput& alarms, bool emit) {
  DebugAlarms debug;
  debug.front_veh_collision_warn =
      emit && alarms.front_veh_collision_warn.active;
  debug.front_vru_collision_warn =
      emit && alarms.front_vru_collision_warn.active;
  debug.front_blind_zone_warn = emit && alarms.front_blind_zone_warn.active;
  debug.side_squeeze_warn = emit && alarms.side_squeeze_warn.active;
  debug.side_vru_warn = emit && alarms.side_vru_warn.active;
  debug.rear_fast_approach_veh_warn =
      emit && alarms.rear_fast_approach_veh_warn.active;
  debug.wrong_way_veh_warn = emit && alarms.wrong_way_veh_warn.active;
  debug.road_departure_warn = emit && alarms.road_departure_warn.active;
  debug.ego_rollover_warn = emit && alarms.ego_rollover_warn.active;
  debug.front_warn = emit && alarms.front_warn.active;
  debug.left_warn = emit && alarms.left_warn.active;
  debug.right_warn = emit && alarms.right_warn.active;
  debug.rear_warn = emit && alarms.rear_warn.active;
  debug.ego_inssufficient_braking_warn =
      emit && alarms.ego_inssufficient_braking_warn.active;
  debug.ego_drifting_warn = emit && alarms.ego_drifting_warn.active;
  debug.ego_sway_warn = emit && alarms.ego_sway_warn.active;
  debug.ego_sway_brake = emit && alarms.ego_sway_brake.active;
  debug.ego_crosslane_warn = emit && alarms.ego_crosslane_warn.active;
  debug.ego_hard_steering_warn = emit && alarms.ego_hard_steering_warn.active;
  debug.road_slippery_warn = emit && alarms.road_slippery_warn.active;
  debug.trajectory_sanity_warn = emit && alarms.trajectory_sanity_warn.active;
  debug.reserved_1 = emit && alarms.reserved_1.active;
  debug.reserved_2 = emit && alarms.reserved_2.active;
  debug.reserved_3 = emit && alarms.reserved_3.active;
  debug.reserved_4 = emit && alarms.reserved_4.active;
  debug.reserved_5 = emit && alarms.reserved_5.active;
  return debug;
}

DebugAction BuildDebugAction(
    const SafetyCoDriverActionSnapshot& snapshot) {
  DebugAction debug_action;
  debug_action.emergency_brake = snapshot.emergency_brake_required;
  debug_action.emergency_steering = snapshot.emergency_steering_required;
  debug_action.decelerate_isvalid = snapshot.decelerate_isvalid;
  debug_action.steering_isvalid = snapshot.steering_isvalid;
  debug_action.decelerate = snapshot.decelerate;
  debug_action.steering = snapshot.steering;
  debug_action.steering_rate = snapshot.steering_rate;
  return debug_action;
}

DebugControlPermissionDecision BuildDebugControlPermission(
    const ControlPermissionDecision& decision) {
  DebugControlPermissionDecision debug;
  debug.configured_level =
      ControlPermissionLevelName(decision.configured_level);
  debug.health_ceiling = ControlPermissionLevelName(decision.health_ceiling);
  debug.effective_level = ControlPermissionLevelName(decision.effective_level);
  debug.released_level = ControlPermissionLevelName(decision.released_level);
  debug.configured_level_value = static_cast<int>(decision.configured_level);
  debug.health_ceiling_value = static_cast<int>(decision.health_ceiling);
  debug.effective_level_value = static_cast<int>(decision.effective_level);
  debug.released_level_value = static_cast<int>(decision.released_level);
  debug.state_duration_sec = decision.state_duration_sec;
  debug.recovery_progress_sec = decision.recovery_progress_sec;
  debug.transition_reason = decision.transition_reason;
  for (const auto& blocker : decision.longitudinal_blockers) {
    debug.longitudinal_blockers.push_back({blocker.code, blocker.reason});
  }
  for (const auto& blocker : decision.lateral_blockers) {
    debug.lateral_blockers.push_back({blocker.code, blocker.reason});
  }
  return debug;
}

DebugSafetyCoDriver BuildDebugSafetyCoDriver(
    const SafetyCoDriverModel& model, double timestamp_sec,
    const GuardianOutput& output) {
  DebugSafetyCoDriver debug_model;
  debug_model.timestamp_sec = timestamp_sec;
  debug_model.guardian_state = DebugGuardianStateName(model.guardian_state);
  debug_model.control_permission =
      BuildDebugControlPermission(model.control_permission);
  debug_model.risk_evidence_count = model.risk_ledger.evidences().size();
  const auto* highest_risk = model.risk_ledger.HighestSeverityEvidence();
  debug_model.has_highest_risk = highest_risk != nullptr;
  if (highest_risk != nullptr) {
    debug_model.highest_risk = BuildDebugRiskEvidence(*highest_risk);
  }
  debug_model.selected_trajectory_id = output.selected_trajectory_id;
  debug_model.action_snapshot = BuildDebugAction(model.action_snapshot);
  debug_model.final_output_snapshot =
      BuildDebugAction(model.final_output_snapshot);
  debug_model.final_output_released = model.final_output_released;
  debug_model.output_guard_applied = model.output_guard_applied;
  debug_model.hnp_output_suppressed = model.hnp_output_suppressed;
  debug_model.alarms = BuildDebugAlarms(model.alarms, true);
  debug_model.published_alarms = BuildDebugAlarms(
      model.alarms,
      !SuppressPublishedAlarms(model.control_permission.configured_level,
                               model.control_permission.released_level,
                               model.hnp_output_suppressed));
  // Match SafetyGuardianConversion: drift / slippery publish on
  // ego_rollover_warn; their own wire bits stay unset.
  if (debug_model.published_alarms.ego_drifting_warn ||
      debug_model.published_alarms.road_slippery_warn) {
    debug_model.published_alarms.ego_rollover_warn = true;
    debug_model.published_alarms.ego_drifting_warn = false;
    debug_model.published_alarms.road_slippery_warn = false;
  }
  debug_model.reason = model.reason;
  return debug_model;
}

std::vector<DebugModelIssue> BuildDebugModelIssues(
    const std::vector<ModelIssue>& issues);

void FillDebugStatus(const Frame& processing_frame,
                     const SafetyGuardianConfig& config,
                     SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& input = processing_frame.input_snapshot();
  const auto& planning = input.planning_snapshot;
  const auto& control = input.control_snapshot;
  const auto& chassis = input.chassis_snapshot;
  const auto& primary_driver = processing_frame.primary_driver_model();
  const double frame_time_sec = processing_frame.timestamp_sec();
  const double timeout_sec = config.input.topic_timeout_sec;
  const double relative_speed_mps = planning.speed_difference_kph / 3.6;

  auto* platoon = &debug_frame->platoon;
  platoon->function_mode = IptsFunctionModeToString(planning.ipts_function_mode);
  platoon->scenario = ScenarioTypeToString(planning.scenario_type);
  platoon->stage = StageTypeToString(planning.stage_type);
  platoon->role = "FOLLOWER";
  platoon->platoon_state = PlatooningModeToString(planning.platooning_mode);
  platoon->target_vehicle_id = planning.follow_vehicle_id;
  platoon->lead_vehicle_id = planning.follow_vehicle_id;
  platoon->target_speed_mps = planning.target_speed_mps;
  platoon->lead_speed_mps = input.chassis.received
                                ? chassis.vehicle_speed_info().speed() +
                                      relative_speed_mps
                                : Nan();
  platoon->relative_speed_mps = relative_speed_mps;
  platoon->thw_sec = planning.time_headway_sec;
  platoon->target_thw_sec = Nan();
  platoon->inter_distance_m = planning.front_bumper_distance_m;
  platoon->target_inter_distance_m = Nan();
  platoon->ttc_sec = Nan();
  if (relative_speed_mps < -1.0e-3 && planning.front_bumper_distance_m > 0.0) {
    platoon->ttc_sec =
        planning.front_bumper_distance_m / (-relative_speed_mps);
  }

  auto* planning_status = &debug_frame->planning_status;
  planning_status->mode = IptsFunctionModeToString(planning.ipts_function_mode);
  planning_status->scenario = ScenarioTypeToString(planning.scenario_type);
  planning_status->stage = StageTypeToString(planning.stage_type);
  planning_status->trajectory_type =
      TrajectoryTypeToString(planning.trajectory_type);
  planning_status->target_lane_id = IntToString(planning.target_lane_id);
  planning_status->path_id = IntToString(planning.lane_id);
  planning_status->is_replan = planning.is_replan;
  planning_status->error_code = UintToString(planning.error_code);
  planning_status->timestamp_sec =
      planning.timestamp_sec > 0.0 ? planning.timestamp_sec : Nan();
  planning_status->delay_ms =
      MessageDelayMs(frame_time_sec, planning.timestamp_sec, input.planning);

  auto* control_status = &debug_frame->control_status;
  control_status->timestamp_sec =
      control.timestamp_sec > 0.0 ? control.timestamp_sec : Nan();
  control_status->delay_ms =
      MessageDelayMs(frame_time_sec, control.timestamp_sec, input.control);
  control_status->steering_cmd_deg = control.steering;
  control_status->steering_actual_deg =
      input.chassis.received
          ? chassis.steer_info().steer_angle_actual() * 180.0 / M_PI
          : Nan();
  if (input.chassis.received && chassis.has_steer_info() &&
      chassis.steer_info().has_steer_torque()) {
    control_status->steering_torque_nm = chassis.steer_info().steer_torque();
  } else {
    control_status->steering_torque_nm = Nan();
  }
  control_status->acceleration_cmd_mps2 = control.acceleration;
  control_status->acceleration_actual_mps2 =
      input.chassis.received
          ? chassis.vehicle_speed_info().acceleration()
          : Nan();
  control_status->decelerate_isvalid = control.decelerate_isvalid;
  control_status->decelerate_mps2 =
      control.decelerate_isvalid ? control.decelerate : Nan();
  control_status->brake_cmd =
      control.decelerate_isvalid || control.parking_brake ||
      control.standstill_brake;
  if (input.chassis.received && chassis.has_brake_info()) {
    const auto& brake_info = chassis.brake_info();
    control_status->brake_pedal_actual =
        brake_info.has_pedal_actual() ? brake_info.pedal_actual() : Nan();
    // Prefer percent-like pedal_actual; fall back to pedal_command.
    if (brake_info.has_pedal_actual()) {
      control_status->brake_pedal_percent = brake_info.pedal_actual();
    } else if (brake_info.has_pedal_command()) {
      control_status->brake_pedal_percent = brake_info.pedal_command();
    } else {
      control_status->brake_pedal_percent = Nan();
    }
  } else {
    control_status->brake_pedal_actual = Nan();
    control_status->brake_pedal_percent = Nan();
  }
  control_status->emergency_brake = control.emergency_brake;
  control_status->lateral_error_m =
      primary_driver.HasTrackingError()
          ? primary_driver.tracking_lateral_error_m
          : control.mpc_lateral_error_m;
  control_status->heading_error_deg =
      primary_driver.HasTrackingError()
          ? primary_driver.tracking_heading_error_rad * 180.0 / M_PI
          : Nan();
  control_status->speed_error_mps =
      (control.has_message && input.chassis.received)
          ? control.speed_mps - chassis.vehicle_speed_info().speed()
          : Nan();
  control_status->solver_status =
      "mpc_status_" + UintToString(static_cast<uint64_t>(
                          std::max(0.0, control.mpc_solve_status)));

  auto* input_health = &debug_frame->input_health;
  const auto& model_health = processing_frame.input_health();
  input_health->required_inputs_ready =
      model_health.required_inputs_ready;
  input_health->allow_control_release =
      model_health.allow_control_release;
  input_health->observation_ready = model_health.observation_ready;
  input_health->longitudinal_ready = model_health.longitudinal_ready;
  input_health->lateral_ready = model_health.lateral_ready;
  input_health->reason = model_health.reason;
  for (const auto& blocker : model_health.observation_blockers) {
    input_health->observation_blockers.push_back(
        {blocker.code, blocker.reason});
  }
  for (const auto& blocker : model_health.longitudinal_blockers) {
    input_health->longitudinal_blockers.push_back(
        {blocker.code, blocker.reason});
  }
  for (const auto& blocker : model_health.lateral_blockers) {
    input_health->lateral_blockers.push_back({blocker.code, blocker.reason});
  }
  input_health->issues = BuildDebugModelIssues(model_health.issues);
  input_health->localization_delay_ms =
      TopicAgeMs(input.localization, frame_time_sec);
  input_health->chassis_delay_ms = TopicAgeMs(input.chassis, frame_time_sec);
  input_health->planning_delay_ms = TopicAgeMs(input.planning, frame_time_sec);
  input_health->prediction_delay_ms =
      TopicAgeMs(input.prediction, frame_time_sec);
  input_health->occ_delay_ms = TopicAgeMs(input.occ_obstacles, frame_time_sec);
  input_health->control_delay_ms = TopicAgeMs(input.control, frame_time_sec);
  const auto append_stale_topic = [&](const TopicState& topic,
                                      const std::string& name) {
    if (IsTopicStale(topic, frame_time_sec, timeout_sec)) {
      input_health->stale_topics.emplace_back(name);
    }
  };
  append_stale_topic(input.localization, "localization");
  append_stale_topic(input.chassis, "chassis");
  append_stale_topic(input.planning, "planning");
  append_stale_topic(input.prediction, "prediction");
  append_stale_topic(input.occ_obstacles, "occ");
  append_stale_topic(input.control, "control");
  input_health->sensor_lost = !input_health->stale_topics.empty();
  input_health->map_quality = "";

  debug_frame->topic_states.clear();
  debug_frame->topic_states.reserve(13);
  AppendDebugTopicState("/localization/output", "raw_topic",
                        input.localization,
                        input.localization_snapshot.header().timestamp_sec(),
                        input.localization.received ? 1 : 0,
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("data_interface/chassis/chassis_info", "raw_topic",
                        input.chassis,
                        input.chassis_snapshot.vehicle_speed_info()
                            .header().timestamp_sec(),
                        input.chassis.received ? 1 : 0,
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/pnc/planning", "raw_topic", input.planning,
                        input.planning_snapshot.timestamp_sec,
                        input.planning_snapshot.trajectory_points.size(),
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/pnc/ref_lines", "raw_topic", input.reference_lines,
                        input.reference_line_snapshot.timestamp_sec,
                        input.reference_line_snapshot.lines.size(),
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/perception/em/lanes", "raw_topic", input.em_lanes,
                        input.em_lane_snapshot.header().timestamp_sec(),
                        input.em_lane_snapshot.lane_mark_size() +
                            input.em_lane_snapshot.lane_info_size(),
                        frame_time_sec,
                        timeout_sec, &debug_frame->topic_states);
  AppendDebugTopicState("/perception/em/prediction", "raw_topic",
                        input.prediction,
                        input.prediction_snapshot.header().timestamp_sec(),
                        input.prediction_snapshot.prediction_obstacle_size(),
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/perception/em/predictionleadervehicle", "raw_topic",
                        input.lead_vehicles,
                        input.lead_vehicles_snapshot.header().timestamp_sec(),
                        input.lead_vehicles_snapshot.lead_vehicles_size(),
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState(
      "/perception/em/inner/lidar_trailer_detection", "raw_topic",
      input.trailer_detection,
      input.trailer_detection_snapshot.header().timestamp_sec(),
      input.trailer_detection.received ? 1 : 0,
      frame_time_sec, kEgoTrailerFreshnessSec,
      &debug_frame->topic_states);
  AppendDebugTopicState("/perception/em/occ_polygons", "raw_topic",
                        input.occ_obstacles,
                        input.occ_obstacle_snapshot.header().timestamp_sec(),
                        input.occ_obstacle_snapshot.occ_obstacles_size(),
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/pnc/control", "raw_topic", input.control,
                        input.control_snapshot.timestamp_sec,
                        input.control_snapshot.has_message ? 1 : 0,
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState("/map_mark_info", "raw_topic",
                        input.map_mark_info,
                        input.map_mark_snapshot.timestamp_sec,
                        input.map_mark_snapshot.has_message ? 1 : 0,
                        frame_time_sec, timeout_sec,
                        &debug_frame->topic_states);
  AppendDebugTopicState(
      "/hmi/vehicle_config", "raw_topic", input.hmi_vehicle_config,
      input.hmi_vehicle_config_snapshot.timestamp_sec,
      input.hmi_vehicle_config.received ? 1 : 0, frame_time_sec, timeout_sec,
      &debug_frame->topic_states);
}

void FillTrailerProbeDebug(const Frame& processing_frame,
                           const SafetyGuardianConfig& config,
                           bool /*debug_trailer_polygon_valid*/,
                           TrailerProbeDebug* probe) {
  if (probe == nullptr) {
    return;
  }
  *probe = TrailerProbeDebug{};
  const auto& input = processing_frame.input_snapshot();
  const auto& ego_model = processing_frame.ego_model();
  const auto& trailer_cfg =
      EffectiveTrailerConfig(ego_model, config.ego_geometry.trailer);

  probe->trailer_enabled_conf = config.ego_geometry.trailer.enabled;
  probe->present =
      ego_model.HasChassis() && ego_model.Chassis().trailer_jointed;
  probe->present_source = ego_model.trailer_present_source;

  const auto& hmi = input.hmi_vehicle_config_snapshot;
  probe->has_hmi_towing = hmi.has_towing;
  probe->hmi_towing = hmi.towing;
  probe->has_hmi_vehicle_length = hmi.has_vehicle_length;
  probe->hmi_vehicle_length_m =
      hmi.has_vehicle_length ? hmi.vehicle_length_m : Nan();

  probe->detection_valid = ego_model.trailer_detection_valid;
  if (probe->detection_valid &&
      geometry::IsFinite(ego_model.trailer_detection_angle_rad)) {
    probe->detection_angle_deg =
        ego_model.trailer_detection_angle_rad * kRadToDeg;
  } else {
    probe->detection_angle_deg = Nan();
  }

  if (ego_model.HasTrailerArticulation()) {
    probe->articulation_deg =
        ego_model.TrailerArticulationRad() * kRadToDeg;
  } else {
    probe->articulation_deg = Nan();
  }
  probe->angle_source = ego_model.trailer_angle_source;
  probe->effective_total_length_m = ego_model.trailer_effective_total_length_m;
  probe->trailer_rear_m = trailer_cfg.trailer_rear_offset_m;
  probe->history_rejected = ego_model.trailer_history_rejected;
  probe->history_end_age_sec = ego_model.trailer_history_end_age_sec;
  probe->history_end_gap_m = ego_model.trailer_history_end_gap_m;
  probe->history_reset_count =
      processing_frame.world_model().ego_history_path.recovery_reset_count;
}

void FillLateralEscapeDebug(const Frame& frame,
                            SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& source = frame.safety_codriver_model().lateral_escape_debug;
  auto* lateral_escape = &debug_frame->lateral_escape;
  lateral_escape->admission = source.admission;
  lateral_escape->avoidance_state = source.avoidance_state;
  lateral_escape->avoidance_mode = source.avoidance_mode;
  lateral_escape->avoidance_reason = source.avoidance_reason;
  lateral_escape->planning_clear_exit_count =
      source.planning_clear_exit_count;
  lateral_escape->elka_confirm_count = source.elka_confirm_count;
  lateral_escape->enabled = source.enabled;
  lateral_escape->evaluated = source.evaluated;
  lateral_escape->selected_direction = source.selected_direction;
  lateral_escape->selected_candidate_id = source.selected_candidate_id;
  lateral_escape->current_target_valid = source.current_target_valid;
  lateral_escape->sticky_target_l_m = source.sticky_target_l_m;
  lateral_escape->current_target_l_m = source.current_target_l_m;
  lateral_escape->current_target_dl_m = source.current_target_dl_m;
  lateral_escape->trajectory_point_count = source.trajectory_point_count;
  lateral_escape->search_trajectory_point_count =
      source.search_trajectory_point_count;
  lateral_escape->obstacle_polygon_count = source.obstacle_polygon_count;
  lateral_escape->filtered_obstacle_polygon_count =
      source.filtered_obstacle_polygon_count;
  lateral_escape->lane_line_count = source.lane_line_count;
  lateral_escape->collect_trajectory_ms = source.collect_trajectory_ms;
  lateral_escape->build_search_trajectory_ms =
      source.build_search_trajectory_ms;
  lateral_escape->collect_obstacles_ms = source.collect_obstacles_ms;
  lateral_escape->filter_obstacles_ms = source.filter_obstacles_ms;
  lateral_escape->left_search_ms = source.left_search_ms;
  lateral_escape->right_search_ms = source.right_search_ms;

  const auto fill_side = [](const LateralEscapeSideDebug& src,
                            DebugLateralEscapeSide* dst) {
    if (dst == nullptr) {
      return;
    }
    dst->candidate_id = src.candidate_id;
    dst->direction = src.direction;
    dst->selected = src.selected;
    dst->evaluated = src.evaluated;
    dst->drivable = src.drivable;
    dst->valid = src.valid;
    dst->dynamics_valid = src.dynamics_valid;
    dst->trailer_trajectory_valid = src.trailer_trajectory_valid;
    dst->lateral_shift_m = src.lateral_shift_m;
    dst->obstacle_clearance_m = src.obstacle_clearance_m;
    dst->restricted_line_clearance_m = src.restricted_line_clearance_m;
    dst->max_abs_curvature = src.max_abs_curvature;
    dst->max_lateral_acceleration_mps2 =
        src.max_lateral_acceleration_mps2;
    dst->max_abs_steering_feedforward_deg =
        src.max_abs_steering_feedforward_deg;
    dst->max_abs_steering_rate_degps =
        src.max_abs_steering_rate_degps;
    dst->max_abs_articulation_angle_deg =
        src.max_abs_articulation_angle_deg;
    dst->max_abs_articulation_rate_degps =
        src.max_abs_articulation_rate_degps;
    dst->trailer_obstacle_clearance_m =
        src.trailer_obstacle_clearance_m;
    dst->trailer_restricted_line_clearance_m =
        src.trailer_restricted_line_clearance_m;
    dst->evaluation_count = src.evaluation_count;
    dst->swept_polygon_count = src.swept_polygon_count;
    dst->lane_segment_count = src.lane_segment_count;
    dst->lane_precise_distance_count = src.lane_precise_distance_count;
    dst->obstacle_precise_distance_count =
        src.obstacle_precise_distance_count;
    dst->swept_polygon_build_ms = src.swept_polygon_build_ms;
    dst->lane_check_ms = src.lane_check_ms;
    dst->obstacle_clearance_ms = src.obstacle_clearance_ms;
    dst->avoidance_path_build_ms = src.avoidance_path_build_ms;
    dst->blocked_reason = src.blocked_reason;
    dst->avoidance_path.reserve(src.avoidance_path.size());
    for (const auto& point : src.avoidance_path) {
      DebugTrajectoryPoint debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_point.theta = point.theta;
      debug_point.s = point.s;
      debug_point.v = point.v;
      debug_point.relative_time = point.relative_time;
      dst->avoidance_path.emplace_back(debug_point);
    }
  };
  fill_side(source.left, &lateral_escape->left);
  fill_side(source.right, &lateral_escape->right);
  lateral_escape->candidates.reserve(source.candidates.size());
  for (const auto& candidate : source.candidates) {
    DebugLateralEscapeSide debug_candidate;
    fill_side(candidate, &debug_candidate);
    lateral_escape->candidates.emplace_back(std::move(debug_candidate));
  }
}

DebugCollisionInfo BuildDebugCollisionInfo(
    const WorldModelObstacle::CollisionInfo& collision) {
  DebugCollisionInfo debug_collision;
  debug_collision.evaluated = collision.evaluated;
  debug_collision.has_collision = collision.has_collision;
  debug_collision.contact_region =
      CollisionContactRegionToString(collision.contact_region);
  debug_collision.ttc_sec = collision.ttc_sec;
  debug_collision.collision_x = collision.collision_x;
  debug_collision.collision_y = collision.collision_y;
  debug_collision.path_s = collision.path_s;
  debug_collision.contact_body = collision.contact_body;
  debug_collision.future_overlap_valid = collision.future_overlap_valid;
  debug_collision.future_lateral_overlap_m = collision.future_lateral_overlap_m;
  debug_collision.decision_stage = collision.decision_stage;
  debug_collision.trajectory_source =
      EgoCollisionTrajectorySourceToString(collision.trajectory_source);
  debug_collision.yaw_rate_relieved = collision.yaw_rate_relieved;
  debug_collision.yaw_rate_relieved_ttc_sec =
      collision.yaw_rate_relieved_ttc_sec;
  debug_collision.predicted_ttc_sec = collision.predicted_ttc_sec;
  debug_collision.yaw_rate_ttc_sec = collision.yaw_rate_ttc_sec;
  return debug_collision;
}

DebugObstacleRegion BuildDebugObstacleRegion(
    const WorldModelObstacle::Region& region) {
  DebugObstacleRegion debug_region;
  debug_region.front_driving_area = region.front_driving_area;
  debug_region.front_blind_area = region.front_blind_area;
  debug_region.ego_body_area = region.ego_body_area;
  debug_region.ego_rear_area = region.ego_rear_area;
  debug_region.ego_left_area = region.ego_left_area;
  debug_region.ego_right_area = region.ego_right_area;
  debug_region.ego_left_high_risk_area = region.ego_left_high_risk_area;
  debug_region.ego_right_high_risk_area = region.ego_right_high_risk_area;
  debug_region.left_crossing_area = region.left_crossing_area;
  debug_region.right_crossing_area = region.right_crossing_area;
  return debug_region;
}

DebugOccPolygon BuildDebugOccPolygon(const WorldModelOccPolygon& polygon) {
  DebugOccPolygon debug_polygon;
  debug_polygon.id = polygon.id;
  debug_polygon.has_id = polygon.has_id;
  debug_polygon.vx = polygon.vx;
  debug_polygon.vy = polygon.vy;
  debug_polygon.has_velocity = polygon.has_velocity;
  debug_polygon.is_static = polygon.is_static;
  debug_polygon.type = polygon.type;
  debug_polygon.sub_type = polygon.sub_type;
  debug_polygon.tracking_times = polygon.tracking_times;
  debug_polygon.platoon_veh_order = polygon.platoon_veh_order;
  debug_polygon.fusion_state = polygon.fusion_state;
  debug_polygon.source = polygon.source;
  debug_polygon.is_virtual = polygon.is_virtual;
  debug_polygon.collision_info = BuildDebugCollisionInfo(polygon.collision_info);
  debug_polygon.points.reserve(polygon.points.size());
  for (const auto& point : polygon.points) {
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_polygon.points.emplace_back(debug_point);
  }
  return debug_polygon;
}

DebugTrajectoryPoint BuildDebugTrajectoryPoint(
    const WorldModelTrajectoryPoint& point) {
  DebugTrajectoryPoint debug_point;
  debug_point.x = point.x;
  debug_point.y = point.y;
  debug_point.theta = point.theta;
  debug_point.s = point.s;
  debug_point.v = point.v;
  debug_point.a = point.a;
  debug_point.relative_time = point.relative_time;
  return debug_point;
}

DebugTrajectoryPoint BuildDebugHistoryPoint(
    const WorldModelHistoryPoint& point) {
  DebugTrajectoryPoint debug_point;
  debug_point.x = point.x;
  debug_point.y = point.y;
  debug_point.theta = point.theta;
  debug_point.s = point.s;
  debug_point.v = point.v;
  debug_point.relative_time = point.timestamp;
  return debug_point;
}

DebugHistoryTrajectory BuildDebugHistoryTrajectory(
    const WorldModelHistoryTrajectory& trajectory) {
  DebugHistoryTrajectory debug_trajectory;
  debug_trajectory.valid = trajectory.valid;
  debug_trajectory.id = trajectory.id;
  debug_trajectory.points.reserve(trajectory.points.size());
  for (const auto& point : trajectory.points) {
    debug_trajectory.points.emplace_back(BuildDebugHistoryPoint(point));
  }
  return debug_trajectory;
}

double PredictionObstacleSpeed(const WorldModelObstacle& obstacle) {
  return std::hypot(obstacle.vx, obstacle.vy);
}

std::string PredictionClassificationReason(
    const WorldModelObstacle& obstacle, double static_speed_threshold_mps,
    double static_displacement_threshold_m) {
  if (obstacle.legacy_is_static) {
    return "static: legacy logic refreshes target state";
  }
  if (obstacle.history_is_static) {
    return "static: retained target state; last confirmation=" +
           obstacle.history_motion_state_source;
  }

  double max_displacement_m = 0.0;
  for (const auto& trajectory : obstacle.prediction_trajectories) {
    for (const auto& point : trajectory.points) {
      max_displacement_m =
          std::max(max_displacement_m,
                   std::hypot(point.x - obstacle.x, point.y - obstacle.y));
    }
  }
  const double speed = PredictionObstacleSpeed(obstacle);
  const double speed_threshold = std::max(0.0, static_speed_threshold_mps);
  const double displacement_threshold =
      std::max(0.0, static_displacement_threshold_m);
  if (speed <= speed_threshold &&
      max_displacement_m <= displacement_threshold) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(2) << "speed=" << speed
           << " threshold=" << speed_threshold
           << " max_prediction_displacement=" << max_displacement_m
           << " displacement_threshold=" << displacement_threshold;
    return stream.str();
  }
  if (obstacle.is_static) {
    return "is_static flag from prediction";
  }
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(2) << "speed=" << speed
         << " threshold=" << speed_threshold
         << " max_prediction_displacement=" << max_displacement_m
         << " displacement_threshold=" << displacement_threshold;
  return stream.str();
}

const WorldModelObstacle* FindProcessedPredictionObstacle(
    const WorldModel& world_model, uint32_t id) {
  for (const auto& obstacle : world_model.QueryProcessedPredictionObstacles()) {
    if (obstacle.id == id) {
      return &obstacle;
    }
  }
  return nullptr;
}

DebugObstacle BuildDebugPredictionObstacle(
    const WorldModelObstacle& obstacle, const WorldModel& world_model,
    const SafetyGuardianConfig& config, const EgoState& ego,
    bool defer_lead_message_source) {
  DebugObstacle debug_obstacle;
  debug_obstacle.id = obstacle.id;
  debug_obstacle.x = obstacle.x;
  debug_obstacle.y = obstacle.y;
  const WorldModelObstacle* processed =
      FindProcessedPredictionObstacle(world_model, obstacle.id);
  const WorldModelObstacle& kinematics =
      processed != nullptr ? *processed : obstacle;
  if (processed != nullptr) {
    ComputeForwardRequiredDecelMps2(
        *processed, ego, config.ego_geometry.ego_front_offset_m,
        &debug_obstacle.req_decel_mps2, &config.lon_brake.safety_dist_speed_kph,
        &config.lon_brake.safety_dist_m, config.lon_brake.decel_gain,
        config.lon_brake.response_time_sec,
        config.lon_brake.response_decel_credit_cap_mps2);
  }
  debug_obstacle.heading = kinematics.heading;
  debug_obstacle.vx = kinematics.vx;
  debug_obstacle.vy = kinematics.vy;
  debug_obstacle.native_vx = kinematics.native_vx;
  debug_obstacle.native_vy = kinematics.native_vy;
  debug_obstacle.kalman_vx = kinematics.kalman_vx;
  debug_obstacle.kalman_vy = kinematics.kalman_vy;
  debug_obstacle.fitted_heading = kinematics.fitted_heading;
  debug_obstacle.tangential_accel_mps2 = kinematics.speed_accel_filter.valid
      ? kinematics.speed_accel_filter.accel_mps2
      : std::numeric_limits<double>::quiet_NaN();
  debug_obstacle.history_yaw_rate_radps =
      kinematics.has_history_yaw_rate
          ? kinematics.history_yaw_rate_radps
          : std::numeric_limits<double>::quiet_NaN();
  debug_obstacle.history_yaw_rate_residual_rad =
      kinematics.has_history_yaw_rate
          ? kinematics.history_yaw_rate_residual_rad
          : std::numeric_limits<double>::quiet_NaN();
  debug_obstacle.frenet_fit = kinematics.frenet_fit;
  debug_obstacle.yaw_rate_fit = kinematics.yaw_rate_fit;
  debug_obstacle.has_fitted_direction = kinematics.has_fitted_direction;
  debug_obstacle.direction_source = kinematics.direction_source;
  debug_obstacle.history_timestamp_sec = kinematics.history_timestamp_sec;
  debug_obstacle.history_span_sec = kinematics.history_span_sec;
  debug_obstacle.history_motion_valid = kinematics.history_motion_valid;
  debug_obstacle.history_dimensions_stable =
      kinematics.history_dimensions_stable;
  debug_obstacle.history_speed_mps = kinematics.history_speed_mps;
  debug_obstacle.history_displacement_m = kinematics.history_displacement_m;
  debug_obstacle.history_fit_residual_m = kinematics.history_fit_residual_m;
  debug_obstacle.history_motion_state = kinematics.history_motion_state;
  debug_obstacle.history_motion_state_source =
      kinematics.history_motion_state_source;
  debug_obstacle.history_is_static = kinematics.history_is_static;
  debug_obstacle.legacy_is_static = kinematics.legacy_is_static;

  debug_obstacle.history_ego_frame.reserve(kinematics.history_ego_frame.size());
  for (const auto& point : kinematics.history_ego_frame) {
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_obstacle.history_ego_frame.emplace_back(debug_point);
  }
  debug_obstacle.has_acceleration = kinematics.has_acceleration;
  debug_obstacle.ax = kinematics.ax;
  debug_obstacle.ay = kinematics.ay;
  debug_obstacle.accel_x_rel = kinematics.accel_x_rel;
  debug_obstacle.accel_y_rel = kinematics.accel_y_rel;
  debug_obstacle.has_raw_kinematics = true;
  debug_obstacle.raw_vx = obstacle.vx;
  debug_obstacle.raw_vy = obstacle.vy;
  debug_obstacle.raw_has_acceleration = obstacle.has_acceleration;
  debug_obstacle.raw_ax = obstacle.ax;
  debug_obstacle.raw_ay = obstacle.ay;
  const auto& sl =
      processed != nullptr ? processed->sl_coordinate : obstacle.sl_coordinate;
  debug_obstacle.s = sl.SL_s;
  debug_obstacle.l = sl.SL_l;
  debug_obstacle.s_dot = sl.SL_s_dot;
  debug_obstacle.l_dot = sl.SL_l_dot;
  const auto& gap = kinematics.front_gap;
  debug_obstacle.front_gap.evaluated = gap.evaluated;
  debug_obstacle.front_gap.valid = gap.valid;
  debug_obstacle.front_gap.on_path = gap.on_path;
  if (gap.valid) {
    debug_obstacle.front_gap.near_x = gap.near_x;
    debug_obstacle.front_gap.near_y = gap.near_y;
    debug_obstacle.front_gap.near_s = gap.near_s;
    debug_obstacle.front_gap.ego_front_s = gap.ego_front_s;
    debug_obstacle.front_gap.gap_m = gap.gap_m;
  }
  debug_obstacle.length = obstacle.length;
  debug_obstacle.width = obstacle.width;
  debug_obstacle.type = static_cast<uint32_t>(obstacle.type);
  debug_obstacle.sub_type = static_cast<uint32_t>(obstacle.sub_type);
  debug_obstacle.tracking_times = obstacle.tracking_times;
  debug_obstacle.fusion_state = obstacle.fusion_state;
  debug_obstacle.message_source = obstacle.message_source;
  debug_obstacle.is_debug_obstacle = obstacle.is_debug_obstacle;
  debug_obstacle.is_virtual = obstacle.is_virtual;
  debug_obstacle.has_measurement_timestamp = kinematics.has_measurement_timestamp;
  debug_obstacle.measurement_timestamp_sec = kinematics.measurement_timestamp_sec;
  debug_obstacle.time_alignment_dt_sec = kinematics.time_alignment_dt_sec;
  debug_obstacle.is_in_ego_lane =
      processed != nullptr && processed->is_in_ego_lane;
  debug_obstacle.is_oncoming_vehicle =
      processed != nullptr && processed->is_oncoming_vehicle;

  const double static_speed_threshold_mps =
      config.prediction_obstacle_processing.static_speed_threshold_mps;
  const double static_displacement_threshold_m =
      config.prediction_obstacle_processing
          .static_prediction_displacement_threshold_m;
  if (processed != nullptr) {
    debug_obstacle.is_static = processed->is_static;
    debug_obstacle.used_by_freespace = processed->is_static;
    debug_obstacle.used_by_lateral_escape = true;
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(processed->collision_info);
    debug_obstacle.region = BuildDebugObstacleRegion(processed->region);
    if (processed->region.ego_body_area) {
      debug_obstacle.classification = "filtered_ego_body";
      debug_obstacle.classification_reason =
          "polygon overlaps tractor or trailer body; other region flags "
          "suppressed";
    } else {
      debug_obstacle.classification =
          processed->is_static ? "static" : "dynamic";
      debug_obstacle.classification_reason = PredictionClassificationReason(
          *processed, static_speed_threshold_mps,
          static_displacement_threshold_m);
    }
  } else {
    debug_obstacle.is_static = obstacle.is_static;
    const bool valid_length =
        std::isfinite(obstacle.length) && obstacle.length > 0.1;
    const bool valid_width =
        std::isfinite(obstacle.width) && obstacle.width > 0.1;
    const bool occ_consumed =
        IsPredictionOccConsumedFusionState(obstacle.fusion_state);
    const bool lead_message_source =
        defer_lead_message_source &&
        IsLeadVehicleMessageSource(obstacle.message_source);
    if (valid_length && valid_width && !occ_consumed && lead_message_source) {
      debug_obstacle.classification = "filtered_lead_message_source";
      debug_obstacle.classification_reason =
          "filtered by PredictionObstacleProcessTask: lead vehicle "
          "message_source (HNP_CONTROL)";
    } else if (valid_length && valid_width && !occ_consumed &&
               (obstacle.fusion_state == 2 || obstacle.fusion_state == 0) &&
               obstacle.is_debug_obstacle != 1) {
      debug_obstacle.classification = "filtered_radar_only";
      debug_obstacle.classification_reason =
          "filtered by PredictionObstacleProcessTask: radar-only or unset "
          "fusion";
    } else {
      debug_obstacle.classification = "invalid_geometry";
      debug_obstacle.classification_reason =
          valid_length && valid_width && occ_consumed
              ? "filtered by PredictionObstacleProcessTask: occ-consumed "
                "fusion_state"
              : "filtered by PredictionObstacleProcessTask: invalid "
                "dimensions";
    }
    debug_obstacle.collision_info =
        BuildDebugCollisionInfo(obstacle.collision_info);
    debug_obstacle.region = BuildDebugObstacleRegion(obstacle.region);
  }

  const auto& trajectories_source =
      processed != nullptr ? processed->prediction_trajectories
                           : obstacle.prediction_trajectories;
  debug_obstacle.prediction_trajectories.reserve(trajectories_source.size());
  for (const auto& trajectory : trajectories_source) {
    DebugObstacle::PredictionTrajectory debug_trajectory;
    debug_trajectory.maneuver_type = trajectory.maneuver_type;
    debug_trajectory.probability = trajectory.probability;
    debug_trajectory.points.reserve(trajectory.points.size());
    for (const auto& point : trajectory.points) {
      DebugObstacle::PredictionTrajectoryPoint debug_point;
      debug_point.x = point.x;
      debug_point.y = point.y;
      debug_point.theta = point.theta;
      debug_point.v = point.v;
      debug_point.relative_time = point.relative_time;
      debug_trajectory.points.emplace_back(debug_point);
    }
    if (!debug_trajectory.points.empty()) {
      debug_obstacle.prediction_trajectories.emplace_back(debug_trajectory);
    }
  }

  if (processed != nullptr) {
    debug_obstacle.collision_prediction_source = processed->collision_prediction_source;
    debug_obstacle.collision_prediction_reason = processed->collision_prediction_reason;
    for (const auto& trajectory : processed->collision_prediction_trajectories) {
      DebugObstacle::PredictionTrajectory converted;
      converted.maneuver_type = trajectory.maneuver_type;
      converted.probability = trajectory.probability;
      for (const auto& point : trajectory.points) {
        DebugObstacle::PredictionTrajectoryPoint item;
        item.x = point.x;
        item.y = point.y;
        item.theta = point.theta;
        item.v = point.v;
        item.relative_time = point.relative_time;
        converted.points.push_back(item);
      }
      debug_obstacle.collision_prediction_trajectories.push_back(std::move(converted));
    }
  }
  debug_obstacle.polygon_points.reserve(obstacle.polygon_points.size());
  for (const auto& point : obstacle.polygon_points) {
    if (!geometry::IsFinite(point.x) || !geometry::IsFinite(point.y)) {
      continue;
    }
    DebugPoint2D debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_obstacle.polygon_points.emplace_back(debug_point);
  }

  if (obstacle.length > 1.0e-3 && obstacle.width > 1.0e-3 &&
      geometry::IsFinite(obstacle.length) &&
      geometry::IsFinite(obstacle.width)) {
    geometry::Point2D obstacle_center;
    obstacle_center.x = obstacle.x;
    obstacle_center.y = obstacle.y;
    debug_obstacle.polygon = ToDebugPoints(geometry::BuildOrientedBox(
        obstacle_center, obstacle.heading, obstacle.length * 0.5,
        obstacle.width * 0.5));
  }
  return debug_obstacle;
}

DebugModelIssue BuildDebugModelIssue(const ModelIssue& issue) {
  DebugModelIssue debug_issue;
  debug_issue.code = issue.code;
  debug_issue.reason = issue.reason;
  debug_issue.target_id = issue.target_id;
  debug_issue.metric_name = issue.metric_name;
  debug_issue.metric_value = issue.metric_value;
  debug_issue.metric_unit = issue.metric_unit;
  debug_issue.duration_sec = issue.duration_sec;
  return debug_issue;
}

std::vector<DebugModelIssue> BuildDebugModelIssues(
    const std::vector<ModelIssue>& issues) {
  std::vector<DebugModelIssue> debug_issues;
  debug_issues.reserve(issues.size());
  for (const auto& issue : issues) {
    debug_issues.emplace_back(BuildDebugModelIssue(issue));
  }
  return debug_issues;
}

DebugWorldModelStats BuildDebugWorldModelStats(const Frame& frame) {
  DebugWorldModelStats stats;
  const auto& world_model = frame.world_model();
  const auto& primary_driver = frame.primary_driver_model();
  stats.valid = world_model.valid;
  stats.invalid_reason = world_model.invalid_reason;
  stats.planning_trajectory_point_count =
      primary_driver.planning.trajectory.size();
  stats.control_adjusted_planning_trajectory_point_count =
      primary_driver.control_adjusted_planning_trajectory.size();
  stats.prediction_obstacle_count = world_model.prediction_obstacles.size();
  stats.processed_prediction_obstacle_count =
      world_model.processed_prediction_obstacles.size();
  stats.static_prediction_obstacle_count = 0;
  stats.dynamic_prediction_obstacle_count = 0;
  for (const auto& obstacle : world_model.processed_prediction_obstacles) {
    if (obstacle.is_static) {
      ++stats.static_prediction_obstacle_count;
    } else {
      ++stats.dynamic_prediction_obstacle_count;
    }
  }
  stats.occ_polygon_count = world_model.occ_polygons.size();
  stats.processed_occ_polygon_count =
      world_model.processed_occ_polygons.size();
  stats.static_occ_polygon_count = 0;
  stats.dynamic_occ_polygon_count = 0;
  for (const auto& polygon : world_model.processed_occ_polygons) {
    if (polygon.is_static) {
      ++stats.static_occ_polygon_count;
    } else {
      ++stats.dynamic_occ_polygon_count;
    }
  }

  const auto& freespace = world_model.freespace;
  stats.freespace_valid = freespace.valid;
  stats.freespace_invalid_reason = freespace.invalid_reason;
  stats.freespace_sample_count = freespace.samples.size();
  stats.freespace_static_obstacle_count = freespace.static_obstacle_count;
  stats.freespace_center_corridor_blocked =
      freespace.center_corridor_blocked;
  stats.freespace_nearest_center_blocked_s =
      freespace.nearest_center_blocked_s;

  const auto& lateral_escape = frame.safety_codriver_model().lateral_escape_debug;
  stats.lateral_escape_obstacle_polygon_count =
      lateral_escape.obstacle_polygon_count;
  stats.lateral_escape_filtered_obstacle_polygon_count =
      lateral_escape.filtered_obstacle_polygon_count;
  stats.issues = BuildDebugModelIssues(world_model.issues);
  return stats;
}

DebugFreeSpace BuildDebugFreeSpace(const Frame& frame) {
  const auto& source = frame.world_model().freespace;
  DebugFreeSpace debug;
  debug.valid = source.valid;
  debug.invalid_reason = source.invalid_reason;
  debug.used_default_road_boundary = source.used_default_road_boundary;
  debug.sample_step_m = source.sample_step_m;
  debug.max_s_m = source.max_s_m;
  debug.static_obstacle_count = source.static_obstacle_count;
  debug.center_corridor_blocked = source.center_corridor_blocked;
  debug.nearest_center_blocked_s = source.nearest_center_blocked_s;
  debug.samples.reserve(source.samples.size());
  for (const auto& source_sample : source.samples) {
    DebugFreeSpaceSample sample;
    sample.valid = source_sample.valid;
    sample.invalid_reason = source_sample.invalid_reason;
    sample.s = source_sample.s;
    sample.x = source_sample.x;
    sample.y = source_sample.y;
    sample.theta = source_sample.theta;
    sample.has_road_boundary = source_sample.has_road_boundary;
    sample.road_right_l = source_sample.road_right_l;
    sample.road_left_l = source_sample.road_left_l;
    sample.center_blocked = source_sample.center_blocked;
    sample.center_clearance_m = source_sample.center_clearance_m;
    sample.widest_interval_width_m = source_sample.widest_interval_width_m;
    sample.widest_interval.l_min = source_sample.widest_interval.l_min;
    sample.widest_interval.l_max = source_sample.widest_interval.l_max;
    sample.free_intervals.reserve(source_sample.free_intervals.size());
    for (const auto& source_interval : source_sample.free_intervals) {
      DebugFreeSpaceLateralInterval interval;
      interval.l_min = source_interval.l_min;
      interval.l_max = source_interval.l_max;
      sample.free_intervals.emplace_back(interval);
    }
    sample.blocked_intervals.reserve(source_sample.blocked_intervals.size());
    for (const auto& source_interval : source_sample.blocked_intervals) {
      DebugFreeSpaceBlockedInterval interval;
      interval.l_min = source_interval.l_min;
      interval.l_max = source_interval.l_max;
      interval.source_type = source_interval.source_type;
      interval.source_id = source_interval.source_id;
      sample.blocked_intervals.emplace_back(interval);
    }
    debug.samples.emplace_back(std::move(sample));
  }
  return debug;
}

void FillSceneContextDebug(const Frame& frame,
                           SafetyGuardianDebugFrame* debug_frame) {
  if (debug_frame == nullptr) {
    return;
  }
  const auto& src = frame.world_model().scene_context;
  auto* ctx = &debug_frame->scene_context;
  ctx->valid = src.valid;

  auto fill_mark = [](const SceneMarkInfo& m, DebugSceneMark* d) {
    d->state = SceneStateToString(m.state);
    d->distance_m = m.distance_m;
    d->distance_valid = m.distance_valid;
    d->data_time_sec = m.data_time_sec;
    d->age_sec = m.age_sec;
    d->source = SceneSourceToString(m.source);
  };
  fill_mark(src.toll_station, &ctx->toll_station);
  fill_mark(src.intersection, &ctx->intersection);
  fill_mark(src.ramp, &ctx->ramp);
  fill_mark(src.tunnel, &ctx->tunnel);

  ctx->primary_scene = SceneTypeToString(src.primary_scene);
  ctx->primary_state = SceneStateToString(src.primary_state);
  ctx->primary_distance_m = src.primary_distance_m;
  ctx->primary_distance_valid = src.primary_distance_valid;
  ctx->primary_source = SceneSourceToString(src.primary_source);
  ctx->data_time_sec = src.data_time_sec;
  ctx->age_sec = src.age_sec;
}

}  // namespace

SafetyGuardianDebugFrame BuildSafetyGuardianDebugFrame(
    uint64_t frame_index, const Frame& processing_frame,
    const SafetyGuardianConfig& config, const GuardianOutput& output) {
  SafetyGuardianDebugFrame frame;
  frame.frame_index = frame_index;
  frame.timestamp_sec = processing_frame.timestamp_sec();
  frame.process_time_ms = processing_frame.process_time_ms();

  const auto& world_model = processing_frame.world_model();
  frame.world_model = BuildDebugWorldModelStats(processing_frame);
  frame.freespace = BuildDebugFreeSpace(processing_frame);
  const auto& ego_model = processing_frame.ego_model();
  frame.ego_model.issues = BuildDebugModelIssues(ego_model.issues);
  const auto& primary_driver = processing_frame.primary_driver_model();
  frame.primary_driver_model.issues =
      BuildDebugModelIssues(primary_driver.issues);
  const auto& summary = primary_driver.planning.trajectory_summary;
  auto* debug_summary =
      &frame.primary_driver_model.planning_trajectory;
  debug_summary->checked = summary.checked;
  debug_summary->valid = summary.valid;
  debug_summary->point_count = summary.point_count;
  debug_summary->horizon_time_sec = summary.horizon_time_sec;
  debug_summary->horizon_distance_m = summary.horizon_distance_m;
  debug_summary->max_time_gap_sec = summary.max_time_gap_sec;
  debug_summary->max_distance_gap_m = summary.max_distance_gap_m;
  debug_summary->max_speed_mps = summary.max_speed_mps;
  debug_summary->min_speed_mps = summary.min_speed_mps;
  debug_summary->max_abs_accel_mps2 = summary.max_abs_accel_mps2;
  debug_summary->max_abs_kappa = summary.max_abs_kappa;
  debug_summary->reason = summary.reason;
  const auto& ego_state = ego_model.State();
  frame.ego.valid = ego_model.HasState();
  frame.ego.x = ego_state.loc_x;
  frame.ego.y = ego_state.loc_y;
  frame.ego.heading = ego_state.loc_heading;
  frame.ego.speed_mps = ego_model.SpeedMpsOr(ego_state.speed_mps);
  frame.ego.acceleration_mps2 =
      ego_model.HasState() ? ego_state.acceleration_mps2 : Nan();
  frame.ego.lateral_acceleration_mps2 =
      ego_model.HasState() ? ego_state.lateral_acceleration_mps2 : Nan();
  frame.ego.yaw_rate_radps =
      ego_model.HasState() ? ego_state.yaw_rate : Nan();
  frame.ego.yaw_rate_sanitize_valid = ego_model.yaw_rate_sanitize_valid;
  frame.ego.yaw_rate_sanitize_clamped = ego_model.yaw_rate_sanitize_clamped;
  frame.ego.yaw_rate_sanitize_raw_radps =
      ego_model.yaw_rate_sanitize_raw_radps;
  frame.ego.yaw_rate_sanitize_ema_radps =
      ego_model.yaw_rate_sanitize_ema_radps;
  frame.ego.yaw_rate_sanitize_result_radps =
      ego_model.yaw_rate_sanitize_result_radps;
  frame.ego.yaw_rate_rollout_mode_effective =
      ego_model.yaw_rate_rollout_mode_effective;
  frame.ego.yaw_rate_kappa_blend_source = ego_model.yaw_rate_kappa_blend_source;
  frame.ego.yaw_rate_curve_u = ego_model.yaw_rate_curve_u;
  frame.ego.yaw_rate_kappa_blend_hold_sec_effective =
      ego_model.yaw_rate_kappa_blend_hold_sec_effective;
  frame.ego.yaw_rate_blend_time_sec_effective =
      ego_model.yaw_rate_blend_time_sec_effective;
  frame.ego.yaw_rate_kappa_blend_max_weight_effective =
      ego_model.yaw_rate_kappa_blend_max_weight_effective;
  const auto& input = processing_frame.input_snapshot();
  const auto& localization = input.localization_snapshot;
  if (localization.has_global_state()) {
    frame.ego.has_global_state = true;
    frame.ego.global_state = static_cast<int32_t>(localization.global_state());
    frame.ego.global_state_name =
        GlobalLocalizeStateToString(frame.ego.global_state);
  }
  if (input.chassis_snapshot.has_vehicle_body_info()) {
    const auto& body = input.chassis_snapshot.vehicle_body_info();
    if (body.has_hnp_work_status()) {
      frame.ego.has_hnp_work_status = true;
      frame.ego.hnp_work_status = body.hnp_work_status();
      frame.ego.hnp_status_name =
          HnpWorkStatusToString(frame.ego.hnp_work_status);
    }
    if (body.has_ipts_function_mode_req()) {
      frame.ego.has_ipts_function_mode_req = true;
      frame.ego.ipts_function_mode_req =
          static_cast<int32_t>(body.ipts_function_mode_req());
      frame.ego.ipts_function_mode_req_name =
          ChassisIptsFuncModeReqToString(frame.ego.ipts_function_mode_req);
    }
    if (body.has_emergency_light_signal()) {
      frame.ego.has_emergency_light_signal = true;
      frame.ego.emergency_light_signal = body.emergency_light_signal();
    }
    if (body.has_left_turn_signal()) {
      frame.ego.has_left_turn_signal = true;
      frame.ego.left_turn_signal = body.left_turn_signal();
    }
    if (body.has_right_turn_signal()) {
      frame.ego.has_right_turn_signal = true;
      frame.ego.right_turn_signal = body.right_turn_signal();
    }
  }
  if (input.lead_vehicles.received) {
    for (const auto& lead : input.lead_vehicles_snapshot.lead_vehicles()) {
      if (!lead.has_vehicle_body_info() ||
          !lead.vehicle_body_info().has_leader_veh_safe_stop_req()) {
        continue;
      }
      frame.ego.has_leader_veh_safe_stop_req = true;
      if (lead.vehicle_body_info().leader_veh_safe_stop_req()) {
        frame.ego.leader_veh_safe_stop_req = true;
        break;
      }
    }
  }
  geometry::Point2D ego_center;
  ego_center.x = frame.ego.x;
  ego_center.y = frame.ego.y;
  frame.ego.polygon = ToDebugPoints(
      geometry::BuildVehicleBoxFromReference(
          ego_center, frame.ego.heading,
          config.ego_geometry.ego_front_offset_m,
          config.ego_geometry.ego_rear_offset_m,
          config.ego_geometry.ego_half_width_m));
  if (config.ego_geometry.enable_side_mirrors) {
    const auto mirrors = geometry::BuildMirrorPolygon(
        ego_center, frame.ego.heading,
        config.ego_geometry.ego_front_offset_m,
        config.ego_geometry.ego_half_width_m,
        config.ego_geometry.mirror_protrusion_m,
        config.ego_geometry.mirror_length_m,
        config.ego_geometry.mirror_rear_of_front_m);
    frame.ego.mirror_polygon.reserve(mirrors.size());
    for (const auto& mirror : mirrors) {
      frame.ego.mirror_polygon.emplace_back(ToDebugPoints(mirror));
    }
  }

  const auto& trailer_config =
      EffectiveTrailerConfig(ego_model, config.ego_geometry.trailer);
  const bool trailer_present =
      trailer_config.enabled && ego_model.HasChassis() &&
      ego_model.Chassis().trailer_jointed &&
      (ego_model.HasTrailerArticulation() || ego_model.HasTrailerHeading());
  if (frame.ego.valid && trailer_present) {
    const double tractor_cos = std::cos(frame.ego.heading);
    const double tractor_sin = std::sin(frame.ego.heading);
    frame.ego.hitch_point.x =
        frame.ego.x - trailer_config.tractor_rear_axle_to_hitch_m * tractor_cos;
    frame.ego.hitch_point.y =
        frame.ego.y - trailer_config.tractor_rear_axle_to_hitch_m * tractor_sin;
    frame.ego.hitch_point_valid = true;
    if (ego_model.HasTrailerArticulation()) {
      frame.ego.trailer_heading = geometry::NormalizeAngle(
          frame.ego.heading + ego_model.TrailerArticulationRad());
    } else {
      frame.ego.trailer_heading = ego_model.TrailerHeading();
    }
    const double trailer_axle_x =
        frame.ego.hitch_point.x - trailer_config.hitch_to_trailer_axle_m *
            std::cos(frame.ego.trailer_heading);
    const double trailer_axle_y =
        frame.ego.hitch_point.y - trailer_config.hitch_to_trailer_axle_m *
            std::sin(frame.ego.trailer_heading);
    frame.ego.trailer_polygon = ToDebugPoints(
        geometry::BuildVehicleBoxFromReference(
            {trailer_axle_x, trailer_axle_y}, frame.ego.trailer_heading,
            trailer_config.trailer_front_offset_m,
            trailer_config.trailer_rear_offset_m,
            trailer_config.trailer_half_width_m));
    frame.ego.trailer_valid = frame.ego.trailer_polygon.size() == 4U;
  }

  frame.planning_trajectory.reserve(primary_driver.planning.trajectory.size());
  for (const auto& point : primary_driver.planning.trajectory) {
    frame.planning_trajectory.emplace_back(BuildDebugTrajectoryPoint(point));
  }

  frame.control_adjusted_planning_trajectory.reserve(
      primary_driver.control_adjusted_planning_trajectory.size());
  for (const auto& point : primary_driver.control_adjusted_planning_trajectory) {
    frame.control_adjusted_planning_trajectory.emplace_back(
        BuildDebugTrajectoryPoint(point));
  }

  const auto& yaw_rate_path = ego_model.yaw_rate_predicted_trajectory;
  frame.yaw_rate_predicted_trajectory.valid =
      yaw_rate_path.HasTimeTrajectory();
  switch (ego_model.yaw_rate_prediction_input) {
    case YawRatePredictionInput::STEERING_ANGLE:
      frame.yaw_rate_predicted_trajectory.source =
          "VEHICLE_MOTION_STEERING_ANGLE";
      break;
    case YawRatePredictionInput::ZERO_YAW_RATE:
      frame.yaw_rate_predicted_trajectory.source =
          "VEHICLE_MOTION_ZERO_YAW_RATE";
      break;
    case YawRatePredictionInput::FILTERED_YAW_RATE:
    default:
      frame.yaw_rate_predicted_trajectory.source =
          "VEHICLE_MOTION_YAW_RATE";
      break;
  }
  frame.yaw_rate_predicted_trajectory.coordinate_frame = "EGO_VEHICLE";
  frame.yaw_rate_predicted_trajectory.sample_dt_sec =
      yaw_rate_path.sample_dt_sec;
  frame.yaw_rate_predicted_trajectory.horizon_sec = yaw_rate_path.horizon_sec;
  frame.yaw_rate_predicted_trajectory.points.reserve(
      yaw_rate_path.trajectory_samples.size());
  for (const auto& sample : yaw_rate_path.trajectory_samples) {
    DebugTrajectoryPoint point;
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
    point.s = sample.path_s;
    point.v = sample.v;
    point.a = sample.a;
    point.relative_time = sample.relative_time;
    point.tractor_polygon = ToDebugPoints(sample.tractor_polygon);
    point.trailer_valid = sample.trailer_valid;
    point.trailer_polygon = ToDebugPoints(sample.trailer_polygon);
    frame.yaw_rate_predicted_trajectory.points.emplace_back(point);
  }

  const auto& yaw_rate_const_path =
      ego_model.yaw_rate_const_predicted_trajectory;
  frame.yaw_rate_const_predicted_trajectory.valid =
      yaw_rate_const_path.HasTimeTrajectory();
  frame.yaw_rate_const_predicted_trajectory.source =
      "VEHICLE_MOTION_YAW_RATE_CONST";
  frame.yaw_rate_const_predicted_trajectory.coordinate_frame = "EGO_VEHICLE";
  frame.yaw_rate_const_predicted_trajectory.sample_dt_sec =
      yaw_rate_const_path.sample_dt_sec;
  frame.yaw_rate_const_predicted_trajectory.horizon_sec =
      yaw_rate_const_path.horizon_sec;
  frame.yaw_rate_const_predicted_trajectory.points.reserve(
      yaw_rate_const_path.trajectory_samples.size());
  for (const auto& sample : yaw_rate_const_path.trajectory_samples) {
    DebugTrajectoryPoint point;
    point.x = sample.x;
    point.y = sample.y;
    point.theta = sample.theta;
    point.s = sample.path_s;
    point.v = sample.v;
    point.a = sample.a;
    point.relative_time = sample.relative_time;
    point.tractor_polygon = ToDebugPoints(sample.tractor_polygon);
    point.trailer_valid = sample.trailer_valid;
    point.trailer_polygon = ToDebugPoints(sample.trailer_polygon);
    frame.yaw_rate_const_predicted_trajectory.points.emplace_back(point);
  }

  const auto& centerline = ego_model.ego_lane_centerline_trajectory;
  frame.ego_lane_centerline_trajectory.valid =
      ego_model.ego_lane_centerline_trajectory_valid;
  frame.ego_lane_centerline_trajectory.source =
      "EM_LANES_CURRENT_EGO_LANE";
  frame.ego_lane_centerline_trajectory.coordinate_frame = "EGO_VEHICLE";
  frame.ego_lane_centerline_trajectory.has_lane_id = ego_model.has_ego_lane_id;
  frame.ego_lane_centerline_trajectory.lane_id = ego_model.ego_lane_id;
  frame.ego_lane_centerline_trajectory.sample_dt_sec =
      yaw_rate_path.sample_dt_sec;
  frame.ego_lane_centerline_trajectory.horizon_sec =
      yaw_rate_path.horizon_sec;
  for (const auto& point : centerline) {
    if (std::isfinite(point.relative_time)) {
      frame.ego_lane_centerline_trajectory.horizon_sec =
          std::max(frame.ego_lane_centerline_trajectory.horizon_sec,
                   point.relative_time);
    }
  }
  frame.ego_lane_centerline_trajectory.points.reserve(centerline.size());
  for (const auto& point : centerline) {
    frame.ego_lane_centerline_trajectory.points.emplace_back(
        BuildDebugTrajectoryPoint(point));
  }

  const auto& predicted_path = ego_model.PredictedTrajectory();
  frame.ego_predicted_trajectory.source =
      EgoPredictedTrajectorySourceToString(predicted_path.source);
  frame.ego_predicted_trajectory.path_valid = predicted_path.path_valid;
  frame.ego_predicted_trajectory.path_points.reserve(
      predicted_path.path_points.size());
  for (const auto& point : predicted_path.path_points) {
    DebugEgoPredictedPathPoint debug_point;
    debug_point.x = point.x;
    debug_point.y = point.y;
    debug_point.theta = point.theta;
    debug_point.kappa = point.kappa;
    debug_point.s = point.s;
    debug_point.theta_sub_valid = point.theta_sub_valid;
    debug_point.theta_sub = point.theta_sub;
    frame.ego_predicted_trajectory.path_points.emplace_back(debug_point);
  }
  frame.ego_predicted_trajectory.trajectory_valid =
      predicted_path.trajectory_valid;
  frame.ego_predicted_trajectory.sample_dt_sec = predicted_path.sample_dt_sec;
  frame.ego_predicted_trajectory.horizon_sec = predicted_path.horizon_sec;
  frame.ego_predicted_trajectory.coarse_window_sec =
      predicted_path.coarse_window_sec;
  frame.ego_predicted_trajectory.trajectory_samples.reserve(predicted_path.trajectory_samples.size());
  for (const auto& sample : predicted_path.trajectory_samples) {
    DebugEgoPredictedTrajectorySample debug_sample;
    debug_sample.relative_time = sample.relative_time;
    debug_sample.path_s = sample.path_s;
    debug_sample.x = sample.x;
    debug_sample.y = sample.y;
    debug_sample.theta = sample.theta;
    debug_sample.kappa = sample.kappa;
    debug_sample.v = sample.v;
    debug_sample.a = sample.a;
    debug_sample.tractor_polygon = ToDebugPoints(sample.tractor_polygon);
    debug_sample.mirror_polygon.reserve(sample.mirror_polygon.size());
    for (const auto& mirror : sample.mirror_polygon) {
      debug_sample.mirror_polygon.emplace_back(ToDebugPoints(mirror));
    }
    debug_sample.trailer_valid = sample.trailer_valid;
    debug_sample.trailer_polygon = ToDebugPoints(sample.trailer_polygon);
    debug_sample.coarse_envelope_valid = sample.coarse_envelope_valid;
    debug_sample.coarse_window_t_begin = sample.coarse_window_t_begin;
    debug_sample.coarse_window_t_end = sample.coarse_window_t_end;
    debug_sample.tractor_coarse_envelope =
        ToDebugPoints(sample.tractor_coarse_envelope);
    debug_sample.trailer_coarse_envelope =
        ToDebugPoints(sample.trailer_coarse_envelope);
    frame.ego_predicted_trajectory.trajectory_samples.emplace_back(
        std::move(debug_sample));
  }

  frame.ego_history_path =
      BuildDebugHistoryTrajectory(world_model.QueryEgoHistoryPath());
  frame.lead_history_path =
      BuildDebugHistoryTrajectory(world_model.QueryLeadHistoryPath());

  AppendLaneLines(processing_frame.input_snapshot(), world_model,
                  processing_frame.reference_line_snapshot(),
                  processing_frame.timestamp_sec(),
                  config.world_model.topic_timeout_sec, &frame);
  AppendPlatoonObjects(processing_frame.input_snapshot(), world_model,
                       processing_frame.lead_vehicles_snapshot(),
                       processing_frame.timestamp_sec(), &frame);

  const bool defer_lead_message_source =
      IsHnpControl(processing_frame.input_snapshot());
  frame.prediction_obstacles.reserve(world_model.prediction_obstacles.size());
  for (const auto& obstacle : world_model.prediction_obstacles) {
    frame.prediction_obstacles.emplace_back(BuildDebugPredictionObstacle(
        obstacle, world_model, config, ego_model.State(),
        defer_lead_message_source));
  }

  frame.occ_polygons.reserve(world_model.occ_polygons.size());
  for (std::size_t index = 0; index < world_model.occ_polygons.size();
       ++index) {
    DebugOccPolygon debug_polygon =
        BuildDebugOccPolygon(world_model.occ_polygons[index]);
    for (const auto& processed : world_model.processed_occ_polygons) {
      if (processed.has_occ_source_index &&
          static_cast<std::size_t>(processed.occ_source_index) == index) {
        debug_polygon.collision_info =
            BuildDebugCollisionInfo(processed.collision_info);
        break;
      }
    }
    frame.occ_polygons.emplace_back(std::move(debug_polygon));
  }

  frame.processed_occ_polygons.reserve(
      world_model.processed_occ_polygons.size());
  for (const auto& polygon : world_model.processed_occ_polygons) {
    frame.processed_occ_polygons.emplace_back(BuildDebugOccPolygon(polygon));
  }

  const auto& ego_region_map = world_model.QueryEgoRegionMap();
  frame.ego_region_map.valid = ego_region_map.valid;
  frame.ego_region_map.invalid_reason = ego_region_map.invalid_reason;
  frame.ego_region_map.has_trailer = ego_region_map.has_trailer;
  frame.ego_region_map.articulation_angle_rad =
      ego_region_map.articulation_angle_rad;
  frame.ego_region_map.articulation_angle_valid =
      ego_region_map.articulation_angle_valid;
  auto AppendRegionPolygon = [&](const char* name,
                                 const geometry::Polygon2D& polygon) {
    if (polygon.empty()) {
      return;
    }
    DebugNamedPolygon debug_polygon;
    debug_polygon.name = name;
    debug_polygon.points = ToDebugPoints(polygon);
    frame.ego_region_map.polygons.emplace_back(std::move(debug_polygon));
  };
  AppendRegionPolygon("tractor_polygon", ego_region_map.tractor_polygon);
  // Display-only: not part of region-map classification / collision geometry.
  for (const auto& mirror : frame.ego.mirror_polygon) {
    geometry::Polygon2D poly;
    poly.reserve(mirror.size());
    for (const auto& point : mirror) {
      poly.push_back({point.x, point.y});
    }
    AppendRegionPolygon("mirror_polygon", poly);
  }
  AppendRegionPolygon("trailer_polygon", ego_region_map.trailer_polygon);
  AppendRegionPolygon("front_blind_area", ego_region_map.front_blind_area);
  AppendRegionPolygon("front_driving_area", ego_region_map.front_driving_area);
  AppendRegionPolygon("ego_rear_area", ego_region_map.ego_rear_area);
  for (const auto& part : ego_region_map.ego_left_area) {
    AppendRegionPolygon("ego_left_area", part);
  }
  for (const auto& part : ego_region_map.ego_right_area) {
    AppendRegionPolygon("ego_right_area", part);
  }
  for (const auto& part : ego_region_map.ego_left_high_risk_area) {
    AppendRegionPolygon("ego_left_high_risk_area", part);
  }
  for (const auto& part : ego_region_map.ego_right_high_risk_area) {
    AppendRegionPolygon("ego_right_high_risk_area", part);
  }
  for (const auto& part : ego_region_map.left_crossing_area) {
    AppendRegionPolygon("left_crossing_area", part);
  }
  for (const auto& part : ego_region_map.right_crossing_area) {
    AppendRegionPolygon("right_crossing_area", part);
  }

  frame.occ_collision = processing_frame.occ_collision_debug();
  frame.occ_collision.raw_occ_polygon_count =
      processing_frame.world_model().occ_polygons.size();
  frame.planner_sway = processing_frame.planner_sway_debug();
  frame.road_departure = processing_frame.road_departure_debug();
  frame.dynamics_monitor = processing_frame.dynamics_monitor_debug();
  frame.trajectory_sanity = processing_frame.trajectory_sanity_debug();
  {
    const auto& lane_cfg = config.lane_deviation;
    const auto& rear_cfg = config.classified_risk.rear_fast_approaching;
    const char* source = "none";
    const lane_intent::LaneChangeSide side = lane_intent::ResolveDeviationSide(
        processing_frame, config.ego_geometry.ego_half_width_m,
        lane_cfg.path_lateral_eps_m, lane_cfg.path_sample_s_min_m,
        lane_cfg.path_sample_s_max_m, rear_cfg.deviation_source_mask, &source);
    frame.lane_deviation.valid = true;
    frame.lane_deviation.side =
        side == lane_intent::LaneChangeSide::kLeft
            ? "left"
            : (side == lane_intent::LaneChangeSide::kRight ? "right" : "none");
    frame.lane_deviation.source = source != nullptr ? source : "none";
    frame.lane_deviation.source_mask = rear_cfg.deviation_source_mask;
    const auto& chassis = processing_frame.input_snapshot().chassis_snapshot;
    if (chassis.has_vehicle_body_info()) {
      const auto& body = chassis.vehicle_body_info();
      frame.lane_deviation.chassis_left_turn = body.left_turn_signal();
      frame.lane_deviation.chassis_right_turn = body.right_turn_signal();
    }
    frame.lane_deviation.planning_turn_signal =
        processing_frame.primary_driver_model().Planning().turn_signal;
    frame.lane_deviation.intent_active =
        lane_intent::ResolveLaneChangeIntentActive(
            processing_frame, lane_cfg.path_lateral_eps_m,
            lane_cfg.path_sample_s_min_m, lane_cfg.path_sample_s_max_m);
  }
  frame.prediction_obstacle_collision =
      processing_frame.prediction_obstacle_collision_debug();
  frame.planning_path_collision =
      processing_frame.safety_codriver_model().planning_path_collision;

  frame.risk_evidences.reserve(
      processing_frame.safety_codriver_model().risk_ledger.evidences().size());
  for (const auto& evidence : processing_frame.safety_codriver_model().risk_ledger.evidences()) {
    frame.risk_evidences.emplace_back(BuildDebugRiskEvidence(evidence));
  }
  frame.collision_events =
      processing_frame.collision_event_debug().events;
  AppendRiskTriggers(processing_frame, &frame);

  frame.risk_severity = output.risk_severity;
  frame.risk_source = output.risk_source;
  frame.reason = output.reason;
  frame.primary_risk_evidence_id = output.primary_risk_evidence_id;
  frame.controlling_evidence_id = output.controlling_evidence_id;
  frame.selected_trajectory_id = output.selected_trajectory_id;
  frame.action.emergency_brake = output.emergency_brake_required;
  frame.action.emergency_steering = output.emergency_steering_required;
  frame.action.decelerate_isvalid = output.decelerate_isvalid;
  frame.action.steering_isvalid = output.steering_isvalid;
  frame.action.decelerate = output.decelerate;
  frame.action.steering = output.steering;
  frame.action.steering_rate = output.steering_rate;
  frame.selected_trajectory =
      processing_frame.safety_codriver_model().action_workspace.selected_trajectory();
  frame.trajectory_tracking_control =
      processing_frame.safety_codriver_model().trajectory_tracking_control;
  frame.safety_codriver = BuildDebugSafetyCoDriver(
      processing_frame.safety_codriver_model(), processing_frame.timestamp_sec(),
      output);
  FillDebugStatus(processing_frame, config, &frame);
  FillLateralEscapeDebug(processing_frame, &frame);
  frame.search_space = processing_frame.safety_codriver_model()
                           .action_workspace.search_space();
  frame.lateral_free_l = frame.search_space.lateral_free_l;
  FillSceneContextDebug(processing_frame, &frame);
  frame.task_trace = processing_frame.task_trace_debug();
  const auto& limits = ego_model.CapabilityLimitsOr(
      processing_frame.ego_model().capability_limits);
  auto& capability_debug = frame.capability_limits_decision;
  capability_debug.valid = limits.valid;
  const auto& selected =
      processing_frame.safety_codriver_model().action_workspace.selected_trajectory();
  const bool action_requested = selected.valid &&
      selected.type != ResponseTrajectoryType::WARNING;
  const bool lateral_requested =
      selected.type == ResponseTrajectoryType::LATERAL_LEFT ||
      selected.type == ResponseTrajectoryType::LATERAL_RIGHT;
  const auto& tracking = processing_frame.safety_codriver_model().trajectory_tracking_control;
  capability_debug.decelerate_requested = action_requested;
  capability_debug.steering_requested =
      lateral_requested && tracking.tracking_valid;
  capability_debug.requested_decelerate = action_requested
      ? -selected.deceleration_mps2
      : 0.0;
  if (lateral_requested && !tracking.tracking_valid) {
    const auto& limits = processing_frame.ego_model().CapabilityLimits();
    capability_debug.requested_decelerate =
        limits.valid ? SignedMaxBrakeDecelMps2(limits) : -5.0;
  }
  capability_debug.final_decelerate = output.decelerate;
  capability_debug.min_allowed_decelerate = limits.min_allowed_decelerate_mps2;
  capability_debug.max_allowed_decelerate = limits.max_allowed_decelerate_mps2;
  capability_debug.decelerate_clamped = output.decelerate_isvalid &&
      std::fabs(capability_debug.requested_decelerate - output.decelerate) >
          1.0e-6;
  capability_debug.requested_steering =
      capability_debug.steering_requested
          ? tracking.limited_steering_deg
          : 0.0;
  capability_debug.final_steering = output.steering;
  capability_debug.max_abs_steering = limits.max_abs_steering_deg;
  capability_debug.steering_clamped = output.steering_isvalid &&
      std::fabs(capability_debug.requested_steering - output.steering) >
          1.0e-6;
  capability_debug.requested_steering_rate =
      capability_debug.steering_requested
          ? tracking.steering_rate_degps
          : 0.0;
  capability_debug.final_steering_rate = output.steering_rate;
  capability_debug.max_abs_steering_rate = limits.max_abs_steering_rate_degps;
  capability_debug.steering_rate_clamped = output.steering_isvalid &&
      std::fabs(capability_debug.requested_steering_rate -
                output.steering_rate) > 1.0e-6;
  FillTrailerProbeDebug(processing_frame, config, frame.ego.trailer_valid,
                        &frame.trailer_probe);
  return frame;
}

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace debug_frame_builder_test_hooks {

std::string ScenarioTypeForTest(uint32_t value) {
  return ScenarioTypeToString(value);
}
std::string StageTypeForTest(uint32_t value) {
  return StageTypeToString(value);
}
std::string TrajectoryTypeForTest(uint32_t value) {
  return TrajectoryTypeToString(value);
}
std::string IptsFunctionModeForTest(uint32_t value) {
  return IptsFunctionModeToString(value);
}
std::string GlobalLocalizeStateForTest(int value) {
  return GlobalLocalizeStateToString(value);
}
std::string HnpWorkStatusForTest(int value) {
  return HnpWorkStatusToString(value);
}
std::string ChassisIptsFuncModeReqForTest(int value) {
  return ChassisIptsFuncModeReqToString(value);
}
std::string PlatooningModeForTest(uint32_t value) {
  return PlatooningModeToString(value);
}
std::string RiskTypeForTest(RiskType type) { return RiskTypeName(type); }
std::string RiskSeverityForTest(RiskSeverity severity) {
  return RiskSeverityName(severity);
}
std::string RoadBoundaryPointTypeForTest(int type) {
  return RoadBoundaryPointTypeToString(type);
}
std::string GuardianStateForTest(GuardianState state) {
  return DebugGuardianStateName(state);
}

}  // namespace debug_frame_builder_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
