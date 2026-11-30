/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/builders/world_model_task.h"

#include "common/ego/trailer_signal_resolver.h"
#include "common/geometry/geometry2d.h"
#include "common/input/hnp_status.h"
#include "common/math/math_utils.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/types/ego_state.h"
#include "common/util/coordinate.h"
#include "common/world/lane_topology_calculator.h"
#include "common/world/prediction_obstacle_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace deepway {
namespace safety_guardian {
namespace {

bool IsFresh(const TopicState& topic_state, double now_sec,
             double timeout_sec) {
  return topic_state.received &&
         now_sec - topic_state.last_receive_time_sec <= timeout_sec;
}

void AppendOccPolygonsFromPrediction(
    const pnc::PredictionObstacles& predictions, bool is_virtual,
    bool defer_lead_message_source, const EgoState& source,
    const EgoState& current, double observation_time, double geometry_time,
    bool advance_time, WorldModel* world_model) {
  if (world_model == nullptr) {
    return;
  }
  for (const auto& prediction : predictions.prediction_obstacle()) {
    const auto& obstacle = prediction.perception_obstacle();
    // fusion_state 8 (OCC only) or 10 (OCC|radar) -> OCC polygons.
    // Lead-vehicle message_source (1/2) is deferred to platoon (not OCC) only
    // while HNP_CONTROL.
    if (!obstacle.has_fusion_state() ||
        !IsPredictionOccConsumedFusionState(obstacle.fusion_state())) {
      continue;
    }
    if (defer_lead_message_source && obstacle.has_message_source() &&
        IsLeadVehicleMessageSource(obstacle.message_source())) {
      continue;
    }
    WorldModelOccPolygon world_polygon;
    world_polygon.has_id = obstacle.has_id();
    if (world_polygon.has_id) {
      world_polygon.id = obstacle.id();
    }
    world_polygon.has_velocity = obstacle.has_velocity();
    if (world_polygon.has_velocity) {
      world_polygon.vx = obstacle.velocity().x();
      world_polygon.vy = obstacle.velocity().y();
    }
    world_polygon.has_acceleration = obstacle.has_acceleration();
    if (world_polygon.has_acceleration) {
      world_polygon.ax = obstacle.acceleration().x();
      world_polygon.ay = obstacle.acceleration().y();
    }
    const VehicleFrameTransform transform(source, current);
    transform.Rotate(&world_polygon.vx, &world_polygon.vy);
    transform.Rotate(&world_polygon.ax, &world_polygon.ay);
    const double dt = geometry_time - observation_time;
    const bool moving = advance_time && obstacle.message_source() == 0 &&
        dt > 0.0 && dt <= 0.5 &&
        world_polygon.has_velocity &&
        std::hypot(world_polygon.vx, world_polygon.vy) > 0.2;
    world_polygon.type = static_cast<uint32_t>(obstacle.type());
    world_polygon.sub_type = static_cast<uint32_t>(obstacle.sub_type());
    world_polygon.fusion_state = obstacle.fusion_state();
    world_polygon.tracking_times = obstacle.tracking_times();
    world_polygon.is_virtual = is_virtual;
    world_polygon.target_source = TargetSource::OCC;
    world_polygon.source = is_virtual ? "/pnc/virtual_scene/prediction"
                                      : "/perception/em/prediction";
    world_polygon.points.reserve(obstacle.polygon_point_size());
    for (const auto& point : obstacle.polygon_point()) {
      WorldModelOccPoint world_point;
      world_point.x = point.x();
      world_point.y = point.y();
      transform.Transform(&world_point.x, &world_point.y);
      if (moving) {
        world_point.x += world_polygon.vx * dt;
        world_point.y += world_polygon.vy * dt;
      }
      world_polygon.points.emplace_back(world_point);
    }
    if (!world_polygon.points.empty()) {
      world_model->occ_polygons.emplace_back(std::move(world_polygon));
    }
  }
}

WorldModelObstacle ToWorldModelObstacle(
    const pnc::PredictionObstacle& prediction_obstacle, bool is_virtual) {
  const auto& obstacle = prediction_obstacle.perception_obstacle();
  WorldModelObstacle world_obstacle;
  world_obstacle.id = obstacle.id();
  world_obstacle.source = TargetSource::FUSION;
  world_obstacle.type =
      static_cast<WorldModelObstacle::ObstacleType>(obstacle.type());
  world_obstacle.sub_type =
      static_cast<WorldModelObstacle::ObstacleSubType>(obstacle.sub_type());
  world_obstacle.is_static = prediction_obstacle.is_static();
  world_obstacle.is_caution = prediction_obstacle.is_caution();
  world_obstacle.x = obstacle.position().x();
  world_obstacle.y = obstacle.position().y();
  world_obstacle.z = obstacle.position().z();
  world_obstacle.vx = obstacle.velocity().x();
  world_obstacle.vy = obstacle.velocity().y();
  world_obstacle.has_acceleration = obstacle.has_acceleration();
  if (world_obstacle.has_acceleration) {
    world_obstacle.ax = obstacle.acceleration().x();
    world_obstacle.ay = obstacle.acceleration().y();
    if (!std::isfinite(world_obstacle.ax) ||
        !std::isfinite(world_obstacle.ay)) {
      world_obstacle.has_acceleration = false;
      world_obstacle.ax = 0.0;
      world_obstacle.ay = 0.0;
    }
  } else {
    world_obstacle.ax = 0.0;
    world_obstacle.ay = 0.0;
  }
  world_obstacle.heading = obstacle.heading();
  world_obstacle.length = obstacle.length();
  world_obstacle.width = obstacle.width();
  world_obstacle.height = obstacle.height();
  world_obstacle.polygon_points.reserve(
      static_cast<std::size_t>(obstacle.polygon_point_size()));
  for (const auto& point : obstacle.polygon_point()) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
      continue;
    }
    WorldModelObstacle::PolygonPoint world_point;
    world_point.x = point.x();
    world_point.y = point.y();
    world_obstacle.polygon_points.emplace_back(world_point);
  }
  world_obstacle.tracking_times = obstacle.tracking_times();
  world_obstacle.fusion_state = obstacle.fusion_state();
  if (obstacle.has_message_source()) {
    world_obstacle.message_source = obstacle.message_source();
  }
  world_obstacle.is_debug_obstacle = obstacle.is_debug_obstacle();
  world_obstacle.is_virtual = is_virtual;
  world_obstacle.prediction_trajectories.reserve(
      prediction_obstacle.prediction_trajectory_size());
  for (const auto& trajectory : prediction_obstacle.prediction_trajectory()) {
    WorldModelObstacle::PredictionTrajectory world_trajectory;
    world_trajectory.maneuver_type = trajectory.maneuver_type();
    world_trajectory.probability = trajectory.probability();
    world_trajectory.points.reserve(
        trajectory.trajectory().trajectory_point_size());
    for (const auto& point : trajectory.trajectory().trajectory_point()) {
      WorldModelObstacle::TrajectoryPoint world_point;
      world_point.x = point.path_point().x();
      world_point.y = point.path_point().y();
      world_point.theta = point.path_point().theta();
      world_point.v = point.v();
      world_point.a = point.a();
      world_point.relative_time = point.relative_time();
      world_trajectory.points.emplace_back(world_point);
    }
    if (!world_trajectory.points.empty()) {
      world_obstacle.prediction_trajectories.emplace_back(
          std::move(world_trajectory));
    }
  }
  return world_obstacle;
}

void AppendPredictionObstacles(const pnc::PredictionObstacles& snapshot,
                               bool is_virtual, WorldModel* world_model,
                               double now, double timeout,
                               double future_tolerance, bool align_time,
                               const std::unordered_map<uint32_t, double>& times) {
  if (world_model == nullptr) {
    return;
  }
  world_model->prediction_obstacles.reserve(
      world_model->prediction_obstacles.size() +
      snapshot.prediction_obstacle_size());
  for (const auto& prediction_obstacle : snapshot.prediction_obstacle()) {
    WorldModelObstacle world_obstacle =
        ToWorldModelObstacle(prediction_obstacle, is_virtual);
    const auto time_it = times.find(world_obstacle.id);
    world_obstacle.has_measurement_timestamp = true;
    world_obstacle.measurement_timestamp_sec = time_it != times.end()
        ? time_it->second
        : snapshot.header().has_timestamp_sec()
            ? PredictionObservationTime(snapshot, align_time && !is_virtual)
            : std::numeric_limits<double>::quiet_NaN();
    const double measurement_time = world_obstacle.measurement_timestamp_sec;
    // Apply the same gate to every timestamped target. Missing measurement
    // time remains invalid for history/pose matching, never replaced by now.
    if ((time_it != times.end() || snapshot.header().has_timestamp_sec()) &&
        (!std::isfinite(measurement_time) || measurement_time <= 0.0 ||
         now - measurement_time > timeout ||
         measurement_time > now + std::max(0.0, future_tolerance))) {
      continue;
    }
    world_model->prediction_obstacles.emplace_back(std::move(world_obstacle));
  }
  world_model->has_prediction_obstacles =
      !world_model->prediction_obstacles.empty();
}

std::string LaneMarkingTypeToString(uint32_t type) {
  switch (type) {
    case 0: return "LANE_MARK_NONE";
    case 1: return "LANE_MARK_DASHED";
    case 2: return "LANE_MARK_DOUBLE_SOLID";
    case 3: return "LANE_MARK_SOLID";
    case 4: return "LANE_MARK_RIGHT_SOLID_LEFT_DASHED";
    case 5: return "LANE_MARK_LEFT_SOLID_RIGHT_DASHED";
    case 6: return "LANE_MARK_DOUBLE_WHITE_YELLOW_SOLID";
    case 7: return "LANE_MARK_DOUBLE_WHITE_YELLOW_DASHED";
    case 9: return "LANE_MARK_DOUBLE_DASHED";
    case 10: return "LANE_MARK_CURB";
    case 11: return "LANE_MARK_GUARDRAIL";
    case 12: return "LANE_MARK_VIRTUAL";
    default: return "LANE_MARK_UNKNOWN";
  }
}

template <typename PointRange>
void AppendLanePoints(const std::string& id, const std::string& type,
                      const std::string& source, const PointRange& points,
                      WorldModel* world_model) {
  WorldModelLaneLine world_line;
  world_line.id = id;
  world_line.type = type;
  world_line.source = source;
  world_line.points.reserve(points.size());
  for (const auto& point : points) {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
      continue;
    }
    world_line.points.push_back({point.x(), point.y()});
  }
  if (world_line.points.size() >= 2) {
    world_model->lane_lines.emplace_back(std::move(world_line));
  }
}

template <typename PointRange, typename TypeRange>
void AppendRoadBoundaryPoints(const std::string& id, const std::string& type,
                              const std::string& source,
                              const PointRange& points, const TypeRange& types,
                              WorldModel* world_model) {
  WorldModelLaneLine world_line;
  world_line.id = id;
  world_line.type = type;
  world_line.source = source;
  world_line.points.reserve(points.size());
  const int type_count = static_cast<int>(types.size());
  int index = 0;
  for (const auto& point : points) {
    if (std::isfinite(point.x()) && std::isfinite(point.y())) {
      WorldModelLanePoint world_point;
      world_point.x = point.x();
      world_point.y = point.y();
      if (index < type_count) {
        world_point.has_boundary_type = true;
        world_point.boundary_type = static_cast<int>(types.Get(index));
      }
      world_line.points.push_back(world_point);
    }
    ++index;
  }
  if (world_line.points.size() >= 2) {
    world_model->lane_lines.emplace_back(std::move(world_line));
  }
}

void AppendCubicLane(const std::string& id, const std::string& type,
                     const std::string& source, const pnc::CubicCurve& curve,
                     WorldModel* world_model) {
  if (!std::isfinite(curve.start()) || !std::isfinite(curve.end()) ||
      curve.end() <= curve.start()) {
    return;
  }
  WorldModelLaneLine world_line;
  world_line.id = id;
  world_line.type = type;
  world_line.source = source;
  constexpr double kSampleStepM = 1.0;
  const std::size_t sample_count = static_cast<std::size_t>(
      std::ceil((curve.end() - curve.start()) / kSampleStepM)) + 1;
  world_line.points.reserve(sample_count);
  for (std::size_t i = 0; i < sample_count; ++i) {
    const double x = std::min(
        static_cast<double>(curve.end()),
        static_cast<double>(curve.start()) + i * kSampleStepM);
    const double y = curve.c0() + curve.c1() * x + curve.c2() * x * x +
                     curve.c3() * x * x * x;
    if (std::isfinite(x) && std::isfinite(y)) {
      world_line.points.push_back({x, y});
    }
  }
  if (world_line.points.size() >= 2) {
    world_model->lane_lines.emplace_back(std::move(world_line));
  }
}

void AppendLeadReferenceLine(const LaneSnapshot& reference_lines,
                             WorldModel* world_model) {
  if (world_model == nullptr) {
    return;
  }
  world_model->has_lead_reference_line = false;
  world_model->lead_reference_line = WorldModelLaneLine{};
  if (!reference_lines.has_message) {
    return;
  }
  for (const auto& line : reference_lines.lines) {
    if (line.type != "REFERENCE_LINE_LEAD_VEHICLE" || line.points.size() < 2) {
      continue;
    }
    WorldModelLaneLine lead_line;
    lead_line.id = line.id;
    lead_line.type = line.type;
    lead_line.source = line.source;
    lead_line.points.reserve(line.points.size());
    for (const auto& point : line.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        continue;
      }
      lead_line.points.push_back({point.x, point.y});
    }
    if (lead_line.points.size() < 2) {
      continue;
    }
    world_model->lead_reference_line = std::move(lead_line);
    world_model->has_lead_reference_line = true;
    return;
  }
}

void AlignEmLaneLines(const pnc::EmLanes& em_lanes,
                      const EgoModel& ego_model, std::size_t first_line,
                      WorldModel* world_model) {
  if (first_line == world_model->lane_lines.size()) {
    return;
  }
  const auto& pose = em_lanes.em_pose();
  if (!em_lanes.has_em_pose() || !pose.has_x() || !pose.has_y() ||
      !pose.has_theta() || !std::isfinite(pose.x()) ||
      !std::isfinite(pose.y()) || !std::isfinite(pose.theta()) ||
      !ego_model.HasState()) {
    ModelIssue issue;
    issue.code = "EM_LANES_POSE_ALIGNMENT_UNAVAILABLE";
    issue.reason = "Missing or invalid EM/current ego pose; lane geometry "
                   "retained in the input frame";
    issue.target_id = "perception_em_lanes";
    world_model->issues.emplace_back(std::move(issue));
    return;
  }

  // Same rigid transform as planning ReferenceLineProvider: EM vehicle frame
  // -> world -> current ego frame. em_pose already describes the observation
  // frame, so no velocity extrapolation or timestamp-based pose estimate is
  // needed. Apply after cubic sampling and before boundary debug offsets.
  const auto& ego = ego_model.State();
  const double angle = pose.theta() - ego.world_heading;
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const double ego_c = std::cos(ego.world_heading);
  const double ego_s = std::sin(ego.world_heading);
  const double dx = pose.x() - ego.world_x;
  const double dy = pose.y() - ego.world_y;
  const double tx = ego_c * dx + ego_s * dy;
  const double ty = -ego_s * dx + ego_c * dy;
  for (std::size_t i = first_line; i < world_model->lane_lines.size(); ++i) {
    for (auto& point : world_model->lane_lines[i].points) {
      const double x = point.x;
      const double y = point.y;
      point.x = c * x - s * y + tx;
      point.y = s * x + c * y + ty;
    }
  }
}

void AppendEmLanesToWorldModel(const pnc::EmLanes& em_lanes,
                               const EgoModel& ego_model,
                               WorldModel* world_model) {
  const std::size_t first_line = world_model->lane_lines.size();
  for (const auto& lane_mark : em_lanes.lane_mark()) {
    const std::string id = "lane_mark_" + std::to_string(lane_mark.id());
    const std::string type = LaneMarkingTypeToString(lane_mark.type());
    if (lane_mark.pts_vehicle_coord_size() > 0) {
      AppendLanePoints(id, type, "perception_em_lanes.lane_mark",
                       lane_mark.pts_vehicle_coord(), world_model);
    } else {
      AppendCubicLane(id, type, "perception_em_lanes.lane_mark_curve",
                      lane_mark.curve_vehicle_coord(), world_model);
    }
  }
  for (const auto& lane_info : em_lanes.lane_info()) {
    const std::string id =
        "lane_center_" + std::to_string(lane_info.lane_id());
    if (lane_info.pts_center_size() > 0) {
      AppendLanePoints(id, "LANE_CENTER", "perception_em_lanes.lane_info",
                       lane_info.pts_center(), world_model);
    } else {
      AppendCubicLane(id, "LANE_CENTER",
                      "perception_em_lanes.lane_center_curve",
                      lane_info.curve_center(), world_model);
    }
  }
  AppendRoadBoundaryPoints("left_road_boundary", "LEFT_ROAD_BOUNDARY",
                            "perception_em_lanes.road_boundary",
                            em_lanes.left_road_boudary(),
                            em_lanes.left_road_boundary_types(), world_model);
  AppendRoadBoundaryPoints("right_road_boundary", "RIGHT_ROAD_BOUNDARY",
                            "perception_em_lanes.road_boundary",
                            em_lanes.right_road_boudary(),
                            em_lanes.right_road_boundary_types(), world_model);
  AlignEmLaneLines(em_lanes, ego_model, first_line, world_model);
}

bool IsFinite(double value) { return std::isfinite(value); }

bool IsFiniteEgoState(const EgoState& ego_state) {
  return IsFinite(ego_state.world_x) && IsFinite(ego_state.world_y) &&
         IsFinite(ego_state.world_z) && IsFinite(ego_state.world_heading) &&
         IsFinite(ego_state.speed_mps) &&
         IsFinite(ego_state.lateral_speed_mps) &&
         IsFinite(ego_state.acceleration_mps2) &&
         IsFinite(ego_state.lateral_acceleration_mps2) &&
         IsFinite(ego_state.yaw_rate);
}

bool IsFiniteChassisState(const ChassisState& chassis_state) {
  return IsFinite(chassis_state.speed_mps) &&
         IsFinite(chassis_state.acceleration_mps2) &&
         IsFinite(chassis_state.steer_angle_rad) &&
         IsFinite(chassis_state.steer_angle_speed_radps) &&
         (!chassis_state.front_left_wheel_speed_valid ||
          IsFinite(chassis_state.front_left_wheel_speed_kph)) &&
         (!chassis_state.front_right_wheel_speed_valid ||
          IsFinite(chassis_state.front_right_wheel_speed_kph)) &&
         (!chassis_state.rear_left_wheel_speed_valid ||
          IsFinite(chassis_state.rear_left_wheel_speed_kph)) &&
         (!chassis_state.rear_right_wheel_speed_valid ||
          IsFinite(chassis_state.rear_right_wheel_speed_kph));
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

const pnc::LeadVehicle* SelectLeadVehicle(
    const InputSnapshot& input, const PlanningSnapshot& planning) {
  if (!input.lead_vehicles.received ||
      input.lead_vehicles_snapshot.lead_vehicles_size() == 0) {
    return nullptr;
  }

  const auto& lead_vehicles = input.lead_vehicles_snapshot.lead_vehicles();
  if (!planning.follow_vehicle_id.empty() &&
      planning.follow_vehicle_id != "-1") {
    for (const auto& vehicle : lead_vehicles) {
      if (std::to_string(vehicle.id()) == planning.follow_vehicle_id) {
        return &vehicle;
      }
    }
    int32_t follow_id = 0;
    if (ParseLeadId(planning.follow_vehicle_id, &follow_id)) {
      for (const auto& vehicle : lead_vehicles) {
        if (vehicle.id() == follow_id) {
          return &vehicle;
        }
      }
    }
  }

  if (lead_vehicles.size() == 1) {
    return &lead_vehicles.Get(0);
  }
  // Prefer the nearest lead ahead of ego in vehicle frame when multiple exist.
  const pnc::LeadVehicle* best = nullptr;
  double best_score = std::numeric_limits<double>::infinity();
  for (const auto& vehicle : lead_vehicles) {
    if (!vehicle.has_position() || !IsFinite(vehicle.position().x()) ||
        !IsFinite(vehicle.position().y())) {
      continue;
    }
    const double x = vehicle.position().x();
    const double y = vehicle.position().y();
    if (x <= 0.0) {
      continue;
    }
    const double score = x * x + y * y;
    if (score < best_score) {
      best_score = score;
      best = &vehicle;
    }
  }
  return best;
}

// Match planning LeadVehicle::set_current_localize (non-UTM path):
// vehicle-frame EM pose -> optional rear-axle shift -> transform with
// LeadVehicles.localization_pose (fallback: ego localize).
bool ResolveLeadLocalPoseLikePlanning(const pnc::LeadVehicles& lead_vehicles,
                                      const pnc::LeadVehicle& lead,
                                      double ego_x, double ego_y,
                                      double ego_theta, double* local_x,
                                      double* local_y, double* local_theta,
                                      double* vehicle_x, double* vehicle_y) {
  if (local_x == nullptr || local_y == nullptr || local_theta == nullptr ||
      vehicle_x == nullptr || vehicle_y == nullptr) {
    return false;
  }
  if (!lead.has_position() || !IsFinite(lead.position().x()) ||
      !IsFinite(lead.position().y()) || !IsFinite(lead.position().theta())) {
    return false;
  }

  double x = lead.position().x();
  double y = lead.position().y();
  double theta = lead.position().theta();
  *vehicle_x = x;
  *vehicle_y = y;

  const uint32_t message_source =
      lead.has_message_source() ? lead.message_source() : 0U;
  const uint32_t perception_id =
      lead.has_perception_id() ? lead.perception_id() : 0U;
  const bool is_trailer_towing =
      !lead.has_vehicle_config() || lead.vehicle_config().towing() != 2U;
  if ((message_source == 2U ||
       (message_source == 1U && perception_id == 0U)) &&
      is_trailer_towing && lead.has_length() && lead.length() > 1.0e-3) {
    const auto& tractor =
        pnc::TruckConfigProvider::GetConfig().tractor_config();
    const double shift_dis =
        lead.length() / 2.0 -
        (tractor.front_edge_to_center() + tractor.rear_axle_to_center());
    x += shift_dis * std::cos(theta);
    y += shift_dis * std::sin(theta);
  }

  double origin_x = ego_x;
  double origin_y = ego_y;
  double origin_theta = ego_theta;
  if (lead_vehicles.has_localization_pose() &&
      lead_vehicles.localization_pose().has_x() &&
      lead_vehicles.localization_pose().has_y() &&
      lead_vehicles.localization_pose().has_theta() &&
      IsFinite(lead_vehicles.localization_pose().x()) &&
      IsFinite(lead_vehicles.localization_pose().y()) &&
      IsFinite(lead_vehicles.localization_pose().theta())) {
    origin_x = lead_vehicles.localization_pose().x();
    origin_y = lead_vehicles.localization_pose().y();
    origin_theta = lead_vehicles.localization_pose().theta();
  }

  pnc::TransformVehicleToLocalCoord(origin_x, origin_y, origin_theta, &x, &y,
                                    &theta);
  *local_x = x;
  *local_y = y;
  *local_theta = theta;
  return IsFinite(x) && IsFinite(y) && IsFinite(theta);
}

// Match planning LeadVehicle::IsLeadVehicleLegal (+ IsValied zero gate).
bool IsLeadVehicleLegalLikePlanning(double local_x, double local_y,
                                    double local_theta, double vehicle_x,
                                    double vehicle_y, double ego_x,
                                    double ego_y, double ego_theta,
                                    double ego_speed_mps) {
  if (std::fabs(vehicle_x) < pnc::kMathEpsilon &&
      std::fabs(vehicle_y) < pnc::kMathEpsilon) {
    return false;
  }

  const double distance = std::hypot(local_x - ego_x, local_y - ego_y);
  constexpr double kTimeFactor = 12.0;
  const double valid_distance_threshold =
      std::max(220.0, ego_speed_mps * kTimeFactor);
  if (distance > valid_distance_threshold || distance < 7.0) {
    return false;
  }

  double lead_x = local_x;
  double lead_y = local_y;
  double lead_theta = local_theta;
  pnc::TransformLocalToVehicleCoord(ego_x, ego_y, ego_theta, &lead_x, &lead_y,
                                    &lead_theta);
  const auto& tractor =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  if (std::fabs(lead_theta) < M_PI / 4.0 &&
      lead_x < tractor.wheel_base() + tractor.front_overhang_length()) {
    return false;
  }
  return true;
}

bool IsRoadBoundaryLine(const std::string& type) {
  return type.find("ROAD_BOUNDARY") != std::string::npos ||
         type.find("CURB") != std::string::npos ||
         type.find("GUARDRAIL") != std::string::npos;
}

}  // namespace

void OffsetRoadBoundaryLines(double left_offset_m, double right_offset_m,
                             WorldModel* world_model) {
  if (world_model == nullptr) {
    return;
  }
  for (auto& line : world_model->lane_lines) {
    if (!IsRoadBoundaryLine(line.type) || line.points.size() < 2U) {
      continue;
    }
    bool left = line.type.find("LEFT") != std::string::npos;
    if (!left && line.type.find("RIGHT") == std::string::npos) {
      const auto nearest = std::min_element(
          line.points.begin(), line.points.end(),
          [](const WorldModelLanePoint& a, const WorldModelLanePoint& b) {
            return std::fabs(a.x) < std::fabs(b.x);
          });
      left = nearest->y >= 0.0;
    }
    const double offset = left ? left_offset_m : right_offset_m;
    if (!std::isfinite(offset) || std::fabs(offset) < 1.0e-6) {
      continue;
    }
    // Distance along the left normal of the x-increasing tangent.
    const double along_left_normal = left ? -offset : offset;
    const bool forward = line.points.back().x >= line.points.front().x;
    const std::vector<WorldModelLanePoint> original = line.points;
    const std::size_t n = original.size();
    for (std::size_t i = 0; i < n; ++i) {
      const auto& prev = original[i == 0U ? 0U : i - 1U];
      const auto& next = original[i + 1U < n ? i + 1U : n - 1U];
      double tx = next.x - prev.x;
      double ty = next.y - prev.y;
      const double norm = std::hypot(tx, ty);
      if (norm < 1.0e-6) {
        continue;
      }
      if (!forward) {
        tx = -tx;
        ty = -ty;
      }
      line.points[i].x += along_left_normal * (-ty / norm);
      line.points[i].y += along_left_normal * (tx / norm);
    }
    line.source += "+debug_offset";
  }
}

void WorldModelTask::UpdateLaneTopology(
    Frame* frame, WorldModel* world_model) {
  if (frame == nullptr || world_model == nullptr || injector_ == nullptr) {
    return;
  }

  world_model->has_lane_topology = false;
  world_model->lane_topology = WorldModelLaneTopologySet{};

  const auto& input = frame->input_snapshot();
  const auto& config = injector_->internal()->config().world_model;
  const double now_sec = frame->timestamp_sec();
  const bool em_lanes_ready =
      IsFresh(input.em_lanes, now_sec, config.topic_timeout_sec) &&
      input.em_lane_snapshot.lane_info_size() >= 2;

  std::vector<WorldModelLaneTopology> current_infos;
  if (em_lanes_ready) {
    LaneTopologyCalculator calculator;
    calculator.Calculate(input.em_lane_snapshot, &current_infos);
  }

  using Key = LaneTopologyKey;
  std::map<Key, WorldModelLaneTopology> current_by_key;
  for (const auto& topology : current_infos) {
    const Key key{topology.lane_id, topology.overlap_lane_id};
    current_by_key[key] = topology;
    lane_topology_history_[key] = {topology, now_sec};
  }

  world_model->lane_topology.infos = std::move(current_infos);
  const double hold_sec = std::max(0.0, config.lane_topology_hold_sec);
  for (auto history_it = lane_topology_history_.begin();
       history_it != lane_topology_history_.end();) {
    const double age_sec = now_sec - history_it->second.last_seen_sec;
    if (!std::isfinite(age_sec) || age_sec > hold_sec) {
      history_it = lane_topology_history_.erase(history_it);
      continue;
    }
    if (current_by_key.find(history_it->first) == current_by_key.end()) {
      world_model->lane_topology.infos.emplace_back(
          history_it->second.topology);
    }
    ++history_it;
  }

  world_model->lane_topology.valid =
      !world_model->lane_topology.infos.empty();
  world_model->has_lane_topology = world_model->lane_topology.valid;
}

WorldModelTask::WorldModelTask(
    const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "WorldModelTask";
}

bool WorldModelTask::Init() { return true; }

void WorldModelTask::Reset() {
  pose_history_.Clear();
  ego_history_tracker_.Clear();
  lead_history_tracker_.Clear();
  lane_topology_history_.clear();
  trailer_angle_sticky_ = TrailerAngleStickyState{};
  occ_guardrail_hold_ = {};
}

void WorldModelTask::HoldMissingOccGuardrail(const EgoState& ego,
                                            WorldModel* world_model) {
  if (world_model == nullptr) {
    return;
  }
  std::vector<WorldModelOccPolygon> observed;
  for (const auto& polygon : world_model->occ_polygons) {
    if (IsOccGuardrail(polygon)) {
      observed.push_back(polygon);
    }
  }
  if (!observed.empty()) {
    if (ego.valid) {
      occ_guardrail_hold_.valid = true;
      occ_guardrail_hold_.missing_frames = 0;
      occ_guardrail_hold_.pose = ego;
      occ_guardrail_hold_.polygons = std::move(observed);
    } else {
      occ_guardrail_hold_ = {};
    }
    return;
  }
  constexpr int kMaxMissingFrames = 2;
  if (!occ_guardrail_hold_.valid ||
      occ_guardrail_hold_.missing_frames >= kMaxMissingFrames ||
      !occ_guardrail_hold_.pose.valid || !ego.valid) {
    occ_guardrail_hold_ = {};
    return;
  }
  const VehicleFrameTransform transform(occ_guardrail_hold_.pose, ego);
  for (auto polygon : occ_guardrail_hold_.polygons) {
    for (auto& point : polygon.points) {
      transform.Transform(&point.x, &point.y);
    }
    if (polygon.has_velocity) {
      transform.Rotate(&polygon.vx, &polygon.vy);
    }
    if (polygon.has_acceleration) {
      transform.Rotate(&polygon.ax, &polygon.ay);
    }
    world_model->occ_polygons.push_back(std::move(polygon));
  }
  // Always transform the last real observation, never a previously held copy.
  ++occ_guardrail_hold_.missing_frames;
}

void WorldModelTask::AlignInputSnapshots(Frame* frame) {
  auto* aligned = frame->mutable_aligned_input_snapshot();
  *aligned = AlignedInputSnapshot{};
  aligned->built = true;
  const auto& input = frame->input_snapshot();
  const auto& root_config = injector_->internal()->config();
  const double timeout = root_config.world_model.topic_timeout_sec;
  const double max_extrapolation = root_config.prediction_obstacle_processing
                                      .history_pose_max_extrapolation_sec;
  auto* world = frame->mutable_world_model();
  const auto issue = [&](const std::string& target) {
    ModelIssue diagnostic;
    diagnostic.code = "INPUT_POSE_ALIGNMENT_UNAVAILABLE";
    diagnostic.target_id = target;
    diagnostic.reason = "Cannot match observation pose; geometry omitted";
    world->issues.emplace_back(std::move(diagnostic));
  };
  aligned->planning_snapshot = input.planning_snapshot;
  aligned->planning_snapshot.trajectory_points.clear();
  if (!frame->ego_model().HasState()) {
    pose_history_.Clear();
    return;
  }
  const auto& ego = frame->ego_model().State();
  const double localization_time =
      input.localization_snapshot.header().timestamp_sec();
  const double geometry_time = IsMeasurementTimeValid(localization_time)
      ? localization_time : frame->timestamp_sec();
  aligned->geometry_timestamp_sec = geometry_time;
  pose_history_.Update(geometry_time, ego);

  if (input.planning_snapshot.has_message &&
      IsFresh(input.planning, frame->timestamp_sec(), timeout)) {
    EgoState source;
    const double time = input.planning_snapshot.timestamp_sec;
    if (IsMeasurementTimeValid(time) &&
        (ReadMeasurementPose(input.planning_snapshot.source_pose, ego, &source) ||
         pose_history_.Match(time, max_extrapolation, &source))) {
      const VehicleFrameTransform transform(source, ego);
      aligned->planning_snapshot.trajectory_points =
          input.planning_snapshot.trajectory_points;
      for (auto& point : aligned->planning_snapshot.trajectory_points) {
        transform.Transform(&point.x, &point.y);
        point.theta = transform.Heading(point.theta);
        if (point.theta_sub_valid)
          point.theta_sub = transform.Heading(point.theta_sub);
        point.relative_time += time - geometry_time;
      }
    } else if (!input.planning_snapshot.trajectory_points.empty()) {
      issue("planning");
    }
  }

  if (input.reference_line_snapshot.has_message &&
      IsFresh(input.reference_lines, frame->timestamp_sec(), timeout)) {
    EgoState source;
    if (pose_history_.Match(input.reference_line_snapshot.timestamp_sec,
                            max_extrapolation, &source)) {
      aligned->reference_line_snapshot = input.reference_line_snapshot;
      const VehicleFrameTransform transform(source, ego);
      for (auto& line : aligned->reference_line_snapshot.lines) {
        for (auto& point : line.points)
          transform.Transform(&point.x, &point.y);
      }
    } else {
      issue("reference_lines");
    }
  }

  if (IsFresh(input.lead_vehicles, frame->timestamp_sec(), timeout)) {
    const auto& batch = input.lead_vehicles_snapshot;
    const double time = batch.header().timestamp_sec();
    EgoState source;
    const bool pose_valid = IsMeasurementTimeValid(time) &&
        time <= frame->timestamp_sec() +
                    root_config.world_model.prediction_future_tolerance_sec &&
        ((batch.has_localization_pose() &&
          ReadMeasurementPose(batch.localization_pose(), ego, &source)) ||
         pose_history_.Match(time, max_extrapolation, &source));
    if (!pose_valid) {
      if (batch.lead_vehicles_size() > 0) issue("lead_vehicles");
      return;
    }
    aligned->lead_vehicles_snapshot = batch;
    aligned->lead_vehicles_snapshot.clear_lead_vehicles();
    auto* origin = aligned->lead_vehicles_snapshot.mutable_localization_pose();
    origin->set_x(ego.world_x);
    origin->set_y(ego.world_y);
    origin->set_theta(ego.world_heading);
    for (const auto& raw_lead : batch.lead_vehicles()) {
      const double dt = geometry_time - time;
      if (!raw_lead.has_position() ||
          !std::isfinite(raw_lead.position().x()) ||
          !std::isfinite(raw_lead.position().y()) ||
          !std::isfinite(raw_lead.position().theta()) ||
          !std::isfinite(raw_lead.speed()) ||
          (dt > 0.5 && std::fabs(raw_lead.speed()) >= 0.5)) {
        issue("lead_" + std::to_string(raw_lead.id()));
        continue;
      }
      pnc::LeadVehicle lead = raw_lead;
      WorldModelObstacle obstacle;
      obstacle.x = lead.position().x();
      obstacle.y = lead.position().y();
      obstacle.heading = lead.position().theta();
      obstacle.vx = lead.speed() * std::cos(obstacle.heading);
      obstacle.vy = lead.speed() * std::sin(obstacle.heading);
      obstacle.is_static = std::fabs(lead.speed()) < 0.5;
      WorldModelObstacle::PredictionTrajectory trajectory;
      for (const auto& point : lead.prediction_trajectory()) {
        WorldModelObstacle::TrajectoryPoint converted;
        converted.x = point.path_point().x();
        converted.y = point.path_point().y();
        converted.theta = point.path_point().theta();
        converted.relative_time = point.relative_time();
        converted.v = point.v();
        converted.a = point.a();
        trajectory.points.push_back(converted);
      }
      obstacle.prediction_trajectories.push_back(std::move(trajectory));
      AlignPredictionObstacleToEgo(source, ego, &obstacle);
      if (dt > 0.0 && dt <= 0.5)
        AdvancePredictionObstacleTime(dt, &obstacle, !obstacle.is_static);
      else {
        for (auto& prediction : obstacle.prediction_trajectories)
          for (auto& point : prediction.points) point.relative_time -= dt;
      }
      if (lead.has_position()) {
        lead.mutable_position()->set_x(obstacle.x);
        lead.mutable_position()->set_y(obstacle.y);
        lead.mutable_position()->set_theta(obstacle.heading);
      }
      lead.clear_prediction_trajectory();
      for (const auto& point : obstacle.prediction_trajectories.front().points) {
        auto* converted = lead.add_prediction_trajectory();
        converted->mutable_path_point()->set_x(point.x);
        converted->mutable_path_point()->set_y(point.y);
        converted->mutable_path_point()->set_theta(point.theta);
        converted->set_relative_time(point.relative_time);
        converted->set_v(point.v);
        converted->set_a(point.a);
      }
      *aligned->lead_vehicles_snapshot.add_lead_vehicles() = std::move(lead);
    }
  }
}

void WorldModelTask::UpdateEgoHistoryPath(Frame* frame,
                                          WorldModel* world_model) {
  if (frame == nullptr || world_model == nullptr || injector_ == nullptr) {
    return;
  }
  const auto& ego_model = frame->ego_model();
  if (!ego_model.HasState()) {
    ego_history_tracker_.Clear();
    world_model->has_ego_history_path = false;
    world_model->ego_history_path = WorldModelHistoryTrajectory{};
    return;
  }

  const auto& ego = ego_model.State();
  const double speed_mps = ego_model.SpeedMpsOr(ego.speed_mps);
  const double accel_mps2 =
      ego_model.HasChassis() ? ego_model.Chassis().acceleration_mps2
                             : ego.acceleration_mps2;
  const double retain_length_m =
      injector_->internal()->config().world_model.history_retain_length_m;
  const double min_point_spacing_m =
      injector_->internal()->config().world_model.history_min_point_spacing_m;

  ego_history_tracker_.set_id(0);
  const double localization_time = frame->input_snapshot()
      .localization_snapshot.header().timestamp_sec();
  HistoryRecoveryOptions recovery;
  recovery.enabled = true;
  recovery.ego_reversing = IsEgoReversing(ego_model);
  ego_history_tracker_.Update(
      IsMeasurementTimeValid(localization_time) ? localization_time :
          frame->timestamp_sec(),
      ego.world_x, ego.world_y, ego.world_heading,
      speed_mps, accel_mps2, ego.world_x, ego.world_y, ego.world_heading,
      retain_length_m, speed_mps,
      /*judge_first_segment_in_ref_frame=*/false, min_point_spacing_m,
      recovery);
  ego_history_tracker_.FillTrajectory(&world_model->ego_history_path);
  world_model->has_ego_history_path = world_model->ego_history_path.HasPath();
}

void WorldModelTask::UpdateLeadHistoryPath(Frame* frame,
                                           WorldModel* world_model) {
  if (frame == nullptr || world_model == nullptr || injector_ == nullptr) {
    return;
  }

  const auto& input = frame->input_snapshot();
  const auto& config = injector_->internal()->config().world_model;
  const bool lead_fresh =
      IsFresh(input.lead_vehicles, frame->timestamp_sec(),
              config.topic_timeout_sec);
  const auto& ego_model = frame->ego_model();
  if (!lead_fresh || !ego_model.HasState()) {
    lead_history_tracker_.Clear();
    world_model->has_lead_history_path = false;
    world_model->lead_history_path = WorldModelHistoryTrajectory{};
    return;
  }

  const pnc::LeadVehicle* lead =
      SelectLeadVehicle(input, input.planning_snapshot);
  if (lead == nullptr) {
    lead_history_tracker_.Clear();
    world_model->has_lead_history_path = false;
    world_model->lead_history_path = WorldModelHistoryTrajectory{};
    return;
  }

  if (!lead_history_tracker_.points().empty() &&
      lead_history_tracker_.id() != lead->id()) {
    lead_history_tracker_.Clear();
  }
  lead_history_tracker_.set_id(lead->id());

  const auto& ego = ego_model.State();
  const double ego_speed = ego_model.SpeedMpsOr(ego.speed_mps);
  const double observed = input.lead_vehicles_snapshot.header().timestamp_sec();
  EgoState source;
  const auto& batch = input.lead_vehicles_snapshot;
  if (!IsMeasurementTimeValid(observed) ||
      !((batch.has_localization_pose() &&
         ReadMeasurementPose(batch.localization_pose(), ego, &source)) ||
        pose_history_.Match(observed,
            injector_->internal()->config().prediction_obstacle_processing
                .history_pose_max_extrapolation_sec, &source))) {
    lead_history_tracker_.Clear();
    return;
  }
  pnc::LeadVehicles source_batch = batch;
  source_batch.mutable_localization_pose()->set_x(source.world_x);
  source_batch.mutable_localization_pose()->set_y(source.world_y);
  source_batch.mutable_localization_pose()->set_theta(source.world_heading);
  double local_x = 0.0;
  double local_y = 0.0;
  double local_theta = 0.0;
  double vehicle_x = 0.0;
  double vehicle_y = 0.0;
  if (!ResolveLeadLocalPoseLikePlanning(source_batch, *lead,
                                        ego.world_x, ego.world_y,
                                        ego.world_heading, &local_x, &local_y,
                                        &local_theta, &vehicle_x,
                                        &vehicle_y) ||
      !IsLeadVehicleLegalLikePlanning(local_x, local_y, local_theta, vehicle_x,
                                      vehicle_y, ego.world_x, ego.world_y,
                                      ego.world_heading, ego_speed)) {
    // Match planning set_history_trajectory: illegal lead clears history.
    lead_history_tracker_.Clear();
    world_model->has_lead_history_path = false;
    world_model->lead_history_path = WorldModelHistoryTrajectory{};
    return;
  }

  const double lead_speed = lead->has_speed() ? lead->speed() : 0.0;
  double lead_acc = lead->has_accelerate() ? lead->accelerate() : 0.0;
  if (lead_acc < -10.0 || lead_acc > 5.0 || lead_acc == -99.0) {
    lead_acc = 0.0;
  }

  // Planning LeadVehicle::set_history_trajectory has no min-spacing filter.
  lead_history_tracker_.Update(
      observed, local_x, local_y, local_theta, lead_speed,
      lead_acc, ego.world_x, ego.world_y, ego.world_heading,
      config.history_retain_length_m, ego_speed,
      /*judge_first_segment_in_ref_frame=*/true,
      /*min_point_spacing_m=*/0.0);
  lead_history_tracker_.FillTrajectory(&world_model->lead_history_path);
  world_model->has_lead_history_path = world_model->lead_history_path.HasPath();
}

bool WorldModelTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }

  const auto& input_snapshot = frame->input_snapshot();
  const auto& root_config = injector_->internal()->config();
  const auto& config = root_config.world_model;
  auto* world_model = frame->mutable_world_model();
  *world_model = WorldModel{};
  auto* ego_model = frame->mutable_ego_model();
  *ego_model = EgoModel{};

  const bool localization_fresh =
      IsFresh(input_snapshot.localization, frame->timestamp_sec(),
              config.topic_timeout_sec);
  if (localization_fresh) {
    const auto& localization = input_snapshot.localization_snapshot;
    auto* ego_state = &ego_model->state;
    ego_state->world_x = localization.position().x();
    ego_state->world_y = localization.position().y();
    ego_state->world_z = localization.position().z();
    ego_state->world_heading = localization.eular_angles().x();
    ego_state->loc_x = 0.0;
    ego_state->loc_y = 0.0;
    ego_state->loc_z = 0.0;
    ego_state->loc_heading = 0.0;
    ego_state->speed_mps = localization.linear_velocity().x();
    ego_state->lateral_speed_mps = localization.linear_velocity().y();
    ego_state->acceleration_mps2 = localization.linear_acceleration().x();
    ego_state->lateral_acceleration_mps2 =
        localization.linear_acceleration().y();
    ego_state->yaw_rate = localization.angular_velocity().z();
    ego_state->valid = IsFiniteEgoState(*ego_state);
    ego_model->has_state = ego_state->valid;
  }

  const bool chassis_fresh = IsFresh(input_snapshot.chassis,
                                     frame->timestamp_sec(),
                                     config.topic_timeout_sec);
  if (chassis_fresh) {
    const auto& chassis = input_snapshot.chassis_snapshot;
    const auto& vehicle_speed = chassis.vehicle_speed_info();
    const auto& steer = chassis.steer_info();
    const auto& brake = chassis.brake_info();
    const auto& wheel_speed = chassis.wheel_speed_info();
    auto* chassis_state = &ego_model->chassis;
    chassis_state->speed_mps = vehicle_speed.speed();
    chassis_state->acceleration_mps2 = vehicle_speed.acceleration();
    chassis_state->steer_angle_rad = steer.steer_angle_actual();
    chassis_state->steer_angle_speed_radps = steer.steer_angle_speed();
    chassis_state->steer_angle_valid = steer.steer_angle_isvalid();
    chassis_state->steer_angle_speed_valid =
        steer.steer_angle_speed_isvalid();
    chassis_state->steer_fault = steer.steer_fault();
    chassis_state->ebs_fault = brake.ebs_fault();
    chassis_state->epb_fault = brake.epb_fault();
    chassis_state->front_left_wheel_speed_valid =
        wheel_speed.front_left_valid();
    chassis_state->front_right_wheel_speed_valid =
        wheel_speed.front_right_valid();
    chassis_state->rear_left_wheel_speed_valid =
        wheel_speed.rear_left_valid();
    chassis_state->rear_right_wheel_speed_valid =
        wheel_speed.rear_right_valid();
    chassis_state->front_left_wheel_speed_kph =
        wheel_speed.front_left_speed();
    chassis_state->front_right_wheel_speed_kph =
        wheel_speed.front_right_speed();
    chassis_state->rear_left_wheel_speed_kph =
        wheel_speed.rear_left_speed();
    chassis_state->rear_right_wheel_speed_kph =
        wheel_speed.rear_right_speed();
    chassis_state->gear = chassis.gear_info().gearbox_actual();
    chassis_state->direction = vehicle_speed.direction();
    // Trailer present is resolved below from HMI towing (not chassis jointed).
    chassis_state->trailer_jointed = false;
    chassis_state->ebs_vehicle_mass_kg =
        chassis.vehicle_body_info().vehicle_mass_kg();
    chassis_state->wiper_valid = false;
    chassis_state->wiper = 0;
    if (chassis.has_vehicle_body_info()) {
      const auto& body = chassis.vehicle_body_info();
      chassis_state->wiper_valid = body.wiper_valid();
      chassis_state->wiper = body.wiper();
    }
    chassis_state->has_ipts_function_mode_req = false;
    chassis_state->ipts_function_mode_req = 0;
    if (chassis.has_vehicle_body_info() &&
        chassis.vehicle_body_info().has_ipts_function_mode_req()) {
      chassis_state->has_ipts_function_mode_req = true;
      chassis_state->ipts_function_mode_req = static_cast<uint32_t>(
          chassis.vehicle_body_info().ipts_function_mode_req());
    }
    chassis_state->valid =
        vehicle_speed.isvalid() && IsFiniteChassisState(*chassis_state);
    // Keep the copied chassis even when speed is invalid so steer-only checks
    // (planner sway) can still run, matching safety_monitor.
    ego_model->has_chassis = true;
  }

  const auto& ego_geometry = root_config.ego_geometry;
  const TrailerPresentResult present = ResolveTrailerPresent(
      input_snapshot, ego_geometry.trailer, frame->timestamp_sec(),
      config.topic_timeout_sec);
  if (ego_model->has_chassis) {
    ego_model->chassis.trailer_jointed = present.present;
  }
  ego_model->trailer_present_source = present.source;

  const TrailerLengthResult length = ResolveTrailerLength(
      input_snapshot, ego_geometry, present.present);
  ego_model->trailer_geometry = length.geometry;
  ego_model->has_trailer_geometry = true;
  ego_model->trailer_effective_total_length_m = length.effective_total_length_m;

  ego_model->has_trailer_heading = false;
  ego_model->has_trailer_articulation = false;
  ego_model->trailer_heading = 0.0;
  ego_model->trailer_articulation_rad = 0.0;
  const TrailerAngleResult angle = ResolveTrailerAngle(
      input_snapshot, *ego_model, ego_model->trailer_geometry, present.present,
      frame->timestamp_sec(), config.topic_timeout_sec,
      &trailer_angle_sticky_);
  ego_model->trailer_angle_source = angle.source;
  ego_model->trailer_detection_valid = angle.detection_valid;
  ego_model->trailer_detection_angle_rad = angle.detection_angle_rad;
  ego_model->trailer_history_rejected = angle.history_rejected;
  ego_model->trailer_history_end_age_sec = angle.history_end_age_sec;
  ego_model->trailer_history_end_gap_m = angle.history_end_gap_m;
  ego_model->has_trailer_articulation = angle.has_articulation;
  ego_model->trailer_articulation_rad = angle.articulation_rad;
  ego_model->has_trailer_heading = angle.has_heading;
  ego_model->trailer_heading = angle.trailer_heading;

  AlignInputSnapshots(frame);
  const bool align_time =
      root_config.prediction_obstacle_processing.time_alignment_enabled;
  const bool prediction_fresh =
      IsFresh(input_snapshot.prediction, frame->timestamp_sec(),
              config.topic_timeout_sec);
  AppendPredictionObstacles(input_snapshot.prediction_snapshot, false,
                            world_model, frame->timestamp_sec(),
                            config.topic_timeout_sec,
                            config.prediction_future_tolerance_sec,
                            align_time, {});
  if (input_snapshot.has_virtual_prediction) {
    AppendPredictionObstacles(input_snapshot.virtual_prediction_snapshot, true,
                              world_model, frame->timestamp_sec(),
                              config.topic_timeout_sec,
                              config.prediction_future_tolerance_sec,
                              false,
                              input_snapshot.virtual_prediction_measurement_times);
  }

  if (prediction_fresh) {
    EgoState source;
    const auto& batch = input_snapshot.prediction_snapshot;
    const double observed = PredictionObservationTime(batch, align_time);
    const auto& ego = ego_model->State();
    if (ego_model->HasState() && IsMeasurementTimeValid(observed) &&
        frame->timestamp_sec() - observed <= config.topic_timeout_sec &&
        observed <= frame->timestamp_sec() +
                        config.prediction_future_tolerance_sec &&
        ResolvePredictionPose(batch, ego, observed, align_time,
            [&](double time, EgoState* pose) {
              return pose_history_.Match(time,
                  root_config.prediction_obstacle_processing
                      .history_pose_max_extrapolation_sec, pose);
            }, &source)) {
      AppendOccPolygonsFromPrediction(batch, false,
          IsHnpControl(input_snapshot), source, ego, observed,
          frame->aligned_input_snapshot().geometry_timestamp_sec,
          align_time, world_model);
    } else if (std::any_of(batch.prediction_obstacle().begin(),
                           batch.prediction_obstacle().end(),
                           [](const pnc::PredictionObstacle& obstacle) {
          return IsPredictionOccConsumedFusionState(
              obstacle.perception_obstacle().fusion_state());
        })) {
      ModelIssue issue;
      issue.code = "OCC_POSE_ALIGNMENT_UNAVAILABLE";
      issue.reason = "Cannot match OCC observation pose; polygons omitted";
      world_model->issues.emplace_back(std::move(issue));
    }
  }
  HoldMissingOccGuardrail(ego_model->State(), world_model);
  world_model->has_occ_polygons = !world_model->occ_polygons.empty();

  const bool em_lanes_fresh = IsFresh(input_snapshot.em_lanes,
                                      frame->timestamp_sec(),
                                      config.topic_timeout_sec);
  if (em_lanes_fresh) {
    const auto& em_lane_msg = input_snapshot.em_lane_snapshot;
    world_model->lane_mark_count = em_lane_msg.lane_mark_size();
    world_model->lane_mark_invalid_count = 0;
    for (const auto& lane_mark : em_lane_msg.lane_mark()) {
      if (lane_mark.quality() == pnc::LaneMarkingQuality::MARKING_INVALID) {
        ++world_model->lane_mark_invalid_count;
      }
    }
    world_model->lane_marking_quality_invalid =
        world_model->lane_mark_invalid_count > 0;
    AppendEmLanesToWorldModel(input_snapshot.em_lane_snapshot, *ego_model,
                             world_model);
    if (config.debug_road_boundary_offset_enabled) {
      OffsetRoadBoundaryLines(config.debug_road_boundary_left_offset_m,
                              config.debug_road_boundary_right_offset_m,
                              world_model);
    }
    world_model->has_lane_lines = !world_model->lane_lines.empty();
  }
  if (config.enable_lane_topology) {
    UpdateLaneTopology(frame, world_model);
  } else {
    lane_topology_history_.clear();
    world_model->has_lane_topology = false;
    world_model->lane_topology = WorldModelLaneTopologySet{};
  }

  const bool reference_lines_fresh =
      IsFresh(input_snapshot.reference_lines, frame->timestamp_sec(),
              config.topic_timeout_sec);
  if (reference_lines_fresh) {
    AppendLeadReferenceLine(frame->reference_line_snapshot(),
                            world_model);
  }

  UpdateEgoHistoryPath(frame, world_model);
  UpdateLeadHistoryPath(frame, world_model);

  world_model->valid = true;
  return true;
}

#ifdef SAFETY_GUARDIAN_ENABLE_TEST_HOOKS
namespace world_model_task_test_hooks {

bool IsFreshForTest(bool received, double last_receive_time_sec, double now_sec,
                    double timeout_sec) {
  TopicState topic;
  topic.received = received;
  topic.last_receive_time_sec = last_receive_time_sec;
  return IsFresh(topic, now_sec, timeout_sec);
}

std::string LaneMarkingTypeForTest(uint32_t type) {
  return LaneMarkingTypeToString(type);
}

bool IsFiniteEgoStateForTest(const EgoState& state) {
  return IsFiniteEgoState(state);
}

bool IsFiniteChassisStateForTest(const ChassisState& state) {
  return IsFiniteChassisState(state);
}

bool ParseLeadIdForTest(const std::string& text, int32_t* id) {
  return ParseLeadId(text, id);
}

int SelectLeadIdForTest(const InputSnapshot& input) {
  const pnc::LeadVehicle* lead = SelectLeadVehicle(input, input.planning_snapshot);
  return lead == nullptr ? -1 : lead->id();
}

bool IsRoadBoundaryLineForTest(const std::string& type) {
  return IsRoadBoundaryLine(type);
}

bool ResolveLeadLocalPoseForTest(const pnc::LeadVehicles& lead_vehicles,
                                 const pnc::LeadVehicle& lead, double ego_x,
                                 double ego_y, double ego_theta, double* local_x,
                                 double* local_y, double* local_theta) {
  double vehicle_x = 0.0;
  double vehicle_y = 0.0;
  return ResolveLeadLocalPoseLikePlanning(
      lead_vehicles, lead, ego_x, ego_y, ego_theta, local_x, local_y,
      local_theta, &vehicle_x, &vehicle_y);
}

bool IsLeadLegalForTest(double local_x, double local_y, double local_theta,
                        double vehicle_x, double vehicle_y, double ego_x,
                        double ego_y, double ego_theta, double ego_speed_mps) {
  return IsLeadVehicleLegalLikePlanning(local_x, local_y, local_theta,
                                        vehicle_x, vehicle_y, ego_x, ego_y,
                                        ego_theta, ego_speed_mps);
}

}  // namespace world_model_task_test_hooks
#endif

}  // namespace safety_guardian
}  // namespace deepway
