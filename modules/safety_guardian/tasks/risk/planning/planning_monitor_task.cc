/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planning_monitor_task.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "common/ego/ego_model.h"
#include "common/ego/planning_path_collision.h"
#include "common/input/hnp_control_grace_gate.h"
#include "common/logger.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_evidence_builder.h"
#include "common/scene/scene_context.h"
#include "common/world/world_model.h"
#include "common/truck_config/truck_config_provider.h"
#include "tasks/risk/lane_deviation_side.h"
#include "tasks/risk/planning/planning_curve_suppress.h"

namespace deepway {
namespace safety_guardian {
namespace {

// Chassis VehicleBodyInfo.IptsFuncModeReq::TRAJ_FOLLOW.
constexpr uint32_t kIptsTrajectoryFollowModeReq = 2;

// planning_msgs::msg::Planning::VehicleBehavior::PLATOON_TOLL_GATE. This is the
// numbering of the /pnc/planning wire field (see the mapping in
// common/interface/ros/planning.cc), NOT pnc::ScenarioType, where the toll gate
// is 9 and 6 is INTEGRATED_CRUISE.
constexpr uint32_t kPlanningScenarioTollGate = 6;

bool ShouldSkipCrosslaneInFollow(const EgoModel& ego,
                                 const PlanningMonitorConfig& config) {
  if (!config.skip_crosslane_in_follow_mode || !ego.has_chassis) {
    return false;
  }
  const auto& chassis = ego.chassis;
  if (!chassis.has_ipts_function_mode_req) {
    return false;
  }
  return chassis.ipts_function_mode_req == kIptsTrajectoryFollowModeReq;
}

// Motion κ = ω/v. Use the sanitizer result when it ran; raw localization
// yaw can flip sign on a single bad sample and send curvature feedforward
// the opposite way from the steering wheel.
const EgoState* EgoStateForMotionKappa(const EgoModel& ego, EgoState* scratch) {
  if (scratch == nullptr || !ego.HasState()) {
    return nullptr;
  }
  *scratch = ego.State();
  if (ego.yaw_rate_sanitize_valid &&
      std::isfinite(ego.yaw_rate_sanitize_result_radps)) {
    scratch->yaw_rate = ego.yaw_rate_sanitize_result_radps;
  }
  return scratch;
}

PlannerSwayContext BuildSwayContext(const Frame& frame,
                                    const PlanningMonitorConfig& config,
                                    const EgoGeometryConfig& ego_geometry,
                                    bool lane_change_intent_active,
                                    bool suppress_type_a) {
  PlannerSwayContext context;
  context.ego_front_offset_m = ego_geometry.ego_front_offset_m;
  context.ego_rear_offset_m = ego_geometry.ego_rear_offset_m;
  context.ego_half_width_m = ego_geometry.ego_half_width_m;

  context.lane_change_intent_active = lane_change_intent_active;
  context.suppress_type_a = suppress_type_a;

  const auto& primary = frame.primary_driver_model();
  context.planning_path = SelectSwayPlanningPath(primary);
  EgoState motion_ego;
  const EgoState* ego_state =
      EgoStateForMotionKappa(frame.ego_model(), &motion_ego);
  double path_kappa = 0.0;
  if (ResolveSwayPeakPathKappa(context.planning_path, ego_state,
                               config.sway_curve_kappa_look_ahead_sec,
                               &path_kappa)) {
    context.path_kappa = path_kappa;
    context.path_kappa_valid = true;
  }
  return context;
}

bool ShouldSuppressRoadDepartureForToll(const SceneContext& scene,
                                        const PlanningMonitorConfig& config) {
  const auto& toll = scene.toll_station;
  if (toll.state == SceneState::ON) {
    return true;
  }
  if (toll.state != SceneState::APPROACH && toll.state != SceneState::EXIT) {
    return false;
  }
  if (!toll.distance_valid || !std::isfinite(toll.distance_m)) {
    return false;
  }
  const double buffer = std::max(0.0, config.road_departure_toll_buffer_m);
  return toll.distance_m <= buffer;
}

// Second-smallest curvature radius over the ego-lane centerline ahead.
// A time-based window keeps the curve visible at low speed; the second-smallest
// sub-window rejects a single lane-junction outlier while still picking up the
// tight part of the curve.
double CurveRadiusSecondSmallestM(
    const std::vector<WorldModelTrajectoryPoint>& path, double speed_mps,
    const RoadDepartureCurveGateConfig& config, bool* valid,
    int* inside_side) {
  if (valid != nullptr) {
    *valid = false;
  }
  if (inside_side != nullptr) {
    *inside_side = 0;
  }
  if (path.size() < 4 || config.sub_window_m <= 0.0) {
    return 0.0;
  }
  std::vector<double> s(path.size(), 0.0);
  std::vector<double> theta(path.size(), 0.0);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
    const double ds = std::hypot(dx, dy);
    if (!std::isfinite(ds) || ds <= 1.0e-6) {
      s[i] = s[i - 1];
      theta[i] = theta[i - 1];
      continue;
    }
    s[i] = s[i - 1] + ds;
    theta[i] = std::atan2(dy, dx);
  }
  // theta[0] is the lane tangent at the ego, not the ego heading: use the first
  // non-degenerate segment so a lane offset does not look like curvature.
  for (std::size_t i = 1; i < theta.size(); ++i) {
    if (s[i] > s[i - 1] + 1.0e-6 && std::isfinite(theta[i])) {
      theta.front() = theta[i];
      break;
    }
  }
  const double total_s = s.back();
  if (!std::isfinite(total_s) || total_s < config.sub_window_m) {
    return 0.0;
  }
  const double lookahead_m = std::min(
      config.max_lookahead_m,
      std::max(config.min_lookahead_m, speed_mps * config.lookahead_sec));
  const double window_m = std::min(total_s, lookahead_m);
  if (window_m < config.sub_window_m) {
    return 0.0;
  }
  const auto theta_at = [&](double target_s) {
    if (target_s <= 0.0) {
      return theta.front();
    }
    if (target_s >= total_s) {
      return theta.back();
    }
    std::size_t hi = 1;
    while (hi < s.size() && s[hi] < target_s) {
      ++hi;
    }
    const double s0 = s[hi - 1];
    const double s1 = s[hi];
    const double ratio = s1 > s0 ? (target_s - s0) / (s1 - s0) : 0.0;
    const double a = theta[hi - 1];
    const double b = theta[hi];
    return a + ratio * std::atan2(std::sin(b - a), std::cos(b - a));
  };
  std::vector<double> radii;
  const double step_m = std::max(1.0, config.sub_window_m * 0.5);
  for (double start_s = 0.0;
       start_s + config.sub_window_m <= window_m + 1.0e-9;
       start_s += step_m) {
    const double theta0 = theta_at(start_s);
    const double theta1 = theta_at(start_s + config.sub_window_m);
    const double dtheta =
        std::fabs(std::atan2(std::sin(theta1 - theta0),
                             std::cos(theta1 - theta0)));
    if (!std::isfinite(dtheta)) {
      continue;
    }
    radii.push_back(dtheta < 1.0e-4 ? 1.0e9 : config.sub_window_m / dtheta);
  }
  if (radii.empty()) {
    return 0.0;
  }
  std::sort(radii.begin(), radii.end());
  // n>=3: second smallest rejects one junction outlier; n<3: smallest.
  const std::size_t index = radii.size() >= 3 ? 1 : 0;
  double radius_m = radii[index];
  // Whole-window net turn as a second, much smoother estimate. At low speed the
  // window is only min_lookahead_m long, so there are very few sub-windows and
  // the second-smallest value jumps between frames as the boundary/lane points
  // are resampled around the ego. That flicker kept resetting the gate's
  // enter confirmation, so the gate stayed unarmed (reason "curve_gate=arming")
  // on the very frames the predicted channel escalated and armed ELKA. The net
  // turn over the whole window is monotone in the mean curvature, so taking the
  // smaller of the two keeps the gate at least as sensitive as before while
  // removing the entry flicker. A straight path stays >> enter_radius_m and an
  // S-curve still falls back to the sub-window value.
  const double net_dtheta =
      std::atan2(std::sin(theta_at(window_m) - theta_at(0.0)),
                 std::cos(theta_at(window_m) - theta_at(0.0)));
  if (std::isfinite(net_dtheta) && std::fabs(net_dtheta) > 1.0e-4) {
    const double net_radius_m = window_m / std::fabs(net_dtheta);
    if (std::isfinite(net_radius_m) && net_radius_m > 0.0) {
      radius_m = std::min(radius_m, net_radius_m);
    }
    if (inside_side != nullptr) {
      *inside_side = net_dtheta > 0.0 ? 1 : -1;
    }
  }
  if (valid != nullptr) {
    *valid = true;
  }
  return radius_m;
}

// Radius of the arc the ego's own yaw rate describes: R = v / |yaw rate|.
// The predicted road-departure channel extrapolates exactly this yaw rate, so
// a gate that only looks at the EM lane pick can report "straight" (a
// mis-picked lane center yields R in the hundreds of metres) on the very frame
// the prediction escalates an inner-corner cut seconds ahead.
bool MotionRadiusM(const EgoModel& ego,
                   const RoadDepartureCurveGateConfig& config,
                   double* radius_m, int* inside_side) {
  if (radius_m == nullptr || !ego.HasYawRatePredictedTrajectory()) {
    return false;
  }
  const double speed_mps = std::fabs(ego.SpeedMpsOr(0.0));
  if (!std::isfinite(speed_mps) ||
      speed_mps < config.motion_min_speed_mps) {
    return false;
  }
  // Same filtered yaw rate the yaw-rate predicted trajectory is built from.
  double yaw_rate_radps = ego.yaw_rate_sanitize_ema_radps;
  if (!std::isfinite(yaw_rate_radps)) {
    yaw_rate_radps = ego.yaw_rate_sanitize_result_radps;
  }
  if (!ego.yaw_rate_sanitize_valid || ego.yaw_rate_sanitize_clamped ||
      !std::isfinite(yaw_rate_radps) || std::fabs(yaw_rate_radps) < 1.0e-4) {
    return false;
  }
  const double radius = speed_mps / std::fabs(yaw_rate_radps);
  if (!std::isfinite(radius) || radius <= 0.0) {
    return false;
  }
  *radius_m = radius;
  if (inside_side != nullptr) {
    // Positive yaw rate turns left, so the inside of the turn is the left side.
    *inside_side = yaw_rate_radps > 0.0 ? 1 : -1;
  }
  return true;
}

// Tightest planning-path curvature radius within the window starting at the
// ego. Planning kappa is the geometry the ego is about to drive, independent of
// which EM lane the curve gate managed to pick.
bool PlanningPathRadiusM(const EgoModel& ego, double window_m,
                         double* radius_m, int* inside_side) {
  if (radius_m == nullptr || !ego.HasPathGeometry()) {
    return false;
  }
  double best_radius_m = std::numeric_limits<double>::infinity();
  int best_inside_side = 0;
  for (const auto& point : ego.PredictedTrajectory().path_points) {
    if (!std::isfinite(point.s) || point.s < 0.0 || point.s > window_m ||
        !std::isfinite(point.kappa)) {
      continue;
    }
    const double abs_kappa = std::fabs(point.kappa);
    const double radius = abs_kappa > 1.0e-9 ? 1.0 / abs_kappa : 1.0e9;
    if (radius < best_radius_m) {
      best_radius_m = radius;
      // Positive kappa turns left, so the inside of the turn is the left side.
      best_inside_side = point.kappa > 0.0 ? 1 : (point.kappa < 0.0 ? -1 : 0);
    }
  }
  if (!std::isfinite(best_radius_m)) {
    return false;
  }
  *radius_m = best_radius_m;
  if (inside_side != nullptr) {
    *inside_side = best_inside_side;
  }
  return true;
}

// Build a path from a world-model lane line, anchored at the ego. The line
// must exist and have at least four usable points. Boundary lines can drop
// virtual segments (crossable |l| beyond the real road edge).
bool BuildPathFromLine(const Frame& frame, const std::string& line_id,
                       const std::string& line_type, bool filter_virtual,
                       std::vector<WorldModelTrajectoryPoint>* path) {
  if (path == nullptr || !frame.world_model().has_lane_lines) {
    return false;
  }
  const WorldModelLaneLine* selected = nullptr;
  for (const auto& line : frame.world_model().lane_lines) {
    if (line.id == line_id && line.type == line_type) {
      selected = &line;
      break;
    }
  }
  if (selected == nullptr || selected->points.size() < 4) {
    return false;
  }
  bool any_typed = false;
  for (const auto& point : selected->points) {
    any_typed = any_typed || point.has_boundary_type;
  }
  std::size_t nearest = 0;
  double best_distance2 = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < selected->points.size(); ++i) {
    const auto& point = selected->points[i];
    if (filter_virtual && any_typed && point.has_boundary_type &&
        point.boundary_type == 4) {
      continue;
    }
    const double distance2 = point.x * point.x + point.y * point.y;
    if (distance2 < best_distance2) {
      best_distance2 = distance2;
      nearest = i;
    }
  }
  if (best_distance2 == std::numeric_limits<double>::max()) {
    return false;
  }
  // Keep one point behind the ego so the first segment carries the lane
  // tangent at the ego station, then walk forward.
  std::size_t start = nearest;
  if (start > 0) {
    const auto& previous = selected->points[start - 1];
    const bool previous_virtual =
        filter_virtual && any_typed && previous.has_boundary_type &&
        previous.boundary_type == 4;
    if (!previous_virtual) {
      --start;
    }
  }
  path->clear();
  for (std::size_t i = start; i < selected->points.size(); ++i) {
    const auto& point = selected->points[i];
    if (filter_virtual && any_typed && point.has_boundary_type &&
        point.boundary_type == 4) {
      continue;
    }
    WorldModelTrajectoryPoint trajectory_point;
    trajectory_point.x = point.x;
    trajectory_point.y = point.y;
    path->push_back(trajectory_point);
  }
  return path->size() >= 4;
}

// Lane-geometry fallback when the ego lane centerline is missing:
//   lane center -> planning lane reference.
// Returns 0 when neither is usable; the caller then tries the 4 s projection
// and, only after that, the road boundary.
int BuildLaneGeometryPath(const Frame& frame, int lane_id,
                          std::vector<WorldModelTrajectoryPoint>* path) {
  if (lane_id <= 0) {
    return 0;
  }
  const std::string suffix = std::to_string(lane_id);
  if (BuildPathFromLine(frame, "lane_center_" + suffix, "LANE_CENTER", false,
                        path)) {
    return 1;
  }
  if (BuildPathFromLine(frame, "reference_line_" + suffix,
                        "REFERENCE_LINE_LANE", false, path)) {
    return 2;
  }
  return 0;
}

// Reject a world-model lane center that is not plausibly the ego's own lane.
// One lane width, not half: in a curve the ego is routinely offset from the
// centerline it belongs to, and a lane center picked one lane over still has
// the curvature of the road ahead (a wrong pick only ends up as a wrong
// inside_side, which disables the cap instead of misapplying it).
constexpr double kCurveGateMaxLaneCenterOffsetM = 5.0;

// "lane_center_<id>" -> id. Lane centers are the only geometry the curve gate
// may consume without further checks; anything else keeps its old fallback.
bool ParseLaneCenterId(const std::string& id, int* lane_id) {
  if (lane_id == nullptr) {
    return false;
  }
  constexpr const char* kPrefix = "lane_center_";
  const std::string prefix(kPrefix);
  if (id.size() <= prefix.size() || id.compare(0, prefix.size(), prefix) != 0) {
    return false;
  }
  int value = 0;
  for (std::size_t i = prefix.size(); i < id.size(); ++i) {
    const char c = id[i];
    if (c < '0' || c > '9') {
      return false;
    }
    value = value * 10 + (c - '0');
  }
  if (value <= 0) {
    return false;
  }
  *lane_id = value;
  return true;
}

// Distance from the ego origin to a lane-center polyline, also considering the
// first segment extended behind the polyline start. EM lane centers are clipped
// at the ego's front bumper, so a pure point-to-segment distance reports the
// front overhang (6.5 m) even for the ego's own lane, which would reject every
// candidate.
double DistanceToLaneCenterExtension(
    const std::vector<WorldModelLanePoint>& points) {
  if (points.size() < 2) {
    return std::numeric_limits<double>::max();
  }
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 1; i < points.size(); ++i) {
    const double ax = points[i - 1].x;
    const double ay = points[i - 1].y;
    const double dx = points[i].x - ax;
    const double dy = points[i].y - ay;
    const double length2 = dx * dx + dy * dy;
    if (length2 < 1.0e-9) {
      continue;
    }
    const double t = -(ax * dx + ay * dy) / length2;
    if (t >= 0.0 && t <= 1.0) {
      best = std::min(best, std::hypot(ax + t * dx, ay + t * dy));
    }
  }
  const double ax = points[0].x;
  const double ay = points[0].y;
  const double dx = points[1].x - ax;
  const double dy = points[1].y - ay;
  const double length = std::hypot(dx, dy);
  if (length > 1.0e-6) {
    best = std::min(best, std::fabs(dx * ay - dy * ax) / length);
  }
  return best;
}

// Ego lane id for the curve gate geometry.
//
// EgoModel::has_ego_lane_id is only set when the primary-driver lane-centerline
// selection succeeds. EM can still publish usable lane_center_* geometry when
// that selection fails (e.g. selected_points=0 on a platoon-follow reference),
// and treating that as "no lane id" dropped the radius estimate onto the noisy
// road boundary, where it flicks between curve and straight and never arms.
// Fall back to the world-model lane center closest to the ego instead.
int ResolveCurveGateLaneId(const Frame& frame) {
  const auto& ego = frame.ego_model();
  if (ego.HasEgoLaneId() && ego.EgoLaneId() > 0) {
    return ego.EgoLaneId();
  }
  if (!frame.world_model().has_lane_lines) {
    return 0;
  }
  int best_id = 0;
  double best_offset_m = std::numeric_limits<double>::max();
  for (const auto& line : frame.world_model().lane_lines) {
    if (line.type != "LANE_CENTER" || line.points.size() < 4) {
      continue;
    }
    int lane_id = 0;
    if (!ParseLaneCenterId(line.id, &lane_id)) {
      continue;
    }
    const double offset_m = DistanceToLaneCenterExtension(line.points);
    if (offset_m < best_offset_m) {
      best_offset_m = offset_m;
      best_id = lane_id;
    }
  }
  return best_offset_m <= kCurveGateMaxLaneCenterOffsetM ? best_id : 0;
}

// Last-resort road-edge fallback; the boundary is noisy and may be virtual, so
// it is only used when no lane geometry exists at all.
int BuildBoundaryPath(const Frame& frame,
                      std::vector<WorldModelTrajectoryPoint>* path) {
  if (BuildPathFromLine(frame, "right_road_boundary", "RIGHT_ROAD_BOUNDARY",
                        true, path)) {
    return 3;
  }
  if (BuildPathFromLine(frame, "left_road_boundary", "LEFT_ROAD_BOUNDARY",
                        true, path)) {
    return 4;
  }
  return 0;
}

}  // namespace

PlanningMonitorTask::PlanningMonitorTask(
  const std::shared_ptr<DependencyInjector>& injector)
    : Task(injector) {
  name_ = "PlanningBehaviorDiagnosticsTask";
}

bool PlanningMonitorTask::Init() { return true; }

void PlanningMonitorTask::Reset() {
  sway_check_.Reset();
  crosslane_check_.Reset();
  hard_steering_check_.Reset();
  road_departure_check_.Reset();
  sway_hold_.Reset();
  sway_brake_hold_.Reset();
  crosslane_hold_.Reset();
  hard_steering_hold_.Reset();
  road_departure_hold_.Reset();
  curve_gate_ = CurveGateState{};
  toll_hold_ = TollScenarioHold{};
}

// Planning runs the toll gate as its own scenario, so a plaza does not need the
// map mark to be recognised: the AVM road boundary is delivered right beside the
// body there and the corridor leaves ELKA nowhere to steer to. The verdict is
// held for `road_departure_toll_buffer_m` after the scenario ends so the queue
// and the stop at the booth stay covered.
bool PlanningMonitorTask::UpdateTollScenarioHold(
    const Frame& frame, const PlanningMonitorConfig& config,
    double topic_timeout_sec, bool* in_scenario) {
  if (in_scenario != nullptr) {
    *in_scenario = false;
  }
  if (!config.road_departure_suppress_in_toll_scenario_enabled) {
    toll_hold_ = TollScenarioHold{};
    return false;
  }
  const auto& input = frame.input_snapshot();
  const bool fresh = input.planning_snapshot.has_message &&
                     input.planning.received &&
                     frame.timestamp_sec() -
                             input.planning.last_receive_time_sec <=
                         std::max(0.0, topic_timeout_sec);
  // A planning message that is missing or stale is not evidence about the
  // scenario, and holding the suppression through it would keep a real
  // departure blind for as long as the topic stays down.
  if (!fresh) {
    toll_hold_ = TollScenarioHold{};
    return false;
  }
  const double now_sec = frame.timestamp_sec();
  const double dt_sec =
      toll_hold_.last_timestamp_sec >= 0.0
          ? std::max(0.0, now_sec - toll_hold_.last_timestamp_sec)
          : 0.0;
  toll_hold_.last_timestamp_sec = now_sec;
  if (input.planning_snapshot.scenario_type == kPlanningScenarioTollGate) {
    toll_hold_.active = true;
    toll_hold_.traveled_m = 0.0;
    if (in_scenario != nullptr) {
      *in_scenario = true;
    }
    return true;
  }
  if (!toll_hold_.active) {
    return false;
  }
  toll_hold_.traveled_m +=
      std::max(0.0, frame.ego_model().SpeedMpsOr(0.0)) * dt_sec;
  if (toll_hold_.traveled_m >
      std::max(0.0, config.road_departure_toll_buffer_m)) {
    toll_hold_ = TollScenarioHold{};
    toll_hold_.last_timestamp_sec = now_sec;
    return false;
  }
  return true;
}

bool PlanningMonitorTask::UpdateCurveGate(
    const Frame& frame, const RoadDepartureCurveGateConfig& config) {
  if (!config.enabled) {
    curve_gate_ = CurveGateState{};
    return false;
  }
  const double now = frame.timestamp_sec();
  const auto& ego = frame.ego_model();
  // Resolve the ego lane even when the primary-driver lane-centerline selection
  // failed: EM still publishes lane_center_* geometry the gate can use.
  const int lane_id = ResolveCurveGateLaneId(frame);
  if (lane_id > 0 &&
      (!curve_gate_.has_lane_id || lane_id != curve_gate_.lane_id)) {
    if (curve_gate_.has_lane_id) {
      curve_gate_.lane_id_change_sec = now;
      // No inside/outside decision on stale geometry: allow ELKA during the
      // hand-over instead of suppressing on the wrong side.
      curve_gate_.inside_side = 0;
    }
    curve_gate_.has_lane_id = true;
    curve_gate_.lane_id = lane_id;
  }
  // Hold the previous state while the lane-centerline selector hands over.
  if (curve_gate_.lane_id_change_sec >= 0.0 &&
      now - curve_gate_.lane_id_change_sec < config.lane_id_settle_sec) {
    return curve_gate_.active;
  }
  bool valid = false;
  double radius_m = 0.0;
  int geometry_source = 0;
  std::vector<WorldModelTrajectoryPoint> geometry_path;
  geometry_source = BuildLaneGeometryPath(frame, lane_id, &geometry_path);
  if (geometry_source != 0) {
    radius_m = CurveRadiusSecondSmallestM(
        geometry_path, ego.SpeedMpsOr(0.0), config, &valid,
        &curve_gate_.inside_side);
  }
  if (!valid && ego.HasEgoLaneCenterlineTrajectory()) {
    radius_m = CurveRadiusSecondSmallestM(
        ego.EgoLaneCenterlineTrajectory(), ego.SpeedMpsOr(0.0), config,
        &valid, &curve_gate_.inside_side);
    geometry_source = 5;  // 4 s projected trajectory
  }
  if (!valid) {
    geometry_source = BuildBoundaryPath(frame, &geometry_path);
    if (geometry_source != 0) {
      radius_m = CurveRadiusSecondSmallestM(
          geometry_path, ego.SpeedMpsOr(0.0), config, &valid,
          &curve_gate_.inside_side);
    }
  }
  // Extra radius sources built from the ego's own motion and from the planning
  // path: the geometry that is actually tightest ahead, not the EM lane pick.
  // A stale or mis-picked lane center made the gate report a straight road
  // (r=1386 m from a lane whose curvature had nothing to do with the driven
  // path) on the frame the yaw-rate prediction escalated a 0.16 m inner-corner
  // cut to IMMINENT and armed ELKA. The tightest source wins and brings its own
  // inside side, so the gate can never disagree with the geometry that triggers
  // the prediction.
  double extra_radius_m = std::numeric_limits<double>::infinity();
  int extra_inside_side = 0;
  int extra_source = 0;
  const auto consider_extra = [&](double radius, int inside_side, int source) {
    if (!std::isfinite(radius) || radius <= 0.0) {
      return;
    }
    if (radius < extra_radius_m) {
      extra_radius_m = radius;
      extra_inside_side = inside_side;
      extra_source = source;
    }
  };
  if (config.use_planning_path_radius) {
    const double gate_window_m =
        std::min(config.max_lookahead_m,
                 std::max(config.min_lookahead_m,
                          std::fabs(ego.SpeedMpsOr(0.0)) *
                              config.lookahead_sec));
    double radius = 0.0;
    int inside_side = 0;
    if (PlanningPathRadiusM(ego, gate_window_m, &radius, &inside_side)) {
      consider_extra(radius, inside_side, 6);
    }
  }
  if (config.use_motion_radius) {
    double radius = 0.0;
    int inside_side = 0;
    if (MotionRadiusM(ego, config, &radius, &inside_side)) {
      consider_extra(radius, inside_side, 7);
    }
  }
  // Both extra sources are instantaneous, so require them to hold for a few
  // frames: one noisy yaw-rate sample must not arm the gate and swallow a real
  // escalation. The lane-geometry sources keep their own hysteresis below.
  if (extra_source != 0 && extra_radius_m < config.enter_radius_m) {
    ++curve_gate_.extra_curve_frames;
  } else {
    curve_gate_.extra_curve_frames = 0;
    extra_source = 0;
  }
  const std::size_t extra_confirm_frames =
      std::max<std::size_t>(1, config.extra_confirm_frames);
  if (extra_source != 0 &&
      curve_gate_.extra_curve_frames >= extra_confirm_frames &&
      (valid ? extra_radius_m < radius_m : true)) {
    valid = true;
    radius_m = extra_radius_m;
    curve_gate_.inside_side = extra_inside_side;
    geometry_source = extra_source;
  }
  if (valid) {
    curve_gate_.source = geometry_source;
    curve_gate_.radius_valid = true;
    curve_gate_.radius_m = radius_m;
  }
  if (!valid) {
    // Do not default to "curve" when the centerline is missing: keep the last
    // state briefly, then clear so ELKA is not suppressed by bad data.
    curve_gate_.inside_side = 0;
    curve_gate_.radius_valid = false;
    if (curve_gate_.last_valid_sec >= 0.0 &&
        now - curve_gate_.last_valid_sec <= config.invalid_hold_sec) {
      return curve_gate_.active;
    }
    curve_gate_ = CurveGateState{};
    return false;
  }
  curve_gate_.last_valid_sec = now;
  // Hysteresis. Arming progress must survive single-frame noise: the gate is
  // advisory (it only caps a predicted-only corner cut at WARNING) while ELKA
  // arms on the first IMMINENT frame with no confirmation of its own. Clearing
  // enter_since_sec on every dead-band or one-frame straight sample therefore
  // kept the gate stuck in "arming" exactly while a real curve was starting.
  // Only a straight reading that persists for exit_hold_sec drops the progress.
  if (radius_m > config.exit_radius_m) {
    if (curve_gate_.exit_since_sec < 0.0) {
      curve_gate_.exit_since_sec = now;
    }
  } else {
    curve_gate_.exit_since_sec = -1.0;
  }
  const bool straight_confirmed =
      curve_gate_.exit_since_sec >= 0.0 &&
      now - curve_gate_.exit_since_sec + 1.0e-6 >= config.exit_hold_sec;
  if (straight_confirmed) {
    curve_gate_.enter_since_sec = -1.0;
    curve_gate_.active = false;
    return curve_gate_.active;
  }
  if (radius_m < config.enter_radius_m) {
    if (curve_gate_.enter_since_sec < 0.0) {
      curve_gate_.enter_since_sec = now;
    }
    if (!curve_gate_.active &&
        now - curve_gate_.enter_since_sec + 1.0e-6 >= config.enter_hold_sec) {
      curve_gate_.active = true;
    }
  }
  return curve_gate_.active;
}

void PlanningMonitorTask::FillRoadDepartureDebug(
    Frame* frame, bool gate_active, const std::string& cap_reason,
    const PlanningMonitorCheckResult& reported, bool toll_suppressed,
    bool toll_in_scenario) const {
  if (frame == nullptr) {
    return;
  }
  auto* debug = frame->mutable_road_departure_debug();
  const auto& road_departure_config =
      injector_->internal()->config().planning_monitor;
  debug->gate_enabled = road_departure_config.road_departure_curve_gate.enabled;
  debug->gate_active = gate_active;
  debug->radius_valid = curve_gate_.radius_valid;
  debug->radius_m = curve_gate_.radius_m;
  debug->lane_id = curve_gate_.lane_id;
  debug->has_lane_id = curve_gate_.has_lane_id;
  debug->geometry_source = curve_gate_.source;
  debug->inside_side = curve_gate_.inside_side;
  debug->capped = cap_reason == "ok";
  debug->cap_reason = cap_reason;
  const double now = frame->timestamp_sec();
  debug->arming_sec = curve_gate_.enter_since_sec >= 0.0 && !gate_active
                          ? std::max(0.0, now - curve_gate_.enter_since_sec)
                          : 0.0;
  const auto& untrust = road_departure_check_.leader_untrust();
  debug->leader_untrust_enabled = untrust.enabled;
  debug->leader_valid = untrust.leader_valid;
  debug->leader_x_m = untrust.leader_x_m;
  debug->leader_y_m = untrust.leader_y_m;
  debug->geometry_untrusted = reported.boundary_geometry_untrusted;
  debug->platoon_plan_hug = reported.platoon_follow_plan_hug;
  debug->narrow_corridor = reported.narrow_corridor_no_escape;
  debug->narrow_clearance_valid = reported.narrow_corridor_clearance_valid;
  debug->narrow_left_room_m = reported.narrow_left_room_m;
  debug->narrow_right_room_m = reported.narrow_right_room_m;
  const auto& lane_quality_world = frame->world_model();
  debug->lane_quality_gate_enabled =
      road_departure_config.road_departure_lane_quality_untrust_enabled;
  debug->lane_quality_untrusted =
      debug->lane_quality_gate_enabled &&
      lane_quality_world.lane_marking_quality_invalid;
  debug->lane_mark_count = lane_quality_world.lane_mark_count;
  debug->lane_mark_invalid_count = lane_quality_world.lane_mark_invalid_count;
  debug->toll_suppressed = toll_suppressed;
  debug->toll_scenario = toll_in_scenario;
  // Planning-trajectory cross-check
  debug->plan_cross_check_enabled =
      road_departure_config.road_departure_plan_cross_check_enabled;
  debug->plan_available = reported.plan_trajectory_available;
  debug->plan_risk = reported.plan_trajectory_risk;
  debug->plan_ttc_sec = reported.plan_ttc_sec;
  debug->plan_exceed_m = reported.plan_exceed_m;
  debug->escalate_deferred = reported.plan_clear_deferred;
  debug->severity_capped_at_imminent = reported.cap_severity_at_imminent;
  // Yaw-rate channel of this frame. The reported predicted_ttc_sec is cleared
  // on a delayed frame, so the raw values are published separately: without
  // them a "plan clear" frame looks like it had no TTC at all.
  debug->predicted_hit = reported.raw_predicted_hit;
  debug->predicted_ttc_sec = reported.raw_predicted_ttc_sec;
  debug->predicted_exceed_m = reported.raw_predicted_exceed_m;
  debug->predicted_escalation_ttc_sec =
      std::isfinite(reported.predicted_ttc_sec) ? reported.predicted_ttc_sec
                                                : 1.0e9;
  debug->current_body_hit = reported.current_body_hit;
  // Publish the tracking error that gated the trust decision, so a frame where
  // the plan was clear but ignored can be explained from the log.
  const auto& primary_driver = frame->primary_driver_model();
  debug->plan_tracking_ok = primary_driver.HasControlAdjustedPlanningTrajectory() &&
      primary_driver.HasTrackingError() &&
      std::isfinite(primary_driver.tracking_lateral_error_m) &&
      std::fabs(primary_driver.tracking_lateral_error_m) <=
          std::max(0.0, road_departure_config
                            .road_departure_plan_trust_max_tracking_error_m);
  if (primary_driver.HasTrackingError() &&
      std::isfinite(primary_driver.tracking_lateral_error_m)) {
    debug->plan_tracking_error_m = primary_driver.tracking_lateral_error_m;
  }
  // Report the left side when both are untrusted: it is the rarer case and the
  // window fields then still identify which side produced the decision.
  const int reported_side = untrust.valid[kBoundarySideLeft]
                                ? kBoundarySideLeft
                                : kBoundarySideRight;
  if (untrust.valid[reported_side]) {
    debug->leader_untrust_side =
        reported_side == kBoundarySideLeft ? "left" : "right";
    debug->leader_untrust_begin_m = untrust.s_begin_m[reported_side];
    debug->leader_untrust_end_m = untrust.s_end_m[reported_side];
    debug->leader_untrust_beyond_m = untrust.leader_beyond_m[reported_side];
  }
}

void PlanningMonitorTask::RecordIssue(
    const PlanningMonitorCheckResult& result, Frame* frame) const {
  if (frame == nullptr || !result.triggered) {
    return;
  }
  ModelIssue issue;
  issue.code = result.code;
  issue.reason = result.reason;
  issue.target_id = result.target_id;
  issue.metric_name = result.metric_name;
  issue.metric_value = result.metric;
  issue.metric_unit = result.metric_unit;
  issue.duration_sec = result.duration_sec;
  frame->mutable_primary_driver_model()->issues.emplace_back(
      std::move(issue));
  RiskType type = RiskType::UNKNOWN;
  int oscillation_count = 0;
  RiskSeverity severity = RiskSeverity::WARNING;
  if (result.code == "PLANNER_SWAY") {
    type = RiskType::EGO_SWAY;
    oscillation_count = static_cast<int>(std::lround(result.metric));
    if (result.brake_triggered &&
        injector_->internal()->config().planning_monitor.sway_upgrade_enabled) {
      severity = RiskSeverity::IMMINENT;
    }
  } else if (result.code == "PLANNER_CROSSLANE") {
    type = RiskType::EGO_CROSSLANE;
  } else if (result.code == "VEHICLE_HARD_STEERING") {
    type = RiskType::EGO_HARD_STEERING;
  } else if (result.code == "PLANNER_ROAD_DEPARTURE") {
    type = RiskType::EGO_ROAD_DEPARTURE;
    // Use predicted TTC from freespace_prediction to set severity.
    // The prediction detects future road-boundary departure via yaw-rate
    // trajectory projection before the vehicle physically reaches the edge.
    const auto& config = injector_->internal()->config();
    const auto& elka = config.elka;
    if (config.planning_monitor.road_departure_upgrade_enabled &&
        std::isfinite(result.predicted_ttc_sec) &&
        result.predicted_ttc_sec < 100.0) {
      if (result.predicted_ttc_sec < elka.prediction_critical_ttc_sec) {
        severity = RiskSeverity::CRITICAL;
      } else if (result.predicted_ttc_sec < elka.prediction_imminent_ttc_sec) {
        severity = RiskSeverity::IMMINENT;
      }
    }
    // The LEAD vehicle is already well beyond this side's measured road
    // boundary, so that edge cannot be a real road edge ahead (map -> no-map
    // transition: planner follows the LEAD reference while perception still
    // carries the previous map branch). Keep the HMI alarm, never escalate:
    // ELKA requires IMMINENT and therefore cannot arm on an impossible edge.
    // The platoon-follow plan-hug caps the same way: a low-speed follower that
    // is faithfully executing a plan which itself crosses the edge is doing the
    // commanded follow behaviour, not an unintended road exit.
    if ((result.boundary_geometry_untrusted || result.platoon_follow_plan_hug) &&
        static_cast<int>(severity) > static_cast<int>(RiskSeverity::WARNING)) {
      severity = RiskSeverity::WARNING;
    }
    // The planning trajectory was the safer verdict on this predicted-only hit,
    // so the departure may still arm ELKA but must not reach CRITICAL: CRITICAL
    // raises the ELKA target-l slew to the escape rate, which is only justified
    // when the plan also predicts the departure.
    if (result.cap_severity_at_imminent &&
        static_cast<int>(severity) > static_cast<int>(RiskSeverity::IMMINENT)) {
      severity = RiskSeverity::IMMINENT;
    }
  }
  if (type != RiskType::UNKNOWN) {
    frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(
        BuildEgoPlanningEvidence(type, result.reason, result.side,
                                 result.metric_name, result.metric,
                                 result.metric_unit, result.duration_sec,
                                 oscillation_count, severity));
  }
}

PlanningMonitorCheckResult PlanningMonitorTask::HoldIssue(
    TriggeredIssueHold<PlanningMonitorCheckResult>* hold,
    const PlanningMonitorCheckResult& raw, double timestamp_sec) {
  if (hold == nullptr || injector_ == nullptr) {
    return raw;
  }
  return hold->Apply(raw, timestamp_sec,
                     injector_->internal()->config().risk.min_alarm_hold_sec);
}

bool PlanningMonitorTask::Execute(Frame* frame, GuardianOutput* output) {
  (void)output;
  if (frame == nullptr || injector_ == nullptr) {
    return false;
  }
  const auto& guardian_config = injector_->internal()->config();
  const auto& config = guardian_config.planning_monitor;
  const double ego_half_width_m = guardian_config.ego_geometry.ego_half_width_m;
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* alarm = &alarms->road_departure_warn;
  alarm->active = false;
  alarms->ego_sway_warn.active = false;
  alarms->ego_sway_brake.active = false;
  alarms->ego_crosslane_warn.active = false;
  alarms->ego_hard_steering_warn.active = false;
  if (!config.enabled) {
    sway_hold_.Reset();
    sway_brake_hold_.Reset();
    crosslane_hold_.Reset();
    hard_steering_hold_.Reset();
    road_departure_hold_.Reset();
    return true;
  }

  const auto& world_model = frame->world_model();
  const auto& ego_model = frame->ego_model();
  const double timestamp_sec = frame->timestamp_sec();
  const double ego_speed_mps = ego_model.SpeedMpsOr(0.0);
  const bool ego_speed_ok = std::isfinite(ego_speed_mps) &&
                            ego_speed_mps > config.min_ego_speed_mps;
  const auto& chassis = ego_model.chassis;
  *frame->mutable_planner_sway_debug() = PlannerSwayDebug{};
  // Level-1 warn and level-2 brake, including their min-alarm hold, both
  // suppress the hard-steering alarm. The sway checker is reset below the
  // speed floor, but the hold is still advanced so a held sway alarm keeps
  // suppressing.
  // Shared with sway Type B/C and hard-steer: LC / turn signal / path residual.
  const auto& lane_deviation = guardian_config.lane_deviation;
  const bool lane_change_intent_active =
      lane_intent::ResolveLaneChangeIntentActive(
          *frame, lane_deviation.path_lateral_eps_m,
          lane_deviation.path_sample_s_min_m,
          lane_deviation.path_sample_s_max_m);
  bool sway_alarm_active = false;
  if (ego_speed_ok) {
    // Type A shares the platform HNP_CONTROL enter-grace with trajectory sanity.
    bool suppress_type_a = true;
    if (injector_ != nullptr && injector_->internal() != nullptr) {
      const HnpControlGraceStatus hnp_gate =
          injector_->internal()->hnp_control_grace_gate.Update(
              frame->input_snapshot(), timestamp_sec,
              guardian_config.planning_trajectory_sanity
                  .input_hnp_control_grace_sec);
      suppress_type_a = !hnp_gate.allow_evaluate;
    }
    const PlannerSwayContext sway_context = BuildSwayContext(
        *frame, config, guardian_config.ego_geometry,
        lane_change_intent_active, suppress_type_a);
    const auto sway = sway_check_.Check(
        timestamp_sec, ego_model, config, sway_context,
        frame->mutable_planner_sway_debug());
    if (!config.sway_upgrade_enabled) {
      sway_brake_hold_.Reset();
    }
    alarms->ego_sway_warn.active = sway.triggered;
    alarms->ego_sway_brake.active = sway.brake_triggered;
    if (sway.brake_triggered) {
      AWARN << "PlanningMonitorPlannerSwayBrake " << sway.reason;
    } else if (sway.triggered) {
      AWARN << "PlanningMonitorPlannerSway " << sway.reason;
    }
    PlanningMonitorCheckResult warn_raw = sway;
    PlanningMonitorCheckResult brake_raw = sway;
    brake_raw.triggered = sway.brake_triggered;
    const auto held_warn = HoldIssue(&sway_hold_, warn_raw, timestamp_sec);
    const auto held_brake =
        HoldIssue(&sway_brake_hold_, brake_raw, timestamp_sec);
    sway_alarm_active = held_warn.triggered || held_brake.triggered;
    if (held_brake.triggered) {
      auto issued = held_brake;
      issued.brake_triggered = true;
      RecordIssue(issued, frame);
    } else {
      RecordIssue(held_warn, frame);
    }
  } else {
    sway_check_.Reset();
    PlanningMonitorCheckResult quiet;
    const auto held_warn = HoldIssue(&sway_hold_, quiet, timestamp_sec);
    const auto held_brake = HoldIssue(&sway_brake_hold_, quiet, timestamp_sec);
    sway_alarm_active = held_warn.triggered || held_brake.triggered;
  }
  if (ShouldSkipCrosslaneInFollow(ego_model, config)) {
    crosslane_check_.Reset();
    crosslane_hold_.Reset();
    AINFO << "CheckPlanningPlannerCrosslane leader_vehicle_mode is "
             "TRAJECTORY_FOLLOW";
  } else if (!ego_speed_ok) {
    crosslane_check_.Reset();
  } else {
    const auto crosslane = crosslane_check_.Check(
        timestamp_sec, world_model, config, ego_half_width_m);
    alarms->ego_crosslane_warn.active = crosslane.triggered;
    RecordIssue(HoldIssue(&crosslane_hold_, crosslane, timestamp_sec), frame);
  }
  if (ego_model.HasState() || chassis.steer_angle_valid) {
    HardSteeringContext hard_context;
    const double wheel_base =
        pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
    hard_context.wheelbase_m =
        std::isfinite(wheel_base) && wheel_base >= 1.0 ? wheel_base : 5.9;
    const double steering_ratio =
        pnc::TruckConfigProvider::GetConfig().tractor_config().steer_ratio();
    hard_context.steering_ratio =
        std::isfinite(steering_ratio) && steering_ratio > 1.0e-3
            ? steering_ratio
            : 18.0;
    hard_context.lane_change_intent_active = lane_change_intent_active;
    EgoState motion_ego;
    const EgoState* ego_state =
        EgoStateForMotionKappa(ego_model, &motion_ego);
    const auto* planning_path =
        SelectSwayPlanningPath(frame->primary_driver_model());
    // Peak-|κ| for curve suppress / κ limit scales: same horizon as sway.
    double path_kappa = 0.0;
    if (ResolveSwayPeakPathKappa(planning_path, ego_state,
                                 config.sway_curve_kappa_look_ahead_sec,
                                 &path_kappa)) {
      hard_context.path_kappa = path_kappa;
      hard_context.path_kappa_valid = true;
    }
    // Near-|κ| for residual feedforward only (defaults to 1 s; ≤0 → shared
    // sway horizon so conf can fall back without a code fork).
    const double ff_look_ahead_sec =
        config.hard_steering_ff_kappa_look_ahead_sec > 0.0
            ? config.hard_steering_ff_kappa_look_ahead_sec
            : config.sway_curve_kappa_look_ahead_sec;
    double ff_kappa = 0.0;
    if (ResolveSwayPeakPathKappa(planning_path, ego_state, ff_look_ahead_sec,
                                 &ff_kappa)) {
      hard_context.ff_kappa = ff_kappa;
      hard_context.ff_kappa_valid = true;
    }
    const double hard_speed_mps =
        ego_model.SpeedMpsOr(ego_state != nullptr ? ego_state->speed_mps : 0.0);
    const bool safety_steering =
        injector_->internal()->HardSteeringSuppressed(timestamp_sec);
    const auto hard_steering = hard_steering_check_.Check(
        timestamp_sec, hard_speed_mps, chassis, config, &hard_context);
    if (safety_steering) {
      // The wheel rate is the safety command being followed. Drop the
      // accumulated timer so release does not inherit this interval.
      hard_steering_check_.Reset();
      hard_steering_hold_.Reset();
      if (hard_steering.triggered) {
        AWARN << "PlanningMonitorHardSteering suppressed by safety steering "
              << hard_steering.reason;
      }
    } else if (sway_alarm_active) {
      if (hard_steering.triggered) {
        AWARN << "PlanningMonitorHardSteering suppressed by sway "
              << hard_steering.reason;
      }
    } else {
      if (hard_steering.triggered) {
        AWARN << "PlanningMonitorHardSteering " << hard_steering.reason;
      }
      alarms->ego_hard_steering_warn.active = hard_steering.triggered;
      RecordIssue(HoldIssue(&hard_steering_hold_, hard_steering, timestamp_sec),
                  frame);
    }
  } else {
    hard_steering_check_.Reset();
  }
  PlanningMonitorCheckResult road_departure;
  const bool curve_gate_active =
      UpdateCurveGate(*frame, config.road_departure_curve_gate);
  const bool toll_by_map_mark =
      ShouldSuppressRoadDepartureForToll(world_model.scene_context, config);
  bool toll_in_scenario = false;
  const bool toll_by_scenario = UpdateTollScenarioHold(
      *frame, config, guardian_config.input.topic_timeout_sec,
      &toll_in_scenario);
  if (toll_by_map_mark || toll_by_scenario) {
    road_departure_check_.Reset();
    road_departure_hold_.Reset();
  } else if (!ego_speed_ok) {
    // Below the speed floor nothing is evaluated this frame, so the hold must
    // not keep the previous verdict alive either: it replays a real predicted
    // TTC, and that alone is enough to arm ELKA for min_alarm_hold_sec after the
    // monitor was intentionally switched off (a crawl below the floor then reads
    // as CRITICAL and requests the lateral-only brake floor). Same treatment as
    // the toll and disabled-config branches, which reset both.
    road_departure_check_.Reset();
    road_departure_hold_.Reset();
  } else {
    // The prediction report window must never fall below the ELKA arming
    // threshold, or a future departure could not escalate to IMMINENT and ELKA
    // could never arm. A non-positive window means "report any hit", so it is
    // left untouched.
    PlanningMonitorConfig check_config = config;
    if (check_config.road_departure_prediction_report_ttc_sec > 0.0) {
      check_config.road_departure_prediction_report_ttc_sec = std::max(
          check_config.road_departure_prediction_report_ttc_sec,
          guardian_config.elka.prediction_imminent_ttc_sec);
    }
    // Both channels are judged inside the same IMMINENT window: a planning hit
    // later than the TTC at which the yaw-rate channel escalates is as good as
    // no hit. Taken from the ELKA config so the two cannot drift apart.
    check_config.road_departure_plan_imminent_ttc_sec =
        guardian_config.elka.prediction_imminent_ttc_sec;
    // The planning trajectory is baked with collision_buffer_m +
    // planning_ego_buffer_add_m(speed), which is larger than the yaw-rate
    // prediction's buffer. Pass the real value so the cross-check and the
    // yaw-rate channel judge the true body outline on the same terms.
    road_departure = road_departure_check_.Check(
        *frame, check_config, ego_half_width_m,
        guardian_config.ego_geometry.collision_buffer_m,
        PlanningEgoCollisionBufferM(
            guardian_config, frame->ego_model().SpeedMpsOr(0.0)));
  }
  // Curve gate: a yaw-rate extrapolation in a curve predicts the inner body
  // corner crossing the inner boundary; for a long-wheelbase truck that is
  // normal cornering, not a departure. Cap only the predicted-only, small
  // exceed case at WARNING so ELKA cannot arm. The current-body channels and
  // the HMI alarm stay untouched, and a large predicted exceed still escalates.
  // Only the inside of the turn is capped: an outside-of-turn departure is a
  // real understeer/overshoot risk and must keep the normal escalation.
  //
  // The gate is applied AFTER the min-alarm hold on purpose. The hold keeps the
  // previous triggered payload for risk.min_alarm_hold_sec, including a real
  // predicted TTC. Capping the raw result only meant a frame that is alive
  // through the hold could still escalate to IMMINENT and re-arm ELKA even
  // though the gate had already armed. TriggeredIssueHold now also preserves
  // current_body_hit / exceed_m, so the gate judges the reported result without
  // ever capping a real current-body departure.
  PlanningMonitorCheckResult reported =
      HoldIssue(&road_departure_hold_, road_departure, timestamp_sec);
  // Radius marker: a frame log alone should tell an arming frame (R just below
  // enter_radius_m) from a straight road without a rebuild.
  const auto gate_radius_text = [this]() {
    if (curve_gate_.source == 0 || !std::isfinite(curve_gate_.radius_m)) {
      return std::string();
    }
    return std::string(" r=") +
           std::to_string(static_cast<long>(std::lround(curve_gate_.radius_m))) +
           "m";
  };
  const bool inside_side_departure =
      (curve_gate_.inside_side < 0 && reported.side == "right") ||
      (curve_gate_.inside_side > 0 && reported.side == "left");
  const bool predicted_departure =
      reported.triggered && reported.predicted_ttc_sec < 1.0e9 &&
      std::isfinite(reported.predicted_ttc_sec);
  std::string cap_reason = "off";
  if (curve_gate_active && inside_side_departure && predicted_departure &&
      !reported.current_body_hit &&
      std::fabs(reported.exceed_m) <
          config.road_departure_curve_gate.max_predicted_exceed_m) {
    reported.predicted_ttc_sec = 1.0e9;
    reported.metric_name = "curve_gate_predicted_exceed";
    reported.metric = reported.exceed_m;
    reported.metric_unit = "m";
    cap_reason = "ok";
    const char* source_name = "lane_center";
    if (curve_gate_.source == 2) {
      source_name = "reference_line";
    } else if (curve_gate_.source == 3) {
      source_name = "right_boundary";
    } else if (curve_gate_.source == 4) {
      source_name = "left_boundary";
    } else if (curve_gate_.source == 5) {
      source_name = "projected";
    } else if (curve_gate_.source == 6) {
      source_name = "planning_path";
    } else if (curve_gate_.source == 7) {
      source_name = "motion";
    }
    reported.reason += std::string(" curve_gate=on source=") + source_name +
                       gate_radius_text();
  } else if (config.road_departure_curve_gate.enabled && predicted_departure) {
    // Diagnostic marker: explains why the gate did not cap this departure.
    if (curve_gate_.source == 0) {
      cap_reason = "no_geometry";
    } else if (!curve_gate_active) {
      cap_reason = curve_gate_.enter_since_sec >= 0.0 ? "arming" : "off";
    } else if (!inside_side_departure) {
      cap_reason = "outside";
    } else if (reported.current_body_hit) {
      cap_reason = "body_hit";
    } else {
      cap_reason = "large_exceed";
    }
    reported.reason += (" curve_gate=" + cap_reason) + gate_radius_text();
  }
  FillRoadDepartureDebug(frame, curve_gate_active, cap_reason, reported,
                         toll_by_map_mark || toll_by_scenario,
                         toll_in_scenario);
  // A body-width corridor suppresses the road departure outright, not just its
  // escalation: with a measured edge on both sides of the body the alarm fires on
  // boundary noise on every pass and the driver has nothing to act on, and ELK
  // has no direction to steer to anyway. The debug block above stays filled (the
  // side clearances and the corridor marker are still in the frame) so a silent
  // passage is explainable, and the hold is cleared so nothing re-escalates when
  // the corridor opens again. Freespace and OCC-guardrail hits are never part of
  // this: a hard obstacle next to the body still alarms and still brakes.
  if (reported.narrow_corridor_no_escape) {
    road_departure_hold_.Reset();
    return true;
  }
  // Planning already refuses to build an EM road boundary when the ego lane
  // marking quality is invalid, because the boundary polyline and the lane
  // marks come from the same perception. safety_guardian used to ingest that
  // boundary unconditionally, so ELK armed on an edge planning had discarded.
  // Any lane_mark reporting MARKING_INVALID makes the whole boundary unusable
  // this frame: drop the departure outright (no alarm, no evidence, no ELKA, no
  // observer upgrade), including the freespace and OCC-guardrail channels,
  // which the narrow-corridor gate deliberately exempts. Both the consecutive
  // counter and the min-alarm hold are cleared so a stale hit cannot re-arm
  // once the quality recovers; the debug block above keeps the counts.
  if (config.road_departure_lane_quality_untrust_enabled &&
      world_model.lane_marking_quality_invalid) {
    road_departure_check_.Reset();
    road_departure_hold_.Reset();
    return true;
  }
  alarm->active = reported.triggered;
  RecordIssue(reported, frame);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
