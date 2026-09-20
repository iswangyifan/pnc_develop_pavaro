/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "virtual_scene/virtual_scene_engine.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/math/math_utils.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr int32_t kVirtualIdBase = 99991;
constexpr int32_t kPredictionFusionState = 5;  // fuod | lod
constexpr uint32_t kPrimaryDebugObstacle = 1;
constexpr double kPredictionHorizonSec = 4.0;
constexpr double kPredictionDtSec = 0.5;
constexpr double kStaticSpeedThresholdMps = 0.2;

int32_t ResolveFusionState(const VirtualSceneShape& shape) {
  int32_t value = kPredictionFusionState;
  if (shape.has_fusion_state()) {
    value = shape.fusion_state();
  }
  if (value < 0) {
    return 0;
  }
  if (value > 63) {
    return 63;
  }
  return value;
}

uint32_t ResolveDebugObstacle(const VirtualSceneShape& shape) {
  return shape.has_is_debug_obstacle() ? shape.is_debug_obstacle()
                                       : kPrimaryDebugObstacle;
}

pnc::PerceptionObstacle::Type AsObstacleType(uint32_t raw) {
  const int value = static_cast<int>(raw);
  if (pnc::PerceptionObstacle::Type_IsValid(value)) {
    return static_cast<pnc::PerceptionObstacle::Type>(value);
  }
  return pnc::PerceptionObstacle::UNKNOWN;
}

pnc::PerceptionObstacle::SubType AsObstacleSubType(uint32_t raw) {
  const int value = static_cast<int>(raw);
  if (pnc::PerceptionObstacle::SubType_IsValid(value)) {
    return static_cast<pnc::PerceptionObstacle::SubType>(value);
  }
  return pnc::PerceptionObstacle::ST_UNKNOWN;
}

double Clamp01(double value) {
  return std::max(0.0, std::min(1.0, value));
}

double Smoothstep(double ratio) {
  const double x = Clamp01(ratio);
  return x * x * (3.0 - 2.0 * x);
}

void AddOrientedBox(double x, double y, double heading, double length,
                    double width, pnc::PerceptionObstacle* obstacle) {
  const auto box = geometry::BuildOrientedBox({x, y}, heading, 0.5 * length,
                                              0.5 * width);
  obstacle->clear_polygon_point();
  for (const auto& corner : box) {
    auto* point = obstacle->add_polygon_point();
    point->set_x(corner.x);
    point->set_y(corner.y);
    point->set_z(0.0);
  }
}

void AddConstantVelocityTrajectory(double x, double y, double heading,
                                   double vx, double vy,
                                   pnc::PredictionObstacle* po) {
  auto* trajectory = po->add_prediction_trajectory();
  trajectory->set_probability(1.0);
  trajectory->set_maneuver_type(0);
  const double speed = std::hypot(vx, vy);
  const double theta = speed > 1.0e-6 ? std::atan2(vy, vx) : heading;
  for (double t = 0.0; t <= kPredictionHorizonSec + 1.0e-9; t += kPredictionDtSec) {
    auto* point = trajectory->mutable_trajectory()->add_trajectory_point();
    point->mutable_path_point()->set_x(x + vx * t);
    point->mutable_path_point()->set_y(y + vy * t);
    point->mutable_path_point()->set_theta(theta);
    point->set_v(speed);
    point->set_relative_time(t);
  }
}

double ResolveSpeedConfig(const VirtualSceneSpeed& speed, double ego_speed) {
  if (speed.mode() == VirtualSceneSpeed::ABSOLUTE) {
    return std::max(0.0, speed.absolute_mps());
  }
  return std::max(0.0, ego_speed + speed.delta_mps());
}

double ResolveActionSpeed(const VirtualSceneMotion& action, double ego_speed,
                          double fallback) {
  if (!action.has_speed()) {
    return fallback;
  }
  return ResolveSpeedConfig(action.speed(), ego_speed);
}

struct SpawnFramePose {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double speed = 0.0;
};

std::vector<const VirtualSceneMotion*> CollectActions(
    const VirtualSceneObject& object) {
  std::vector<const VirtualSceneMotion*> actions;
  if (object.action_size() > 0) {
    for (const auto& action : object.action()) {
      actions.push_back(&action);
    }
  } else if (object.action_line_size() > 0) {
    for (const auto& line : object.action_line()) {
      for (const auto& action : line.action()) {
        actions.push_back(&action);
      }
    }
  } else {
    actions.push_back(&object.motion());
  }
  return actions;
}

double ActionEndSec(const VirtualSceneObject& object) {
  double end_sec = 0.0;
  for (const auto* action : CollectActions(object)) {
    end_sec += std::max(0.0, action->duration_sec());
  }
  return end_sec;
}

bool UsesSpeedOverride(const VirtualSceneMotion& action) {
  const auto type = action.type();
  if (type == VirtualSceneMotion::MOVE_TO ||
      type == VirtualSceneMotion::ACCELERATE ||
      type == VirtualSceneMotion::BRAKE ||
      type == VirtualSceneMotion::STATIC_WORLD) {
    return false;
  }
  return true;
}

bool UsesLiveVehicleFrame(
    const std::vector<const VirtualSceneMotion*>& actions) {
  if (actions.empty()) {
    return false;
  }
  for (const auto* action : actions) {
    const auto type = action->type();
    if (type != VirtualSceneMotion::MOVE_TO &&
        type != VirtualSceneMotion::STATIC_WORLD) {
      return false;
    }
  }
  return true;
}

void InterpolateEgoPose(double spawn_x, double spawn_y, double spawn_heading,
                        const VirtualSceneEgoInput& now, double tau,
                        double age, double* x, double* y, double* heading) {
  const double u = age > 1.0e-9 ? std::max(0.0, std::min(1.0, tau / age)) : 0.0;
  *x = spawn_x + u * (now.world_x - spawn_x);
  *y = spawn_y + u * (now.world_y - spawn_y);
  const double dh = std::atan2(std::sin(now.world_heading - spawn_heading),
                               std::cos(now.world_heading - spawn_heading));
  *heading = spawn_heading + u * dh;
}

void TranslateAlongHeading(SpawnFramePose* pose, double distance) {
  pose->x += distance * std::cos(pose->heading);
  pose->y += distance * std::sin(pose->heading);
}

SpawnFramePose AdvanceLonSpeed(const SpawnFramePose& start, double accel,
                               double v_end, double dt) {
  SpawnFramePose out = start;
  const double v0 = start.speed;
  const double a = accel;
  if (std::fabs(a) < 1.0e-6 || dt <= 0.0) {
    TranslateAlongHeading(&out, v0 * dt);
    return out;
  }
  const double dv = v_end - v0;
  double t_hit = dt;
  if (std::fabs(a) > 1.0e-6) {
    t_hit = dv / a;
  }
  if (t_hit < 0.0 || t_hit > dt) {
    const double v1 = v0 + a * dt;
    TranslateAlongHeading(&out, v0 * dt + 0.5 * a * dt * dt);
    out.speed = std::max(0.0, v1);
    return out;
  }
  const double dist_accel = v0 * t_hit + 0.5 * a * t_hit * t_hit;
  const double dist_hold = v_end * (dt - t_hit);
  TranslateAlongHeading(&out, dist_accel + dist_hold);
  out.speed = std::max(0.0, v_end);
  return out;
}

SpawnFramePose AdvanceAction(const SpawnFramePose& start,
                             const VirtualSceneMotion& action, double duration,
                             double dt) {
  SpawnFramePose out = start;
  const auto type = action.type();
  if (type == VirtualSceneMotion::STATIC_WORLD) {
    out.speed = 0.0;
    return out;
  }
  if (type == VirtualSceneMotion::MOVE_TO) {
    const double x1 = action.target_x_m();
    const double y1 = action.target_y_m();
    const double dx = x1 - start.x;
    const double dy = y1 - start.y;
    const double dist = std::hypot(dx, dy);
    const double heading =
        dist > 1.0e-6 ? std::atan2(dy, dx) : start.heading;
    const double speed = dist / duration;
    const double clamped = std::min(dt, duration);
    const double ratio = clamped / duration;
    out.x = start.x + ratio * dx;
    out.y = start.y + ratio * dy;
    out.heading = heading;
    out.speed = speed;
    if (dt > duration) {
      out.x += speed * std::cos(heading) * (dt - duration);
      out.y += speed * std::sin(heading) * (dt - duration);
    }
    return out;
  }
  if (type == VirtualSceneMotion::ACCELERATE) {
    const double a = std::max(0.0, action.accel_mps2());
    const double v_end = action.has_target_speed_mps()
                             ? std::max(0.0, action.target_speed_mps())
                             : 50.0;
    return AdvanceLonSpeed(start, a, std::max(start.speed, v_end), dt);
  }
  if (type == VirtualSceneMotion::BRAKE ||
      type == VirtualSceneMotion::DECELERATE) {
    const double a = std::max(0.0, action.decelerate_mps2());
    const double v_end = action.has_target_speed_mps()
                             ? std::max(0.0, action.target_speed_mps())
                             : 0.0;
    return AdvanceLonSpeed(start, -a, std::min(start.speed, v_end), dt);
  }
  if (type == VirtualSceneMotion::CUT_IN ||
      type == VirtualSceneMotion::CUT_OUT) {
    const double ratio = Smoothstep(dt / duration);
    out.x = start.x + start.speed * dt;
    out.y = start.y + ratio * (action.target_y_m() - start.y);
    out.heading = start.heading * (1.0 - ratio);
    return out;
  }
  TranslateAlongHeading(&out, start.speed * dt);
  return out;
}

SpawnFramePose PoseAlongActions(const VirtualSceneObject& object,
                                double spawn_x, double spawn_y,
                                double spawn_heading, double start_speed,
                                double ego_speed, double age_sec) {
  SpawnFramePose pose;
  pose.x = spawn_x;
  pose.y = spawn_y;
  pose.heading = spawn_heading;
  pose.speed = start_speed;
  double t = std::max(0.0, age_sec);
  const auto actions = CollectActions(object);
  const int n = static_cast<int>(actions.size());
  for (int i = 0; i < n; ++i) {
    const VirtualSceneMotion& action = *actions[static_cast<size_t>(i)];
    if (UsesSpeedOverride(action)) {
      pose.speed = ResolveActionSpeed(action, ego_speed, pose.speed);
    }
    const double duration = std::max(1.0e-3, action.duration_sec());
    const double slice = std::min(t, duration);
    pose = AdvanceAction(pose, action, duration, slice);
    if (t <= duration) {
      break;
    }
    t -= duration;
  }
  return pose;
}

}  // namespace

bool VirtualSceneEngine::Init(const VirtualSceneLibrary& library,
                              int32_t active_scenario_id,
                              VirtualSceneTrigger::Type trigger,
                              std::string* error_message) {
  return Init(library, active_scenario_id, trigger, 0.0, error_message);
}

bool VirtualSceneEngine::Init(const VirtualSceneLibrary& library,
                              int32_t active_scenario_id,
                              VirtualSceneTrigger::Type trigger,
                              double on_time_delay_sec,
                              std::string* error_message) {
  library_ = library;
  trigger_ = trigger;
  on_time_delay_sec_ = std::max(0.0, on_time_delay_sec);
  set_active_scenario_id(active_scenario_id);
  if (active_scenario_id != 0 && active_scene_ == nullptr) {
    if (error_message != nullptr) {
      *error_message =
          "virtual scene id not found: " + std::to_string(active_scenario_id);
    }
    return false;
  }
  Reset();
  return true;
}

void VirtualSceneEngine::Reset() {
  prev_hazard_on_ = false;
  running_ = false;
  finished_ = false;
  has_run_origin_ = false;
  run_origin_sec_ = 0.0;
  start_time_sec_ = 0.0;
  has_prev_time_ = false;
  prev_time_sec_ = 0.0;
  agents_.clear();
}

void VirtualSceneEngine::set_active_scenario_id(int32_t scenario_id) {
  if (active_scenario_id_ == scenario_id && active_scene_ != nullptr) {
    return;
  }
  active_scenario_id_ = scenario_id;
  active_scene_ = FindScene(scenario_id);
  Reset();
}

void VirtualSceneEngine::set_trigger(VirtualSceneTrigger::Type trigger) {
  if (trigger_ == trigger) {
    return;
  }
  trigger_ = trigger;
  Reset();
}

void VirtualSceneEngine::set_on_time_delay_sec(double delay_sec) {
  const double delay = std::max(0.0, delay_sec);
  if (on_time_delay_sec_ == delay) {
    return;
  }
  on_time_delay_sec_ = delay;
  Reset();
}

const VirtualScene* VirtualSceneEngine::FindScene(int32_t scenario_id) const {
  for (const auto& scene : library_.scenario()) {
    if (scene.id() == scenario_id) {
      return &scene;
    }
  }
  return nullptr;
}

double VirtualSceneEngine::ResolveSpeed(const VirtualSceneObject& object,
                                        double ego_speed) {
  return ResolveSpeedConfig(object.speed(), ego_speed);
}

bool VirtualSceneEngine::ShouldStart(const VirtualSceneEgoInput& ego) const {
  if (finished_ || !ego.loc_valid || active_scene_ == nullptr) {
    return false;
  }
  if (trigger_ == VirtualSceneTrigger::ON_TIME) {
    return has_run_origin_ &&
           ego.timestamp_sec + 1.0e-9 >=
               run_origin_sec_ + on_time_delay_sec_;
  }
  return ego.hazard_on && !prev_hazard_on_;
}

void VirtualSceneEngine::Spawn(const VirtualSceneEgoInput& ego) {
  agents_.clear();
  running_ = true;
  start_time_sec_ = ego.timestamp_sec;
  std::vector<int32_t> reserved_ids;
  reserved_ids.reserve(static_cast<size_t>(active_scene_->object_size()));
  for (const auto& object : active_scene_->object()) {
    if (object.id() > 0) {
      reserved_ids.push_back(object.id());
    }
  }
  int32_t next_id = kVirtualIdBase;
  auto allocate_id = [&reserved_ids, &next_id]() {
    while (std::find(reserved_ids.begin(), reserved_ids.end(), next_id) !=
           reserved_ids.end()) {
      ++next_id;
    }
    const int32_t id = next_id++;
    reserved_ids.push_back(id);
    return id;
  };
  for (const auto& object : active_scene_->object()) {
    if (object.shape().kind() == VirtualSceneShape::OCC) {
      continue;
    }
    LiveAgent agent;
    agent.config = object;
    agent.id = object.id() > 0 ? object.id() : allocate_id();
    agent.spawn_time_sec = ego.timestamp_sec;
    agent.spawn_ego_x = ego.world_x;
    agent.spawn_ego_y = ego.world_y;
    agent.spawn_ego_heading = ego.world_heading;
    agent.spawn_veh_x = object.spawn().x_m();
    agent.spawn_veh_y = object.spawn().y_m();
    agent.spawn_heading_offset_rad = object.spawn().heading_offset_rad();
    agent.speed_mps = ResolveSpeed(object, ego.speed_mps);
    agents_.push_back(agent);
  }
}

void VirtualSceneEngine::AgentPoseInVehicle(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego, double age_sec,
    double* veh_x, double* veh_y, double* veh_heading, double* veh_vx,
    double* veh_vy) const {
  const auto actions = CollectActions(agent.config);
  if (UsesLiveVehicleFrame(actions)) {
    double frame_x = agent.spawn_veh_x;
    double frame_y = agent.spawn_veh_y;
    double veh_h = agent.spawn_heading_offset_rad;
    double rel_speed = 0.0;
    bool static_world = false;
    double t = std::max(0.0, age_sec);
    double elapsed = 0.0;
    const int n = static_cast<int>(actions.size());
    for (int i = 0; i < n; ++i) {
      const VirtualSceneMotion& action = *actions[static_cast<size_t>(i)];
      const double duration = std::max(1.0e-3, action.duration_sec());
      const double slice = std::min(t, duration);
      if (action.type() == VirtualSceneMotion::STATIC_WORLD) {
        double ego_x0 = 0.0;
        double ego_y0 = 0.0;
        double ego_h0 = 0.0;
        double ego_x1 = 0.0;
        double ego_y1 = 0.0;
        double ego_h1 = 0.0;
        InterpolateEgoPose(agent.spawn_ego_x, agent.spawn_ego_y,
                           agent.spawn_ego_heading, ego, elapsed, age_sec,
                           &ego_x0, &ego_y0, &ego_h0);
        InterpolateEgoPose(agent.spawn_ego_x, agent.spawn_ego_y,
                           agent.spawn_ego_heading, ego, elapsed + slice,
                           age_sec, &ego_x1, &ego_y1, &ego_h1);
        double world_x = frame_x;
        double world_y = frame_y;
        double world_h = veh_h;
        pnc::TransformVehicleToLocalCoord(ego_x0, ego_y0, ego_h0, &world_x,
                                          &world_y, &world_h);
        pnc::TransformLocalToVehicleCoord(ego_x1, ego_y1, ego_h1, &world_x,
                                          &world_y, &world_h);
        frame_x = world_x;
        frame_y = world_y;
        veh_h = world_h;
        rel_speed = 0.0;
        static_world = true;
      } else {
        SpawnFramePose start;
        start.x = frame_x;
        start.y = frame_y;
        start.heading = veh_h;
        start.speed = rel_speed;
        const SpawnFramePose pose = AdvanceAction(start, action, duration, slice);
        frame_x = pose.x;
        frame_y = pose.y;
        veh_h = pose.heading;
        rel_speed = pose.speed;
        static_world = false;
      }
      elapsed += slice;
      if (t <= duration) {
        break;
      }
      t -= duration;
    }
    *veh_x = frame_x;
    *veh_y = frame_y;
    *veh_heading = veh_h;
    if (static_world) {
      *veh_vx = 0.0;
      *veh_vy = 0.0;
    } else {
      *veh_vx = ego.speed_mps + rel_speed * std::cos(veh_h);
      *veh_vy = rel_speed * std::sin(veh_h);
    }
    return;
  }

  const SpawnFramePose pose =
      PoseAlongActions(agent.config, agent.spawn_veh_x, agent.spawn_veh_y,
                       agent.spawn_heading_offset_rad, agent.speed_mps,
                       ego.speed_mps, age_sec);
  const double heading_offset = pose.heading;
  const double speed = pose.speed;

  double world_x = pose.x;
  double world_y = pose.y;
  double world_heading = heading_offset;
  pnc::TransformVehicleToLocalCoord(agent.spawn_ego_x, agent.spawn_ego_y,
                                    agent.spawn_ego_heading, &world_x, &world_y,
                                    &world_heading);

  const double world_vx = speed * std::cos(world_heading);
  const double world_vy = speed * std::sin(world_heading);

  double x = world_x;
  double y = world_y;
  double heading = world_heading;
  pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y, ego.world_heading,
                                    &x, &y, &heading);
  const double cos_h = std::cos(ego.world_heading);
  const double sin_h = std::sin(ego.world_heading);
  *veh_x = x;
  *veh_y = y;
  *veh_heading = heading;
  *veh_vx = world_vx * cos_h + world_vy * sin_h;
  *veh_vy = -world_vx * sin_h + world_vy * cos_h;
}

void VirtualSceneEngine::StepAgents(const VirtualSceneEgoInput& ego) {
  const double now = ego.timestamp_sec;
  std::vector<LiveAgent> kept;
  kept.reserve(agents_.size());
  for (const auto& agent : agents_) {
    const double age = now - agent.spawn_time_sec;
    if (age <= ActionEndSec(agent.config)) {
      kept.push_back(agent);
    }
  }
  agents_.swap(kept);
  if (agents_.empty()) {
    running_ = false;
    finished_ = true;
  }
}

void VirtualSceneEngine::FillOutput(const VirtualSceneEgoInput& ego,
                                    VirtualSceneTick* tick) const {
  tick->prediction.Clear();
  tick->prediction.mutable_header()->set_timestamp_sec(ego.timestamp_sec);
  tick->prediction.mutable_header()->set_module_name("virtual_scene");
  tick->prediction.mutable_localization_pose()->set_x(ego.world_x);
  tick->prediction.mutable_localization_pose()->set_y(ego.world_y);
  tick->prediction.mutable_localization_pose()->set_theta(ego.world_heading);

  for (const auto& agent : agents_) {
    if (agent.config.shape().kind() == VirtualSceneShape::OCC) {
      continue;
    }
    const double age = ego.timestamp_sec - agent.spawn_time_sec;
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    AgentPoseInVehicle(agent, ego, age, &x, &y, &heading, &vx, &vy);
    const auto& shape = agent.config.shape();
    const double length = shape.length() > 0.0 ? shape.length() : 4.5;
    const double width = shape.width() > 0.0 ? shape.width() : 1.8;
    const double height = shape.height() > 0.0 ? shape.height() : 1.5;
    const double speed = std::hypot(vx, vy);
    auto* po = tick->prediction.add_prediction_obstacle();
    if (agent.config.has_is_static()) {
      po->set_is_static(agent.config.is_static());
    } else {
      po->set_is_static(speed < kStaticSpeedThresholdMps);
    }
    po->set_is_caution(false);
    auto* obstacle = po->mutable_perception_obstacle();
    obstacle->set_id(agent.id);
    obstacle->mutable_position()->set_x(x);
    obstacle->mutable_position()->set_y(y);
    obstacle->mutable_position()->set_z(0.0);
    obstacle->set_heading(heading);
    obstacle->mutable_velocity()->set_x(vx);
    obstacle->mutable_velocity()->set_y(vy);
    obstacle->mutable_velocity()->set_z(0.0);
    obstacle->set_length(length);
    obstacle->set_width(width);
    obstacle->set_height(height);
    obstacle->set_type(AsObstacleType(shape.type()));
    obstacle->set_sub_type(AsObstacleSubType(shape.sub_type()));
    obstacle->set_is_debug_obstacle(ResolveDebugObstacle(shape));
    obstacle->set_fusion_state(ResolveFusionState(shape));
    obstacle->set_tracking_time(std::max(0.0, age));
    AddOrientedBox(x, y, heading, length, width, obstacle);
    AddConstantVelocityTrajectory(x, y, heading, vx, vy, po);
  }
}

VirtualSceneTick VirtualSceneEngine::Tick(const VirtualSceneEgoInput& ego) {
  VirtualSceneTick tick;
  tick.enabled = true;
  tick.scenario_id = active_scenario_id_;
  if (active_scene_ != nullptr) {
    tick.scenario_name = active_scene_->name();
  }

  if (has_prev_time_ && ego.timestamp_sec + 1.0e-3 < prev_time_sec_) {
    Reset();
  }
  if (!has_run_origin_) {
    run_origin_sec_ = ego.timestamp_sec;
    has_run_origin_ = true;
  }
  has_prev_time_ = true;
  prev_time_sec_ = ego.timestamp_sec;

  if (!ego.loc_valid || active_scene_ == nullptr) {
    prev_hazard_on_ = ego.hazard_on;
    tick.running = false;
    return tick;
  }

  if (!running_ && ShouldStart(ego)) {
    Spawn(ego);
  } else if (running_) {
    StepAgents(ego);
  }

  tick.running = running_;
  if (running_) {
    FillOutput(ego, &tick);
  }
  prev_hazard_on_ = ego.hazard_on;
  return tick;
}

}  // namespace safety_guardian
}  // namespace deepway
