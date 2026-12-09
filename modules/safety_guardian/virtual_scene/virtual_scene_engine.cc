/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "virtual_scene/virtual_scene_engine.h"

#include "virtual_scene/virtual_scene_motion.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/math/math_utils.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace safety_guardian {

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
  if (!ego.loc_valid || active_scene_ == nullptr) {
    return false;
  }
  if (trigger_ == VirtualSceneTrigger::ON_TIME) {
    if (finished_) {
      return false;
    }
    // run_origin_ is the first loc-valid frame timestamp; wait delay after that.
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
    agent.spawn_ego_speed_mps = std::max(0.0, ego.speed_mps);
    agent.spawn_veh_x = object.spawn().x_m();
    agent.spawn_veh_y = object.spawn().y_m();
    agent.spawn_heading_offset_rad = object.spawn().heading_offset_rad();
    agent.speed_mps = ResolveSpeed(object, agent.spawn_ego_speed_mps);
    agents_.push_back(agent);
  }
}

void VirtualSceneEngine::AgentPoseInVehicle(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego, double age_sec,
    double* veh_x, double* veh_y, double* veh_heading, double* veh_vx,
    double* veh_vy) const {
  double action_start_age = 0.0;
  const VirtualSceneMotion* action =
      ActionAtAge(agent.config, age_sec, &action_start_age);
  const bool static_world =
      action != nullptr &&
      action->type() == VirtualSceneMotion::STATIC_WORLD;
  const bool world_frame = action != nullptr && IsWorldFrame(*action);
  const double pose_age = static_world ? action_start_age : age_sec;
  // WORLD: freeze the spawn ego pose so actions integrate in world.
  const double frame_age = world_frame ? 0.0 : pose_age;

  const SpawnFramePose pose = PoseAlongActions(
      agent.config, agent.spawn_veh_x, agent.spawn_veh_y,
      agent.spawn_heading_offset_rad, agent.speed_mps,
      agent.spawn_ego_speed_mps, pose_age);

  double frame_x = 0.0;
  double frame_y = 0.0;
  double frame_heading = 0.0;
  VirtualEgoWorldPose(agent.spawn_ego_x, agent.spawn_ego_y,
                      agent.spawn_ego_heading, agent.spawn_ego_speed_mps,
                      frame_age, &frame_x, &frame_y, &frame_heading);

  double world_x = pose.x;
  double world_y = pose.y;
  double world_heading = pose.heading;
  pnc::TransformVehicleToLocalCoord(frame_x, frame_y, frame_heading, &world_x,
                                    &world_y, &world_heading);

  double world_vx = 0.0;
  double world_vy = 0.0;
  if (!static_world) {
    const double cos_f = std::cos(frame_heading);
    const double sin_f = std::sin(frame_heading);
    world_vx = pose.vx * cos_f - pose.vy * sin_f;
    world_vy = pose.vx * sin_f + pose.vy * cos_f;
    if (!world_frame) {
      const double v_ego = std::max(0.0, agent.spawn_ego_speed_mps);
      world_vx += v_ego * cos_f;
      world_vy += v_ego * sin_f;
    }
  }

  double x = world_x;
  double y = world_y;
  double heading = world_heading;
  pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y, ego.world_heading,
                                    &x, &y, &heading);
  const double cos_h = std::cos(ego.world_heading);
  const double sin_h = std::sin(ego.world_heading);
  *veh_x = x;
  *veh_y = y;
  *veh_vx = world_vx * cos_h + world_vy * sin_h;
  *veh_vy = -world_vx * sin_h + world_vy * cos_h;
  const double speed = std::hypot(*veh_vx, *veh_vy);
  *veh_heading = speed > 1.0e-6 ? std::atan2(*veh_vy, *veh_vx) : heading;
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
                                    VirtualSceneTick* tick) {
  tick->prediction.Clear();
  tick->prediction.mutable_header()->set_timestamp_sec(ego.timestamp_sec);
  tick->prediction.mutable_header()->set_module_name("virtual_scene");
  tick->prediction.mutable_localization_pose()->set_x(ego.world_x);
  tick->prediction.mutable_localization_pose()->set_y(ego.world_y);
  tick->prediction.mutable_localization_pose()->set_theta(ego.world_heading);

  for (auto& agent : agents_) {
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
    if ((agent.tracking_times == 0 ||
         ego.timestamp_sec > agent.last_tracking_timestamp_sec) &&
        agent.tracking_times < std::numeric_limits<uint32_t>::max()) {
      ++agent.tracking_times;
      agent.last_tracking_timestamp_sec = ego.timestamp_sec;
    }
    obstacle->set_tracking_times(agent.tracking_times);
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

  // Localization/bag time went backward (seek or clock handoff). Restart.
  if (has_prev_time_ && ego.timestamp_sec + 1.0e-3 < prev_time_sec_) {
    if (trigger_ == VirtualSceneTrigger::ON_TIME) {
      running_ = false;
      finished_ = false;
      agents_.clear();
      start_time_sec_ = 0.0;
      // Re-anchor delay to the new first loc-valid frame after the jump.
      has_run_origin_ = false;
      run_origin_sec_ = 0.0;
    } else {
      Reset();
    }
  }
  has_prev_time_ = true;
  prev_time_sec_ = ego.timestamp_sec;

  if (!ego.loc_valid || active_scene_ == nullptr) {
    prev_hazard_on_ = ego.hazard_on;
    tick.running = false;
    return tick;
  }

  // Latch origin only after localization is valid — never on pre-loc / Now()==0
  // ticks, otherwise a later bag-time jump looks like delay already elapsed.
  if (!has_run_origin_ && std::isfinite(ego.timestamp_sec)) {
    run_origin_sec_ = ego.timestamp_sec;
    has_run_origin_ = true;
  }

  const bool hazard_rising =
      trigger_ == VirtualSceneTrigger::HAZARD_RISING && ego.hazard_on &&
      !prev_hazard_on_;
  if (hazard_rising && ego.loc_valid && active_scene_ != nullptr) {
    Spawn(ego);
  } else if (!running_ && ShouldStart(ego)) {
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
