/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "trigger_scene_engine.h"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <limits>

#include "common/util/coordinate.h"

namespace deepway {
namespace simulator {

using safety_guardian::VirtualSceneLibrary;
using safety_guardian::VirtualSceneTick;
using safety_guardian::VirtualSceneEgoInput;
using safety_guardian::ActionAtAge;
using safety_guardian::ActionEndSec;
using safety_guardian::ActionRefSpeed;
using safety_guardian::AddConstantVelocityTrajectory;
using safety_guardian::AddOrientedBox;
using safety_guardian::AsObstacleSubType;
using safety_guardian::AsObstacleType;
using safety_guardian::CollectActions;
using safety_guardian::IsWorldFrame;
using safety_guardian::kStaticSpeedThresholdMps;
using safety_guardian::kVirtualIdBase;
using safety_guardian::PoseAlongActions;
using safety_guardian::ResolveActionSpeed;
using safety_guardian::ResolveDebugObstacle;
using safety_guardian::ResolveFusionState;
using safety_guardian::ResolveSpeedConfig;
using safety_guardian::UsesSpeedOverride;
using safety_guardian::VirtualEgoWorldPose;
using safety_guardian::VirtualSceneCircleTrigger;
using safety_guardian::VirtualSceneMotion;
using safety_guardian::VirtualSceneShape;
using safety_guardian::VirtualSceneSpeed;
using safety_guardian::VirtualSceneTrigger;

namespace {
using Trigger = VirtualSceneCircleTrigger;

bool ExtendedTrigger(const Trigger& tr) {
  return tr.condition() == Trigger::RELATIVE || tr.relative_size() > 0 ||
         tr.interrupt_prev();
}
}  // namespace

bool TriggerSceneEngine::Init(const VirtualSceneLibrary& library,
                              int32_t active_scenario_id,
                              VirtualSceneTrigger::Type trigger,
                              std::string* error_message) {
  return Init(library, active_scenario_id, trigger, 0.0, error_message);
}

bool TriggerSceneEngine::Init(const VirtualSceneLibrary& library,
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
  if (active_scene_ != nullptr && !ValidateTriggers(error_message)) {
    return false;
  }
  Reset();
  return true;
}

void TriggerSceneEngine::Reset() {
  prev_hazard_on_ = false;
  running_ = false;
  finished_ = false;
  has_run_origin_ = false;
  run_origin_sec_ = 0.0;
  has_prev_time_ = false;
  prev_time_sec_ = 0.0;
  agents_.clear();
  last_positions_.clear();
  events_.clear();
  history_.clear();
}

void TriggerSceneEngine::set_active_scenario_id(int32_t scenario_id) {
  if (active_scenario_id_ == scenario_id && active_scene_ != nullptr) {
    return;
  }
  active_scenario_id_ = scenario_id;
  active_scene_ = FindScene(scenario_id);
  Reset();
}

void TriggerSceneEngine::set_trigger(VirtualSceneTrigger::Type trigger) {
  if (trigger_ == trigger) {
    return;
  }
  trigger_ = trigger;
  Reset();
}

void TriggerSceneEngine::set_on_time_delay_sec(double delay_sec) {
  const double delay = std::max(0.0, delay_sec);
  if (on_time_delay_sec_ == delay) {
    return;
  }
  on_time_delay_sec_ = delay;
  Reset();
}

void TriggerSceneEngine::set_ego_geometry(double length, double back_overhang) {
  if (std::isfinite(length) && std::isfinite(back_overhang) &&
      length > 0.0 && back_overhang >= 0.0 && back_overhang < length) {
    ego_length_ = length;
    ego_back_overhang_ = back_overhang;
  }
}

const safety_guardian::VirtualScene* TriggerSceneEngine::FindScene(
    int32_t scenario_id) const {
  for (const auto& scene : library_.scenario()) {
    if (scene.id() == scenario_id) {
      return &scene;
    }
  }
  return nullptr;
}

const TriggerSceneEngine::VirtualSceneObject* TriggerSceneEngine::FindObject(
    int32_t object_id) const {
  if (active_scene_ == nullptr || object_id <= 0) {
    return nullptr;
  }
  for (const auto& object : active_scene_->object()) {
    if (object.id() == object_id) {
      return &object;
    }
  }
  return nullptr;
}

bool TriggerSceneEngine::ValidateTriggers(std::string* error_message) const {
  auto fail = [error_message](const std::string& message) {
    if (error_message != nullptr) {
      *error_message = message;
    }
    return false;
  };
  const auto validate = [&](const VirtualSceneObject& object,
                            const Trigger& trigger, int segment) {
    const std::string tag = "目标 " + std::to_string(object.id()) +
        (segment < 0 ? "" : " 第 " + std::to_string(segment + 1) + " 段") +
        " 的触发器：";
    if (segment == 0) {
      return fail(tag + "首段请用目标启动条件，不能提前打断");
    }
    if (object.shape().kind() == VirtualSceneShape::OCC && ExtendedTrigger(trigger)) {
      return fail(tag + "OCC 目标不支持相对条件或提前打断");
    }
    if (segment < 0 && trigger.interrupt_prev()) {
      return fail(tag + "只有后续动作段可打断上一段");
    }
    if (segment >= 0 && (trigger.repeat() || trigger.effect() == Trigger::SPAWN)) {
      return fail(tag + "动作段不支持重复或延迟生成");
    }
    if (trigger.condition() == Trigger::RELATIVE && !trigger.relative_size()) {
      return fail(tag + "至少需要一条相对条件");
    }
    if (trigger.relative_size() > 0 && trigger.effect() == Trigger::SPAWN) {
      return fail(tag + "生成前没有目标状态，不能使用相对条件");
    }
    for (const auto& row : trigger.relative()) {
      if (!row.has_value() || !std::isfinite(row.value()) ||
          (row.metric() != Trigger::RELATIVE_SPEED && row.value() < 0.0)) {
        return fail(tag + "相对条件需指定有限阈值，只有相对速度允许负值");
      }
      if (row.metric() != Trigger::RELATIVE_SPEED) {
        const bool lateral = row.metric() == Trigger::LATERAL_DISTANCE;
        if (lateral != (row.direction() == Trigger::LEFT ||
                        row.direction() == Trigger::RIGHT)) {
          return fail(tag + "横距使用左/右，纵距、TTC、THW 使用前/后");
        }
      }
    }
    // 切换到相对条件后，编辑器仍可保留隐藏的旧圆参数。仅在圆参与
    // 组合时检查它们；不含相对条件的旧触发器沿用原校验规则。
    const bool check_circle =
        trigger.condition() == Trigger::CIRCLE || trigger.relative_size() == 0;
    const int32_t follow = trigger.follow_object_id();
    if (check_circle) {
      if (!std::isfinite(trigger.radius_m()) || trigger.radius_m() <= 0.0) {
        return fail(tag + "半径必须为正的有限值");
      }
      if (!std::isfinite(trigger.center_x_m()) ||
          !std::isfinite(trigger.center_y_m())) {
        return fail(tag + "圆心坐标必须为有限值");
      }
      if (follow != 0 && follow != -1 && FindObject(follow) == nullptr) {
        return fail(tag + "跟随目标 " + std::to_string(follow) + " 不存在");
      }
    }
    if (trigger.condition() == VirtualSceneCircleTrigger::TIME) {
      if (trigger.has_at_sec() &&
          (!std::isfinite(trigger.at_sec()) || trigger.at_sec() < 0.0)) {
        return fail(tag + "at_sec 必须为非负有限值");
      }
      if (!std::isfinite(trigger.delay_sec()) || trigger.delay_sec() < 0.0) {
        return fail(tag + "delay_sec 必须为非负有限值");
      }
      if (trigger.repeat()) {
        return fail(tag + "时间触发不支持 repeat（请用圆或事件触发）");
      }
    }
    if (trigger.condition() == VirtualSceneCircleTrigger::AFTER) {
      const std::string kind = trigger.after_kind();
      if (kind != "spawn" && kind != "fire" && kind != "line_done" &&
          kind != "rearm" && kind != "segment_done") {
        return fail(tag + "after_kind 只能是 spawn/fire/line_done/rearm/segment_done");
      }
      if (trigger.after_object_id() != 0 &&
          FindObject(trigger.after_object_id()) == nullptr) {
        return fail(tag + "after 引用的目标不存在");
      }
      if (!std::isfinite(trigger.after_delay_sec()) ||
          trigger.after_delay_sec() < 0.0) {
        return fail(tag + "after_delay_sec 必须为非负有限值");
      }
    }
    if (trigger.effect() == VirtualSceneCircleTrigger::SPAWN) {
      if (follow == -1 &&
          trigger.condition() == VirtualSceneCircleTrigger::CIRCLE) {
        return fail(tag + "延迟生成不支持圆心跟随自身");
      }
      if (trigger.spawn_frame() == VirtualSceneCircleTrigger::RELATIVE_OBJECT) {
        const int32_t ref = trigger.spawn_object_id();
        if (ref <= 0 || ref == object.id()) {
          return fail(tag + "生成锚点目标不能是自身，且必须指定其他目标");
        }
        if (FindObject(ref) == nullptr) {
          return fail(tag + "生成锚点目标 " + std::to_string(ref) + " 不存在");
        }
      }
    }
    if (check_circle && trigger.subject() == VirtualSceneCircleTrigger::OBJECT) {
      const int32_t subject = trigger.subject_object_id();
      if (subject <= 0 || subject == object.id()) {
        return fail(tag + "主体不能是自身，且必须指定其他目标");
      }
      if (FindObject(subject) == nullptr) {
        return fail(tag + "主体目标 " + std::to_string(subject) + " 不存在");
      }
    }
    return true;
  };
  for (const auto& object : active_scene_->object()) {
    if (object.has_circle_trigger() &&
        !validate(object, object.circle_trigger(), -1)) {
      return false;
    }
    const auto acts = CollectActions(object);
    for (int i = 0; i < static_cast<int>(acts.size()); ++i) {
      // 旧段触发器没有统一校验，保留旧库加载行为。
      const auto& tr = acts[i]->trigger();
      if (ExtendedTrigger(tr) && !validate(object, tr, i)) return false;
    }
  }
  return true;
}

double TriggerSceneEngine::ResolveSpeed(const VirtualSceneObject& object,
                                        double ego_speed) {
  return ResolveSpeedConfig(object.speed(), ego_speed);
}

bool TriggerSceneEngine::ShouldStart(const VirtualSceneEgoInput& ego) const {
  if (!ego.loc_valid || active_scene_ == nullptr) {
    return false;
  }
  if (trigger_ == VirtualSceneTrigger::ON_TIME) {
    if (finished_) {
      return false;
    }
    return has_run_origin_ &&
           ego.timestamp_sec + 1.0e-9 >=
               run_origin_sec_ + on_time_delay_sec_;
  }
  return ego.hazard_on && !prev_hazard_on_;
}

void TriggerSceneEngine::Spawn(const VirtualSceneEgoInput& ego) {
  agents_.clear();
  last_positions_.clear();
  history_.clear();
  running_ = true;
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
  const double cos_h = std::cos(ego.world_heading);
  const double sin_h = std::sin(ego.world_heading);
  bool check_initial = false;
  for (const auto& object : active_scene_->object()) {
    if (object.shape().kind() == VirtualSceneShape::OCC) {
      continue;
    }
    LiveAgent agent;
    agent.config = object;
    agent.id = object.id() > 0 ? object.id() : allocate_id();
    agent.spawn_time_sec = ego.timestamp_sec;
    agent.scene_ego_x = ego.world_x;
    agent.scene_ego_y = ego.world_y;
    agent.scene_ego_heading = ego.world_heading;
    agent.spawn_ego_x = ego.world_x;
    agent.spawn_ego_y = ego.world_y;
    agent.spawn_ego_heading = ego.world_heading;
    agent.spawn_ego_speed_mps = std::max(0.0, ego.speed_mps);
    agent.spawn_veh_x = object.spawn().x_m();
    agent.spawn_veh_y = object.spawn().y_m();
    agent.spawn_heading_offset_rad = object.spawn().heading_offset_rad();
    agent.speed_mps = ResolveSpeed(object, agent.spawn_ego_speed_mps);
    agent.seg_start_sec = ego.timestamp_sec;
    agent.seg_start_pose = {agent.spawn_veh_x, agent.spawn_veh_y,
                            agent.spawn_heading_offset_rad, agent.speed_mps,
                            0.0, 0.0};
    {
      const auto acts = CollectActions(object);
      agent.has_interrupt = std::any_of(
          acts.begin(), acts.end(), [](const VirtualSceneMotion* act) {
            return act->trigger().interrupt_prev();
          });
      check_initial |= agent.has_interrupt || object.circle_trigger().relative_size() > 0;
      if (!acts.empty() && UsesSpeedOverride(*acts[0])) {
        agent.seg_start_pose.speed = ResolveActionSpeed(
            *acts[0], agent.spawn_ego_speed_mps, agent.seg_start_pose.speed);
      }
    }
    if (object.has_circle_trigger()) {
      const auto& trigger = object.circle_trigger();
      agent.has_trigger = true;
      agent.waiting = true;
      agent.absent =
          trigger.effect() == VirtualSceneCircleTrigger::SPAWN;
      agent.fixed_center_world_x =
          ego.world_x + trigger.center_x_m() * cos_h - trigger.center_y_m() * sin_h;
      agent.fixed_center_world_y =
          ego.world_y + trigger.center_x_m() * sin_h + trigger.center_y_m() * cos_h;
      agent.wait_world_x =
          ego.world_x + agent.spawn_veh_x * cos_h - agent.spawn_veh_y * sin_h;
      agent.wait_world_y =
          ego.world_y + agent.spawn_veh_x * sin_h + agent.spawn_veh_y * cos_h;
      agent.wait_world_heading = ego.world_heading + agent.spawn_heading_offset_rad;
    }
    agents_.push_back(agent);
  }
  // 首帧即可能满足相对条件；旧触发器仍在下一 tick 开始求值。
  if (check_initial) StepAgents(ego, true);
}

// P2a：运行态位姿 = 当前段从段初态积分（段 cursor）。
void TriggerSceneEngine::AgentPoseInVehicle(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego, double age_sec,
    double* veh_x, double* veh_y, double* veh_heading, double* veh_vx,
    double* veh_vy) const {
  double wx = 0.0, wy = 0.0, wh = 0.0, wvx = 0.0, wvy = 0.0;
  const double age_in_seg = ego.timestamp_sec - agent.seg_start_sec;
  RunningWorldPose(agent, ego, age_in_seg, &wx, &wy, &wh, &wvx, &wvy);
  double x = wx, y = wy, h = wh;
  pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y, ego.world_heading,
                                    &x, &y, &h);
  const double c = std::cos(ego.world_heading), s = std::sin(ego.world_heading);
  *veh_x = x;
  *veh_y = y;
  *veh_vx = wvx * c + wvy * s;
  *veh_vy = -wvx * s + wvy * c;
  const double speed = std::hypot(*veh_vx, *veh_vy);
  *veh_heading = speed > 1.0e-6 ? std::atan2(*veh_vy, *veh_vx) : h;
}

void TriggerSceneEngine::RunningWorldPose(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego, double age_in_seg,
    double* x, double* y, double* h, double* vx, double* vy) const {
  const auto acts = CollectActions(agent.config);
  const VirtualSceneMotion& act = *acts[agent.seg_index];
  const double dur = std::max(1.0e-3, act.duration_sec());
  const bool world_frame = IsWorldFrame(act);
  const bool static_world = act.type() == VirtualSceneMotion::STATIC_WORLD;
  const double frame_age =
      world_frame ? 0.0
                  : (static_world ? (agent.seg_start_sec - agent.spawn_time_sec)
                                  : (ego.timestamp_sec - agent.spawn_time_sec));
  double fx = 0.0, fy = 0.0, fh = 0.0;
  VirtualEgoWorldPose(agent.spawn_ego_x, agent.spawn_ego_y,
                      agent.spawn_ego_heading, agent.spawn_ego_speed_mps,
                      frame_age, &fx, &fy, &fh);
  const double pose_age = static_world ? 0.0 : age_in_seg;
  const SpawnFramePose pose = AdvanceAction(
      agent.seg_start_pose, act, dur, pose_age,
      ActionRefSpeed(act, agent.spawn_ego_speed_mps));
  double lx = pose.x, ly = pose.y, lh = pose.heading;
  pnc::TransformVehicleToLocalCoord(fx, fy, fh, &lx, &ly, &lh);
  *x = lx;
  *y = ly;
  *h = lh;
  if (static_world) {
    *vx = 0.0;
    *vy = 0.0;
    return;
  }
  const double cf = std::cos(fh), sf = std::sin(fh);
  *vx = pose.vx * cf - pose.vy * sf;
  *vy = pose.vx * sf + pose.vy * cf;
  if (!world_frame) {
    const double ve = std::max(0.0, agent.spawn_ego_speed_mps);
    *vx += ve * cf;
    *vy += ve * sf;
  }
}

void TriggerSceneEngine::StartSegment(
    LiveAgent* agent, const VirtualSceneEgoInput& ego, double wx, double wy,
    double wh, double wvx, double wvy, double at_sec) {
  const auto acts = CollectActions(agent->config);
  const VirtualSceneMotion& act = *acts[agent->seg_index];
  // 新触发段从当前世界位姿转到下一段坐标系，跨系切换时位置连续。
  // 旧段仍沿用原引擎按上一段坐标系反变换的约定，保留对拍结果。
  const bool extended = ExtendedTrigger(act.trigger());
  const bool world = extended ? IsWorldFrame(act)
      : agent->seg_index > 0 && IsWorldFrame(*acts[agent->seg_index - 1]);
  const double frame_age = world ? 0.0 : (at_sec - agent->spawn_time_sec);
  double fx = 0.0, fy = 0.0, fh = 0.0;
  VirtualEgoWorldPose(agent->spawn_ego_x, agent->spawn_ego_y,
                      agent->spawn_ego_heading, agent->spawn_ego_speed_mps,
                      frame_age, &fx, &fy, &fh);
  double px = wx, py = wy, ph = wh;
  pnc::TransformLocalToVehicleCoord(fx, fy, fh, &px, &py, &ph);
  // 出生帧表示下 pose.speed 即世界纵向速度（ref 只在积分时扣除），
  // 因此段初态速度直接取世界速度在航向方向的投影，不扣帧速度。
  const double yaw = extended ? wh : ph;
  SpawnFramePose pose{px, py, ph,
                      std::max(0.0, wvx * std::cos(yaw) + wvy * std::sin(yaw)),
                      0.0, 0.0};
  if (UsesSpeedOverride(act)) {
    pose.speed = ResolveActionSpeed(act, agent->spawn_ego_speed_mps, pose.speed);
  }
  agent->seg_start_pose = pose;
  agent->seg_start_sec = at_sec;
}

// 待命位姿：CRUISE 按第一段配置速度在出生帧随动（动作线时钟冻结）；
// STATIC 冻结在出生点世界坐标。
void TriggerSceneEngine::WaitWorldPose(const LiveAgent& agent, double age_sec,
                                       double* x, double* y, double* heading,
                                       double* vx, double* vy) const {
  const auto& trigger = agent.config.circle_trigger();
  if (trigger.wait_mode() == VirtualSceneCircleTrigger::STATIC) {
    *x = agent.wait_world_x;
    *y = agent.wait_world_y;
    *heading = agent.wait_world_heading;
    *vx = 0.0;
    *vy = 0.0;
    return;
  }
  const double age = std::max(0.0, age_sec);
  const auto actions = CollectActions(agent.config);
  const VirtualSceneMotion* first = actions.empty() ? nullptr : actions.front();
  double v_wait = agent.speed_mps;
  double ref_speed = 0.0;
  bool world_frame = false;
  if (first != nullptr) {
    if (UsesSpeedOverride(*first)) {
      v_wait = ResolveActionSpeed(*first, agent.spawn_ego_speed_mps, v_wait);
    }
    world_frame = IsWorldFrame(*first);
    ref_speed = ActionRefSpeed(*first, agent.spawn_ego_speed_mps);
  }
  double frame_x = 0.0;
  double frame_y = 0.0;
  double frame_heading = 0.0;
  VirtualEgoWorldPose(agent.spawn_ego_x, agent.spawn_ego_y,
                      agent.spawn_ego_heading, agent.spawn_ego_speed_mps,
                      world_frame ? 0.0 : age, &frame_x, &frame_y,
                      &frame_heading);
  const double rel_v = v_wait - ref_speed;
  const double offset = agent.spawn_heading_offset_rad;
  double local_x = agent.spawn_veh_x + rel_v * age * std::cos(offset);
  double local_y = agent.spawn_veh_y + rel_v * age * std::sin(offset);
  double local_heading = offset;
  pnc::TransformVehicleToLocalCoord(frame_x, frame_y, frame_heading, &local_x,
                                    &local_y, &local_heading);
  *x = local_x;
  *y = local_y;
  *heading = local_heading;
  *vx = rel_v * std::cos(local_heading);
  *vy = rel_v * std::sin(local_heading);
  if (!world_frame) {
    const double v_ego = std::max(0.0, agent.spawn_ego_speed_mps);
    *vx += v_ego * std::cos(frame_heading);
    *vy += v_ego * std::sin(frame_heading);
  }
}

void TriggerSceneEngine::AgentWorldPose(const LiveAgent& agent,
                                        const VirtualSceneEgoInput& ego,
                                        double* x, double* y, double* heading,
                                        double* vx, double* vy) const {
  const double age = ego.timestamp_sec - agent.spawn_time_sec;
  if (agent.waiting) {
    WaitWorldPose(agent, age, x, y, heading, vx, vy);
    return;
  }
  if (agent.seg_waiting) {
    // 段待触发：按段末速度世界系匀速滑行
    const double dt = ego.timestamp_sec - agent.seg_arm_sec;
    *x = agent.hold_wx + agent.hold_wvx * dt;
    *y = agent.hold_wy + agent.hold_wvy * dt;
    *heading = agent.hold_wh;
    *vx = agent.hold_wvx;
    *vy = agent.hold_wvy;
    return;
  }
  double veh_x = 0.0;
  double veh_y = 0.0;
  double veh_heading = 0.0;
  double veh_vx = 0.0;
  double veh_vy = 0.0;
  AgentPoseInVehicle(agent, ego, age, &veh_x, &veh_y, &veh_heading, &veh_vx,
                     &veh_vy);
  const double cos_h = std::cos(ego.world_heading);
  const double sin_h = std::sin(ego.world_heading);
  *x = ego.world_x + veh_x * cos_h - veh_y * sin_h;
  *y = ego.world_y + veh_x * sin_h + veh_y * cos_h;
  *heading = ego.world_heading + veh_heading;
  *vx = veh_vx * cos_h - veh_vy * sin_h;
  *vy = veh_vx * sin_h + veh_vy * cos_h;
}

void TriggerSceneEngine::Reanchor(LiveAgent* agent,
                                  const VirtualSceneEgoInput& ego,
                                  double world_x, double world_y,
                                  double world_heading) {
  double veh_x = world_x;
  double veh_y = world_y;
  double veh_heading = world_heading;
  pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y, ego.world_heading,
                                    &veh_x, &veh_y, &veh_heading);
  agent->spawn_time_sec = ego.timestamp_sec;
  agent->spawn_ego_x = ego.world_x;
  agent->spawn_ego_y = ego.world_y;
  agent->spawn_ego_heading = ego.world_heading;
  agent->spawn_ego_speed_mps = std::max(0.0, ego.speed_mps);
  agent->spawn_veh_x = veh_x;
  agent->spawn_veh_y = veh_y;
  agent->spawn_heading_offset_rad = veh_heading;
  agent->speed_mps = ResolveSpeed(agent->config, agent->spawn_ego_speed_mps);
  agent->wait_world_x = world_x;
  agent->wait_world_y = world_y;
  agent->wait_world_heading = world_heading;
}

bool TriggerSceneEngine::CenterPosition(
    const LiveAgent& agent, const VirtualSceneCircleTrigger& trigger,
    bool target_level, double* x, double* y) const {
  const int32_t follow = trigger.follow_object_id();
  if (follow == 0) {
    if (target_level) {
      *x = agent.fixed_center_world_x;
      *y = agent.fixed_center_world_y;
    } else {
      // 段级固定圆心：按动作线启动时刻自车系锚定
      const double c = std::cos(agent.scene_ego_heading);
      const double s = std::sin(agent.scene_ego_heading);
      *x = agent.scene_ego_x + trigger.center_x_m() * c - trigger.center_y_m() * s;
      *y = agent.scene_ego_y + trigger.center_x_m() * s + trigger.center_y_m() * c;
    }
    return true;
  }
  const int32_t target_id = follow == -1 ? agent.id : follow;
  for (const auto& other : agents_) {
    if (other.id == target_id && !other.absent) {
      *x = other.world_x;
      *y = other.world_y;
      return true;
    }
  }
  const auto it = last_positions_.find(target_id);
  if (it != last_positions_.end()) {
    *x = it->second.first;
    *y = it->second.second;
    return true;
  }
  return false;
}

bool TriggerSceneEngine::SubjectPosition(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego,
    const VirtualSceneCircleTrigger& trigger, double* x, double* y) const {
  if (trigger.subject() == VirtualSceneCircleTrigger::EGO) {
    *x = ego.world_x;
    *y = ego.world_y;
    return true;
  }
  const int32_t subject_id = trigger.subject_object_id();
  for (const auto& other : agents_) {
    if (other.id == subject_id && !other.absent) {
      *x = other.world_x;
      *y = other.world_y;
      return true;
    }
  }
  const auto it = last_positions_.find(subject_id);
  if (it != last_positions_.end()) {
    *x = it->second.first;
    *y = it->second.second;
    return true;
  }
  return false;
}

bool TriggerSceneEngine::SpawnWorldPose(const LiveAgent& agent,
                                        const VirtualSceneEgoInput& ego,
                                        double* x, double* y,
                                        double* heading) const {
  const auto& trigger = agent.config.circle_trigger();
  const double sx = agent.config.spawn().x_m();
  const double sy = agent.config.spawn().y_m();
  const double off = agent.config.spawn().heading_offset_rad();
  if (trigger.spawn_frame() == VirtualSceneCircleTrigger::TRIGGER_EGO) {
    const double c = std::cos(ego.world_heading);
    const double s = std::sin(ego.world_heading);
    *x = ego.world_x + sx * c - sy * s;
    *y = ego.world_y + sx * s + sy * c;
    // 位置按触发时刻自车系，航向按世界系：交通参与者沿道路方向生成，
    // 不随自车弯道航向旋转（否则匝道上的自车会把主路目标带偏）。
    *heading = off;
    return true;
  }
  if (trigger.spawn_frame() == VirtualSceneCircleTrigger::RELATIVE_OBJECT) {
    const int32_t ref = trigger.spawn_object_id();
    for (const auto& other : agents_) {
      if (other.id == ref && !other.absent) {
        const double c = std::cos(other.world_heading);
        const double s = std::sin(other.world_heading);
        *x = other.world_x + sx * c - sy * s;
        *y = other.world_y + sx * s + sy * c;
        *heading = other.world_heading + off;
        return true;
      }
    }
    return false;
  }
  // SCENE_START_EGO：场景启动时锚定的固定世界点
  *x = agent.wait_world_x;
  *y = agent.wait_world_y;
  *heading = agent.wait_world_heading;
  return true;
}

void TriggerSceneEngine::RecordEvent(int32_t object_id, double time_sec,
                                     const std::string& kind, int segment) {
  events_.push_back({object_id, time_sec, kind, segment});
  history_.push_back({object_id, time_sec, kind, segment});
}

bool TriggerSceneEngine::LatestEvent(int32_t object_id, const std::string& kind,
                                     double after_sec, double* time,
                                     int segment) const {
  for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
    if (it->object_id == object_id && it->kind == kind &&
        (segment < 0 || it->segment_index == segment) &&
        it->timestamp_sec > after_sec + 1e-9) {
      *time = it->timestamp_sec;
      return true;
    }
  }
  return false;
}

bool TriggerSceneEngine::EvaluateRelative(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego,
    const Trigger& tr) const {
  if (agent.absent || tr.relative_size() == 0) return false;
  const double c = std::cos(ego.world_heading);
  const double s = std::sin(ego.world_heading);
  const double dx = agent.world_x - ego.world_x;
  const double dy = agent.world_y - ego.world_y;
  const double x = dx * c + dy * s - (ego_length_ * 0.5 - ego_back_overhang_);
  const double y = dy * c - dx * s;
  const bool front = x >= 0.0;
  const auto& shape = agent.config.shape();
  const double length = shape.length() > 0.0 ? shape.length() : 4.5;
  const double width = shape.width() > 0.0 ? shape.width() : 1.8;
  const double yaw = agent.world_heading - ego.world_heading;
  const double extent = (length * std::fabs(std::cos(yaw)) +
                         width * std::fabs(std::sin(yaw))) * 0.5;
  const double gap = std::max(0.0, std::fabs(x) - ego_length_ * 0.5 - extent);
  const double target_v = agent.world_vx * c + agent.world_vy * s;
  const double dv = target_v - ego.speed_mps;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(extent) ||
      !std::isfinite(dv)) return false;

  // 每次使用同一帧的几何和速度，不缓存之前满足过的单项条件。
  const auto matches = [&](const Trigger::RelativeCondition& row) {
    double value;
    if (row.metric() == Trigger::RELATIVE_SPEED) {
      value = dv;
    } else if (row.metric() == Trigger::LATERAL_DISTANCE) {
      if (row.direction() != (y >= 0.0 ? Trigger::LEFT : Trigger::RIGHT)) return false;
      value = std::fabs(y);
    } else {
      if (row.direction() != (front ? Trigger::FRONT : Trigger::REAR)) return false;
      value = gap;
      // 纵向 TTC 不推定两车同车道；THW 使用后车向前的速度。
      if (row.metric() == Trigger::TTC || row.metric() == Trigger::THW) {
        const double speed = row.metric() == Trigger::TTC
            ? (front ? -dv : dv) : (front ? ego.speed_mps : target_v);
        if (speed <= 1e-6) return false;
        value /= speed;
      }
    }
    return row.op() == Trigger::LTE ? value <= row.value() + 1e-9
                                   : value + 1e-9 >= row.value();
  };
  for (const auto& row : tr.relative()) {
    if (matches(row) == tr.match_any()) return tr.match_any();
  }
  return !tr.match_any();
}

bool TriggerSceneEngine::EvaluateCondition(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego,
    const Trigger& tr, bool target_level, double* event_time) const {
  *event_time = -1.0;
  bool ready = false;
  if (tr.condition() == Trigger::RELATIVE) {
    return EvaluateRelative(agent, ego, tr);
  } else if (tr.condition() == Trigger::TIME) {
    double origin = run_origin_sec_;
    if (!target_level && !tr.has_at_sec()) {
      // 允许打断时从上一段启动计时，自然完成转待命不重置。
      origin = tr.interrupt_prev() ? agent.seg_start_sec : agent.seg_arm_sec;
    }
    ready = ego.timestamp_sec - origin + 1e-9 >=
            (tr.has_at_sec() ? tr.at_sec() : tr.delay_sec());
  } else if (tr.condition() == Trigger::AFTER) {
    const int32_t id = tr.after_object_id() == 0 ? agent.id : tr.after_object_id();
    const double consumed = target_level ? agent.after_consumed_sec : -1.0;
    double time = 0.0;
    ready = LatestEvent(id, tr.after_kind(), consumed, &time, tr.after_segment()) &&
            ego.timestamp_sec + 1e-9 >= time + tr.after_delay_sec();
    if (ready) *event_time = time;
  } else {
    ready = EvaluateInside(agent, ego, tr, target_level);
  }
  if (tr.relative_size() == 0) return ready;
  return tr.match_any() ? ready || EvaluateRelative(agent, ego, tr)
                        : ready && EvaluateRelative(agent, ego, tr);
}

bool TriggerSceneEngine::EvaluateInside(
    const LiveAgent& agent, const VirtualSceneEgoInput& ego,
    const VirtualSceneCircleTrigger& trigger, bool target_level) const {
  double cx = 0.0;
  double cy = 0.0;
  if (!CenterPosition(agent, trigger, target_level, &cx, &cy)) {
    return false;
  }
  const double radius = trigger.radius_m();
  if (trigger.subject() == VirtualSceneCircleTrigger::ANY_OBJECT) {
    for (const auto& other : agents_) {
      if (other.id == agent.id || other.absent) {
        continue;
      }
      if (std::hypot(other.world_x - cx, other.world_y - cy) <= radius) {
        return true;
      }
    }
    return false;
  }
  double sx = 0.0;
  double sy = 0.0;
  if (!SubjectPosition(agent, ego, trigger, &sx, &sy)) {
    return false;
  }
  return std::hypot(sx - cx, sy - cy) <= radius;
}

void TriggerSceneEngine::CheckInterrupt(
    LiveAgent* agent, const VirtualSceneEgoInput& ego) {
  if (!agent->has_interrupt || agent->waiting || agent->seg_waiting) return;
  const auto acts = CollectActions(agent->config);
  const int next = agent->seg_index + 1;
  if (next >= static_cast<int>(acts.size())) return;
  const auto& tr = acts[next]->trigger();
  if (!tr.interrupt_prev()) return;
  const double duration =
      std::max(1e-3, acts[agent->seg_index]->duration_sec());
  // 正常结束的边界不抢占；segment_done 仍由原来的段结束逻辑发出。
  if (ego.timestamp_sec - agent->seg_start_sec + 1e-9 >= duration) return;
  // 本帧可能刚启动了上一段，须取切换后的真实位姿和速度。
  AgentWorldPose(*agent, ego, &agent->world_x, &agent->world_y,
                 &agent->world_heading, &agent->world_vx, &agent->world_vy);
  double event_time = 0.0;
  if (!EvaluateCondition(*agent, ego, tr, false, &event_time)) return;
  RecordEvent(agent->id, ego.timestamp_sec, "segment_interrupted",
              agent->seg_index);
  agent->seg_index = next;
  StartSegment(agent, ego, agent->world_x, agent->world_y, agent->world_heading,
               agent->world_vx, agent->world_vy, ego.timestamp_sec);
}

void TriggerSceneEngine::StepAgents(const VirtualSceneEgoInput& ego,
                                    bool initial) {
  const double now = ego.timestamp_sec;
  // 第一遍：缓存所有目标当前世界位姿（跟随圆心/主体引用要用）。
  for (auto& agent : agents_) {
    if (agent.absent) continue;
    AgentWorldPose(agent, ego, &agent.world_x, &agent.world_y,
                   &agent.world_heading, &agent.world_vx, &agent.world_vy);
    last_positions_[agent.id] = {agent.world_x, agent.world_y};
  }
  // 第二遍：动作线结束处理（once/无触发器回收；repeat 原地再武装）。
  std::vector<LiveAgent> kept;
  kept.reserve(agents_.size());
  for (auto& agent : agents_) {
    if (!agent.waiting && !agent.seg_waiting) {
      const auto acts = CollectActions(agent.config);
      const double dur = std::max(1.0e-3, acts[agent.seg_index]->duration_sec());
      const double age_seg = now - agent.seg_start_sec;
      const bool last = agent.seg_index + 1 >= static_cast<int>(acts.size());
      const bool extended = !last && ExtendedTrigger(acts[agent.seg_index + 1]->trigger());
      // 新条件在上一段自然结束的同一帧也要评估，不能漏掉只持续一帧的窗口。
      if (age_seg > dur || (extended && age_seg + 1e-9 >= dur)) {
        const double end_sec = agent.seg_start_sec + dur;
        // 新触发段等待期间从上段精确结束位置滑行，避免自车滑动帧重复位移。
        auto boundary = ego;
        if (extended) boundary.timestamp_sec = end_sec;
        double bx = 0, by = 0, bh = 0, bvx = 0, bvy = 0;
        RunningWorldPose(agent, boundary, dur, &bx, &by, &bh, &bvx, &bvy);
        if (extended && std::hypot(bvx, bvy) > 1e-6) {
          bh = std::atan2(bvy, bvx);  // 与运行中障碍物的实际朝向一致。
        }
        RecordEvent(agent.id, end_sec, "segment_done", agent.seg_index);
        agent.hold_wx = bx; agent.hold_wy = by; agent.hold_wh = bh;
        agent.hold_wvx = bvx; agent.hold_wvy = bvy;
        if (!last) {
          agent.seg_index += 1;
          agent.seg_arm_sec = end_sec;
          if (acts[agent.seg_index]->has_trigger()) {
            agent.seg_waiting = true;
            if (extended) {
              AgentWorldPose(agent, ego, &agent.world_x, &agent.world_y,
                             &agent.world_heading, &agent.world_vx, &agent.world_vy);
            }
          } else {
            StartSegment(&agent, ego, bx, by, bh, bvx, bvy, end_sec);
          }
          kept.push_back(agent);
          continue;
        }
        RecordEvent(agent.id, end_sec, "line_done");
      } else {
        kept.push_back(agent);
        continue;
      }
      if (agent.has_trigger && agent.config.circle_trigger().repeat()) {
        if (agent.config.circle_trigger().effect() ==
            VirtualSceneCircleTrigger::SPAWN) {
          // 延迟生成 + repeat：动作线结束后目标重新消失，等下次进圆再生成。
          agent.absent = true;
        } else {
          Reanchor(&agent, ego, agent.world_x, agent.world_y,
                   agent.world_heading);
        }
        agent.waiting = true;
        agent.seg_index = 0;
        agent.seg_waiting = false;
        agent.seg_start_sec = now;
        agent.seg_start_pose = {agent.spawn_veh_x, agent.spawn_veh_y,
                                agent.spawn_heading_offset_rad,
                                agent.speed_mps, 0.0, 0.0};
        {
          const auto acts0 = CollectActions(agent.config);
          if (!acts0.empty() && UsesSpeedOverride(*acts0[0])) {
            agent.seg_start_pose.speed = ResolveActionSpeed(
                *acts0[0], agent.spawn_ego_speed_mps,
                agent.seg_start_pose.speed);
          }
        }
        // 再武装时记录整个条件组的值，持续满足不能反复启动动作线。
        const auto& tr = agent.config.circle_trigger();
        if (tr.relative_size() > 0) {
          AgentWorldPose(agent, ego, &agent.world_x, &agent.world_y,
                         &agent.world_heading, &agent.world_vx, &agent.world_vy);
        }
        double ignored = 0.0;
        agent.inside_prev = (tr.condition() == Trigger::CIRCLE || tr.relative_size() > 0) &&
                            EvaluateCondition(agent, ego, tr, true, &ignored);
        RecordEvent(agent.id, now, "rearm");
        kept.push_back(agent);
      }
      continue;
    }
    kept.push_back(agent);
  }
  agents_.swap(kept);
  // 第三遍 a：段待触发评估（P2a）。
  for (auto& agent : agents_) {
    if (!agent.seg_waiting) continue;
    const auto acts = CollectActions(agent.config);
    const auto& tr = acts[agent.seg_index]->trigger();
    double ev_t = 0.0;
    // 段等待在首次满足条件时结束，未满足时不会记住任何单项条件。
    if (EvaluateCondition(agent, ego, tr, false, &ev_t)) {
      const double dt = now - agent.seg_arm_sec;
      StartSegment(&agent, ego, agent.hold_wx + agent.hold_wvx * dt,
                   agent.hold_wy + agent.hold_wvy * dt, agent.hold_wh,
                   agent.hold_wvx, agent.hold_wvy, now);
      agent.seg_waiting = false;
    }
  }
  // 第三遍 b：待命目标的进入边沿评估与触发。
  for (auto& agent : agents_) {
    if (!agent.waiting) {
      continue;
    }
    const auto& cond = agent.config.circle_trigger();
    if (initial && cond.relative_size() == 0) continue;
    double event_time = 0.0;
    const bool ready = EvaluateCondition(agent, ego, cond, true, &event_time);
    const bool needs_edge = cond.condition() == Trigger::CIRCLE ||
                            cond.relative_size() > 0;
    if (ready && (!needs_edge || !agent.inside_prev)) {
      const bool spawn_mode =
          agent.config.circle_trigger().effect() ==
          VirtualSceneCircleTrigger::SPAWN;
      double sx = agent.world_x;
      double sy = agent.world_y;
      double sh = agent.world_heading;
      bool anchored = true;
      if (spawn_mode) {
        anchored = SpawnWorldPose(agent, ego, &sx, &sy, &sh);
      }
      if (anchored) {
        Reanchor(&agent, ego, sx, sy, sh);
        agent.waiting = false;
        agent.absent = false;
        agent.fired = true;
        agent.seg_index = 0;
        agent.seg_waiting = false;
        agent.seg_start_sec = now;
        agent.seg_start_pose = {agent.spawn_veh_x, agent.spawn_veh_y,
                                agent.spawn_heading_offset_rad,
                                agent.speed_mps, 0.0, 0.0};
        {
          const auto acts0 = CollectActions(agent.config);
          if (!acts0.empty() && UsesSpeedOverride(*acts0[0])) {
            agent.seg_start_pose.speed = ResolveActionSpeed(
                *acts0[0], agent.spawn_ego_speed_mps,
                agent.seg_start_pose.speed);
          }
        }
        if (event_time >= 0.0) {
          agent.after_consumed_sec = event_time;
        }
        RecordEvent(agent.id, now, spawn_mode ? "spawn" : "fire");
      }
    }
    if (needs_edge) agent.inside_prev = ready;
  }
  // 每目标只检查紧邻的下一段，每帧最多提前切换一次。
  for (auto& agent : agents_) {
    CheckInterrupt(&agent, ego);
  }
  if (agents_.empty()) {
    running_ = false;
    finished_ = true;
  }
}

void TriggerSceneEngine::FillOutput(const VirtualSceneEgoInput& ego,
                                    VirtualSceneTick* tick) {
  tick->prediction.Clear();
  tick->prediction.mutable_header()->set_timestamp_sec(ego.timestamp_sec);
  tick->prediction.mutable_header()->set_module_name("virtual_scene");
  tick->prediction.mutable_localization_pose()->set_x(ego.world_x);
  tick->prediction.mutable_localization_pose()->set_y(ego.world_y);
  tick->prediction.mutable_localization_pose()->set_theta(ego.world_heading);

  for (auto& agent : agents_) {
    if (agent.config.shape().kind() == VirtualSceneShape::OCC || agent.absent) {
      continue;
    }
    const double age = ego.timestamp_sec - agent.spawn_time_sec;
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    if (agent.seg_waiting) {
      // 段待触发：直接用第一遍缓存的滑行世界位姿
      x = agent.world_x;
      y = agent.world_y;
      heading = agent.world_heading;
      pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y,
                                        ego.world_heading, &x, &y, &heading);
      const double c = std::cos(ego.world_heading), s = std::sin(ego.world_heading);
      vx = agent.world_vx * c + agent.world_vy * s;
      vy = -agent.world_vx * s + agent.world_vy * c;
    } else if (agent.waiting) {
      double wx = 0.0;
      double wy = 0.0;
      double wh = 0.0;
      double wvx = 0.0;
      double wvy = 0.0;
      WaitWorldPose(agent, age, &wx, &wy, &wh, &wvx, &wvy);
      x = wx;
      y = wy;
      heading = wh;
      pnc::TransformLocalToVehicleCoord(ego.world_x, ego.world_y,
                                        ego.world_heading, &x, &y, &heading);
      const double cos_h = std::cos(ego.world_heading);
      const double sin_h = std::sin(ego.world_heading);
      vx = wvx * cos_h + wvy * sin_h;
      vy = -wvx * sin_h + wvy * cos_h;
    } else {
      AgentPoseInVehicle(agent, ego, age, &x, &y, &heading, &vx, &vy);
    }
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

VirtualSceneTick TriggerSceneEngine::Tick(const VirtualSceneEgoInput& ego) {
  VirtualSceneTick tick;
  tick.enabled = true;
  tick.scenario_id = active_scenario_id_;
  if (active_scene_ != nullptr) {
    tick.scenario_name = active_scene_->name();
  }

  if (has_prev_time_ && ego.timestamp_sec + 1.0e-3 < prev_time_sec_) {
    if (trigger_ == VirtualSceneTrigger::ON_TIME) {
      running_ = false;
      finished_ = false;
      agents_.clear();
      last_positions_.clear();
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

std::vector<TriggerSceneEngine::TriggerEvent> TriggerSceneEngine::TakeEvents() {
  std::vector<TriggerEvent> events;
  events.swap(events_);
  return events;
}

std::vector<TriggerSceneEngine::AgentStatus> TriggerSceneEngine::TriggerStatus()
    const {
  std::vector<AgentStatus> status;
  for (const auto& agent : agents_) {
    if (agent.has_trigger) {
      status.push_back({agent.id, agent.waiting, agent.fired, agent.absent});
    }
  }
  return status;
}

}  // namespace simulator
}  // namespace deepway
