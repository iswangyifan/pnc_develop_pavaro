/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "virtual_scene/virtual_scene_motion.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "common/geometry/geometry2d.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace safety_guardian {
namespace {

constexpr int32_t kPredictionFusionState = 5;  // fuod | lod
constexpr uint32_t kPrimaryDebugObstacle = 1;
constexpr double kPredictionHorizonSec = 4.0;
constexpr double kPredictionDtSec = 0.5;
double Clamp01(double value) {
  return std::max(0.0, std::min(1.0, value));
}

double Smoothstep(double ratio) {
  const double x = Clamp01(ratio);
  return x * x * (3.0 - 2.0 * x);
}

void TranslateAlongHeading(SpawnFramePose* pose, double distance) {
  pose->x += distance * std::cos(pose->heading);
  pose->y += distance * std::sin(pose->heading);
}

void SetRelativeVelocityAlongHeading(SpawnFramePose* pose, double ref_speed) {
  const double rel_v = pose->speed - ref_speed;
  pose->vx = rel_v * std::cos(pose->heading);
  pose->vy = rel_v * std::sin(pose->heading);
}

SpawnFramePose AdvanceLonSpeed(const SpawnFramePose& start, double accel,
                               double v_end, double dt, double ref_speed) {
  SpawnFramePose out = start;
  const double v0 = start.speed;
  const double a = accel;
  if (std::fabs(a) < 1.0e-6 || dt <= 0.0) {
    TranslateAlongHeading(&out, (v0 - ref_speed) * dt);
    SetRelativeVelocityAlongHeading(&out, ref_speed);
    return out;
  }
  const double dv = v_end - v0;
  double t_hit = dt;
  if (std::fabs(a) > 1.0e-6) {
    t_hit = dv / a;
  }
  if (t_hit < 0.0 || t_hit > dt) {
    const double v1 = v0 + a * dt;
    TranslateAlongHeading(&out, (v0 - ref_speed) * dt + 0.5 * a * dt * dt);
    out.speed = std::max(0.0, v1);
    SetRelativeVelocityAlongHeading(&out, ref_speed);
    return out;
  }
  const double dist_accel = v0 * t_hit + 0.5 * a * t_hit * t_hit;
  const double dist_hold = v_end * (dt - t_hit);
  TranslateAlongHeading(&out, dist_accel + dist_hold - ref_speed * dt);
  out.speed = std::max(0.0, v_end);
  SetRelativeVelocityAlongHeading(&out, ref_speed);
  return out;
}

}  // namespace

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

bool IsWorldFrame(const VirtualSceneMotion& action) {
  return action.frame() == VirtualSceneMotion::WORLD;
}

double ActionRefSpeed(const VirtualSceneMotion& action, double ego_speed) {
  return IsWorldFrame(action) ? 0.0 : ego_speed;
}

SpawnFramePose AdvanceAction(const SpawnFramePose& start,
                             const VirtualSceneMotion& action, double duration,
                             double dt, double ref_speed) {
  SpawnFramePose out = start;
  const auto type = action.type();
  if (type == VirtualSceneMotion::STATIC_WORLD) {
    out.speed = 0.0;
    out.vx = 0.0;
    out.vy = 0.0;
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
    out.vx = dx / duration;
    out.vy = dy / duration;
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
    return AdvanceLonSpeed(start, a, std::max(start.speed, v_end), dt,
                           ref_speed);
  }
  if (type == VirtualSceneMotion::BRAKE ||
      type == VirtualSceneMotion::DECELERATE) {
    const double a = std::max(0.0, action.decelerate_mps2());
    const double v_end = action.has_target_speed_mps()
                             ? std::max(0.0, action.target_speed_mps())
                             : 0.0;
    return AdvanceLonSpeed(start, -a, std::min(start.speed, v_end), dt,
                           ref_speed);
  }
  if (type == VirtualSceneMotion::CUT_IN ||
      type == VirtualSceneMotion::CUT_OUT) {
    const double ratio = Smoothstep(dt / duration);
    const double rel_v = start.speed - ref_speed;
    out.x = start.x + rel_v * dt;
    out.y = start.y + ratio * (action.target_y_m() - start.y);
    out.vx = rel_v;
    out.vy = 0.0;
    if (duration > 1.0e-6) {
      const double x = Clamp01(dt / duration);
      const double d_smooth = 6.0 * x * (1.0 - x) / duration;
      out.vy = d_smooth * (action.target_y_m() - start.y);
    }
    // 航向跟随瞬时速度方向：横移期间产生转向偏航，起止点横向速度为零、回到原航向。
    out.heading = start.heading + std::atan2(out.vy, std::max(0.1, start.speed));
    return out;
  }
  TranslateAlongHeading(&out, (start.speed - ref_speed) * dt);
  SetRelativeVelocityAlongHeading(&out, ref_speed);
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
  const auto actions = CollectActions(object);
  const double init_ref =
      actions.empty() ? ego_speed : ActionRefSpeed(*actions.front(), ego_speed);
  SetRelativeVelocityAlongHeading(&pose, init_ref);
  double t = std::max(0.0, age_sec);
  const int n = static_cast<int>(actions.size());
  for (int i = 0; i < n; ++i) {
    const VirtualSceneMotion& action = *actions[static_cast<size_t>(i)];
    if (UsesSpeedOverride(action)) {
      pose.speed = ResolveActionSpeed(action, ego_speed, pose.speed);
    }
    const double duration = std::max(1.0e-3, action.duration_sec());
    const double slice = std::min(t, duration);
    pose = AdvanceAction(pose, action, duration, slice,
                         ActionRefSpeed(action, ego_speed));
    if (t <= duration) {
      break;
    }
    t -= duration;
  }
  return pose;
}

const VirtualSceneMotion* ActionAtAge(const VirtualSceneObject& object,
                                      double age_sec, double* start_age) {
  double t = std::max(0.0, age_sec);
  double start = 0.0;
  const auto actions = CollectActions(object);
  if (actions.empty()) {
    if (start_age != nullptr) {
      *start_age = 0.0;
    }
    return nullptr;
  }
  for (std::size_t i = 0; i < actions.size(); ++i) {
    const double duration = std::max(1.0e-3, actions[i]->duration_sec());
    if (t <= duration || i + 1U == actions.size()) {
      if (start_age != nullptr) {
        *start_age = start;
      }
      return actions[i];
    }
    t -= duration;
    start += duration;
  }
  return nullptr;
}

void VirtualEgoWorldPose(double spawn_x, double spawn_y, double spawn_heading,
                         double spawn_speed, double age_sec, double* x,
                         double* y, double* heading) {
  const double t = std::max(0.0, age_sec);
  const double v = std::max(0.0, spawn_speed);
  *x = spawn_x + v * t * std::cos(spawn_heading);
  *y = spawn_y + v * t * std::sin(spawn_heading);
  *heading = spawn_heading;
}


}  // namespace safety_guardian
}  // namespace deepway
