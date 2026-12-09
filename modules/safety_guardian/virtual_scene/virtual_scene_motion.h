/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *
 * 虚拟场景动作运动学与 prediction 输出辅助（纯函数，无状态）。
 * 从 virtual_scene_engine.cc 匿名命名空间提取，供旧引擎（SG）与
 * scenario_simulator 的触发器引擎共用；行为与提取前逐字节一致。
 *****************************************************************************/

#ifndef SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_MOTION_H_
#define SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_MOTION_H_

#include <cstdint>
#include <vector>

#include "prediction_obstacle.pb.h"
#include "virtual_scene.pb.h"

namespace deepway {
namespace safety_guardian {

constexpr int32_t kVirtualIdBase = 99991;
constexpr double kStaticSpeedThresholdMps = 0.2;

struct SpawnFramePose {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double speed = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

// ---- 速度解析 ----
double ResolveSpeedConfig(const VirtualSceneSpeed& speed, double ego_speed);
double ResolveActionSpeed(const VirtualSceneMotion& action, double ego_speed,
                          double fallback);

// ---- 动作线辅助 ----
std::vector<const VirtualSceneMotion*> CollectActions(
    const VirtualSceneObject& object);
double ActionEndSec(const VirtualSceneObject& object);
bool UsesSpeedOverride(const VirtualSceneMotion& action);
bool IsWorldFrame(const VirtualSceneMotion& action);
double ActionRefSpeed(const VirtualSceneMotion& action, double ego_speed);
const VirtualSceneMotion* ActionAtAge(const VirtualSceneObject& object,
                                      double age_sec, double* start_age);

// ---- 运动学 ----
SpawnFramePose AdvanceAction(const SpawnFramePose& start,
                             const VirtualSceneMotion& action, double duration,
                             double dt, double ref_speed);
SpawnFramePose PoseAlongActions(const VirtualSceneObject& object,
                                double spawn_x, double spawn_y,
                                double spawn_heading, double start_speed,
                                double ego_speed, double age_sec);
void VirtualEgoWorldPose(double spawn_x, double spawn_y, double spawn_heading,
                         double spawn_speed, double age_sec, double* x,
                         double* y, double* heading);

// ---- prediction 输出辅助 ----
int32_t ResolveFusionState(const VirtualSceneShape& shape);
uint32_t ResolveDebugObstacle(const VirtualSceneShape& shape);
pnc::PerceptionObstacle::Type AsObstacleType(uint32_t raw);
pnc::PerceptionObstacle::SubType AsObstacleSubType(uint32_t raw);
void AddOrientedBox(double x, double y, double heading, double length,
                    double width, pnc::PerceptionObstacle* obstacle);
void AddConstantVelocityTrajectory(double x, double y, double heading,
                                   double vx, double vy,
                                   pnc::PredictionObstacle* po);

}  // namespace safety_guardian
}  // namespace deepway

#endif  // SAFETY_GUARDIAN_VIRTUAL_SCENE_VIRTUAL_SCENE_MOTION_H_
