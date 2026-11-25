/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>

#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/world/prediction_obstacle_utils.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double value, double expected, double tol,
                const std::string& message) {
  ExpectTrue(std::fabs(value - expected) <= tol, message);
}

WorldModelObstacle MakeMoving(double x, double vx, double ax) {
  WorldModelObstacle obstacle;
  obstacle.x = x;
  obstacle.y = 0.0;
  obstacle.vx = vx;
  obstacle.vy = 0.0;
  obstacle.native_vx = vx;
  obstacle.native_vy = 0.0;
  obstacle.ax = ax;
  obstacle.ay = 0.0;
  obstacle.has_acceleration = true;
  obstacle.heading = 0.0;
  return obstacle;
}

const WorldModelObstacle::TrajectoryPoint* PointAt(
    const WorldModelObstacle::PredictionTrajectory& trajectory, double t) {
  for (const auto& point : trajectory.points) {
    if (std::fabs(point.relative_time - t) < 1.0e-6) {
      return &point;
    }
  }
  return nullptr;
}

void TestZeroAccelMatchesConstantVelocity() {
  auto obstacle = MakeMoving(10.0, 8.0, 0.0);
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 2.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  const auto* p2 = PointAt(trajectory, 2.0);
  ExpectTrue(p1 != nullptr && p2 != nullptr, "CV samples exist");
  ExpectNear(p1->x, 18.0, 1.0e-6, "x = x0 + vx t when a=0");
  ExpectNear(p2->x, 26.0, 1.0e-6, "x at horizon when a=0");
  ExpectNear(p2->a, 0.0, 1.0e-6, "a stays 0 without accel");
}

void TestNativeVelocityOverridesSelectedSpeedAndAcceleration() {
  auto obstacle = MakeMoving(0.0, 10.0, -2.0);
  obstacle.native_vx = 3.0;
  obstacle.native_vy = -0.5;
  obstacle.vy = 4.0;
  obstacle.ay = 5.0;
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 2.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  ExpectTrue(p1 != nullptr, "native CV sample at 1s exists");
  if (p1 == nullptr) return;
  ExpectNear(p1->x, 3.0, 1.0e-6, "x uses native vx instead of selected vx");
  ExpectNear(p1->y, -0.5, 1.0e-6, "y uses native vy instead of selected vy");
  ExpectNear(p1->v, std::hypot(3.0, -0.5), 1.0e-6, "native speed is constant");
  ExpectNear(p1->a, 0.0, 1.0e-6, "acceleration is ignored on both axes");
}

void TestAccelerationDoesNotStopOrReversePrediction() {
  auto obstacle = MakeMoving(0.0, 4.0, -4.0);
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 3.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  const auto* p_late = PointAt(trajectory, 3.0);
  ExpectTrue(p1 != nullptr && p_late != nullptr, "CV samples exist");
  if (p1 == nullptr || p_late == nullptr) return;
  ExpectNear(p1->x, 4.0, 1.0e-6, "brake estimate does not change position");
  ExpectNear(p_late->x, 12.0, 1.0e-6, "native velocity continues to horizon");
  ExpectNear(p_late->v, 4.0, 1.0e-6, "brake estimate does not change speed");
}

void TestKinematicTrajectoryPreservesBodyHeading() {
  const double velocities[][2] = {{0.605304, 0.085507}, {10.0, -2.0},
                                  {-3.0, 0.5}, {0.0, 2.0}, {0.0, 0.0}};
  for (const auto& velocity : velocities) {
    auto obstacle = MakeMoving(10.0, velocity[0], 0.0);
    obstacle.y = 3.0;
    obstacle.native_vy = velocity[1];
    obstacle.heading = 0.3;
    for (double horizon : {0.0, 2.0}) {
      const auto trajectory =
          BuildKinematicTrajectory(obstacle, horizon, 0, 0.5);
      ExpectTrue(!trajectory.points.empty(), "CV keeps at least one sample");
      for (const auto& point : trajectory.points) {
        ExpectNear(point.theta, obstacle.heading, 1.0e-9,
                   "CV preserves body heading at every sample");
        ExpectNear(point.x, obstacle.x + velocity[0] * point.relative_time,
                   1.0e-9, "preserving body heading does not change native vx");
        ExpectNear(point.y, obstacle.y + velocity[1] * point.relative_time,
                   1.0e-9, "preserving body heading does not change native vy");
      }
    }
  }
}

void TestZeroNativeVelocityKeepsPose() {
  auto obstacle = MakeMoving(0.0, 10.0, -4.0);
  obstacle.native_vx = 0.0;
  obstacle.heading = 0.3;
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 1.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  ExpectTrue(p1 != nullptr, "sample exists");
  if (p1 == nullptr) return;
  ExpectNear(p1->x, 0.0, 1.0e-6, "zero native speed keeps current position");
  ExpectNear(p1->v, 0.0, 1.0e-6, "zero native speed stays stationary");
  ExpectNear(p1->theta, 0.3, 1.0e-6, "stationary prediction keeps body heading");
}

void Test36737FallbackDoesNotInventFrontCollision() {
  auto obstacle = MakeMoving(9.350401, 8.111773, -5.236367);
  obstacle.y = 7.220993;
  obstacle.native_vy = -0.384497;
  obstacle.vy = -0.384497;
  obstacle.heading = -0.007763;
  obstacle.length = 11.760439;
  obstacle.width = 2.790323;
  obstacle.frenet_fit.reason = "outside_roi";
  PredictionObstacleCollisionConfig config;
  config.obstacle_trajectory_source = "history_fit";
  config.future_trajectory_horizon_sec = 4.0;
  config.obstacle_buffer_m = 0.3;
  std::string source, reason;
  obstacle.collision_prediction_trajectories =
      SelectCollisionTrajectories(obstacle, config, &source, &reason);
  obstacle.collision_prediction_cached = true;
  ExpectTrue(source == "kinematic" &&
                 reason == "history_unavailable_or_incomplete:outside_roi",
             "outside ROI uses kinematic fallback");
  for (const auto& point : obstacle.collision_prediction_trajectories[0].points) {
    ExpectNear(point.theta, obstacle.heading, 1.0e-6,
               "36737 retains body heading through the horizon");
    ExpectNear(point.a, 0.0, 1.0e-6, "36737 ignores filtered acceleration");
  }
  EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  for (int i = 0; i <= 20; ++i) {
    EgoPredictedTrajectorySample sample;
    sample.relative_time = i * 0.2;
    sample.x = 9.551448 * sample.relative_time -
               0.5 * 0.963496 * sample.relative_time * sample.relative_time;
    sample.path_s = sample.x;
    // Frame 578's buffered tractor on the nearly straight ego path.
    sample.tractor_polygon = {{sample.x + 6.721, 1.475},
                              {sample.x + 6.721, -1.475},
                              {sample.x - 1.654, -1.475},
                              {sample.x - 1.654, 1.475}};
    ego.trajectory_samples.push_back(sample);
  }
  const auto collision = EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, EgoGeometryConfig{}, config, TrailerCollisionConfig{},
      false, nullptr);
  ExpectTrue(collision.severity == RiskSeverity::NONE,
             "36737 native CV fallback does not invent FRONT_LEFT collision");
}

void TestFrame69FallbackDoesNotRotateTruckIntoEgo() {
  auto obstacle = MakeMoving(17.039669, 0.605304, 0.0);
  obstacle.y = 3.672919;
  obstacle.native_vy = 0.085507;
  obstacle.vy = obstacle.native_vy;
  obstacle.heading = 0.009463;
  obstacle.length = 13.797045;
  obstacle.width = 2.706951;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.sub_type = WorldModelObstacle::ObstacleSubType::ST_FREIGHT_HAULER;
  obstacle.frenet_fit.reason = "history_speed_below_threshold";
  PredictionObstacleCollisionConfig config;
  config.obstacle_trajectory_source = "history_fit";
  config.future_trajectory_horizon_sec = 4.0;
  config.truck_obstacle_buffer_m = 0.3;
  // The direct geometry query receives the subtype-selected buffer.
  config.obstacle_buffer_m = PredictionObstacleBufferM(config, obstacle);
  std::string source, reason;
  obstacle.collision_prediction_trajectories =
      SelectCollisionTrajectories(obstacle, config, &source, &reason);
  obstacle.collision_prediction_cached = true;
  ExpectTrue(source == "kinematic" &&
                 reason == "history_unavailable_or_incomplete:"
                           "history_speed_below_threshold",
             "frame 69 low-speed truck uses CV fallback");

  // Frame 69's buffered tractor pose at the original 0.6s collision time.
  EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 0.6;
  sample.x = 3.751837;
  sample.y = -0.003820;
  sample.theta = -0.000824;
  sample.path_s = 3.751839;
  sample.tractor_polygon = {{10.474050, 1.465643}, {10.471620, -1.484356},
                            {2.096623, -1.477457}, {2.099053, 1.472542}};
  ego.trajectory_samples.push_back(sample);
  const auto collision = EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, EgoGeometryConfig{}, config, TrailerCollisionConfig{},
      false, nullptr);
  ExpectTrue(collision.severity == RiskSeverity::NONE,
             "frame 69 body-heading CV avoids the buffered false collision");

  // The old velocity-heading rotation must reproduce the reported contact.
  for (auto& point : obstacle.collision_prediction_trajectories[0].points) {
    point.theta = std::atan2(obstacle.native_vy, obstacle.native_vx);
  }
  const auto rotated_collision = EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, EgoGeometryConfig{}, config, TrailerCollisionConfig{},
      false, nullptr);
  ExpectTrue(rotated_collision.severity != RiskSeverity::NONE,
             "frame 69 velocity-heading rotation reproduces false collision");
  ExpectNear(rotated_collision.time_sec, 0.6, 1.0e-6,
             "frame 69 original buffered collision occurs at 0.6s");
}

void TestNativeLateralMotionStillDetectsCollision() {
  auto obstacle = MakeMoving(5.0, 0.0, 0.0);
  obstacle.y = 5.0;
  obstacle.native_vy = -2.0;
  obstacle.vy = 10.0;
  obstacle.ay = 4.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.collision_prediction_cached = true;
  obstacle.collision_prediction_trajectories = {
      BuildKinematicTrajectory(obstacle, 2.0, 0)};
  EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 2.0;
  sample.tractor_polygon = {{6.721, 1.475}, {6.721, -1.475},
                            {-1.654, -1.475}, {-1.654, 1.475}};
  ego.trajectory_samples.push_back(sample);
  const auto collision = EvaluatePredictionObstacleFutureCollision(
      obstacle, ego, EgoGeometryConfig{}, PredictionObstacleCollisionConfig{},
      TrailerCollisionConfig{}, false, nullptr);
  ExpectTrue(collision.severity != RiskSeverity::NONE,
             "native lateral motion still detects a real cut-in collision");
}

void TestPredictionOccConsumedFusionStates() {
  ExpectTrue(IsPredictionOccConsumedFusionState(8), "OCC only (8)");
  ExpectTrue(IsPredictionOccConsumedFusionState(10), "OCC|radar (10)");
  ExpectTrue(!IsPredictionOccConsumedFusionState(2), "radar-only is not OCC");
  ExpectTrue(!IsPredictionOccConsumedFusionState(8 | 32),
             "OCC|camera stays prediction");
  ExpectTrue(!IsPredictionOccConsumedFusionState(0), "unset is not OCC");
}

void TestLeadVehicleMessageSources() {
  ExpectTrue(!IsLeadVehicleMessageSource(0), "social obstacle stays");
  ExpectTrue(IsLeadVehicleMessageSource(1), "lead v2v/hold tagged");
  ExpectTrue(IsLeadVehicleMessageSource(2), "lead both tagged");
  ExpectTrue(!IsLeadVehicleMessageSource(3), "unknown source stays");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(prediction_obstacle_utils_unit_test, TestZeroAccelMatchesConstantVelocity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestZeroAccelMatchesConstantVelocity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestNativeVelocityOverridesSelectedSpeedAndAcceleration) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNativeVelocityOverridesSelectedSpeedAndAcceleration();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestAccelerationDoesNotStopOrReversePrediction) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAccelerationDoesNotStopOrReversePrediction();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestKinematicTrajectoryPreservesBodyHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKinematicTrajectoryPreservesBodyHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestZeroNativeVelocityKeepsPose) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestZeroNativeVelocityKeepsPose();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, Test36737FallbackDoesNotInventFrontCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::Test36737FallbackDoesNotInventFrontCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestFrame69FallbackDoesNotRotateTruckIntoEgo) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFrame69FallbackDoesNotRotateTruckIntoEgo();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestNativeLateralMotionStillDetectsCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNativeLateralMotionStillDetectsCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestPredictionOccConsumedFusionStates) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPredictionOccConsumedFusionStates();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(prediction_obstacle_utils_unit_test, TestLeadVehicleMessageSources) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadVehicleMessageSources();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

