/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>

#include "common/world/prediction_obstacle_utils.h"
#include "common/world/world_model.h"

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

void TestUsesKalmanAcceleration() {
  auto obstacle = MakeMoving(0.0, 10.0, -2.0);
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 2.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  ExpectTrue(p1 != nullptr, "CA sample at 1s exists");
  // x = 10*1 + 0.5*(-2)*1^2 = 9
  ExpectNear(p1->x, 9.0, 1.0e-6, "x uses 0.5 a t^2");
  ExpectNear(p1->v, 8.0, 1.0e-6, "v = v0 + a t");
}

void TestBrakeDoesNotReverse() {
  // v=4, a=-4 → stop at t=1s. Horizon 3s must stay at stop pose.
  auto obstacle = MakeMoving(0.0, 4.0, -4.0);
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 3.0, 0, 0.5);
  const auto* p_stop = PointAt(trajectory, 1.0);
  const auto* p_late = PointAt(trajectory, 3.0);
  ExpectTrue(p_stop != nullptr && p_late != nullptr, "brake samples exist");
  // x_stop = 4*1 + 0.5*(-4)*1 = 2
  ExpectNear(p_stop->x, 2.0, 1.0e-5, "stop pose at t_stop");
  ExpectNear(p_late->x, 2.0, 1.0e-5, "must not reverse after stop");
  ExpectNear(p_late->v, 0.0, 1.0e-6, "speed is zero after stop");
}

void TestIgnoresAccelWhenFlagFalse() {
  auto obstacle = MakeMoving(0.0, 10.0, -4.0);
  obstacle.has_acceleration = false;
  const auto trajectory =
      BuildKinematicTrajectory(obstacle, 1.0, 0, 0.5);
  const auto* p1 = PointAt(trajectory, 1.0);
  ExpectTrue(p1 != nullptr, "sample exists");
  ExpectNear(p1->x, 10.0, 1.0e-6, "without has_acceleration keep CV");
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
  ExpectTrue(IsLeadVehicleMessageSource(1), "lead v2v/hold dropped");
  ExpectTrue(IsLeadVehicleMessageSource(2), "lead both dropped");
  ExpectTrue(!IsLeadVehicleMessageSource(3), "unknown source stays");
}

}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestZeroAccelMatchesConstantVelocity();
  deepway::safety_guardian::TestUsesKalmanAcceleration();
  deepway::safety_guardian::TestBrakeDoesNotReverse();
  deepway::safety_guardian::TestIgnoresAccelWhenFlagFalse();
  deepway::safety_guardian::TestPredictionOccConsumedFusionStates();
  deepway::safety_guardian::TestLeadVehicleMessageSources();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "prediction obstacle utils tests passed." << std::endl;
  return 0;
}
