/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>

#include "common/world/target_lateral_buffer.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectNear(double actual, double expected, double eps,
                const std::string& message) {
  if (std::fabs(actual - expected) > eps) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

void TestZeroBufferIsNoOp() {
  WorldModelObstacle obstacle;
  obstacle.y = 2.5;
  WorldModelObstacle::PredictionTrajectory traj;
  WorldModelObstacle::TrajectoryPoint point;
  point.y = 2.7;
  traj.points.push_back(point);
  obstacle.prediction_trajectories.push_back(traj);

  ApplyTargetLateralBuffer(0.0, &obstacle);
  ExpectNear(obstacle.y, 2.5, 1.0e-12, "zero buffer must not move obstacle y");
  ExpectNear(obstacle.prediction_trajectories.front().points.front().y, 2.7,
             1.0e-12, "zero buffer must not move trajectory y");
}

void TestPositiveBufferMovesLeft() {
  WorldModelObstacle obstacle;
  obstacle.y = 2.5;
  WorldModelObstacle::PredictionTrajectory traj;
  WorldModelObstacle::TrajectoryPoint p0;
  p0.y = 2.7;
  WorldModelObstacle::TrajectoryPoint p1;
  p1.y = 3.1;
  traj.points.push_back(p0);
  traj.points.push_back(p1);
  obstacle.prediction_trajectories.push_back(traj);

  ApplyTargetLateralBuffer(1.25, &obstacle);
  ExpectNear(obstacle.y, 3.75, 1.0e-12, "positive buffer is +y left");
  ExpectNear(obstacle.prediction_trajectories.front().points[0].y, 3.95,
             1.0e-12, "positive buffer shifts first traj y");
  ExpectNear(obstacle.prediction_trajectories.front().points[1].y, 4.35,
             1.0e-12, "positive buffer shifts later traj y");
}

void TestNegativeBufferMovesRight() {
  WorldModelOccPolygon polygon;
  polygon.points.push_back(WorldModelOccPoint{10.0, 1.5});
  polygon.points.push_back(WorldModelOccPoint{12.0, 1.8});

  ApplyTargetLateralBuffer(-0.4, &polygon);
  ExpectNear(polygon.points[0].y, 1.1, 1.0e-12, "negative buffer is -y right");
  ExpectNear(polygon.points[1].y, 1.4, 1.0e-12,
             "negative buffer shifts every OCC vertex");
  ExpectNear(polygon.points[0].x, 10.0, 1.0e-12, "buffer must not change x");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestZeroBufferIsNoOp();
  deepway::safety_guardian::TestPositiveBufferMovesLeft();
  deepway::safety_guardian::TestNegativeBufferMovesRight();
  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "target lateral buffer tests passed." << std::endl;
  return 0;
}
