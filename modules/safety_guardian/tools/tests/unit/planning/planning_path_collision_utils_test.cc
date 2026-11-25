/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/ego/planning_path_collision.h"

#include <vector>

#include "common/config/safety_guardian_config.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(PlanningPathCollisionUtilsTest, PlanningBufferAdd) {
  SafetyGuardianConfig config;
  EXPECT_DOUBLE_EQ(PlanningBufferAddM(config, {}, 10.0), 0.0);
  EXPECT_DOUBLE_EQ(PlanningBufferAddM(config, {0.5}, 10.0), 0.0);

  const std::vector<double> add = {0.0, 0.2, 0.4, 0.6, 0.8, 1.0};
  EXPECT_DOUBLE_EQ(PlanningBufferAddM(config, add, 0.0), 0.0);
  EXPECT_GT(PlanningBufferAddM(config, add, 10.0), 0.0);
  EXPECT_GT(PlanningBufferAddM(config, add, 20.0), 0.0);
  EXPECT_GE(PlanningBufferAddM(config, add, 100.0), 1.0);
  EXPECT_GE(PlanningBufferAddM(config, add, -10.0), 0.0);

  SafetyGuardianConfig negative = config;
  negative.lateral_escape.planning_ego_buffer_add_m = {-1.0, -1.0, -1.0,
                                                       -1.0, -1.0, -1.0};
  EXPECT_NEAR(PlanningBufferAddM(
                  negative, negative.lateral_escape.planning_ego_buffer_add_m,
                  10.0),
              0.0, 1e-12);
}

TEST(PlanningPathCollisionUtilsTest, RiskBufferLookup) {
  EXPECT_DOUBLE_EQ(RiskCollisionBufferBySpeedM({}, {}, 10.0, 0.7), 0.7);
  EXPECT_DOUBLE_EQ(RiskCollisionBufferBySpeedM({0.0, 10.0}, {0.1}, 5.0, 0.7),
                   0.7);
  const std::vector<double> speed = {0.0, 10.0, 20.0};
  const std::vector<double> buffer = {0.1, 0.2, 0.3};
  EXPECT_GT(RiskCollisionBufferBySpeedM(speed, buffer, -1.0, 0.7), 0.0);
  EXPECT_GT(RiskCollisionBufferBySpeedM(speed, buffer, 5.0, 0.7), 0.0);
  EXPECT_LE(RiskCollisionBufferBySpeedM(speed, buffer, 100.0, 0.7), 0.3);
  EXPECT_LT(
      RiskCollisionBufferBySpeedM(speed, {-0.1, -0.2, -0.3}, 5.0, 0.7, true),
      0.0);
  EXPECT_GT(RiskCollisionBufferBySpeedM(speed, buffer, -1.0, 0.7, false), 0.0);
}

TEST(PlanningPathCollisionUtilsTest, ConfigLookups) {
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.buffer_speed_kph = {0.0, 10.0, 20.0};
  config.prediction_obstacle_collision.ego_buffer_m_by_speed = {0.1, 0.2, 0.3};
  config.prediction_obstacle_collision.obstacle_buffer_m_by_speed = {0.4, 0.5, 0.6};
  config.prediction_obstacle_collision.truck_obstacle_buffer_m_by_speed = {0.7, 0.8, 0.9};
  config.prediction_obstacle_collision.vru_obstacle_buffer_m_by_speed = {1.0, 1.1, 1.2};

  EXPECT_GT(RiskEgoCollisionBufferM(config, 5.0), 0.0);
  EXPECT_GT(RiskObstacleCollisionBufferM(config, 15.0), 0.0);
  EXPECT_GT(RiskTruckObstacleCollisionBufferM(config, 100.0), 0.0);
  EXPECT_GT(RiskVruObstacleCollisionBufferM(config, -5.0), 0.0);

  config.prediction_obstacle_collision.truck_obstacle_buffer_m_by_speed.clear();
  config.prediction_obstacle_collision.vru_obstacle_buffer_m_by_speed.clear();
  config.prediction_obstacle_collision.truck_obstacle_buffer_m = -1.0;
  config.prediction_obstacle_collision.vru_obstacle_buffer_m = -1.0;
  EXPECT_LE(RiskTruckObstacleCollisionBufferM(config, 5.0), 0.0);
  EXPECT_LE(RiskVruObstacleCollisionBufferM(config, 5.0), 0.0);

  const auto scaled = MakeSpeedScaledCollisionConfig(config, 5.0);
  EXPECT_GT(scaled.ego_geometry.collision_buffer_m, 0.0);
  EXPECT_GT(scaled.prediction_obstacle_collision.obstacle_buffer_m, 0.0);

  EXPECT_GT(PlanningEgoCollisionBufferM(config, 5.0), 0.0);
  const auto clear = MakePlanningClearCollisionConfig(config, 5.0);
  EXPECT_GT(clear.ego_geometry.collision_buffer_m,
            config.ego_geometry.collision_buffer_m);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway