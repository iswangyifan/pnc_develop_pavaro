/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/geometry2d.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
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

EgoGeometryConfig MirrorGeom(bool enable) {
  EgoGeometryConfig geom;
  geom.ego_half_width_m = 1.3;
  geom.ego_front_offset_m = 6.5;
  geom.ego_rear_offset_m = 1.5;
  geom.collision_buffer_m = 0.0;
  geom.enable_side_mirrors = enable;
  geom.mirror_protrusion_m = 0.30;
  geom.mirror_length_m = 0.40;
  geom.mirror_rear_of_front_m = 0.35;
  return geom;
}

EgoPredictedTrajectorySample MakeSample(const EgoGeometryConfig& geom) {
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 0.0;
  sample.path_s = 0.0;
  sample.x = 0.0;
  sample.y = 0.0;
  sample.theta = 0.0;
  sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
      {0.0, 0.0}, 0.0, geom.ego_front_offset_m, geom.ego_rear_offset_m,
      geom.ego_half_width_m);
  if (geom.enable_side_mirrors) {
    sample.mirror_polygon = geometry::BuildMirrorPolygon(
        {0.0, 0.0}, 0.0, geom.ego_front_offset_m, geom.ego_half_width_m,
        geom.mirror_protrusion_m, geom.mirror_length_m,
        geom.mirror_rear_of_front_m);
  }
  return sample;
}

EgoPredictedTrajectory MakeEgo(const EgoPredictedTrajectorySample& sample) {
  EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  ego.path_valid = true;
  ego.horizon_sec = 1.0;
  ego.trajectory_samples.push_back(sample);
  return ego;
}

WorldModelObstacle MakeBoxObstacle(double x, double y, double length,
                                   double width,
                                   WorldModelObstacle::ObstacleSubType sub,
                                   WorldModelObstacle::ObstacleType type) {
  WorldModelObstacle obstacle;
  obstacle.id = 1;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.length = length;
  obstacle.width = width;
  obstacle.heading = 0.0;
  obstacle.sub_type = sub;
  obstacle.type = type;
  obstacle.is_static = true;
  return obstacle;
}

// Place a thin box that only overlaps the left mirror, not the body.
WorldModelObstacle MirrorOnlyTouch(WorldModelObstacle::ObstacleSubType sub,
                                   WorldModelObstacle::ObstacleType type) {
  // Body half-width 1.3; mirror flush [1.3, 1.6]. Obstacle at y=1.55 with
  // width 0.3 covers [1.40, 1.70] — overlaps mirror, clears body.
  return MakeBoxObstacle(/*x=*/6.0, /*y=*/1.55, /*length=*/1.0, /*width=*/0.3,
                         sub, type);
}

void TestBodyUnchangedWhenMirrorsEnabled() {
  const auto off = MakeSample(MirrorGeom(false));
  const auto on = MakeSample(MirrorGeom(true));
  ExpectTrue(off.tractor_polygon.size() == on.tractor_polygon.size(),
             "tractor_polygon size unchanged with mirrors");
  ExpectTrue(off.tractor_polygon.size() == 4U, "body is a box");
  for (std::size_t i = 0; i < off.tractor_polygon.size(); ++i) {
    ExpectTrue(std::fabs(off.tractor_polygon[i].x - on.tractor_polygon[i].x) <
                       1.0e-9 &&
                   std::fabs(off.tractor_polygon[i].y - on.tractor_polygon[i].y) <
                       1.0e-9,
               "tractor_polygon corners unchanged with mirrors");
  }
  ExpectTrue(on.mirror_polygon.size() == 2U, "two mirror boxes when enabled");
  ExpectTrue(off.mirror_polygon.empty(), "no mirrors when disabled");
}

void TestLargeTruckMirrorHit() {
  const auto geom = MirrorGeom(true);
  const auto ego = MakeEgo(MakeSample(geom));
  PredictionObstacleCollisionConfig config;
  config.obstacle_buffer_m = 0.0;
  config.future_trajectory_horizon_sec = 1.0;

  auto freight = MirrorOnlyTouch(
      WorldModelObstacle::ObstacleSubType::ST_FREIGHT_HAULER,
      WorldModelObstacle::ObstacleType::VEHICLE);
  ExpectTrue(IsLargeTruckObstacle(freight), "freight is large truck");
  const auto freight_hit = QueryPredictionObstaclePathCollision(
      ego, freight, geom, config, false);
  ExpectTrue(freight_hit.valid && freight_hit.body_clearance_m <= 1.0e-6,
             "freight grazing mirror reports overlap");
  ExpectTrue(freight_hit.contact_detail.valid &&
                 freight_hit.contact_detail.body == "MIRROR",
             "freight mirror hit tags contact_body=MIRROR");

  auto bus = MirrorOnlyTouch(WorldModelObstacle::ObstacleSubType::ST_BUS,
                             WorldModelObstacle::ObstacleType::VEHICLE);
  ExpectTrue(IsLargeTruckObstacle(bus), "bus is large truck");
  const auto bus_hit =
      QueryPredictionObstaclePathCollision(ego, bus, geom, config, false);
  ExpectTrue(bus_hit.valid && bus_hit.body_clearance_m <= 1.0e-6,
             "bus grazing mirror reports overlap");
  ExpectTrue(bus_hit.contact_detail.valid &&
                 bus_hit.contact_detail.body == "MIRROR",
             "bus mirror hit tags contact_body=MIRROR");
}

void TestCarAndVruIgnoreMirrors() {
  const auto geom = MirrorGeom(true);
  const auto ego = MakeEgo(MakeSample(geom));
  PredictionObstacleCollisionConfig config;
  config.obstacle_buffer_m = 0.0;
  config.future_trajectory_horizon_sec = 1.0;

  auto car = MirrorOnlyTouch(WorldModelObstacle::ObstacleSubType::ST_CAR,
                             WorldModelObstacle::ObstacleType::VEHICLE);
  ExpectTrue(!IsLargeTruckObstacle(car), "car is not large truck");
  const auto car_hit =
      QueryPredictionObstaclePathCollision(ego, car, geom, config, false);
  ExpectTrue(!car_hit.valid || car_hit.body_clearance_m > 1.0e-3,
             "car grazing mirror does not count as body overlap");

  auto vru = MirrorOnlyTouch(WorldModelObstacle::ObstacleSubType::ST_PEDESTRIAN,
                             WorldModelObstacle::ObstacleType::PEDESTRIAN);
  ExpectTrue(!IsLargeTruckObstacle(vru), "VRU is not large truck");
  const auto vru_hit =
      QueryPredictionObstaclePathCollision(ego, vru, geom, config, false);
  ExpectTrue(!vru_hit.valid || vru_hit.body_clearance_m > 1.0e-3,
             "VRU grazing mirror does not count as body overlap");
}

void TestMirrorsDisabledNoHit() {
  const auto geom = MirrorGeom(false);
  const auto ego = MakeEgo(MakeSample(geom));
  PredictionObstacleCollisionConfig config;
  config.obstacle_buffer_m = 0.0;
  config.future_trajectory_horizon_sec = 1.0;
  auto freight = MirrorOnlyTouch(
      WorldModelObstacle::ObstacleSubType::ST_FREIGHT_HAULER,
      WorldModelObstacle::ObstacleType::VEHICLE);
  const auto hit =
      QueryPredictionObstaclePathCollision(ego, freight, geom, config, false);
  ExpectTrue(!hit.valid || hit.body_clearance_m > 1.0e-3,
             "mirrors off: large truck grazing mirror does not hit");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(side_mirror_collision_unit_test, TestBodyUnchangedWhenMirrorsEnabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBodyUnchangedWhenMirrorsEnabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_mirror_collision_unit_test, TestLargeTruckMirrorHit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLargeTruckMirrorHit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_mirror_collision_unit_test, TestCarAndVruIgnoreMirrors) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCarAndVruIgnoreMirrors();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(side_mirror_collision_unit_test, TestMirrorsDisabledNoHit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMirrorsDisabledNoHit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

