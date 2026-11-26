/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/collision/classified_alarm_utils.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/ego/ego_predicted_trajectory.h"
#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace classified_alarm {
namespace {

using Obstacle = WorldModelObstacle;
using Type = Obstacle::ObstacleType;
using SubType = Obstacle::ObstacleSubType;

TEST(ClassifiedAlarmUtilsTest, SubTypePredicates) {
  const std::vector<SubType> vehicles = {
      SubType::ST_CAR,          SubType::ST_LIGHT_TRUCK,
      SubType::ST_TOW_TRUCK,    SubType::ST_TRAILER,
      SubType::ST_FREIGHT_HAULER, SubType::ST_ENGINEERING_TRUCK,
      SubType::ST_BUS,          SubType::ST_FIRE_ENGINE,
      SubType::ST_NONSTANDARD_VEHICLE};
  for (auto sub : vehicles) {
    EXPECT_TRUE(IsVehicleSubType(sub));
    EXPECT_FALSE(IsVruSubType(sub));
  }
  const std::vector<SubType> vrus = {
      SubType::ST_PEDESTRIAN, SubType::ST_CART, SubType::ST_MOTORCYCLE,
      SubType::ST_TRICYCLE};
  for (auto sub : vrus) {
    EXPECT_FALSE(IsVehicleSubType(sub));
    EXPECT_TRUE(IsVruSubType(sub));
  }
  EXPECT_FALSE(IsVehicleSubType(SubType::ST_UNKNOWN));
  EXPECT_FALSE(IsVruSubType(SubType::ST_TRAFFIC_CONE));
}

TEST(ClassifiedAlarmUtilsTest, TypePredicates) {
  for (uint32_t i = 0; i <= static_cast<uint32_t>(Type::MAX_OBJECT_TYPE); ++i) {
    const auto type = static_cast<Type>(i);
    const bool expected =
        type == Type::PEDESTRIAN || type == Type::BICYCLE;
    EXPECT_EQ(IsVruType(type), expected) << i;
  }
}

TEST(ClassifiedAlarmUtilsTest, FitsVruSize) {
  Obstacle obstacle;
  EXPECT_TRUE(FitsVruSize(obstacle));  // both unset
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  EXPECT_TRUE(FitsVruSize(obstacle));
  obstacle.length = 4.01;
  EXPECT_FALSE(FitsVruSize(obstacle));
  obstacle.length = 1.0;
  obstacle.width = 2.01;
  EXPECT_FALSE(FitsVruSize(obstacle));
  obstacle.length = std::numeric_limits<double>::quiet_NaN();
  obstacle.width = 1.0;
  EXPECT_TRUE(FitsVruSize(obstacle));
  obstacle.length = 1.0;
  obstacle.width = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(FitsVruSize(obstacle));
  obstacle.width = -1.0;
  EXPECT_TRUE(FitsVruSize(obstacle));
}

TEST(ClassifiedAlarmUtilsTest, VehicleAndVruClassification) {
  Obstacle obstacle;
  obstacle.sub_type = SubType::ST_CAR;
  EXPECT_TRUE(IsVehicle(obstacle));
  EXPECT_FALSE(IsVru(obstacle));
  EXPECT_FALSE(IsCyclist(obstacle));

  obstacle = Obstacle{};
  obstacle.sub_type = SubType::ST_PEDESTRIAN;
  EXPECT_FALSE(IsVehicle(obstacle));
  EXPECT_TRUE(IsVru(obstacle));
  EXPECT_FALSE(IsCyclist(obstacle));

  obstacle = Obstacle{};
  obstacle.sub_type = SubType::ST_MOTORCYCLE;
  EXPECT_FALSE(IsVehicle(obstacle));
  EXPECT_TRUE(IsVru(obstacle));
  EXPECT_TRUE(IsCyclist(obstacle));

  obstacle = Obstacle{};
  obstacle.sub_type = SubType::ST_TRICYCLE;
  EXPECT_TRUE(IsCyclist(obstacle));

  obstacle = Obstacle{};
  obstacle.type = Type::VEHICLE;
  EXPECT_TRUE(IsVehicle(obstacle));

  obstacle = Obstacle{};
  obstacle.type = Type::BICYCLE;
  EXPECT_TRUE(IsVru(obstacle));
  EXPECT_TRUE(IsCyclist(obstacle));

  obstacle.length = 5.0;
  obstacle.width = 1.0;
  EXPECT_FALSE(IsVru(obstacle));
  EXPECT_FALSE(IsCyclist(obstacle));

  obstacle = Obstacle{};
  obstacle.sub_type = SubType::ST_CAR;
  obstacle.type = Type::PEDESTRIAN;  // subtype wins
  EXPECT_TRUE(IsVehicle(obstacle));
  EXPECT_FALSE(IsVru(obstacle));
}

TEST(ClassifiedAlarmUtilsTest, SpeedAndDirectionPredicates) {
  Obstacle obstacle;
  obstacle.vx = 3.0;
  obstacle.vy = 4.0;
  EXPECT_DOUBLE_EQ(ObstacleSpeedMps(obstacle), 5.0);

  EgoState ego;
  ego.valid = true;
  ego.loc_heading = 0.0;
  obstacle.heading = 0.0;
  EXPECT_DOUBLE_EQ(HeadingAbsDiffDeg(obstacle, ego), 0.0);
  EXPECT_TRUE(IsSameDirection(obstacle, ego, 5.0));
  EXPECT_FALSE(IsOppositeDirection(obstacle, ego, 90.0));

  obstacle.heading = M_PI;
  EXPECT_DOUBLE_EQ(HeadingAbsDiffDeg(obstacle, ego), 180.0);
  EXPECT_FALSE(IsSameDirection(obstacle, ego, 5.0));
  EXPECT_TRUE(IsOppositeDirection(obstacle, ego, 90.0));

  ego.valid = false;
  EXPECT_DOUBLE_EQ(HeadingAbsDiffDeg(obstacle, ego), 180.0);

  WrongWayVehicleAlarmConfig config;
  config.min_speed_mps = 1.0;
  config.min_heading_diff_deg = 150.0;
  obstacle.sub_type = SubType::ST_CAR;
  obstacle.vx = 5.0;
  obstacle.vy = 0.0;
  obstacle.heading = M_PI;
  ego.valid = true;
  EXPECT_TRUE(IsOncomingVehicle(obstacle, ego, config));

  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  EXPECT_FALSE(IsOncomingVehicle(obstacle, ego, config));

  obstacle.vx = 0.0;
  obstacle.vy = 5.0;
  obstacle.heading = 0.0;
  config.min_heading_diff_deg = 80.0;
  EXPECT_TRUE(IsOncomingVehicle(obstacle, ego, config));

  obstacle.sub_type = SubType::ST_PEDESTRIAN;
  EXPECT_FALSE(IsOncomingVehicle(obstacle, ego, config));
  config.upgrade_enabled = false;
  EXPECT_FALSE(AllowsWrongWayUpgrade(&obstacle, config));
  config.upgrade_enabled = true;
  EXPECT_TRUE(AllowsWrongWayUpgrade(&obstacle, config));
}

TEST(ClassifiedAlarmUtilsTest, HeadingDegreesHandlesExtremeInput) {
  for (double angle : {1e20, -1e20, 1e308, -1e308,
                       std::numeric_limits<double>::max(),
                       std::numeric_limits<double>::lowest(),
                       -std::numeric_limits<double>::denorm_min()}) {
    const double degrees = HeadingDeg360(angle);
    EXPECT_TRUE(std::isfinite(degrees));
    EXPECT_GE(degrees, 0.0);
    EXPECT_LT(degrees, 360.0);
  }
  for (double angle : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),
                       -std::numeric_limits<double>::infinity()}) {
    EXPECT_TRUE(std::isnan(HeadingDeg360(angle)));
  }
  EXPECT_DOUBLE_EQ(HeadingDeg360(M_PI), 180.0);
  EXPECT_DOUBLE_EQ(HeadingDeg360(-M_PI), 180.0);
}

TEST(ClassifiedAlarmUtilsTest, HeadingHelpers) {
  EXPECT_DOUBLE_EQ(HeadingDeg360(-M_PI / 2.0), 270.0);
  EXPECT_DOUBLE_EQ(HeadingDeg360(0.0), 0.0);
  EXPECT_DOUBLE_EQ(HeadingDeg360(2.0 * M_PI), 0.0);
  EXPECT_TRUE(std::isnan(HeadingDeg360(
      std::numeric_limits<double>::quiet_NaN())));
  EXPECT_FALSE(HeadingDeg360InRange(0.0, 20.0, 10.0));
  EXPECT_FALSE(HeadingDeg360InRange(
      std::numeric_limits<double>::quiet_NaN(), 0.0, 10.0));
  EXPECT_TRUE(HeadingDeg360InRange(0.0, 0.0, 10.0));
  EXPECT_FALSE(HeadingDeg360InRange(-M_PI, 0.0, 10.0));

  Obstacle obstacle;
  obstacle.heading = 0.2;
  obstacle.sl_coordinate.path_heading = 0.0;
  EXPECT_DOUBLE_EQ(SignedInwardDeg(true, 0.2), -0.2 / kDegToRad);
  EXPECT_DOUBLE_EQ(SignedInwardDeg(false, 0.2), 0.2 / kDegToRad);
  EXPECT_DOUBLE_EQ(InwardHeadingDeg(true, obstacle), -0.2 / kDegToRad);
  EXPECT_DOUBLE_EQ(InwardVelocityHeadingDeg(false, obstacle), 0.2 / kDegToRad);
  EXPECT_DOUBLE_EQ(InwardMotionHeadingDeg(true, obstacle, false),
                   -0.2 / kDegToRad);
  EXPECT_DOUBLE_EQ(InwardMotionHeadingDeg(true, obstacle, true),
                   -0.2 / kDegToRad);

  EXPECT_TRUE(PassesInwardHeading(true, obstacle, 0.0));
  EXPECT_FALSE(PassesInwardHeading(true, obstacle, 1.0));
  obstacle.heading = -0.2;
  EXPECT_TRUE(PassesInwardHeading(true, obstacle, 1.0));
  obstacle.heading = M_PI / 2.0;
  EXPECT_TRUE(PassesInwardHeading(true, obstacle, 1.0));
  obstacle.heading = -0.1;
  EXPECT_FALSE(PassesInwardHeading(true, obstacle, 20.0));
  EXPECT_TRUE(PassesInwardHeadingBoth(true, obstacle, 0.0));
  EXPECT_FALSE(PassesInwardHeadingBoth(true, obstacle, 20.0));

  obstacle.sl_coordinate.path_heading = 0.0;
  obstacle.heading = -179.0 * kDegToRad;
  obstacle.vx = -std::cos(kDegToRad);
  obstacle.vy = -std::sin(kDegToRad);
  EXPECT_TRUE(PassesOncomingHeadingBoth(true, obstacle, 1.0, 45.0));
  EXPECT_FALSE(PassesOncomingHeadingBoth(false, obstacle, 1.0, 45.0));
  obstacle.heading = 135.0 * kDegToRad;
  obstacle.vx = std::cos(135.0 * kDegToRad);
  obstacle.vy = std::sin(135.0 * kDegToRad);
  EXPECT_TRUE(PassesOncomingHeadingBoth(false, obstacle, 1.0, 45.0));
  EXPECT_TRUE(PassesOncomingHeadingBoth(true, obstacle, 0.0, 45.0));
  EXPECT_FALSE(PassesOncomingHeadingBoth(true, obstacle, 1.0, -10.0));
}

TEST(ClassifiedAlarmUtilsTest, ContactAndLateralHelpers) {
  using Region = CollisionContactRegion;
  EXPECT_TRUE(IsLeftSideContact(Region::LEFT));
  EXPECT_TRUE(IsLeftSideContact(Region::FRONT_LEFT));
  EXPECT_FALSE(IsLeftSideContact(Region::REAR_LEFT));
  EXPECT_TRUE(IsRightSideContact(Region::RIGHT));
  EXPECT_TRUE(IsRightSideContact(Region::FRONT_RIGHT));
  EXPECT_FALSE(IsRightSideContact(Region::REAR_RIGHT));

  Obstacle obstacle;
  EXPECT_FALSE(HasLeftBodyCollision(obstacle));
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.contact_region = Region::FRONT_LEFT;
  EXPECT_TRUE(HasLeftBodyCollision(obstacle));
  EXPECT_TRUE(HasSideBodyCollision(obstacle));
  obstacle.collision_info.contact_region = Region::FRONT_RIGHT;
  EXPECT_TRUE(HasRightBodyCollision(obstacle));
  EXPECT_TRUE(HasSideBodyCollision(obstacle));
  obstacle.collision_info.contact_region = Region::FRONT;
  EXPECT_FALSE(HasSideBodyCollision(obstacle));

  obstacle.sl_coordinate.SL_l_dot = 1.5;
  obstacle.vel_y_rel = -2.0;
  EXPECT_DOUBLE_EQ(LateralRateForLatTtc(obstacle, true), 1.5);
  EXPECT_DOUBLE_EQ(LateralRateForLatTtc(obstacle, false), -2.0);
  EXPECT_DOUBLE_EQ(LateralClosingTowardEgo(true, 2.0), -2.0);
  EXPECT_DOUBLE_EQ(LateralClosingTowardEgo(false, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(LateralDepartingFromEgo(true, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(FiniteOrInf(1.0), 1.0);
  EXPECT_TRUE(std::isinf(FiniteOrInf(
      std::numeric_limits<double>::quiet_NaN())));

  EXPECT_DOUBLE_EQ(ObstacleLateralHalfExtent(0.0, 4.0, 2.0), 1.0);
  EXPECT_DOUBLE_EQ(ObstacleLateralHalfExtent(M_PI / 2.0, 4.0, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(ObstacleLateralHalfExtent(
                       std::numeric_limits<double>::quiet_NaN(), 4.0, 2.0),
                   1.0);
  EXPECT_DOUBLE_EQ(ObstacleLateralHalfExtent(
                       0.0, std::numeric_limits<double>::quiet_NaN(), 2.0),
                   1.0);

  obstacle.heading = 0.2;
  obstacle.sl_coordinate.path_heading = 0.0;
  EXPECT_NEAR(PathRelativeHeading(obstacle), 0.2, 1e-12);
  obstacle.heading = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(PathRelativeHeading(obstacle), 0.0);

  obstacle.heading = 0.0;
  obstacle.vx = 1.0;
  obstacle.vy = 0.0;
  EXPECT_NEAR(VelocityPathRelativeHeading(obstacle), 0.0, 1e-12);
  obstacle.vx = 0.1;
  obstacle.vy = 0.0;
  obstacle.heading = 0.2;
  EXPECT_NEAR(VelocityPathRelativeHeading(obstacle), 0.2, 1e-12);

  obstacle = Obstacle{};
  EXPECT_DOUBLE_EQ(SideGapM(obstacle,
                            std::numeric_limits<double>::quiet_NaN()),
                   std::numeric_limits<double>::infinity());
  obstacle.region.ego_body_area = true;
  EXPECT_DOUBLE_EQ(SideGapM(obstacle, 1.0), 0.0);
  obstacle.region.ego_body_area = false;
  obstacle.sl_coordinate.SL_l = 3.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  EXPECT_DOUBLE_EQ(SideGapM(obstacle, 1.0), 1.0);
}

TEST(ClassifiedAlarmUtilsTest, GeometryHelpers) {
  EXPECT_DOUBLE_EQ(LongitudinalSFromEgo(10.0, 0.0, EgoState{}), 10.0);
  EgoState ego;
  ego.loc_heading = M_PI / 2.0;
  EXPECT_NEAR(LongitudinalSFromEgo(0.0, 10.0, ego), 10.0, 1e-12);

  WorldModelTrajectoryPoint point;
  point.x = 1.0;
  point.y = 2.0;
  point.s = 0.0;
  point.theta = 0.0;
  ExtendPathPointToS(nullptr, 1.0);
  ExtendPathPointToS(&point, std::numeric_limits<double>::quiet_NaN());
  ExtendPathPointToS(&point, 0.0);
  EXPECT_DOUBLE_EQ(point.s, 0.0);
  ExtendPathPointToS(&point, 2.0);
  EXPECT_DOUBLE_EQ(point.x, 3.0);
  EXPECT_DOUBLE_EQ(point.s, 2.0);

  double t0 = 0.0;
  double t1 = 1.0;
  EXPECT_TRUE(ClipLeadPathToSlab(0.0, 0.0, 1.0, &t0, &t1));
  t0 = 0.0;
  t1 = 1.0;
  EXPECT_TRUE(ClipLeadPathToSlab(-2.0, 2.0, 1.0, &t0, &t1));
  EXPECT_NEAR(t0, 0.25, 1e-12);
  EXPECT_NEAR(t1, 0.75, 1e-12);
  t0 = 0.0;
  t1 = 1.0;
  EXPECT_FALSE(ClipLeadPathToSlab(2.0, 3.0, 1.0, &t0, &t1));

  double enter = 0.0;
  EXPECT_TRUE(SegmentEntersLeadAabb(-2.0, 0.0, 2.0, 0.0, 1.0, 1.0, &enter));
  EXPECT_NEAR(enter, 0.25, 1e-12);
  EXPECT_FALSE(SegmentEntersLeadAabb(-2.0, 3.0, 2.0, 3.0, 1.0, 1.0, &enter));

  std::vector<WorldModelTrajectoryPoint> path(2);
  path[0].x = -2.0;
  path[0].s = 0.0;
  path[1].x = 2.0;
  path[1].s = 4.0;
  double entry_s = 0.0;
  EXPECT_FALSE(FirstPathSEnteringLeadBox(path, {0.0, 0.0}, 0.0, 0.0, 1.0,
                                         &entry_s));
  EXPECT_TRUE(FirstPathSEnteringLeadBox(path, {0.0, 0.0}, 0.0, 1.0, 1.0,
                                        &entry_s));
  EXPECT_NEAR(entry_s, 1.0, 1e-12);
  path[0].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(FirstPathSEnteringLeadBox(path, {0.0, 0.0}, 0.0, 1.0, 1.0,
                                         &entry_s));
}

TEST(ClassifiedAlarmUtilsTest, EgoPredictedPoseAndOverlap) {
  EgoPredictedTrajectory trajectory;
  EgoPredictedPoseSample pose;
  EXPECT_FALSE(SampleEgoPredictedPoseAtTime(trajectory, 0.0, &pose));
  EXPECT_FALSE(SampleEgoPredictedPoseAtTime(trajectory, 0.0, nullptr));
  trajectory.trajectory_valid = true;
  EgoPredictedTrajectorySample a;
  a.relative_time = 0.0;
  a.x = 0.0;
  a.y = 0.0;
  a.theta = 0.0;
  EgoPredictedTrajectorySample b;
  b.relative_time = 1.0;
  b.x = 2.0;
  b.y = 2.0;
  b.theta = 0.2;
  trajectory.trajectory_samples = {a, b};
  EXPECT_FALSE(SampleEgoPredictedPoseAtTime(trajectory, -1.0, &pose));
  EXPECT_TRUE(SampleEgoPredictedPoseAtTime(trajectory, 0.0, &pose));
  EXPECT_DOUBLE_EQ(pose.x, 0.0);
  EXPECT_TRUE(SampleEgoPredictedPoseAtTime(trajectory, 0.5, &pose));
  EXPECT_DOUBLE_EQ(pose.x, 1.0);
  EXPECT_NEAR(pose.theta, 0.1, 1e-12);
  EXPECT_TRUE(SampleEgoPredictedPoseAtTime(trajectory, 2.0, &pose));
  EXPECT_DOUBLE_EQ(pose.x, 2.0);

  Obstacle obstacle;
  obstacle.x = 10.0;
  obstacle.y = 5.0;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  EgoPredictedPoseSample ego_pose;
  double overlap = 0.0;
  EXPECT_FALSE(LateralOverlapAtEgoPoseM(obstacle, ego_pose, 1.0, nullptr));
  EXPECT_TRUE(LateralOverlapAtEgoPoseM(obstacle, ego_pose, 1.0, &overlap));
  EXPECT_DOUBLE_EQ(overlap, 0.0);
  obstacle.y = 0.0;
  EXPECT_TRUE(LateralOverlapAtEgoPoseM(obstacle, ego_pose, 1.0, &overlap));
  EXPECT_DOUBLE_EQ(overlap, 2.0);
  obstacle.length = 0.0;
  EXPECT_FALSE(LateralOverlapAtEgoPoseM(obstacle, ego_pose, 1.0, &overlap));

  EgoPredictedTrajectory flat;
  flat.trajectory_valid = true;
  EgoPredictedTrajectorySample fa;
  fa.relative_time = 0.0;
  EgoPredictedTrajectorySample fb;
  fb.relative_time = 1.0;
  flat.trajectory_samples = {fa, fb};

  obstacle = Obstacle{};
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  double ratio = 0.0;
  EXPECT_FALSE(ComputeWrongWayCurrentCoverageRatio(
      obstacle, flat, 1.0, nullptr, &ratio));
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.ttc_sec = 0.5;
  EXPECT_TRUE(ComputeWrongWayCurrentCoverageRatio(
      obstacle, flat, 1.0, nullptr, &ratio));
  EXPECT_DOUBLE_EQ(ratio, 1.0);
  EXPECT_TRUE(PassesWrongWayImminentOverlap(obstacle, flat, 1.0, 0.0));
  EXPECT_TRUE(PassesWrongWayImminentOverlap(obstacle, flat, 1.0, 0.5));
  EXPECT_FALSE(PassesWrongWayImminentOverlap(obstacle, flat, 1.0, 1.5));

  WrongWayVehicleAlarmConfig config;
  config.upgrade_enabled = false;
  EXPECT_FALSE(AllowsWrongWayImminent(obstacle, flat, 1.0, config));
  config.upgrade_enabled = true;
  EXPECT_FALSE(AllowsWrongWayImminent(obstacle, flat, 1.0, config));
  obstacle.region.front_driving_area = true;
  EXPECT_TRUE(AllowsWrongWayImminent(obstacle, flat, 1.0, config));
}

TEST(ClassifiedAlarmUtilsTest, ObserverUpgradeGate) {
  EgoGeometryConfig geometry;
  geometry.ego_rear_offset_m = 2.0;
  Obstacle obstacle;
  obstacle.x = 0.0;
  EXPECT_FALSE(BlocksObserverEmergencyUpgrade(obstacle, geometry, false));
  obstacle.x = -100.0;
  EXPECT_TRUE(BlocksObserverEmergencyUpgrade(obstacle, geometry, false));
  obstacle.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(BlocksObserverEmergencyUpgrade(obstacle, geometry, false));
}

}  // namespace
}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace classified_alarm {
namespace {

TEST(ClassifiedAlarmUtilsTest, NonFiniteSweepCoversValidationBranches) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EgoState ego;
  ego.valid = true;
  ego.loc_heading = 0.0;

  Obstacle base;
  base.x = 10.0;
  base.y = 0.0;
  base.heading = 0.2;
  base.length = 4.0;
  base.width = 2.0;
  base.vx = 3.0;
  base.vy = 0.0;
  base.sl_coordinate.path_heading = 0.0;
  base.sl_coordinate.SL_l = 2.0;
  base.sl_coordinate.SL_l_dot = 1.0;
  base.sub_type = SubType::ST_CAR;
  base.type = Type::VEHICLE;

  const std::vector<std::function<void(Obstacle*)>> mutations = {
      [nan](Obstacle* o) { o->x = nan; },
      [nan](Obstacle* o) { o->y = nan; },
      [nan](Obstacle* o) { o->heading = nan; },
      [nan](Obstacle* o) { o->length = nan; },
      [nan](Obstacle* o) { o->width = nan; },
      [nan](Obstacle* o) { o->vx = nan; },
      [nan](Obstacle* o) { o->vy = nan; },
      [nan](Obstacle* o) { o->sl_coordinate.path_heading = nan; },
      [nan](Obstacle* o) { o->sl_coordinate.SL_l = nan; },
      [nan](Obstacle* o) { o->sl_coordinate.SL_l_dot = nan; },
      [inf](Obstacle* o) { o->x = inf; },
      [inf](Obstacle* o) { o->heading = -inf; },
      [inf](Obstacle* o) { o->vx = inf; },
      [inf](Obstacle* o) { o->length = inf; },
      [inf](Obstacle* o) { o->width = inf; }};

  WrongWayVehicleAlarmConfig config;
  EgoPredictedPoseSample pose;
  EgoPredictedTrajectory trajectory;
  trajectory.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 1.0;
  trajectory.trajectory_samples = {sample};

  for (const auto& mutate : mutations) {
    Obstacle obstacle = base;
    mutate(&obstacle);
    (void)PathRelativeHeading(obstacle);
    (void)VelocityPathRelativeHeading(obstacle);
    (void)InwardHeadingDeg(true, obstacle);
    (void)InwardVelocityHeadingDeg(false, obstacle);
    (void)InwardMotionHeadingDeg(true, obstacle, true);
    (void)PassesInwardHeading(true, obstacle, 10.0, true);
    (void)PassesInwardHeadingBoth(true, obstacle, 10.0);
    (void)HeadingAbsDiffDeg(obstacle, ego);
    (void)IsOncomingVehicle(obstacle, ego, config);
    (void)ObstacleLateralHalfExtent(obstacle.heading, obstacle.length,
                                    obstacle.width);
    (void)SideGapM(obstacle, 1.0);
    double overlap = 0.0;
    (void)LateralOverlapAtEgoPoseM(obstacle, pose, 1.0, &overlap);
    double ratio = 0.0;
    obstacle.collision_info.has_collision = true;
    obstacle.collision_info.ttc_sec = 0.5;
    (void)ComputeWrongWayCurrentCoverageRatio(obstacle, trajectory, 1.0,
                                              nullptr, &ratio);
    (void)PassesWrongWayImminentOverlap(obstacle, trajectory, 1.0, 0.5);
    (void)AllowsWrongWayImminent(obstacle, trajectory, 1.0, config);
    (void)BlocksObserverEmergencyUpgrade(obstacle, EgoGeometryConfig{}, false);
  }

  EgoState bad_ego;
  bad_ego.valid = true;
  bad_ego.loc_heading = nan;
  (void)HeadingAbsDiffDeg(base, bad_ego);
  (void)IsOncomingVehicle(base, bad_ego, config);
}

}  // namespace
}  // namespace classified_alarm
}  // namespace safety_guardian
}  // namespace deepway
