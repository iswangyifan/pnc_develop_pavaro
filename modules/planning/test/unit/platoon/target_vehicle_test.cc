#include <cmath>
#include <list>
#include <string>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/util/coordinate.h"
#include "platoon/target_vehicle.h"
#include "support/plt_platoon_fixture.h"

namespace deepway {
namespace planning {
namespace test {

class TargetVehicleTest : public PlatoonFixture {
 protected:
  struct TargetInput {
    int id = 1;
    double x = 40.0;
    double y = 0.0;
    double theta = 0.0;
    double speed = 8.0;
    pnc::PerceptionObstacle::Type type =
        pnc::PerceptionObstacle::Type::PerceptionObstacle_Type_VEHICLE;
    pnc::PerceptionObstacle::SubType sub_type =
        pnc::PerceptionObstacle::ST_BUS;
    bool occ = false;
    bool with_trajectory = true;
  };

  static void SetEgo(double t, double speed, const RuntimeFlags& flags) {
    LeaderSample sample;
    sample.t = t;
    sample.ego_x = 100.0;
    sample.ego_y = 50.0;
    sample.ego_speed = speed;
    ASSERT_TRUE(ApplyEgo(sample, flags));
  }

  static std::vector<Obstacle> Build(const std::vector<TargetInput>& inputs) {
    std::vector<Obstacle> obstacles;
    obstacles.reserve(inputs.size());
    for (const auto& input : inputs) {
      const pnc::PerceptionObstacle perception = MakePerception(
          input.id, input.x, input.y, input.theta, input.type, input.sub_type,
          input.speed);
      if (input.with_trajectory) {
        obstacles.emplace_back(
            std::to_string(input.id), perception,
            StraightTrajectory(input.x, input.y, input.speed), false, 0, false,
            input.occ);
      } else {
        obstacles.emplace_back(std::to_string(input.id), perception, false,
                               false, input.occ);
      }
    }
    return obstacles;
  }

  static std::vector<const Obstacle*> Pointers(const std::vector<Obstacle>& obstacles) {
    std::vector<const Obstacle*> pointers;
    for (const auto& obstacle : obstacles) {
      pointers.push_back(&obstacle);
    }
    return pointers;
  }

  static void Update(const std::vector<Obstacle>& obstacles,
                     std::list<ReferenceLine>* lines) {
    const std::vector<const Obstacle*> pointers = Pointers(obstacles);
    TargetVehicle::Instance()->UpdateInfo(*lines, pointers);
  }
};

TEST_F(TargetVehicleTest, HeavyVehicleAhead_HasTargetAndLine) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(10.0, 12.0, flags);
  std::vector<Obstacle> obstacles = Build({TargetInput{}});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  ASSERT_NE(TargetVehicle::Instance()->target_vehicle_obstacle(), nullptr);
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle()->id(), "1");
  ASSERT_FALSE(lines.empty());
  EXPECT_EQ(lines.back().id(), "9998");
  EXPECT_EQ(lines.back().platoon_property().type,
            PlatooningRefLineProperty::SOCIAL_VEHICLE_CRUISE_PATH);
}

TEST_F(TargetVehicleTest, EmptyOrNonVehicle_HasNoTarget) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(10.0, 12.0, flags);
  std::list<ReferenceLine> lines;
  Update({}, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle(), nullptr);

  TargetInput pedestrian;
  pedestrian.type = pnc::PerceptionObstacle::PEDESTRIAN;
  pedestrian.sub_type = pnc::PerceptionObstacle::ST_PEDESTRIAN;
  std::vector<Obstacle> people = Build({pedestrian});
  Update(people, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());

  TargetInput occ_vehicle;
  occ_vehicle.occ = true;
  std::vector<Obstacle> occ = Build({occ_vehicle});
  Update(occ, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, ClearingObstacles_ClearsTarget) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(10.0, 12.0, flags);
  std::vector<Obstacle> obstacles = Build({TargetInput{}});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  ASSERT_TRUE(TargetVehicle::Instance()->has_target_vehicle());

  std::list<ReferenceLine> empty_lines;
  Update({}, &empty_lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle(), nullptr);
}

TEST_F(TargetVehicleTest, BehindOrTooFar_HasNoTarget) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(11.0, 12.0, flags);
  TargetInput behind;
  behind.x = 5.0;
  std::vector<Obstacle> near = Build({behind});
  std::list<ReferenceLine> lines;
  Update(near, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());

  // Selected geometrically, then rejected because it is farther than 200 m.
  TargetInput far;
  far.x = 250.0;
  std::vector<Obstacle> distant = Build({far});
  Update(distant, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, PrefersHeavyVehicle_AndKeepsItWhenBothRemain) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(12.0, 12.0, flags);
  TargetInput car;
  car.id = 2;
  car.x = 15.0;
  car.sub_type = pnc::PerceptionObstacle::ST_CAR;
  TargetInput bus;
  bus.id = 8;
  bus.x = 50.0;
  bus.sub_type = pnc::PerceptionObstacle::ST_BUS;
  std::vector<Obstacle> both = Build({car, bus});
  std::list<ReferenceLine> lines;
  Update(both, &lines);
  ASSERT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle()->id(), "8");

  // A closer heavy vehicle pays the target-change cost and does not take over.
  TargetInput closer;
  closer.id = 9;
  closer.x = 20.0;
  closer.sub_type = pnc::PerceptionObstacle::ST_LIGHT_TRUCK;
  std::vector<Obstacle> stuck = Build({bus, closer});
  Update(stuck, &lines);
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle()->id(), "8");

  // Once the locked id disappears, the remaining vehicle is the target.
  std::vector<Obstacle> only_new = Build({closer});
  Update(only_new, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle()->id(), "9");
}

TEST_F(TargetVehicleTest, LaneMode_RequiresVehicleOnEgoLane) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_lane_center_line_follow_social_vehicle = true;
  SetEgo(13.0, 12.0, flags);
  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("ego_lane", -20.0, 200.0, 0.0, 1.0));

  TargetInput off_lane;
  off_lane.x = 40.0;
  off_lane.y = 3.0;
  std::vector<Obstacle> outside = Build({off_lane});
  Update(outside, &lines);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());

  TargetInput on_lane;
  on_lane.x = 40.0;
  on_lane.y = 0.2;
  std::vector<Obstacle> inside = Build({on_lane});
  std::list<ReferenceLine> again;
  again.push_back(StraightLane("ego_lane", -20.0, 200.0, 0.0, 1.0));
  Update(inside, &again);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_EQ(TargetVehicle::Instance()->target_vehicle_obstacle()->id(), "1");

  // Second update reuses the quintic coefficients on the same lane.
  std::list<ReferenceLine> third;
  third.push_back(StraightLane("ego_lane", -20.0, 200.0, 0.0, 1.0));
  Update(inside, &third);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, MisalignedTarget_StillSelectedViaDubins) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(14.0, 12.0, flags);
  TargetInput yawed;
  yawed.x = 18.0;
  yawed.y = 8.0;
  yawed.theta = 1.2;
  std::vector<Obstacle> obstacles = Build({yawed});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_FALSE(lines.empty());
}

TEST_F(TargetVehicleTest, LowAndHighSpeed_KeepALegalTarget) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_target_vehicle_history_data = true;
  SetEgo(15.0, 0.05, flags);
  std::vector<Obstacle> stopped = Build({TargetInput{}});
  std::list<ReferenceLine> lines;
  Update(stopped, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());

  // Above 35 kph enters the highway hysteresis; below 25 kph leaves it.
  SetEgo(16.0, 12.0, flags);
  std::vector<Obstacle> fast = Build({TargetInput{}});
  Update(fast, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());

  SetEgo(17.0, 5.0, flags);
  std::vector<Obstacle> mid = Build({TargetInput{}});
  Update(mid, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, LaneModeWithoutReferenceLine_FallsBackToPosition) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_lane_center_line_follow_social_vehicle = true;
  SetEgo(18.0, 10.0, flags);
  TargetInput ahead;
  ahead.x = 25.0;
  std::vector<Obstacle> obstacles = Build({ahead});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, MovingTarget_ExtendsHistory) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_target_vehicle_history_data = true;
  // Ego drives past earlier target samples so the history trail straddles ego.
  for (int i = 0; i < 22; ++i) {
    LeaderSample ego;
    ego.t = 20.0 + 0.2 * i;
    ego.ego_x = 100.0 + 4.0 * i;
    ego.ego_y = 50.0;
    ego.ego_speed = 12.0;
    ASSERT_TRUE(ApplyEgo(ego, flags));
    TargetInput ahead;
    ahead.x = 30.0;
    std::vector<Obstacle> obstacles = Build({ahead});
    std::list<ReferenceLine> lines;
    Update(obstacles, &lines);
    EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle()) << i;
  }
}

TEST_F(TargetVehicleTest, LaneYaw_FallsBackFromFrenet) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_lane_center_line_follow_social_vehicle = true;
  SetEgo(31.0, 12.0, flags);
  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("ego_lane", -20.0, 200.0, 0.0, 1.0));
  // 23 deg is inside the 45 deg lane gate and outside the 12 deg frenet gate.
  TargetInput mild;
  mild.x = 40.0;
  mild.y = 0.2;
  mild.theta = 0.4;
  std::vector<Obstacle> obstacles = Build({mild});
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());

  TargetInput spun;
  spun.x = 40.0;
  spun.theta = 2.2;
  std::vector<Obstacle> rejected = Build({spun});
  std::list<ReferenceLine> again;
  again.push_back(StraightLane("ego_lane", -20.0, 200.0, 0.0, 1.0));
  Update(rejected, &again);
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
}

TEST_F(TargetVehicleTest, ReverseHeading_DubinsKeepsTarget) {
  // Tractor heading follows localization only while the UTM flag is on.
  ATruckStateHelper::Ego ego;
  ego.x = 100.0;
  ego.y = 50.0;
  ego.heading = 2.2;
  ego.speed = 8.0;
  ego.timestamp = 32.0;
  ASSERT_TRUE(ATruckStateHelper::Apply(ego));
  FLAGS_use_utm_coordinate = true;
  ASSERT_TRUE(pnc::TruckStateProvider::Update(
      ATruckStateHelper::MakeLocalization(ego), ATruckStateHelper::MakeChassis(ego),
      ATruckStateHelper::MakeTrailer(ego)));
  PlanningTestEnv::SetSimTime(32.0);

  double x = 18.0;
  double y = 8.0;
  double theta = 1.2;
  pnc::TransformVehicleToLocalCoord(ego.x, ego.y, ego.heading, &x, &y, &theta);
  TargetInput yawed;
  yawed.x = x;
  yawed.y = y;
  yawed.theta = theta;
  std::vector<Obstacle> obstacles = Build({yawed});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_FALSE(lines.empty());
  FLAGS_use_utm_coordinate = false;
}

// Just under the 100 deg selection gate, so the path is Dubins and the first
// radius is long enough that the shrink loop runs.
TEST_F(TargetVehicleTest, SharpHeading_DubinsKeepsTarget) {
  const RuntimeFlags flags = CaptureFlags();
  SetEgo(40.0, 8.0, flags);
  TargetInput sharp;
  sharp.x = 11.0;
  sharp.y = 1.0;
  sharp.theta = 99.0 * M_PI / 180.0;
  std::vector<Obstacle> obstacles = Build({sharp});
  std::list<ReferenceLine> lines;
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_FALSE(lines.empty());
}

// Ego is more than 1.5 m off the lane, so the frenet start keeps that offset.
TEST_F(TargetVehicleTest, EgoOffsetLane_StillFollowsTarget) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_lane_center_line_follow_social_vehicle = true;
  SetEgo(50.0, 8.0, flags);
  TargetInput on_lane;
  on_lane.x = 40.0;
  on_lane.y = -2.0;
  on_lane.theta = 0.0;
  std::vector<Obstacle> obstacles = Build({on_lane});
  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("offset_lane", -20.0, 180.0, -2.0, 1.0));
  Update(obstacles, &lines);
  EXPECT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  EXPECT_FALSE(lines.empty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
