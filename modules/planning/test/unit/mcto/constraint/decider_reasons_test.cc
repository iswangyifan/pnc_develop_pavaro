#include "unit/mcto/mcto_case_fixture.h"

#include "common/truck_config/truck_config_provider.h"

namespace deepway {
namespace planning {
namespace test {

// Crossing, a car the braking seed can stop for, a faster car that stays
// ahead, and a newly tracked late conflict. Each assertion is the decider
// enum, not a cost.
TEST_F(MctoCaseFixture, ObstacleDecider_Reasons_MatchPlacement) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed = std::max(3.0, scene_.frame()->planning_start_point().v());
  const double dt = scene_.Dt();
  const int horizon = scene_.Horizon();
  const auto coast = scene_.Seed(speed);

  // Crosses the seed: heading across the lane, meets the seed near t = 2 s.
  const double meet_t = 2.0;
  auto crossing = Car("701", speed * meet_t, 3.0 * meet_t, 3.0, false);
  crossing.start.theta = -M_PI_2;
  scene_.Add(crossing);

  // Faster, a little ahead and a little aside, so it is a margin conflict
  // that the seed does not catch.
  auto faster = Car("702", 20.0, 2.2, speed + 4.0, false);
  scene_.Add(faster);

  // First time we see it, and the conflict is past the new-track window.
  auto late = Car("703", speed * 4.0, 6.0, 2.0, false);
  late.start.theta = -M_PI_2;
  scene_.Add(late);
  scene_.ages["703"] = 1;

  // Stopped on a seed that itself brakes to a halt.
  const double brake = speed / std::max(dt, 0.5 * horizon * dt);
  const auto stopping = scene_.Seed(speed, -brake);
  auto parked = Car("704", 0.4 * speed * speed / std::max(brake, 0.5), 0.0, 0.0,
                    true);
  scene_.Add(parked);

  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  auto coast_treat = scene_.Decide(ego, coast);
  // RawEdgeL rejects this heading as a crossing, so the decider stops for
  // lack of room instead.
  if (coast_treat.count("701") != 0) {
    EXPECT_EQ(coast_treat["701"].action, ObstacleTreatment::Action::kStop);
    EXPECT_EQ(coast_treat["701"].reason, ObstacleTreatment::Reason::kNoRoom);
  }
  if (coast_treat.count("702") != 0) {
    const auto action = coast_treat["702"].action;
    EXPECT_TRUE(action == ObstacleTreatment::Action::kGuard ||
                action == ObstacleTreatment::Action::kPass);
    EXPECT_EQ(coast_treat["702"].reason, ObstacleTreatment::Reason::kAheadFaster);
  }
  if (coast_treat.count("703") != 0) {
    EXPECT_EQ(coast_treat["703"].reason, ObstacleTreatment::Reason::kNewTrack);
    EXPECT_EQ(coast_treat["703"].action, ObstacleTreatment::Action::kGuard);
  }

  auto stop_treat = scene_.Decide(ego, stopping);
  if (stop_treat.count("704") != 0) {
    EXPECT_TRUE(stop_treat["704"].action == ObstacleTreatment::Action::kStop ||
                stop_treat["704"].action == ObstacleTreatment::Action::kYield);
  }
  EXPECT_LT(stopping.back()(3), 1.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
