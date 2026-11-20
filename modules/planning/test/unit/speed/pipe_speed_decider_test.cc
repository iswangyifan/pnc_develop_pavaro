#include "tasks/deciders/speed_decider/speed_decider.h"
#include "tasks/deciders/st_graph_decider/st_graph_decider.h"

#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// Cross-yield braking in SpeedDecider::Process is gated at 30 km/h.
// Frames at or above that gate are the already-disabled drive-through case.
constexpr double kCrossYieldGate = 30.0 / 3.6;

// SpeedDecider on a warmed toll / pull-over / emergency-stop frame.
// Obstacles are written into the local view before Build.
class PipeSpeedDecider : public PipeTask {
 protected:
  bool MapAndDecide() {
    if (!InstallCenterline(Current().get(), 80.0, 0.0)) {
      return false;
    }
    if (!Load(pnc::ST_GRAPH_DECIDER)) {
      return false;
    }
    StGraphDecider mapper(config_, snapshot_.internal());
    if (!mapper.Process(Current(), snapshot_.frame())) {
      return false;
    }
    if (!Load(pnc::SPEED_DECIDER)) {
      return false;
    }
    SpeedDecider decider(config_, snapshot_.internal());
    return decider.Process(Current(), snapshot_.frame());
  }
};

class TollStopSpeed : public PipeSpeedDecider {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollStop)); }
};

class TollCreepSpeed : public PipeSpeedDecider {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollCreep)); }
};

class EstopApproachSpeed : public PipeSpeedDecider {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeEstopApproach)); }
};

class PullOverSlowSpeed : public PipeSpeedDecider {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipePullOverSlow)); }
};

TEST_F(TollStopSpeed, EmptyRoad_ProfileIsFeasible) {
  ASSERT_TRUE(MapAndDecide());
  ExpectSane(Current()->speed_data());
}

TEST_F(TollStopSpeed, Disabled_LeavesSpeedEmpty) {
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(Load(pnc::SPEED_DECIDER));
  config_.mutable_speed_decider_config()->set_enabled(false);
  SpeedDecider decider(config_, snapshot_.internal());
  EXPECT_TRUE(decider.Process(Current(), snapshot_.frame()));
  EXPECT_TRUE(Current()->speed_data().empty());
}

TEST_F(TollStopSpeed, NullArguments_AreRejected) {
  ASSERT_TRUE(Load(pnc::SPEED_DECIDER));
  SpeedDecider decider(config_, snapshot_.internal());
  EXPECT_FALSE(decider.Process(nullptr, snapshot_.frame()));
  EXPECT_FALSE(decider.Process(Current(), nullptr));
}

// Static box on the centerline. Below the cross-yield gate the profile must
// stay behind the box, or Process must fail outright.
TEST_F(TollCreepSpeed, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 721, 4.5, 2.0));
  const bool ok = MapAndDecide();
  const Obstacle* obstacle = Find("721");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  if (ok) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), obstacle->st_boundary().min_s()));
  }
}

// A neighbor-lane box and a box behind the ego are not on the path.
TEST_F(TollCreepSpeed, OffPathBoxes_DoNotBoundTheProfile) {
  auto info = Current();
  const double ego_s = EgoS(*info);
  ASSERT_TRUE(replay_.ClearObstacles());
  ASSERT_TRUE(AddBoxAt(ego_s + 25.0, 6.0, 722, 4.5, 2.0));
  ASSERT_TRUE(AddBoxAt(ego_s - 12.0, 0.0, 723, 4.5, 2.0));
  ASSERT_TRUE(Rebuild());
  ASSERT_TRUE(MapAndDecide());
  const Obstacle* neighbor = Find("722");
  const Obstacle* rear = Find("723");
  ASSERT_NE(neighbor, nullptr);
  ASSERT_NE(rear, nullptr);
  EXPECT_TRUE(neighbor->st_boundary().IsEmpty());
  EXPECT_TRUE(rear->st_boundary().IsEmpty());
  ExpectSane(Current()->speed_data());
}

TEST_F(EstopApproachSpeed, EmptyRoad_ProfileIsFeasible) {
  ASSERT_TRUE(MapAndDecide());
  ExpectSane(Current()->speed_data());
}

TEST_F(EstopApproachSpeed, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 724, 4.5, 2.0));
  const bool ok = MapAndDecide();
  const Obstacle* obstacle = Find("724");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  if (ok) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), obstacle->st_boundary().min_s()));
  }
}

TEST_F(PullOverSlowSpeed, EmptyRoad_ProfileIsFeasible) {
  ASSERT_TRUE(MapAndDecide());
  ExpectSane(Current()->speed_data());
}

TEST_F(PullOverSlowSpeed, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 725, 4.5, 2.0));
  const bool ok = MapAndDecide();
  const Obstacle* obstacle = Find("725");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  if (ok) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), obstacle->st_boundary().min_s()));
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
