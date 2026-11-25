#include "tasks/deciders/speed_decider/speed_decider.h"
#include "tasks/deciders/st_graph_decider/st_graph_decider.h"
#include "tasks/optimizers/speed_optimizer/speed_optimizer.h"

#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// Same 30 km/h gate as SpeedDecider::Process. This task must not be asked
// to keep a profile behind a box the decider is allowed to drive through.
constexpr double kCrossYieldGate = 30.0 / 3.6;

// SpeedOptimizer on a warmed toll / pull-over / emergency-stop frame.
// Success is a finite profile; weights are not compared.
class PipeSpeedOpt : public PipeTask {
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

  bool Optimize() {
    if (!Load(pnc::SPEED_OPTIMIZER)) {
      return false;
    }
    SpeedOptimizer optimizer(config_, snapshot_.internal());
    return optimizer.Process(Current(), snapshot_.frame());
  }
};

class TollStopSpeedOpt : public PipeSpeedOpt {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollStop)); }
};

class TollCreepSpeedOpt : public PipeSpeedOpt {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollCreep)); }
};

class EstopApproachSpeedOpt : public PipeSpeedOpt {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeEstopApproach)); }
};

class PullOverSlowSpeedOpt : public PipeSpeedOpt {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipePullOverSlow)); }
};

TEST_F(TollStopSpeedOpt, EmptyPath_Fails) {
  ASSERT_TRUE(Load(pnc::SPEED_OPTIMIZER));
  SpeedOptimizer optimizer(config_, snapshot_.internal());
  EXPECT_FALSE(optimizer.Process(Current(), snapshot_.frame()));
}

TEST_F(TollStopSpeedOpt, EmptySpeed_Fails) {
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(Current()->speed_data().empty());
  EXPECT_FALSE(Optimize());
}

TEST_F(TollStopSpeedOpt, EmptyRoad_Succeeds) {
  ASSERT_TRUE(MapAndDecide());
  ASSERT_TRUE(Optimize());
  ExpectSane(Current()->speed_data());
}

// A static box on the path. The optimized curve stays behind it, or a task
// in the chain returns false. Coefficients are not checked.
TEST_F(TollCreepSpeedOpt, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 731, 4.5, 2.0));
  if (!MapAndDecide()) {
    return;
  }
  const Obstacle* obstacle = Find("731");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  const double limit_s = obstacle->st_boundary().min_s();
  if (Optimize()) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), limit_s));
  }
}

TEST_F(EstopApproachSpeedOpt, EmptyRoad_Succeeds) {
  ASSERT_TRUE(MapAndDecide());
  ASSERT_TRUE(Optimize());
  ExpectSane(Current()->speed_data());
}

TEST_F(EstopApproachSpeedOpt, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 732, 4.5, 2.0));
  if (!MapAndDecide()) {
    return;
  }
  const Obstacle* obstacle = Find("732");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  const double limit_s = obstacle->st_boundary().min_s();
  if (Optimize()) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), limit_s));
  }
}

TEST_F(PullOverSlowSpeedOpt, EmptyRoad_Succeeds) {
  ASSERT_TRUE(MapAndDecide());
  ASSERT_TRUE(Optimize());
  ExpectSane(Current()->speed_data());
}

TEST_F(PullOverSlowSpeedOpt, StaticOnPath_StaysBehindOrFails) {
  auto info = Current();
  ASSERT_LT(info->planning_start_point().v(), kCrossYieldGate);
  const double at_s = EgoS(*info) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 733, 4.5, 2.0));
  if (!MapAndDecide()) {
    return;
  }
  const Obstacle* obstacle = Find("733");
  ASSERT_NE(obstacle, nullptr);
  ASSERT_FALSE(obstacle->st_boundary().IsEmpty());
  const double limit_s = obstacle->st_boundary().min_s();
  if (Optimize()) {
    ExpectSane(Current()->speed_data());
    EXPECT_TRUE(StaysBehind(Current()->speed_data(), limit_s));
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
