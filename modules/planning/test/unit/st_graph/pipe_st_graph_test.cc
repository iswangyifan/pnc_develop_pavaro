#include "tasks/deciders/st_graph_decider/st_graph_decider.h"

#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// StGraphDecider on a warmed toll / pull-over / emergency-stop frame.
// An empty path fails the mapper; a centerline path maps only boxes on it.
class PipeStGraph : public PipeTask {
 protected:
  bool RunMapper() {
    if (!Load(pnc::ST_GRAPH_DECIDER)) {
      return false;
    }
    StGraphDecider decider(config_, snapshot_.internal());
    return decider.Process(Current(), snapshot_.frame());
  }
};

class TollCreepSt : public PipeStGraph {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollCreep)); }
};

class EstopApproachSt : public PipeStGraph {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeEstopApproach)); }
};

class PullOverSlowSt : public PipeStGraph {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipePullOverSlow)); }
};

TEST_F(TollCreepSt, EmptyPath_Fails) {
  EXPECT_LT(Current()->path_data().planned_path().size(), 2u);
  EXPECT_FALSE(RunMapper());
}

TEST_F(TollCreepSt, StaticOnPath_HasBoundary) {
  const double at_s = EgoS(*Current()) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 741, 4.5, 2.0));
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(RunMapper());
  const Obstacle* obstacle = Find("741");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_FALSE(obstacle->st_boundary().IsEmpty());
  EXPECT_GT(obstacle->st_boundary().min_s(), 0.0);
}

// Neighbor lane and a vehicle behind the ego do not overlap the path.
TEST_F(TollCreepSt, NeighborAndRear_HaveNoBoundary) {
  const double ego_s = EgoS(*Current());
  ASSERT_TRUE(replay_.ClearObstacles());
  ASSERT_TRUE(AddBoxAt(ego_s + 25.0, 6.0, 742, 4.5, 2.0));
  ASSERT_TRUE(AddBoxAt(ego_s - 12.0, 0.0, 743, 4.5, 2.0));
  ASSERT_TRUE(Rebuild());
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(RunMapper());
  const Obstacle* neighbor = Find("742");
  const Obstacle* rear = Find("743");
  ASSERT_NE(neighbor, nullptr);
  ASSERT_NE(rear, nullptr);
  EXPECT_TRUE(neighbor->st_boundary().IsEmpty());
  EXPECT_TRUE(rear->st_boundary().IsEmpty());
}

TEST_F(EstopApproachSt, EmptyPath_Fails) {
  EXPECT_FALSE(RunMapper());
}

TEST_F(EstopApproachSt, StaticOnPath_HasBoundary) {
  const double at_s = EgoS(*Current()) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 744, 4.5, 2.0));
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(RunMapper());
  const Obstacle* obstacle = Find("744");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_FALSE(obstacle->st_boundary().IsEmpty());
}

TEST_F(PullOverSlowSt, EmptyPath_Fails) {
  EXPECT_FALSE(RunMapper());
}

TEST_F(PullOverSlowSt, StaticOnPath_HasBoundary) {
  const double at_s = EgoS(*Current()) + 30.0;
  ASSERT_TRUE(PutBox(at_s, 0.0, 745, 4.5, 2.0));
  ASSERT_TRUE(InstallCenterline(Current().get(), 80.0, 0.0));
  ASSERT_TRUE(RunMapper());
  const Obstacle* obstacle = Find("745");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_FALSE(obstacle->st_boundary().IsEmpty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
