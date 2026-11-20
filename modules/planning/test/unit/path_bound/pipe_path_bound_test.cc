#include "tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <cmath>
#include <memory>

#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// PathBoundDecider on a warmed toll / pull-over / emergency-stop frame.
// plan_pull_over_path stays unset so the idx == -1 pull-over search is not hit.
// Boxes sit inside the lane, not on the lane line.
class PipePathBound : public PipeTask {
 protected:
  bool Run() {
    StampLaneFollow();
    auto info = Current();
    if (info == nullptr) {
      return false;
    }
    info->mutable_path_boundary()->clear();
    if (!Load(pnc::PATH_BOUND_DECIDER)) {
      return false;
    }
    PathBoundDecider decider(config_, snapshot_.internal());
    return decider.Process(info, snapshot_.frame());
  }

  const PathBoundary* Regular() {
    auto info = Current();
    if (info == nullptr) {
      return nullptr;
    }
    for (const auto& boundary : info->path_boundary()) {
      if (boundary.label() == "regular") {
        return &boundary;
      }
    }
    return nullptr;
  }

  // Left box that crosses the open corridor edge. The center stays off the
  // lane line; that on-line pair is the disabled segfault placement.
  bool AddLeftBoxAgainst(const PathBoundary& open, int id, double* at_s) {
    auto info = Current();
    const double ego_s = EgoS(*info);
    *at_s = ego_s + 20.0;
    double left = 1.8;
    double right = 1.8;
    info->reference_line().GetLaneWidth(*at_s, &left, &right);
    double lateral = std::min(left * 0.55, left - 0.5);
    const double left_edge = BoundAt(open, *at_s).second;
    if (lateral + 0.5 < left_edge - 0.15) {
      lateral = left_edge - 0.3;
    }
    if (std::fabs(lateral - left) < 0.15) {
      lateral -= 0.3;
    }
    if (!(lateral > 0.4)) {
      return false;
    }
    return PutBox(*at_s, lateral, id, 5.0, 1.0);
  }
};

class TollStopBound : public PipePathBound {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollStop)); }
};

class EstopApproachBound : public PipePathBound {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeEstopApproach)); }
};

class PullOverSlowBound : public PipePathBound {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipePullOverSlow)); }
};

TEST_F(TollStopBound, EmptyRoad_ContainsEgo) {
  ASSERT_TRUE(Run());
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  pnc::SLPoint sl;
  const auto& start = Current()->planning_start_point().path_point();
  Current()->reference_line().XYToSL(pnc::Vec2d(start.x(), start.y()), &sl);
  EXPECT_TRUE(ContainsEgo(*regular, sl.l()));
}

TEST_F(TollStopBound, Disabled_WritesNothing) {
  ASSERT_TRUE(Load(pnc::PATH_BOUND_DECIDER));
  config_.mutable_path_bound_decider_config()->set_enabled(false);
  PathBoundDecider decider(config_, snapshot_.internal());
  EXPECT_TRUE(decider.Process(Current(), snapshot_.frame()));
  EXPECT_TRUE(Current()->path_boundary().empty());
}

TEST_F(TollStopBound, NullInputs_AreRejected) {
  ASSERT_TRUE(Load(pnc::PATH_BOUND_DECIDER));
  PathBoundDecider decider(config_, snapshot_.internal());
  EXPECT_FALSE(decider.Process(nullptr, snapshot_.frame()));
  EXPECT_FALSE(decider.Process(Current(), nullptr));
}

TEST_F(TollStopBound, LeftBox_PullsOnlyTheLeftEdge) {
  ASSERT_TRUE(Run());
  const PathBoundary open = *Regular();
  double at_s = 0.0;
  ASSERT_TRUE(AddLeftBoxAgainst(open, 751, &at_s));
  ASSERT_TRUE(Run());
  const PathBoundary* now = Regular();
  ASSERT_NE(now, nullptr);
  EXPECT_LT(BoundAt(*now, at_s).second, BoundAt(open, at_s).second - 0.05);
  EXPECT_NEAR(BoundAt(*now, at_s).first, BoundAt(open, at_s).first, 0.05);
}

TEST_F(TollStopBound, RearBox_DoesNotPull) {
  ASSERT_TRUE(Run());
  const PathBoundary open = *Regular();
  const double ahead = EgoS(*Current()) + 20.0;
  const double rear = EgoS(*Current()) - 12.0;
  ASSERT_TRUE(PutBox(rear, 1.0, 752, 5.0, 1.0));
  ASSERT_TRUE(Run());
  const PathBoundary* now = Regular();
  ASSERT_NE(now, nullptr);
  EXPECT_NEAR(BoundAt(*now, ahead).first, BoundAt(open, ahead).first, 0.05);
  EXPECT_NEAR(BoundAt(*now, ahead).second, BoundAt(open, ahead).second, 0.05);
}

TEST_F(EstopApproachBound, EmptyRoad_ContainsEgo) {
  ASSERT_TRUE(Run());
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  pnc::SLPoint sl;
  const auto& start = Current()->planning_start_point().path_point();
  Current()->reference_line().XYToSL(pnc::Vec2d(start.x(), start.y()), &sl);
  EXPECT_TRUE(ContainsEgo(*regular, sl.l()));
}

TEST_F(EstopApproachBound, LeftBox_PullsOnlyTheLeftEdge) {
  ASSERT_TRUE(Run());
  const PathBoundary open = *Regular();
  double at_s = 0.0;
  ASSERT_TRUE(AddLeftBoxAgainst(open, 753, &at_s));
  ASSERT_TRUE(Run());
  const PathBoundary* now = Regular();
  ASSERT_NE(now, nullptr);
  EXPECT_LT(BoundAt(*now, at_s).second, BoundAt(open, at_s).second - 0.05);
  EXPECT_NEAR(BoundAt(*now, at_s).first, BoundAt(open, at_s).first, 0.05);
}

TEST_F(PullOverSlowBound, EmptyRoad_ContainsEgo) {
  ASSERT_TRUE(Run());
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  pnc::SLPoint sl;
  const auto& start = Current()->planning_start_point().path_point();
  Current()->reference_line().XYToSL(pnc::Vec2d(start.x(), start.y()), &sl);
  EXPECT_TRUE(ContainsEgo(*regular, sl.l()));
}

TEST_F(PullOverSlowBound, LeftBox_PullsOnlyTheLeftEdge) {
  ASSERT_TRUE(Run());
  const PathBoundary open = *Regular();
  double at_s = 0.0;
  ASSERT_TRUE(AddLeftBoxAgainst(open, 754, &at_s));
  ASSERT_TRUE(Run());
  const PathBoundary* now = Regular();
  ASSERT_NE(now, nullptr);
  EXPECT_LT(BoundAt(*now, at_s).second, BoundAt(open, at_s).second - 0.05);
  EXPECT_NEAR(BoundAt(*now, at_s).first, BoundAt(open, at_s).first, 0.05);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
