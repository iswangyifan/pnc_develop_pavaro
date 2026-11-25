#include "tasks/optimizers/path_optimizer/path_optimizer.h"

#include <cmath>

#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// PathOptimizer on a warmed toll / pull-over / emergency-stop frame.
// A legal corridor only has to succeed, stay inside, and keep kappa finite.
class PipePathOpt : public PipeTask {
 protected:
  void PrepareConfig() {
    ASSERT_TRUE(Load(pnc::PATH_OPTIMIZER));
    config_.mutable_path_optimizer_config()->set_enabled(true);
    config_.mutable_path_optimizer_config()->set_enable_multi_thread(false);
  }

  bool Run() {
    PathOptimizer optimizer(config_, snapshot_.internal());
    return optimizer.Process(Current(), snapshot_.frame());
  }

  static void ExpectInside(const PathData& path, const PathBoundary& corridor) {
    ASSERT_FALSE(path.frenet_points().empty());
    ASSERT_FALSE(path.planned_path().empty());
    const double s0 = corridor.start_s();
    const double s1 =
        s0 + corridor.delta_s() *
                 static_cast<double>(corridor.obstacle_boundary().size() - 1);
    for (const auto& point : path.frenet_points()) {
      EXPECT_TRUE(std::isfinite(point.l()));
      EXPECT_TRUE(std::isfinite(point.kappa()));
      if (point.s() < s0 || point.s() > s1) {
        continue;
      }
      const auto bound = BoundAt(corridor, point.s());
      EXPECT_GE(point.l(), bound.first - 0.05) << point.s();
      EXPECT_LE(point.l(), bound.second + 0.05) << point.s();
    }
    for (const auto& point : path.planned_path()) {
      EXPECT_TRUE(std::isfinite(point.kappa()));
    }
  }
};

class TollStopPathOpt : public PipePathOpt {
 protected:
  void SetUp() override {
    ASSERT_TRUE(OpenClip(kPipeTollStop));
    PrepareConfig();
  }
};

class EstopApproachPathOpt : public PipePathOpt {
 protected:
  void SetUp() override {
    ASSERT_TRUE(OpenClip(kPipeEstopApproach));
    PrepareConfig();
  }
};

class PullOverSlowPathOpt : public PipePathOpt {
 protected:
  void SetUp() override {
    ASSERT_TRUE(OpenClip(kPipePullOverSlow));
    PrepareConfig();
  }
};

TEST_F(TollStopPathOpt, MissingLaneChangeStatus_Fails) {
  Install(Current().get(), WideCorridor(*Current(), 8.0, "regular"));
  EXPECT_FALSE(Run());
  EXPECT_TRUE(Current()->path_data().frenet_points().empty());
}

TEST_F(TollStopPathOpt, InvertedBoundary_Fails) {
  StampLaneFollow();
  Install(Current().get(), InvertedCorridor(*Current()));
  EXPECT_FALSE(Run());
  EXPECT_TRUE(Current()->path_data().frenet_points().empty());
}

// Toll pass-through point is on the reference line, inside the corridor.
TEST_F(TollStopPathOpt, WideBoundary_StaysInside) {
  StampLaneFollow();
  auto corridor = WideCorridor(*Current(), 8.0, "regular");
  const auto pass =
      Current()->reference_line().GetReferencePoint(EgoS(*Current()) + 10.0);
  corridor.set_toll_gate_occ_pass_through_point(pass);
  Install(Current().get(), corridor);
  ASSERT_TRUE(Run());
  ExpectInside(Current()->path_data(), corridor);
}

TEST_F(EstopApproachPathOpt, InvertedBoundary_Fails) {
  StampLaneFollow();
  Install(Current().get(), InvertedCorridor(*Current()));
  EXPECT_FALSE(Run());
}

TEST_F(EstopApproachPathOpt, WideBoundary_StaysInside) {
  StampLaneFollow();
  const auto corridor = WideCorridor(*Current(), 8.0, "regular");
  Install(Current().get(), corridor);
  ASSERT_TRUE(Run());
  ExpectInside(Current()->path_data(), corridor);
}

TEST_F(PullOverSlowPathOpt, InvertedBoundary_Fails) {
  StampLaneFollow();
  Install(Current().get(), InvertedCorridor(*Current()));
  EXPECT_FALSE(Run());
}

TEST_F(PullOverSlowPathOpt, WideBoundary_StaysInside) {
  StampLaneFollow();
  const auto corridor = WideCorridor(*Current(), 8.0, "regular");
  Install(Current().get(), corridor);
  ASSERT_TRUE(Run());
  ExpectInside(Current()->path_data(), corridor);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
