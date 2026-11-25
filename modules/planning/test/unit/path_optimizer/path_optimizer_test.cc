#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

// PathOptimizer only instantiates TruckModelOptimizer. Mass-point and OSQP
// classes are compiled in this directory but are not selectable from the
// task config; they are covered by their own public OptimizePath tests.
class PathOptimizerTest : public PathOptFixture {};

TEST_F(PathOptimizerTest, Disabled_ReturnsTrueWithoutPath) {
  scene_.ClearObstacles();
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  pnc::TaskConfig config = opt_config_;
  config.mutable_path_optimizer_config()->set_enabled(false);
  PathOptimizer optimizer(config, scene_.internal_ptr());
  EXPECT_TRUE(optimizer.Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());
  EXPECT_TRUE(info->path_data().planned_path().empty());
}

// Input: enabled optimizer, lane-change status set, frame == nullptr.
// Expected: Process returns false.
// Actual: OptimizeSequence dereferences frame_ (is_replan) and crashes.
TEST_F(PathOptimizerTest, DISABLED_NullFrame_ReturnsFalse) {
  Prepare();
  auto optimizer = MakeOpt(false);
  auto info = scene_.Line("45");
  EXPECT_FALSE(optimizer->Process(info, nullptr));
}

// Input: enabled optimizer, lane-change status set, reference line == nullptr.
// Expected: Process returns false.
// Actual: OptimizeSequence dereferences reference_line_info_ and crashes.
TEST_F(PathOptimizerTest, DISABLED_NullReferenceLine_ReturnsFalse) {
  Prepare();
  auto optimizer = MakeOpt(false);
  EXPECT_FALSE(optimizer->Process(nullptr, scene_.frame()));
}

TEST_F(PathOptimizerTest, MissingLaneChangeStatus_Fails) {
  scene_.ClearObstacles();
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto optimizer = MakeOpt(false);
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());
}

TEST_F(PathOptimizerTest, EmptyWeights_Fails) {
  Prepare();
  auto optimizer = MakeOpt(false);
  pnc::TaskConfig config = opt_config_;
  config.mutable_path_optimizer_config()->set_enable_multi_thread(false);
  config.mutable_path_optimizer_config()->clear_default_weights();
  config.mutable_path_optimizer_config()->clear_lane_change_weights();
  optimizer->Init(config);
  auto info = scene_.Line("45");
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());
}

TEST_F(PathOptimizerTest, EmptyBoundary_Fails) {
  Prepare();
  auto info = scene_.Line("45");
  info->mutable_path_boundary()->clear();
  auto sequence = MakeOpt(false);
  EXPECT_FALSE(sequence->Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());

  // Multi-thread requires exactly two boundaries and rejects an empty list.
  auto threaded = MakeOpt(true);
  EXPECT_FALSE(threaded->Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());
}

TEST_F(PathOptimizerTest, InvertedLBounds_Fail) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const PathBoundary inverted = Uniform(*regular, 1.0, -1.0, "regular");
  ASSERT_TRUE(inverted.Vailed());
  Install(info.get(), inverted);
  auto optimizer = MakeOpt(false);
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
}

TEST_F(PathOptimizerTest, EmptyRoadRegular_PathInsideBoundary) {
  // 4 m/s sits between the 2.78 and 5.56 weight knots.
  PrepareAtSpeed(4.0);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  ASSERT_FALSE(regular->obstacle_boundary().empty());

  auto sequence = MakeOpt(false);
  ASSERT_TRUE(sequence->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "regular");
  ExpectFeasible(info->path_data(), *regular);

  sequence->Reset();
  ASSERT_TRUE(sequence->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "regular");
  ExpectFeasible(info->path_data(), *regular);
}

TEST_F(PathOptimizerTest, EmptyRoadMultiThread_PathInsideBoundary) {
  Prepare();
  auto info = scene_.Line("45");
  ASSERT_EQ(info->path_boundary().size(), 2u) << LineIds(scene_.frame());
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  auto optimizer = MakeOpt(true);
  ASSERT_TRUE(optimizer->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "regular");
  ExpectFeasible(info->path_data(), *regular);
}

TEST_F(PathOptimizerTest, NarrowerThanTractor_Fails) {
  Prepare();
  const double width = TractorWidth();
  ASSERT_GT(width, 0.2);
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  // Half-width is added to l_min and subtracted from l_max, so a 0.1 m
  // corridor is infeasible for the tractor.
  const PathBoundary narrow = Uniform(*regular, -0.05, 0.05, "regular");
  ASSERT_LT(0.1, width);
  Install(info.get(), narrow);
  auto optimizer = MakeOpt(false);
  EXPECT_FALSE(optimizer->Process(info, scene_.frame()));
  EXPECT_TRUE(info->path_data().frenet_points().empty());
}

TEST_F(PathOptimizerTest, NarrowRegular_UsesFallback) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const PathBoundary wide = *regular;
  const PathBoundary narrow = Uniform(*regular, -0.05, 0.05, "regular");
  PathBoundary fallback = wide;
  fallback.set_label("fallback");
  Install(info.get(), narrow, &fallback);

  // Sequence publishes the first successful boundary and stops on "regular".
  auto sequence = MakeOpt(false);
  ASSERT_TRUE(sequence->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "fallback");
  ExpectFeasible(info->path_data(), fallback);

  auto threaded = MakeOpt(true);
  ASSERT_TRUE(threaded->Process(info, scene_.frame()));
  EXPECT_EQ(info->path_data().label(), "fallback");
  ExpectFeasible(info->path_data(), fallback);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
