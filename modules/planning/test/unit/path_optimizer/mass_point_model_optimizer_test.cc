#include "tasks/optimizers/path_optimizer/mass_point_model_optimizer.h"

#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

// Not wired into PathOptimizer (the member is commented out). Exercised
// through the public OptimizePath entry so the directory coverage includes it.
class MassPointModelOptimizerTest : public PathOptFixture {
 protected:
  void Arm(MassPointModelOptimizer* optimizer) {
    optimizer->Init();
    optimizer->set_weights(SampleWeights(opt_config_));
    auto info = scene_.Line("45");
    const double cruise = std::max(1.0, info->cruise_speed());
    const double speed = std::max(1.0, info->planning_start_point().v());
    optimizer->SetSpeedInfo(speed, cruise);
  }
};

TEST_F(MassPointModelOptimizerTest, NullOrShortBoundary_Fails) {
  Prepare();
  auto info = scene_.Line("45");
  MassPointModelOptimizer optimizer;
  Arm(&optimizer);
  const auto& start = info->planning_start_point().path_point();
  EXPECT_FALSE(optimizer.OptimizePath(info->reference_line(), start, nullptr));

  PathBoundary empty(0.0, 0.0, {});
  EXPECT_FALSE(optimizer.OptimizePath(info->reference_line(), start, &empty));
}

TEST_F(MassPointModelOptimizerTest, EmptyRoad_PathInsideBoundary) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  MassPointModelOptimizer optimizer;
  Arm(&optimizer);
  const auto& start = info->planning_start_point().path_point();
  ASSERT_TRUE(
      optimizer.OptimizePath(info->reference_line(), start, regular));
  PathData path;
  ASSERT_TRUE(optimizer.GetOptimizePath(&path));
  ExpectFeasible(path, *regular);
}

// Input: regular empty-road boundary with every sample flipped to l_min=1, l_max=-1.
// Expected: OptimizePath returns false.
// Actual: segfault inside the QP assembly (no clean failure return).
TEST_F(MassPointModelOptimizerTest, DISABLED_InvertedLBounds_Fail) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const PathBoundary inverted = Uniform(*regular, 1.0, -1.0, "regular");
  MassPointModelOptimizer optimizer;
  Arm(&optimizer);
  const auto& start = info->planning_start_point().path_point();
  EXPECT_FALSE(
      optimizer.OptimizePath(info->reference_line(), start, &inverted));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
