#include "common/path/path_boundary.h"

#include <utility>
#include <vector>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class PathBoundaryTest : public ::testing::Test {
 protected:
  using Bounds = std::vector<std::pair<double, double>>;

  static Bounds Uniform(size_t n, double lo, double hi) {
    return Bounds(n, std::make_pair(lo, hi));
  }
};

TEST_F(PathBoundaryTest, Merge_TakesTighterSideOfLaneAndObstacle) {
  Bounds lane = Uniform(4, -1.75, 1.75);
  Bounds obs = {{-10, 10}, {-10, 10}, {0.0, 1.0}, {-0.5, 3.0}};
  PathBoundary pb(10.0, 0.5, lane, obs);
  const auto& merged = pb.path_boundary();
  ASSERT_EQ(merged.size(), 4u);
  EXPECT_DOUBLE_EQ(merged[0].first, -1.75);
  EXPECT_DOUBLE_EQ(merged[0].second, 1.75);
  EXPECT_DOUBLE_EQ(merged[2].first, 0.0);
  EXPECT_DOUBLE_EQ(merged[2].second, 1.0);
  EXPECT_DOUBLE_EQ(merged[3].first, -0.5);
  EXPECT_DOUBLE_EQ(merged[3].second, 1.75);
  EXPECT_TRUE(pb.Vailed());
  EXPECT_NEAR(pb.Length(), 1.5, 1e-9);
  EXPECT_DOUBLE_EQ(pb.start_s(), 10.0);
  EXPECT_DOUBLE_EQ(pb.delta_s(), 0.5);
}

TEST_F(PathBoundaryTest, Merge_EmptyInput_LeavesPathBoundaryEmpty) {
  PathBoundary pb(0.0, 0.5, Bounds(), Uniform(3, -1, 1));
  EXPECT_TRUE(pb.path_boundary().empty());
  EXPECT_FALSE(pb.Vailed());
  EXPECT_DOUBLE_EQ(pb.Length(), 0.0);
}

TEST_F(PathBoundaryTest, Merge_SizeMismatch_LeavesPathBoundaryEmpty) {
  PathBoundary pb(0.0, 0.5, Uniform(3, -1, 1), Uniform(4, -1, 1));
  EXPECT_TRUE(pb.path_boundary().empty());
  EXPECT_FALSE(pb.Vailed());
}

TEST_F(PathBoundaryTest, ThreeArgCtor_UsesGivenBoundaryAsIs) {
  PathBoundary pb(2.0, 1.0, Uniform(5, -2.0, 2.0));
  EXPECT_EQ(pb.path_boundary().size(), 5u);
  EXPECT_TRUE(pb.Vailed());
  EXPECT_NEAR(pb.Length(), 4.0, 1e-9);
}

TEST_F(PathBoundaryTest, Vailed_NonPositiveDeltaS_IsFalse) {
  PathBoundary pb(0.0, 0.0, Uniform(5, -2.0, 2.0));
  EXPECT_FALSE(pb.Vailed());
  pb.set_delta_s(0.5);
  EXPECT_TRUE(pb.Vailed());
}

TEST_F(PathBoundaryTest, Setters_RoundTrip) {
  PathBoundary pb;
  EXPECT_EQ(pb.label(), "regular");
  EXPECT_TRUE(pb.is_path_boundary_clear());
  EXPECT_FALSE(pb.has_toll_gate_occ_pass_through_point());
  EXPECT_FALSE(pb.has_toll_gate_bilateral_constraint());

  pb.set_label("fallback");
  pb.set_start_s(3.0);
  pb.set_delta_s(0.25);
  pb.set_lane_boundary(Uniform(2, -1, 1));
  pb.set_obstacle_boundary(Uniform(2, -2, 2));
  pb.set_path_boundary(Uniform(2, -0.5, 0.5));
  pb.set_blocking_obstacle_id("obs_7");
  pb.set_is_path_boundary_clear(false);
  pb.set_has_toll_gate_bilateral_constraint(true);
  pnc::PathPoint through;
  through.set_x(4.0);
  pb.set_toll_gate_occ_pass_through_point(through);

  EXPECT_EQ(pb.label(), "fallback");
  EXPECT_DOUBLE_EQ(pb.start_s(), 3.0);
  EXPECT_DOUBLE_EQ(pb.delta_s(), 0.25);
  EXPECT_EQ(pb.lane_boundary().size(), 2u);
  EXPECT_DOUBLE_EQ(pb.obstacle_boundary()[0].first, -2.0);
  EXPECT_DOUBLE_EQ(pb.path_boundary()[1].second, 0.5);
  EXPECT_EQ(pb.blocking_obstacle_id(), "obs_7");
  EXPECT_FALSE(pb.is_path_boundary_clear());
  EXPECT_TRUE(pb.has_toll_gate_bilateral_constraint());
  EXPECT_TRUE(pb.has_toll_gate_occ_pass_through_point());
  EXPECT_DOUBLE_EQ(pb.toll_gate_occ_pass_through_point().x(), 4.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
