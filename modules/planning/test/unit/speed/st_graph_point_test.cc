#include "tasks/deciders/speed_decider/st_graph_point.h"

#include <cmath>
#include <limits>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

TEST(StGraphPointTest, DefaultTotalCostIsInfinite) {
  StGraphPoint point;
  EXPECT_TRUE(std::isinf(point.total_cost()));
  EXPECT_EQ(point.pre_point(), nullptr);
}

TEST(StGraphPointTest, InitStoresIndicesAndPoint) {
  StGraphPoint point;
  point.Init(3, 7, STPoint(12.5, 3.0));
  EXPECT_EQ(point.index_t(), 3u);
  EXPECT_EQ(point.index_s(), 7u);
  EXPECT_DOUBLE_EQ(point.point().s(), 12.5);
  EXPECT_DOUBLE_EQ(point.point().t(), 3.0);
}

TEST(StGraphPointTest, SettersRoundTrip) {
  StGraphPoint pre;
  StGraphPoint point;
  point.SetReferenceCost(1.0);
  point.SetObstacleCost(2.0);
  point.SetSpatialPotentialCost(3.0);
  point.SetTotalCost(4.0);
  point.SetOptimalSpeed(5.0);
  point.SetPrePoint(pre);
  EXPECT_DOUBLE_EQ(point.reference_cost(), 1.0);
  EXPECT_DOUBLE_EQ(point.obstacle_cost(), 2.0);
  EXPECT_DOUBLE_EQ(point.spatial_potential_cost(), 3.0);
  EXPECT_DOUBLE_EQ(point.total_cost(), 4.0);
  EXPECT_DOUBLE_EQ(point.GetOptimalSpeed(), 5.0);
  EXPECT_EQ(point.pre_point(), &pre);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
