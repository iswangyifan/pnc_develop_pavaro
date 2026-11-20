#include "pnc_map/topology_cognition/road_topology_helper.h"

#include <cmath>
#include <limits>
#include <string>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class RoadTopologyHelperTest : public ::testing::Test {
 protected:
  void SetUp() override { RoadTopologyHelper::Instance()->clear(); }

  static bool FiniteOrZero(double backward, double forward) {
    return std::isfinite(backward) && std::isfinite(forward);
  }
};

TEST_F(RoadTopologyHelperTest, SplitMergeAndCross_TypesMatchTheEnds) {
  auto* helper = RoadTopologyHelper::Instance();
  // Split: overlap starts at the lane entrance.
  helper->insert("a", 100.0, 0.0, 15.0, "b", 100.0, 0.0, 15.0);
  EXPECT_TRUE(helper->HasOverlap("a"));
  EXPECT_TRUE(helper->IsOverlap("a", "b"));
  EXPECT_TRUE(helper->IsOverlap("b", "a"));
  EXPECT_EQ(helper->OverlapType("a", "b"), OverlapInfo::kSplit);
  EXPECT_TRUE(helper->HasOverlap("a", 5.0));
  EXPECT_FALSE(helper->HasOverlap("a", 40.0));
  EXPECT_EQ(helper->GetOverlapLaneIds("a").size(), 1u);
  EXPECT_EQ(helper->GetOverlapLaneIds("a", 5.0).size(), 1u);
  EXPECT_TRUE(helper->GetOverlapLaneIds("a", 40.0).empty());

  double backward = 0.0;
  double forward = 0.0;
  helper->DistanceIntoOverlap("a", 5.0, &backward, &forward);
  EXPECT_TRUE(FiniteOrZero(backward, forward));
  EXPECT_NEAR(backward, 0.0, 1e-9);
  EXPECT_NEAR(forward, 0.0, 1e-9);
  helper->DistanceIntoOverlap("a", 30.0, &backward, &forward);
  EXPECT_NEAR(backward, 15.0, 1e-6);
  helper->DistanceIntoOverlap("a", -5.0, &backward, &forward);
  EXPECT_NEAR(forward, 5.0, 1e-6);
  helper->DistanceOutOverlap("a", 5.0, &backward, &forward);
  EXPECT_NEAR(backward, 5.0, 1e-6);
  EXPECT_NEAR(forward, 10.0, 1e-6);
  helper->DistanceOutOverlap("a", 40.0, &backward, &forward);
  EXPECT_NEAR(backward, 0.0, 1e-9);

  // A second insert of the same pair does not duplicate the record.
  helper->insert("a", 100.0, 0.0, 15.0, "b", 100.0, 0.0, 15.0);
  EXPECT_EQ(helper->GetOverlapLaneIds("a").size(), 1u);

  helper->clear();
  helper->insert("c", 100.0, 80.0, 100.0, "d", 100.0, 80.0, 100.0);
  EXPECT_EQ(helper->OverlapType("c", "d"), OverlapInfo::KMerge);
  const std::vector<double> range = helper->OverlapInfoRange("c");
  ASSERT_EQ(range.size(), 2u);
  EXPECT_NEAR(range[0], 80.0, 1e-9);
  EXPECT_NEAR(range[1], 100.0, 1e-9);

  helper->clear();
  helper->insert("e", 100.0, 40.0, 55.0, "f", 80.0, 20.0, 30.0);
  EXPECT_EQ(helper->OverlapType("e", "f"), OverlapInfo::KCross);
  EXPECT_EQ(helper->OverlapType("f", "e"), OverlapInfo::KCross);
  EXPECT_FALSE(helper->HasOverlap("missing"));
  EXPECT_TRUE(helper->GetOverlapLaneIds("missing").empty());
  EXPECT_EQ(helper->OverlapType("missing", "e"), OverlapInfo::kNoOverlap);
  EXPECT_TRUE(helper->OverlapInfoRange("missing").empty());
  EXPECT_FALSE(helper->road_topology().empty());
  helper->DistanceIntoOverlap("missing", 1.0, &backward, &forward);
  EXPECT_TRUE(std::isinf(backward));
  EXPECT_TRUE(std::isinf(forward));
  helper->DistanceOutOverlap("missing", 1.0, &backward, &forward);
  EXPECT_NEAR(backward, 0.0, 1e-9);

  // The pair is stored on "e", so a missing first id still searches the second.
  EXPECT_FALSE(helper->IsOverlap("missing", "e"));
  EXPECT_FALSE(helper->HasOverlap("e", -100.0));
  helper->insert("e", 100.0, 40.0, 55.0, "g", 80.0, 10.0, 20.0);
  EXPECT_EQ(helper->OverlapType("e", "g"), OverlapInfo::KCross);
  EXPECT_EQ(helper->GetOverlapLaneIds("e").size(), 2u);
  EXPECT_EQ(helper->OverlapType("none", "other"), OverlapInfo::kNoOverlap);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
