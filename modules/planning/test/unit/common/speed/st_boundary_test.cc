#include "common/speed/st_boundary.h"

#include <utility>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class StBoundaryTest : public ::testing::Test {
 protected:
  using Pairs = std::vector<std::pair<STPoint, STPoint>>;

  // Band [lower_s, upper_s] constant in s for t in [0, 10], 11 samples.
  static Pairs FlatBand(double lower_s = 20.0, double upper_s = 50.0) {
    Pairs pairs;
    for (int i = 0; i <= 10; ++i) {
      pairs.emplace_back(STPoint(lower_s, i), STPoint(upper_s, i));
    }
    return pairs;
  }

  // Band moving at constant speed v: s in [lower_s + v t, upper_s + v t].
  static Pairs MovingBand(double v) {
    Pairs pairs;
    for (int i = 0; i <= 10; ++i) {
      pairs.emplace_back(STPoint(20.0 + v * i, i), STPoint(50.0 + v * i, i));
    }
    return pairs;
  }

  static ObjectDecisionType Decision(const std::string& kind) {
    ObjectDecisionType d;
    if (kind == "stop") d.mutable_stop();
    if (kind == "follow") d.mutable_follow();
    if (kind == "yield") d.mutable_yield();
    if (kind == "overtake") d.mutable_overtake();
    return d;
  }
};

TEST_F(StBoundaryTest, Ctor_ValidPairs_FillsExtents) {
  STBoundary b(FlatBand());
  EXPECT_FALSE(b.IsEmpty());
  EXPECT_NEAR(b.min_t(), 0.0, 1e-9);
  EXPECT_NEAR(b.max_t(), 10.0, 1e-9);
  EXPECT_NEAR(b.min_s(), 20.0, 1e-9);
  EXPECT_NEAR(b.max_s(), 50.0, 1e-9);
  EXPECT_EQ(b.lower_points().size(), 11u);
  EXPECT_EQ(b.upper_points().size(), 11u);
  EXPECT_NEAR(b.bottom_left_point().s(), 20.0, 1e-9);
  EXPECT_NEAR(b.upper_right_point().s(), 50.0, 1e-9);
  EXPECT_NEAR(b.upper_left_point().t(), 0.0, 1e-9);
  EXPECT_NEAR(b.bottom_right_point().t(), 10.0, 1e-9);
}

TEST_F(StBoundaryTest, Ctor_InvalidPairs_YieldsEmptyBoundary) {
  EXPECT_TRUE(STBoundary(Pairs{{STPoint(1, 0), STPoint(2, 0)}}).IsEmpty());
  // upper s below lower s
  EXPECT_TRUE(STBoundary(Pairs{{STPoint(5, 0), STPoint(2, 0)},
                               {STPoint(5, 1), STPoint(6, 1)}}).IsEmpty());
  // lower/upper at different t
  EXPECT_TRUE(STBoundary(Pairs{{STPoint(1, 0), STPoint(2, 0.5)},
                               {STPoint(1, 1), STPoint(2, 1)}}).IsEmpty());
  // time not increasing
  EXPECT_TRUE(STBoundary(Pairs{{STPoint(1, 1), STPoint(2, 1)},
                               {STPoint(1, 1), STPoint(2, 1)}}).IsEmpty());
}

TEST_F(StBoundaryTest, Ctor_NotAccurate_DropsCollinearInteriorPoints) {
  STBoundary accurate(FlatBand(), true);
  STBoundary reduced(FlatBand(), false);
  EXPECT_EQ(accurate.lower_points().size(), 11u);
  EXPECT_EQ(reduced.lower_points().size(), 2u);
  EXPECT_NEAR(reduced.max_t(), 10.0, 1e-9);
}

TEST_F(StBoundaryTest, Ctor_NotAccurate_KeepsCornerPoints) {
  Pairs pairs;
  for (int i = 0; i <= 4; ++i) {
    const double lower = i <= 2 ? 10.0 : 10.0 + 5.0 * (i - 2);
    pairs.emplace_back(STPoint(lower, i), STPoint(lower + 5.0, i));
  }
  STBoundary reduced(pairs, false);
  EXPECT_EQ(reduced.lower_points().size(), 3u);
}

TEST_F(StBoundaryTest, CreateInstance_SizeMismatchOrTooShort_IsEmpty) {
  EXPECT_TRUE(STBoundary::CreateInstance({STPoint(1, 0)}, {STPoint(2, 0)}).IsEmpty());
  EXPECT_TRUE(STBoundary::CreateInstance({STPoint(1, 0), STPoint(1, 1)},
                                         {STPoint(2, 0)}).IsEmpty());
  STBoundary b = STBoundary::CreateInstance({STPoint(1, 0), STPoint(1, 1)},
                                            {STPoint(3, 0), STPoint(3, 1)});
  EXPECT_FALSE(b.IsEmpty());
  EXPECT_NEAR(b.max_s(), 3.0, 1e-9);
}

TEST_F(StBoundaryTest, GetUnblockSRange_OutsideTimeRange_IsFullHorizon) {
  STBoundary b(FlatBand());
  double lower = -1.0, upper = -1.0;
  ASSERT_TRUE(b.GetUnblockSRange(20.0, lower, upper, Decision("stop")));
  EXPECT_DOUBLE_EQ(lower, 0.0);
  EXPECT_DOUBLE_EQ(upper, FLAGS_speed_lon_decision_horizon);
}

TEST_F(StBoundaryTest, GetUnblockSRange_StopFollowYield_CapAtLowerEdge) {
  STBoundary b(FlatBand());
  for (const char* kind : {"stop", "follow", "yield"}) {
    double lower = -1.0, upper = -1.0;
    ASSERT_TRUE(b.GetUnblockSRange(5.0, lower, upper, Decision(kind))) << kind;
    EXPECT_NEAR(lower, 0.0, 1e-9) << kind;
    EXPECT_NEAR(upper, 20.0, 1e-9) << kind;
  }
}

TEST_F(StBoundaryTest, GetUnblockSRange_Overtake_FloorAtUpperEdge) {
  STBoundary b(FlatBand());
  double lower = -1.0, upper = -1.0;
  ASSERT_TRUE(b.GetUnblockSRange(5.0, lower, upper, Decision("overtake")));
  EXPECT_NEAR(lower, 50.0, 1e-9);
  EXPECT_NEAR(upper, FLAGS_speed_lon_decision_horizon, 1e-9);
}

TEST_F(StBoundaryTest, GetUnblockSRange_NoLongitudinalDecision_Fails) {
  STBoundary b(FlatBand());
  double lower = 0.0, upper = 0.0;
  EXPECT_FALSE(b.GetUnblockSRange(5.0, lower, upper, Decision("none")));
}

TEST_F(StBoundaryTest, GetBoundarySRange_InterpolatesBetweenSamples) {
  STBoundary b(MovingBand(2.0));
  double lower = 0.0, upper = 0.0;
  ASSERT_TRUE(b.GetBoundarySRange(2.5, lower, upper));
  EXPECT_NEAR(lower, 25.0, 1e-9);
  EXPECT_NEAR(upper, 55.0, 1e-9);
  EXPECT_FALSE(b.GetBoundarySRange(-0.5, lower, upper));
  EXPECT_FALSE(b.GetBoundarySRange(10.5, lower, upper));
}

TEST_F(StBoundaryTest, GetBoundarySRange_ClampedToZeroAndHorizon) {
  Pairs pairs;
  pairs.emplace_back(STPoint(-5.0, 0.0), STPoint(2.0, 0.0));
  pairs.emplace_back(STPoint(-5.0, 1.0), STPoint(FLAGS_speed_lon_decision_horizon + 50.0, 1.0));
  STBoundary b(pairs);
  double lower = 0.0, upper = 0.0;
  ASSERT_TRUE(b.GetBoundarySRange(1.0, lower, upper));
  EXPECT_DOUBLE_EQ(lower, 0.0);
  EXPECT_DOUBLE_EQ(upper, FLAGS_speed_lon_decision_horizon);
}

TEST_F(StBoundaryTest, GetBoundarySlopes_ConstantSpeedBandHasThatSlope) {
  STBoundary b(MovingBand(3.0));
  double ds_lower = 0.0, ds_upper = 0.0;
  ASSERT_TRUE(b.GetBoundarySlopes(5.0, ds_lower, ds_upper));
  EXPECT_NEAR(ds_lower, 3.0, 1e-6);
  EXPECT_NEAR(ds_upper, 3.0, 1e-6);
}

TEST_F(StBoundaryTest, GetBoundarySlopes_AtTimeEdges_UsesOneSidedDifference) {
  STBoundary b(MovingBand(3.0));
  double ds_lower = 0.0, ds_upper = 0.0;
  ASSERT_TRUE(b.GetBoundarySlopes(0.0, ds_lower, ds_upper));
  EXPECT_NEAR(ds_lower, 3.0, 1e-6);
  ASSERT_TRUE(b.GetBoundarySlopes(10.0, ds_lower, ds_upper));
  EXPECT_NEAR(ds_upper, 3.0, 1e-6);
  EXPECT_FALSE(b.GetBoundarySlopes(11.0, ds_lower, ds_upper));
}

TEST_F(StBoundaryTest, GetBoundarySlopes_ShortInterval_NeitherNeighbourInRange) {
  Pairs pairs;
  pairs.emplace_back(STPoint(1.0, 0.0), STPoint(2.0, 0.0));
  pairs.emplace_back(STPoint(1.0, 0.04), STPoint(2.0, 0.04));
  STBoundary b(pairs);
  double ds_lower = 0.0, ds_upper = 0.0;
  EXPECT_FALSE(b.GetBoundarySlopes(0.02, ds_lower, ds_upper));
}

TEST_F(StBoundaryTest, IsPointInBoundary_InsideOutsideAndTimeEdges) {
  STBoundary b(FlatBand());
  EXPECT_TRUE(b.IsPointInBoundary(STPoint(30.0, 5.0)));
  EXPECT_FALSE(b.IsPointInBoundary(STPoint(10.0, 5.0)));
  EXPECT_FALSE(b.IsPointInBoundary(STPoint(60.0, 5.0)));
  EXPECT_FALSE(b.IsPointInBoundary(STPoint(30.0, 0.0)));
  EXPECT_FALSE(b.IsPointInBoundary(STPoint(30.0, 10.0)));
}

TEST_F(StBoundaryTest, ExpandByS_GrowsBothSidesInS) {
  STBoundary b(FlatBand());
  STBoundary e = b.ExpandByS(1.5);
  EXPECT_NEAR(e.min_s(), 18.5, 1e-9);
  EXPECT_NEAR(e.max_s(), 51.5, 1e-9);
  EXPECT_NEAR(e.min_t(), 0.0, 1e-9);
  EXPECT_NEAR(e.max_t(), 10.0, 1e-9);
  EXPECT_TRUE(STBoundary().ExpandByS(1.0).IsEmpty());
}

TEST_F(StBoundaryTest, ExpandByT_ExtendsTimeSpanAlongEdgeSlope) {
  STBoundary b(MovingBand(2.0));
  STBoundary e = b.ExpandByT(1.0);
  EXPECT_NEAR(e.min_t(), -1.0, 1e-9);
  EXPECT_NEAR(e.max_t(), 11.0, 1e-9);
  EXPECT_NEAR(e.min_s(), 18.0, 1e-9);
  EXPECT_NEAR(e.max_s(), 72.0, 1e-9);
  EXPECT_TRUE(STBoundary().ExpandByT(1.0).IsEmpty());
}

TEST_F(StBoundaryTest, TypeName_CoversAllTypesAndUnknown) {
  EXPECT_EQ(STBoundary::TypeName(STBoundary::STOP), "STOP");
  EXPECT_EQ(STBoundary::TypeName(STBoundary::FOLLOW), "FOLLOW");
  EXPECT_EQ(STBoundary::TypeName(STBoundary::YIELD), "YIELD");
  EXPECT_EQ(STBoundary::TypeName(STBoundary::OVERTAKE), "OVERTAKE");
  EXPECT_EQ(STBoundary::TypeName(STBoundary::KEEP_CLEAR), "KEEP_CLEAR");
  EXPECT_EQ(STBoundary::TypeName(STBoundary::UNKNOWN), "UNKNOWN");
  EXPECT_EQ(STBoundary::TypeName(static_cast<STBoundary::BoundaryType>(99)), "UNKNOWN");
}

TEST_F(StBoundaryTest, Setters_RoundTripAndDebugString) {
  STBoundary b(FlatBand());
  b.set_id("obs_1");
  b.set_boundary_type(STBoundary::FOLLOW);
  b.set_accurate_stop(true);
  b.set_longitudinal_distance_buffer(2.5);
  b.set_is_leading_vehicle(true);
  b.SetCharacteristicLength(4.0);
  b.set_upper_left_point(STPoint(1, 2));
  b.set_upper_right_point(STPoint(3, 4));
  b.set_bottom_left_point(STPoint(5, 6));
  b.set_bottom_right_point(STPoint(7, 8));
  EXPECT_EQ(b.id(), "obs_1");
  EXPECT_EQ(b.boundary_type(), STBoundary::FOLLOW);
  EXPECT_TRUE(b.is_accurate_stop());
  EXPECT_DOUBLE_EQ(b.longitudinal_distance_buffer(), 2.5);
  EXPECT_TRUE(b.is_leading_vehicle());
  EXPECT_NE(b.DebugString().find("obs_1"), std::string::npos);
  EXPECT_NE(STBoundary().DebugString().find("empty"), std::string::npos);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
