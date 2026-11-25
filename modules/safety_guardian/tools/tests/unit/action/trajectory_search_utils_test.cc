/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include <cmath>
#include <limits>
#include <vector>

#include "common/action/trajectory_response.h"
#include "common/frame/frame.h"
#include "common/risk/risk_evidence.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace trajectory_search_test_hooks {
double SqueezeParallelTimeSecForTest(double, double, double, double, double);
ResponseTrajectoryPoint LerpPathPointForTest(const ResponseTrajectoryPoint&,
                                             const ResponseTrajectoryPoint&,
                                             double, double);
ResponseTrajectoryPoint InterpolatePathAtSForTest(
    const std::vector<ResponseTrajectoryPoint>&, double);
std::vector<ResponseTrajectoryPoint> ApplyBrakeAlongGeometryForTest(
    const std::vector<ResponseTrajectoryPoint>&, double, double);
std::size_t SampleShiftCountForTest(const LateralFreeLSpace&, double, double,
                                    bool);
bool UseStickySearchSeedForTest(double);
int FindLaneDepartureSeverityForTest(const Frame&, RiskSeverity);
}  // namespace trajectory_search_test_hooks

namespace {

TEST(TrajectorySearchUtilsTest, SqueezeParallelTime) {
  using namespace trajectory_search_test_hooks;
  EXPECT_DOUBLE_EQ(SqueezeParallelTimeSecForTest(10.0, 10.0, 0.0, 10.0, 2.0),
                   0.0);
  EXPECT_DOUBLE_EQ(SqueezeParallelTimeSecForTest(10.0, 10.0, 10.0, 0.0, 2.0),
                   0.0);
  EXPECT_TRUE(std::isinf(
      SqueezeParallelTimeSecForTest(10.0, 10.0, 10.0, 10.0, 0.0)));
  EXPECT_GT(SqueezeParallelTimeSecForTest(10.0, 20.0, 10.0, 10.0, 0.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(20.0, 10.0, 10.0, 10.0, 0.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(10.0, 5.0, 10.0, 10.0, 2.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(10.0, 15.0, 10.0, 10.0, 2.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(10.0, 10.0, 10.0, 10.0, 2.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(10.0, -5.0, 10.0, 10.0, 2.0), 0.0);
  EXPECT_GT(SqueezeParallelTimeSecForTest(0.0, 5.0, 10.0, 10.0, 2.0), 0.0);
}

TEST(TrajectorySearchUtilsTest, PathInterpolationAndBraking) {
  using namespace trajectory_search_test_hooks;
  ResponseTrajectoryPoint a;
  a.x = 0.0;
  a.y = 0.0;
  a.theta = 0.0;
  a.s = 0.0;
  a.trailer_state_valid = true;
  a.trailer_x = 0.0;
  a.trailer_heading = 0.0;
  ResponseTrajectoryPoint b;
  b.x = 10.0;
  b.y = 10.0;
  b.theta = 3.0;
  b.s = 10.0;
  b.trailer_state_valid = true;
  b.trailer_x = 5.0;
  b.trailer_heading = 1.0;

  const auto lerped = LerpPathPointForTest(a, b, 0.5, 5.0);
  EXPECT_NEAR(lerped.x, 5.0, 1e-9);
  EXPECT_NEAR(lerped.y, 5.0, 1e-9);
  EXPECT_TRUE(lerped.trailer_state_valid);
  EXPECT_NEAR(lerped.trailer_x, 2.5, 1e-9);
  const auto clamped = LerpPathPointForTest(a, b, 2.0, 10.0);
  EXPECT_NEAR(clamped.x, 10.0, 1e-9);
  ResponseTrajectoryPoint no_trailer = a;
  no_trailer.trailer_state_valid = false;
  EXPECT_FALSE(LerpPathPointForTest(no_trailer, b, 0.5, 5.0).trailer_state_valid);

  EXPECT_EQ(InterpolatePathAtSForTest({}, 1.0).s, 0.0);
  EXPECT_EQ(InterpolatePathAtSForTest({a}, 1.0).s, 0.0);
  const std::vector<ResponseTrajectoryPoint> path = {a, b};
  EXPECT_EQ(InterpolatePathAtSForTest(path, -1.0).s, 0.0);
  EXPECT_NEAR(InterpolatePathAtSForTest(path, 5.0).x, 5.0, 1e-9);
  EXPECT_EQ(InterpolatePathAtSForTest(path, 20.0).s, 10.0);

  EXPECT_TRUE(ApplyBrakeAlongGeometryForTest({}, 10.0, 2.0).empty());
  const auto braked = ApplyBrakeAlongGeometryForTest(path, 10.0, 2.0);
  ASSERT_EQ(braked.size(), path.size());
  EXPECT_TRUE(braked.front().dynamics_valid);
  EXPECT_GE(braked.front().v, 0.0);
  EXPECT_EQ(ApplyBrakeAlongGeometryForTest(path, 0.0, 2.0).front().v, 0.0);
  EXPECT_EQ(ApplyBrakeAlongGeometryForTest(path, 10.0, 0.0).size(), path.size());
}

TEST(TrajectorySearchUtilsTest, LateralShiftSampling) {
  using namespace trajectory_search_test_hooks;
  LateralFreeLSpace free_l;
  EXPECT_EQ(SampleShiftCountForTest(free_l, 0.2, 1.0, false), 0U);

  free_l.valid = true;
  free_l.ego_l_m = 0.0;
  free_l.lat_search_space.push_back({-2.0, 2.0});
  free_l.lat_search_space.push_back({1.0, 1.0});  // degenerate
  EXPECT_GT(SampleShiftCountForTest(free_l, 0.2, 1.0, false), 0U);
  EXPECT_GT(SampleShiftCountForTest(free_l, 0.01, 1.5, true), 0U);
  EXPECT_GT(SampleShiftCountForTest(free_l, 1.0, 0.0, true), 0U);
  EXPECT_GT(SampleShiftCountForTest(free_l, 1.0, 2.0, true), 0U);
  EXPECT_GT(SampleShiftCountForTest(free_l, 1.0, 2.0, false), 0U);

  EXPECT_TRUE(UseStickySearchSeedForTest(0.1));
  EXPECT_TRUE(UseStickySearchSeedForTest(-0.1));
  EXPECT_FALSE(UseStickySearchSeedForTest(0.0));
  EXPECT_FALSE(UseStickySearchSeedForTest(
      std::numeric_limits<double>::quiet_NaN()));
}

TEST(TrajectorySearchUtilsTest, LaneDepartureEvidenceSelection) {
  using namespace trajectory_search_test_hooks;
  Frame frame;
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::IMMINENT), -1);

  auto add = [&frame](RiskType type, RiskSeverity severity) {
    RiskEvidence evidence;
    evidence.evidence_id = "e";
    evidence.evidence_key = "e";
    evidence.type = type;
    evidence.severity = severity;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  };
  add(RiskType::EGO_CROSSLANE, RiskSeverity::CRITICAL);
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::IMMINENT), -1);
  add(RiskType::EGO_ROAD_DEPARTURE, RiskSeverity::WARNING);
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::IMMINENT), -1);
  add(RiskType::EGO_ROAD_DEPARTURE, RiskSeverity::IMMINENT);
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::IMMINENT),
            static_cast<int>(RiskSeverity::IMMINENT));
  add(RiskType::EGO_ROAD_DEPARTURE, RiskSeverity::CRITICAL);
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::IMMINENT),
            static_cast<int>(RiskSeverity::CRITICAL));
  EXPECT_EQ(FindLaneDepartureSeverityForTest(frame, RiskSeverity::NONE),
            static_cast<int>(RiskSeverity::CRITICAL));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway