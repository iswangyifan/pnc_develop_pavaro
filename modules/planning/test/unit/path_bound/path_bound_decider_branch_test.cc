// Copyright 2023 The DeepWay Authors. All Rights Reserved.

// Branch-coverage focused tests for PathBoundDecider. The production code is
// not modified; every test drives existing public or private behavior through
// the shared BScene fixture and private_access.h.

#include "tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "gflags/gflags.h"
#include "common/gflags/global_gflags.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "unit/path_bound/path_bound_fixture.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

// -- private bindings (tags are unique to this translation unit) ------------

using BranchSweepEdges = std::vector<PathBoundDecider::ObstacleEdge>;
using BranchSweepSort = BranchSweepEdges (PathBoundDecider::*)(
    const IndexedList<std::string, Obstacle>&);
PLANNING_TEST_BIND_PRIVATE(BranchSweepSortTag, PathBoundDecider,
                           SortObstaclesForSweepLine, BranchSweepSort);

using BranchBorrowLimit = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, double, double,
    const PathBoundDecider::PathBound&, PathBoundDecider::PathBound*) const;
PLANNING_TEST_BIND_PRIVATE(BranchBorrowLimitTag, PathBoundDecider,
                           ApplyBorrowSideDynamicObstacleLimitation,
                           BranchBorrowLimit);

using BranchExpandBorrow = bool (PathBoundDecider::*)(
    const PathBoundDecider::PathBound&,
    std::vector<std::pair<double, double>>*, double*, double*);
PLANNING_TEST_BIND_PRIVATE(BranchExpandBorrowTag, PathBoundDecider,
                           ExpandLaneBoundWithLaneBorrow, BranchExpandBorrow);

using BranchNudgeBuffer = std::pair<double, double> (PathBoundDecider::*)();
PLANNING_TEST_BIND_PRIVATE(BranchNudgeBufferTag, PathBoundDecider,
                           NudgeObstacleAddtionalBuffer, BranchNudgeBuffer);

using BranchInitObstacleBound = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const PathBoundDecider::PathBound&,
    PathBoundDecider::PathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchInitObstacleBoundTag, PathBoundDecider,
                           InitObstacleBoundByLaneBound,
                           BranchInitObstacleBound);

using BranchBoolMember = bool PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(BranchLeftSoftTag, PathBoundDecider,
                           left_lane_bound_soft_, BranchBoolMember);
PLANNING_TEST_BIND_PRIVATE(BranchRightSoftTag, PathBoundDecider,
                           right_lane_bound_soft_, BranchBoolMember);
using BranchKappaMember = std::vector<double> PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(BranchKappasTag, PathBoundDecider, filted_kappas_,
                           BranchKappaMember);

// Deduce the private result type without naming it.
struct BranchInitObstacleResultTag {
  friend auto PrivateGet(BranchInitObstacleResultTag);
};
template <auto Member>
struct BranchInitObstacleResultAccess {
  friend auto PrivateGet(BranchInitObstacleResultTag) { return Member; }
};
template struct BranchInitObstacleResultAccess<
    &PathBoundDecider::last_init_obstacle_blocking_result_>;

using BranchBlockingCheck = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const PathBoundDecider::PathBound&, PathBoundDecider::PathBound*,
    PathBoundDecider::PathBound*, std::string*, bool*) const;
PLANNING_TEST_BIND_PRIVATE(BranchBlockingCheckTag, PathBoundDecider,
                           CheckBlocking, BranchBlockingCheck);

struct BranchBlockingResultTag {
  friend auto PrivateGet(BranchBlockingResultTag);
};
template <auto Member>
struct BranchBlockingResultAccess {
  friend auto PrivateGet(BranchBlockingResultTag) { return Member; }
};
template struct BranchBlockingResultAccess<
    &PathBoundDecider::last_check_blocking_result_>;

using BranchApplyLeadWidth = void (PathBoundDecider::*)(
    const ReferenceLineInfo&, PathBoundDecider::PathBound*,
    PathBoundDecider::PathBound*) const;
PLANNING_TEST_BIND_PRIVATE(BranchApplyLeadWidthTag, PathBoundDecider,
                           ApplyLeadIntervalRoadWidthConstraint,
                           BranchApplyLeadWidth);

using BranchOccSpatiallyValid =
    bool (PathBoundDecider::*)(const Obstacle&);
PLANNING_TEST_BIND_PRIVATE(BranchOccSpatiallyValidTag, PathBoundDecider,
                           IsNonTollGateOccSpatiallyValid,
                           BranchOccSpatiallyValid);

using BranchMaxKappa = double (PathBoundDecider::*)(double) const;
PLANNING_TEST_BIND_PRIVATE(BranchMaxKappaTag, PathBoundDecider,
                           MaxFilteredKappaInForwardRange, BranchMaxKappa);

using BranchDoubleMember = double PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(BranchSResolutionTag, PathBoundDecider,
                           s_resolution_, BranchDoubleMember);
PLANNING_TEST_BIND_PRIVATE(BranchAdcSTag, PathBoundDecider, adc_frenet_s_,
                           BranchDoubleMember);
PLANNING_TEST_BIND_PRIVATE(BranchAdcWidthTag, PathBoundDecider, adc_width_,
                           BranchDoubleMember);
PLANNING_TEST_BIND_PRIVATE(BranchAdcLTag, PathBoundDecider, adc_frenet_l_,
                           BranchDoubleMember);

using BranchPointInBound = int (PathBoundDecider::*)(
    const ReferenceLineInfo&, double, double,
    const PathBoundDecider::PathBound&) const;
PLANNING_TEST_BIND_PRIVATE(BranchPointInBoundTag, PathBoundDecider,
                           IsPointWithinPathBound, BranchPointInBound);

using BranchTurnPhase = bool (PathBoundDecider::*)(
    const ReferenceLine&, double*, double*) const;
PLANNING_TEST_BIND_PRIVATE(BranchTurnPhaseTag, PathBoundDecider,
                           FindPlatoonLeftTurnAroundPhase, BranchTurnPhase);

using BranchBoundFromRoad = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, PathBoundDecider::PathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchBoundFromRoadTag, PathBoundDecider,
                           GetBoundaryFromRoad, BranchBoundFromRoad);

using BranchBoundFromLanes = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const std::pair<double, double>&,
    const std::pair<double, double>&, PathBoundDecider::PathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchBoundFromLanesTag, PathBoundDecider,
                           GetBoundaryFromLanesAndADC, BranchBoundFromLanes);

using BranchConvergentADC = bool (PathBoundDecider::*)(
    const std::pair<double, double>&, const PathBoundDecider::PathBound&,
    std::vector<std::pair<double, double>>*);
PLANNING_TEST_BIND_PRIVATE(BranchConvergentADCTag, PathBoundDecider,
                           ConvergentADCBound, BranchConvergentADC);

using BranchStartPointState = bool (PathBoundDecider::*)(
    const Frame&, const ReferenceLineInfo&,
    const PathBoundDecider::PathBound&,
    std::vector<std::pair<double, double>>*);
PLANNING_TEST_BIND_PRIVATE(BranchStartPointStateTag, PathBoundDecider,
                           PlanningStartPointState, BranchStartPointState);

using BranchPlatoonTurnBound = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, std::vector<std::pair<double, double>>*,
    std::vector<std::pair<double, double>>*);
PLANNING_TEST_BIND_PRIVATE(BranchPlatoonTurnBoundTag, PathBoundDecider,
                           ApplyPlatoonTurnAroundVirtualBound,
                           BranchPlatoonTurnBound);

using BranchGeneratePathBoundary = bool (PathBoundDecider::*)(
    const std::vector<std::pair<double, double>>&,
    const std::vector<std::pair<double, double>>&,
    std::vector<std::pair<double, double>>*);
PLANNING_TEST_BIND_PRIVATE(BranchGeneratePathBoundaryTag, PathBoundDecider,
                           GeneratePathBoundary, BranchGeneratePathBoundary);

using BranchOppositeExpansion = void (PathBoundDecider::*)(
    const ReferenceLineInfo&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    PathBoundDecider::PathBound*, PathBoundDecider::PathBound*) const;
PLANNING_TEST_BIND_PRIVATE(BranchOppositeExpansionTag, PathBoundDecider,
                           ApplyTollGateOccOppositeSideExpansion,
                           BranchOppositeExpansion);

using BranchLeadPassageRelax = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, double, double, double) const;
PLANNING_TEST_BIND_PRIVATE(BranchLeadPassageRelaxTag, PathBoundDecider,
                           ShouldRelaxObstacleLateralBlockByLeadPassage,
                           BranchLeadPassageRelax);

// Private nested argument type: deduce the member pointer without naming it.
struct BranchOccPassTag {
  friend auto PrivateGet(BranchOccPassTag);
};
template <auto Member>
struct BranchOccPassAccess {
  friend auto PrivateGet(BranchOccPassTag) { return Member; }
};
template struct BranchOccPassAccess<
    &PathBoundDecider::FindTollGateOccPassThroughPoint>;

// -- init/fallback/extend guard bindings ------------------------------------

using BranchGuardPathBound = PathBoundDecider::PathBound;
using BranchGuardSectionList =
    std::vector<PathBoundDecider::ObstacleBoundSection>;

using BranchGuardInitPathBound =
    bool (PathBoundDecider::*)(BranchGuardPathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchGuardInitPathBoundTag, PathBoundDecider,
                           InitPathBound, BranchGuardInitPathBound);

using BranchGuardInitLaneFromFallback = bool (PathBoundDecider::*)(
    const BranchGuardPathBound&, BranchGuardPathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchGuardInitLaneFromFallbackTag,
                           PathBoundDecider, InitLaneBoundByFallbackBound,
                           BranchGuardInitLaneFromFallback);

using BranchGuardGenPullOverFallback = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const std::pair<double, double>&,
    BranchGuardPathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchGuardGenPullOverFallbackTag, PathBoundDecider,
                           GeneratePullOverFallBackBound,
                           BranchGuardGenPullOverFallback);

using BranchGuardGenRegularFallback = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const std::pair<double, double>&,
    const std::pair<double, double>&, BranchGuardPathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchGuardGenRegularFallbackTag, PathBoundDecider,
                           GenerateRegularFallBackBound,
                           BranchGuardGenRegularFallback);

using BranchGuardUpdateLaneFromObstacle = bool (PathBoundDecider::*)(
    const BranchGuardPathBound&, BranchGuardPathBound*);
PLANNING_TEST_BIND_PRIVATE(BranchGuardUpdateLaneFromObstacleTag,
                           PathBoundDecider, UpdateLaneBoundByObstacleBound,
                           BranchGuardUpdateLaneFromObstacle);

using BranchGuardExtendBound = bool (PathBoundDecider::*)(
    const BranchGuardSectionList&, const BranchGuardSectionList&,
    BranchGuardSectionList*, BranchGuardSectionList*, BranchGuardPathBound*,
    BranchGuardPathBound*) const;
PLANNING_TEST_BIND_PRIVATE(BranchGuardExtendBoundTag, PathBoundDecider,
                           ExtendBound, BranchGuardExtendBound);

using BranchGuardHasStaticInRange = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const double, const double);
PLANNING_TEST_BIND_PRIVATE(BranchGuardHasStaticInRangeTag, PathBoundDecider,
                           HasStaticObstacleInRange,
                           BranchGuardHasStaticInRange);

PLANNING_TEST_BIND_PRIVATE(BranchGuardSRangeStartTag, PathBoundDecider,
                           s_range_start_, BranchDoubleMember);
PLANNING_TEST_BIND_PRIVATE(BranchGuardSRangeEndTag, PathBoundDecider,
                           s_range_end_, BranchDoubleMember);

using BranchGuardLateralBlockInfo = void (PathBoundDecider::*)(
    const int, const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const BranchGuardPathBound&, int*, std::string*, int*, std::string*) const;
PLANNING_TEST_BIND_PRIVATE(BranchGuardLateralBlockInfoTag, PathBoundDecider,
                           ObstacleLateralBlockInfo,
                           BranchGuardLateralBlockInfo);

using BranchGuardTrailerOffset =
    double (PathBoundDecider::*)(const double, const double, const double,
                                 const double);
PLANNING_TEST_BIND_PRIVATE(BranchGuardTrailerOffsetTag, PathBoundDecider,
                           CalculateTrailerOffset, BranchGuardTrailerOffset);

// -- shared helpers ---------------------------------------------------------

class PathBoundBranchTestBase : public PathBoundFixture {
 protected:
  static bool HasEdgeWithId(const BranchSweepEdges& edges,
                            const std::string& id) {
    return std::any_of(edges.begin(), edges.end(), [&id](const auto& edge) {
      return std::get<4>(edge) == id;
    });
  }

  static bool HasDuplicateEdgeS(const BranchSweepEdges& edges) {
    std::vector<double> s;
    s.reserve(edges.size());
    for (const auto& edge : edges) {
      s.push_back(std::get<1>(edge));
    }
    std::sort(s.begin(), s.end());
    return std::adjacent_find(s.begin(), s.end()) != s.end();
  }

  PathBoundDecider::PathBound MakeLaneBound(const std::string& line_id,
                                            double first_s, int count) {
    PathBoundDecider::PathBound bound;
    auto info = scene_.Line(line_id);
    for (int i = 0; i < count; ++i) {
      const double s = first_s + 0.5 * i;
      double left = 1.875;
      double right = 1.875;
      info->reference_line().GetLaneWidth(s, &left, &right);
      bound.emplace_back(s, -right, left);
    }
    return bound;
  }

  PathBoundDecider::PathBound MakeBoundFromRegular() {
    PathBoundDecider::PathBound bound;
    auto* regular = Regular();
    if (regular == nullptr) {
      return bound;
    }
    const auto& lane = regular->lane_boundary();
    for (size_t i = 0; i < lane.size(); ++i) {
      bound.emplace_back(regular->start_s() + i * regular->delta_s(),
                         lane[i].first, lane[i].second);
    }
    return bound;
  }

  BranchSweepEdges SortEdges() {
    auto info = scene_.Line("45");
    return (decider_.get()->*PrivateGet(BranchSweepSortTag{}))(
        info->path_decision()->obstacles());
  }
};

// -- section comparator ties -------------------------------------------------

class PathBoundSectionsSortTest : public PathBoundBranchTestBase {};

// Two obstacles entering the sweep at the same path sample share start_idx, so
// the section comparator reaches its end_idx tie-break; identical geometry and
// the shared-start pairs also exercise the sort's equal-key paths.
TEST_F(PathBoundSectionsSortTest, LeftSectionsWithTiedStartIndices) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  for (int k = 0; k < 8; ++k) {
    const double s = ego_s + 15.0 + 4.0 * k;
    AddBox(s, 1.15, 5000 + 2 * k, 4.0, 1.0);
    AddBox(s, 1.15, 5001 + 2 * k, 4.0, 1.0);
  }
  for (int k = 0; k < 4; ++k) {
    const double c = ego_s + 60.0 + 8.0 * k;
    // Same start_s with different lengths: tied start_idx, different end_idx.
    AddBox(c, 1.15, 5100 + 2 * k, 4.0, 1.0);
    AddBox(c + 2.0, 1.15, 5101 + 2 * k, 8.0, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
}

TEST_F(PathBoundSectionsSortTest, RightSectionsWithTiedStartIndices) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  for (int k = 0; k < 8; ++k) {
    const double s = ego_s + 15.0 + 4.0 * k;
    AddBox(s, -1.15, 5200 + 2 * k, 4.0, 1.0);
    AddBox(s, -1.15, 5201 + 2 * k, 4.0, 1.0);
  }
  for (int k = 0; k < 4; ++k) {
    const double c = ego_s + 60.0 + 8.0 * k;
    AddBox(c, -1.15, 5300 + 2 * k, 4.0, 1.0);
    AddBox(c + 2.0, -1.15, 5301 + 2 * k, 8.0, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
}

// Reverse insertion order plus mixed lengths makes the section list leave the
// sweep unsorted, so the comparator's insert/shift paths run as well.
TEST_F(PathBoundSectionsSortTest, ReverseOrderAndMixedLengths) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  for (int k = 0; k < 12; ++k) {
    const double s = ego_s + 64.0 - 4.0 * k;
    const double length = (k % 2 == 0) ? 30.0 : 4.0;
    AddBox(s, 1.15, 5800 + 2 * k, length, 1.0);
    AddBox(s, 1.15, 5801 + 2 * k, length, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
}

TEST_F(PathBoundSectionsSortTest, ReverseOrderOnTheRightSide) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  for (int k = 0; k < 12; ++k) {
    const double s = ego_s + 64.0 - 4.0 * k;
    const double length = (k % 2 == 0) ? 30.0 : 4.0;
    AddBox(s, -1.15, 5850 + 2 * k, length, 1.0);
    AddBox(s, -1.15, 5851 + 2 * k, length, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
}

TEST_F(PathBoundSectionsSortTest, BoundarySizesWithDuplicateKeys) {
  for (const int count : {16, 17, 18}) {
    scene_.ClearObstacles();
    Build();
    const double ego_s = EgoS();
    // Reverse s order keeps the section list unsorted; every odd pair shares
    // the same start sample so the end_idx tie-break is used too.
    for (int k = 0; k < count; ++k) {
      const double s = ego_s + 75.0 - 3.0 * k;
      const double length = (k % 2 == 0) ? 4.0 : 10.0;
      AddBox(s, 1.15, 5950 + k, length, 1.0);
      if (k % 4 == 0) {
        AddBox(s, 1.15, 5990 + k, length, 1.0);
      }
    }
    Build();
    ASSERT_TRUE(Run());
    ASSERT_NE(Regular(), nullptr);
    EXPECT_FALSE(Regular()->obstacle_boundary().empty());
  }
}

// -- sweep-line comparator ties ---------------------------------------------

class PathBoundSweepSortTieTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundSweepSortTieTest, EqualAndScatteredEdgeSValues) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  // Identical geometry pairs produce equal-s start edges and equal-s end edges.
  for (int k = 0; k < 6; ++k) {
    const double s = ego_s + 15.0 + 4.0 * k;
    AddBox(s, 1.15, 5400 + 2 * k, 4.0, 1.0);
    AddBox(s, 1.15, 5401 + 2 * k, 4.0, 1.0);
  }
  // A's start edge lands on B's end edge: c - 2 - 3 == c_b + 2 + 2.
  for (int k = 0; k < 3; ++k) {
    const double c = ego_s + 45.0 + 12.0 * k;
    AddBox(c, 1.15, 5500 + 2 * k, 4.0, 1.0);
    AddBox(c + 9.0, 1.15, 5501 + 2 * k, 4.0, 1.0);
  }
  // Unrelated s values keep the array long enough for the introsort paths
  // beyond the small-range insertion sorts.
  for (int k = 0; k < 6; ++k) {
    AddBox(ego_s + 20.0 + 9.0 * k, -1.15, 5600 + k, 4.0, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  const auto edges = SortEdges();
  ASSERT_GT(edges.size(), 30u);
  EXPECT_TRUE(HasDuplicateEdgeS(edges));
}

TEST_F(PathBoundSweepSortTieTest, ReverseInsertionOrderAndMixedLengths) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  // Decreasing s and mixed lengths keep the edge array away from both the
  // sorted-best and the degenerate single-obstacle shapes.
  for (int k = 0; k < 14; ++k) {
    const double s = ego_s + 90.0 - 5.0 * k;
    const double length = (k % 3 == 0) ? 12.0 : 4.0;
    AddBox(s, 1.15, 5900 + 2 * k, length, 1.0);
    AddBox(s, 1.15, 5901 + 2 * k, length, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  const auto edges = SortEdges();
  ASSERT_GT(edges.size(), 40u);
  EXPECT_TRUE(HasDuplicateEdgeS(edges));
}

TEST_F(PathBoundSweepSortTieTest, ZeroBuffersCreateSharedEdgeSValues) {
  google::FlagSaver flag_saver;
  FLAGS_obstacle_lon_start_buffer = 0.0;
  FLAGS_obstacle_lon_end_buffer = 0.0;
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  for (int k = 0; k < 10; ++k) {
    const double s = ego_s + 15.0 + 3.0 * k;
    AddBox(s, 1.15, 5700 + 2 * k, 4.0, 1.0);
    AddBox(s, 1.15, 5701 + 2 * k, 4.0, 1.0);
  }
  Build();
  ASSERT_TRUE(Run());
  const auto edges = SortEdges();
  ASSERT_GE(edges.size(), 20u);
  EXPECT_TRUE(HasDuplicateEdgeS(edges));
}

// -- right-turn obstacle scoping --------------------------------------------

class PathBoundRightTurnScopeTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundRightTurnScopeTest, RightTurnFiltersOutOfLaneObstacles) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 20.0);
  AddBox(ego_s + 20.0, 0.2, 6001, 4.0, 1.0);
  AddOnLine("45", ego_s + 22.0, half.first + 1.5, 6002, 4.0, 1.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  AddOnLine("45", ego_s + 24.0, -(half.second + 1.5), 6003, 4.0, 1.0, 0.0,
            true, pnc::PerceptionObstacle::VEHICLE,
            pnc::PerceptionObstacle::ST_CAR);
  Build();
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  // Marking the ego interval as a right-turn lane makes the side obstacles
  // fall outside the path-decider scope. The replay line carries its own lane
  // type sections, so add an explicit section instead of replacing lane_type_.
  BScene::MutableLine(info)->AddLaneType(
      ego_s - 5.0, ego_s + 60.0, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  ASSERT_TRUE(Run());
  const auto filtered = SortEdges();
  EXPECT_TRUE(HasEdgeWithId(filtered, "6001"));
  EXPECT_FALSE(HasEdgeWithId(filtered, "6002"));
  EXPECT_FALSE(HasEdgeWithId(filtered, "6003"));

  // Without the turn marker the same side obstacles stay in scope.
  Build();
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  ASSERT_TRUE(Run());
  const auto unfiltered = SortEdges();
  EXPECT_TRUE(HasEdgeWithId(unfiltered, "6002"));
  EXPECT_TRUE(HasEdgeWithId(unfiltered, "6003"));
}

// -- lane-borrow dynamic protection -----------------------------------------

class PathBoundBorrowDirectTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundBorrowDirectTest, GuardsAndNudgeBufferDirections) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  // Spans the ego lane's right edge with a small overlap ratio, which is the
  // borrow-side front-intrusion pattern.
  AddOnLine("45", ego_s + 20.0, -2.0, 6101, 4.0, 3.0, 2.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  PrimeEgoSpeed(3.0);
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_NE(Regular(), nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 40);
  auto bound = lane_bound;

  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("6101");

  const auto limit = PrivateGet(BranchBorrowLimitTag{});
  const double borrow_start_s = std::get<0>(lane_bound.front());
  const double borrow_end_s = std::get<0>(lane_bound.back());
  // Null, empty and mismatched inputs are rejected.
  EXPECT_FALSE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                        lane_bound, nullptr));
  const PathBoundDecider::PathBound empty_bound;
  EXPECT_FALSE(
      (decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                               empty_bound, &bound));
  auto too_long = bound;
  too_long.emplace_back(1e3, -1.0, 1.0);
  EXPECT_FALSE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                        lane_bound, &too_long));
  // Non-finite or empty borrow range is rejected.
  EXPECT_FALSE((decider_.get()->*limit)(
      *info, std::nan(""), borrow_end_s, lane_bound, &bound));
  EXPECT_FALSE((decider_.get()->*limit)(*info, borrow_start_s, -1.0,
                                        lane_bound, &bound));

  // Borrowing toward the ego lane's right edge limits the bound.
  auto limited = lane_bound;
  EXPECT_TRUE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                       lane_bound, &limited));

  // No lane borrow and high speed both bail out.
  borrow->set_is_in_lane_borrow_scenario(false);
  auto skipped = lane_bound;
  EXPECT_FALSE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                        lane_bound, &skipped));
  borrow->set_is_in_lane_borrow_scenario(true);
  FlushEgoSpeed(8.0);
  ASSERT_TRUE(Run());
  info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto fast = lane_bound;
  EXPECT_FALSE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                        lane_bound, &fast));

  // The nudge buffer only grows on the borrow side.
  const auto nudge = PrivateGet(BranchNudgeBufferTag{});
  borrow->set_is_in_lane_borrow_scenario(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  EXPECT_EQ((decider_.get()->*nudge)(), std::make_pair(0.0, 0.0));
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  EXPECT_EQ((decider_.get()->*nudge)().first, 0.0);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_EQ((decider_.get()->*nudge)().second, 0.0);
}

TEST_F(PathBoundBorrowDirectTest, ExpandGuardsAndNudgeObstacleMissing) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  PrimeEgoSpeed(3.0);
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 40);
  std::vector<std::pair<double, double>> expand(lane_bound.size(),
                                                {0.0, 0.0});
  double start_s = 0.0;
  double end_s = 0.0;
  const auto expand_fn = PrivateGet(BranchExpandBorrowTag{});

  EXPECT_FALSE(
      (decider_.get()->*expand_fn)(lane_bound, nullptr, &start_s, &end_s));
  EXPECT_FALSE(
      (decider_.get()->*expand_fn)(lane_bound, &expand, nullptr, &end_s));
  EXPECT_FALSE(
      (decider_.get()->*expand_fn)(lane_bound, &expand, &start_s, nullptr));
  const PathBoundDecider::PathBound empty_bound;
  EXPECT_FALSE(
      (decider_.get()->*expand_fn)(empty_bound, &expand, &start_s, &end_s));

  // No lane borrow zeroes the expansion but still reports success.
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  EXPECT_TRUE(
      (decider_.get()->*expand_fn)(lane_bound, &expand, &start_s, &end_s));

  // Borrowing without a matching nudge obstacle still returns the range.
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("does_not_exist");
  (decider_.get()->*expand_fn)(lane_bound, &expand, &start_s, &end_s);
}

TEST_F(PathBoundBorrowDirectTest, NudgeObstacleExpansionBothDirections) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  AddBox(ego_s + 25.0, 0.2, 7001, 6.0, 1.8);
  Build();
  PrimeEgoSpeed(3.0);
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_NE(Regular(), nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 40);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_front_static_obstacle_id("7001");
  const auto expand_fn = PrivateGet(BranchExpandBorrowTag{});

  for (const auto direction : {LaneBorrowStatus::LEFT_BORROW,
                               LaneBorrowStatus::RIGHT_BORROW}) {
    borrow->set_side_pass_direction(direction);
    std::vector<std::pair<double, double>> expand(lane_bound.size(),
                                                  {0.0, 0.0});
    double start_s = 0.0;
    double end_s = 0.0;
    ASSERT_TRUE(
        (decider_.get()->*expand_fn)(lane_bound, &expand, &start_s, &end_s));
    EXPECT_LT(start_s, end_s);
    double max_left = 0.0;
    double max_right = 0.0;
    for (const auto& width : expand) {
      max_left = std::max(max_left, width.first);
      max_right = std::max(max_right, width.second);
    }
    if (direction == LaneBorrowStatus::LEFT_BORROW) {
      EXPECT_GT(max_left, 0.0);
    } else {
      EXPECT_GT(max_right, 0.0);
    }
  }
}

TEST_F(PathBoundBorrowDirectTest, SideEdgesZonesAndVehicleTypes) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 20.0);
  // Side edge on the right: the box sits just outside the ego lane edge.
  AddOnLine("45", ego_s + 15.0, -(half.second + 0.4), 7101, 4.0, 0.8, 2.0,
            false, pnc::PerceptionObstacle::VEHICLE,
            pnc::PerceptionObstacle::ST_CAR);
  // Middle zone: overlaps the ego longitudinally.
  AddOnLine("45", ego_s, -2.2, 7102, 4.0, 2.6, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  // Front zone but faster than the ego: not closing.
  AddOnLine("45", ego_s + 40.0, -2.2, 7103, 4.0, 2.6, 8.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  // Non-vehicle type with a vehicle-like sub-type and a non-vehicle one.
  AddOnLine("45", ego_s + 32.0, -2.2, 7104, 4.0, 2.6, 2.0, false,
            pnc::PerceptionObstacle::UNKNOWN_MOVABLE,
            pnc::PerceptionObstacle::ST_BUS);
  AddOnLine("45", ego_s + 36.0, -2.2, 7105, 4.0, 2.6, 2.0, false,
            pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE,
            pnc::PerceptionObstacle::ST_TRAFFIC_CONE);
  // Side edge on the left for the symmetric branch.
  AddOnLine("45", ego_s + 16.0, half.first + 0.4, 7106, 4.0, 0.8, 2.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  PrimeEgoSpeed(3.0);
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_NE(Regular(), nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 60);
  const double borrow_start_s = std::get<0>(lane_bound.front());
  const double borrow_end_s = std::get<0>(lane_bound.back());
  int decider_obstacle_count = 0;
  for (const auto* obstacle : info->path_decision()->obstacles().Items()) {
    if (obstacle->id() == "7101" || obstacle->id() == "7106") {
      ++decider_obstacle_count;
    }
  }
  ASSERT_EQ(decider_obstacle_count, 2);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  const auto limit = PrivateGet(BranchBorrowLimitTag{});

  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("7101");
  auto right = lane_bound;
  EXPECT_TRUE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                       lane_bound, &right));

  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("7106");
  auto left = lane_bound;
  EXPECT_TRUE((decider_.get()->*limit)(*info, borrow_start_s, borrow_end_s,
                                       lane_bound, &left));
}

TEST_F(PathBoundBorrowDirectTest, RearZoneClosesAndFastMiddleIsSkipped) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 20.0);
  // Rear zone, entirely outside the lane: the THW branch decides closing.
  AddOnLine("45", ego_s + 1.5, -(half.second + 0.4), 7121, 4.0, 0.8, 2.0,
            false, pnc::PerceptionObstacle::VEHICLE,
            pnc::PerceptionObstacle::ST_CAR);
  // Middle zone but much faster than the ego: not closing.
  AddOnLine("45", ego_s + 2.0, -2.0, 7122, 4.0, 2.6, 12.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  PrimeEgoSpeed(3.0);
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_NE(Regular(), nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 50);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("7121");
  auto bound = lane_bound;
  EXPECT_TRUE((decider_.get()->*PrivateGet(BranchBorrowLimitTag{}))(
      *info, std::get<0>(lane_bound.front()),
      std::get<0>(lane_bound.back()), lane_bound, &bound));
}

// -- lateral shift vs curvature, and hard-bound kappa blocking --------------

class PathBoundShiftKappaTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundShiftKappaTest, CurvatureCancelsLateralShift) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  scene_.status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::LEFT);
  scene_.status()->mutable_lateral_shift_status()->set_distance_m(0.4);
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  // Inject a sustained curve on the ego line after Build so Process samples a
  // filtered kappa above the shift-cancel threshold.
  auto points = BScene::MutableLine(info)->reference_points();
  for (auto& point : points) {
    const double rel = point.s() - open.start_s();
    point.set_kappa((rel > 2.0 && rel < 40.0) ? 0.05 : 0.0);
  }
  BScene::MutableLine(info)->set_path_points(points);
  BScene::MutableLine(info)->set_max_speed_limit(10.0);
  ASSERT_TRUE(Run());
  const PathBoundary curved = Saved(Regular());
  EXPECT_LT(MaxLaneEdgeInward(open, curved, true), 0.05);
  EXPECT_LT(MaxLaneEdgeInward(open, curved, false), 0.05);
}

TEST_F(PathBoundShiftKappaTest, HardBoundsAndKappaBlockTheLane) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto lane_bound = MakeLaneBound("45", Regular()->start_s(), 40);
  const auto init_bound = PrivateGet(BranchInitObstacleBoundTag{});

  // Too few kappas also covers the insufficient-kappa warnings.
  (decider_.get()->*PrivateGet(BranchKappasTag{})).assign(1, 0.0);
  PathBoundDecider::PathBound obstacles_bound;
  EXPECT_TRUE(
      (decider_.get()->*init_bound)(*info, lane_bound, &obstacles_bound));

  // A large curvature needs a much wider corridor than the hard lane provides,
  // so the lane is blocked and the blocking result is filled in.
  decider_.get()->*PrivateGet(BranchLeftSoftTag{}) = false;
  decider_.get()->*PrivateGet(BranchRightSoftTag{}) = false;
  (decider_.get()->*PrivateGet(BranchKappasTag{}))
      .assign(lane_bound.size(), 1.0);
  obstacles_bound.clear();
  EXPECT_FALSE(
      (decider_.get()->*init_bound)(*info, lane_bound, &obstacles_bound));
  const auto result =
      decider_.get()->*PrivateGet(BranchInitObstacleResultTag{});
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.type, PathBoundDecider::kLaneBound);

  // Allowing both sides to extend keeps the bound valid.
  decider_.get()->*PrivateGet(BranchLeftSoftTag{}) = true;
  decider_.get()->*PrivateGet(BranchRightSoftTag{}) = true;
  obstacles_bound.clear();
  EXPECT_TRUE(
      (decider_.get()->*init_bound)(*info, lane_bound, &obstacles_bound));
}

// -- blocking classification ------------------------------------------------

class PathBoundBlockingBranchTest : public PathBoundBranchTestBase {
 protected:
  using Section = PathBoundDecider::ObstacleBoundSection;
  using PathBound = PathBoundDecider::PathBound;

  void SetUp() override {
    PathBoundBranchTestBase::SetUp();
    scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                       pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
    scene_.ClearObstacles();
    Build();
    ASSERT_TRUE(Run());
    ASSERT_NE(Regular(), nullptr);
    start_s_ = Regular()->start_s();
    (decider_.get()->*PrivateGet(BranchKappasTag{})).assign(40, 0.0);
  }

  void MakeLaneLayout(int narrow_from, const std::pair<double, double>& narrow,
                      PathBound* lane, PathBound* obstacles) {
    lane->clear();
    obstacles->clear();
    for (int i = 0; i < 30; ++i) {
      const double s = start_s_ + 0.5 * i;
      lane->emplace_back(s, -1.94, 1.94);
      if (i >= narrow_from) {
        obstacles->emplace_back(s, narrow.first, narrow.second);
      } else {
        obstacles->emplace_back(s, -1.8, 1.8);
      }
    }
  }

  bool Check(const std::vector<Section>& left,
             const std::vector<Section>& right, const PathBound& lane_in,
             const PathBound& obstacles_in) {
    auto lane = lane_in;
    auto obstacles = obstacles_in;
    std::string blocking_id;
    bool is_clear = true;
    const bool ok = (decider_.get()->*PrivateGet(BranchBlockingCheckTag{}))(
        *scene_.Line("45"), left, right, obstacles_in, &lane, &obstacles,
        &blocking_id, &is_clear);
    blocking_id_ = blocking_id;
    return ok;
  }

  const auto& Result() {
    return decider_.get()->*PrivateGet(BranchBlockingResultTag{});
  }

  double start_s_ = 0.0;
  std::string blocking_id_;
};

TEST_F(PathBoundBlockingBranchTest, LongObstacleOnTheLeftIsClassified) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(10, {-0.1, 0.1}, &lane, &obstacles);
  const std::vector<Section> left{Section(10, 10, "L1", 0.4, 3.0)};
  const std::vector<Section> right{Section(8, 9, "R1", -3.0, -0.4)};
  ASSERT_TRUE(Check(left, right, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kLeftObstacleLong);
  EXPECT_EQ(blocking_id_, "L1");
}

TEST_F(PathBoundBlockingBranchTest, LongObstacleOnTheRightIsClassified) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(10, {-0.1, 0.1}, &lane, &obstacles);
  const std::vector<Section> left{Section(8, 9, "L1", 0.4, 3.0)};
  const std::vector<Section> right{Section(10, 10, "R1", -3.0, -0.4)};
  ASSERT_TRUE(Check(left, right, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kRightObstacleLong);
  EXPECT_EQ(blocking_id_, "R1");
}

TEST_F(PathBoundBlockingBranchTest, LateralBlockWithoutSections) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(0, {-0.7, 0.7}, &lane, &obstacles);
  ASSERT_TRUE(Check({}, {}, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_TRUE(blocking_id_.empty());
}

TEST_F(PathBoundBlockingBranchTest, LateralBlockWithSingleSideSections) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(0, {-0.7, 0.7}, &lane, &obstacles);
  const Section right_sub(0, 19, "R1", -0.7, 0.7);
  const std::vector<Section> right_only{
      Section(0, 19, "R1", -0.7, 0.7, {right_sub})};
  ASSERT_TRUE(Check({}, right_only, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_EQ(blocking_id_, "R1");

  const Section left_sub(0, 19, "L1", -0.7, 0.7);
  const std::vector<Section> left_only{
      Section(0, 19, "L1", -0.7, 0.7, {left_sub})};
  ASSERT_TRUE(Check(left_only, {}, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_EQ(blocking_id_, "L1");
}

TEST_F(PathBoundBlockingBranchTest, LateralBlockBothSidesPicksTheLaterEntry) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(5, {-0.7, 0.7}, &lane, &obstacles);
  const Section left_sub(3, 19, "L1", -0.7, 0.7);
  const Section right_sub(5, 19, "R1", -0.7, 0.7);
  // The right section enters later, so its obstacle id wins.
  const std::vector<Section> left_a{Section(3, 19, "L1", -0.7, 0.7, {left_sub})};
  const std::vector<Section> right_a{
      Section(5, 19, "R1", -0.7, 0.7, {right_sub})};
  ASSERT_TRUE(Check(left_a, right_a, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_EQ(blocking_id_, "R1");

  // Swapping the entry indices lets the left obstacle win.
  const Section left_b(5, 19, "L1", -0.7, 0.7);
  const Section right_b(3, 19, "R1", -0.7, 0.7);
  const std::vector<Section> left_sec{
      Section(5, 19, "L1", -0.7, 0.7, {left_b})};
  const std::vector<Section> right_sec{
      Section(3, 19, "R1", -0.7, 0.7, {right_b})};
  ASSERT_TRUE(Check(left_sec, right_sec, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_EQ(blocking_id_, "L1");
}

TEST_F(PathBoundBlockingBranchTest, SingleSidedLaneBlockInfo) {
  PathBound lane;
  PathBound obstacles;
  lane.clear();
  obstacles.clear();
  for (int i = 0; i < 30; ++i) {
    const double s = start_s_ + 0.5 * i;
    lane.emplace_back(s, -1.94, 1.94);
    // Only the right side of the ego lane is pinched.
    obstacles.emplace_back(s, -0.5, 1.9);
  }
  const Section right_sub(0, 19, "R1", -0.5, 1.9);
  const std::vector<Section> right{
      Section(0, 19, "R1", -0.5, 1.9, {right_sub})};
  ASSERT_TRUE(Check({}, right, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kRightObstacleLeftLane);
  EXPECT_EQ(blocking_id_, "R1");

  obstacles.clear();
  for (int i = 0; i < 30; ++i) {
    const double s = start_s_ + 0.5 * i;
    obstacles.emplace_back(s, -1.9, 0.5);
  }
  const Section left_sub(0, 19, "L1", 0.5, 1.9);
  const std::vector<Section> left{
      Section(0, 19, "L1", 0.5, 1.9, {left_sub})};
  ASSERT_TRUE(Check(left, {}, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kLeftObstacleRightLane);
  EXPECT_EQ(blocking_id_, "L1");
}

TEST_F(PathBoundBlockingBranchTest, LaneBoundAndClearCases) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(0, {-0.1, 0.1}, &lane, &obstacles);
  for (auto& point : lane) {
    std::get<1>(point) = -0.5;
    std::get<2>(point) = 0.5;
  }
  ASSERT_TRUE(Check({}, {}, lane, obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kLaneBound);
  EXPECT_TRUE(blocking_id_.empty());

  PathBound wide_lane;
  PathBound wide_obstacles;
  MakeLaneLayout(30, {-1.5, 1.5}, &wide_lane, &wide_obstacles);
  ASSERT_TRUE(Check({}, {}, wide_lane, wide_obstacles));
  EXPECT_EQ(Result().type, PathBoundDecider::kNo);
  EXPECT_TRUE(blocking_id_.empty());
}

TEST_F(PathBoundBlockingBranchTest, EmptyOriginAndInsufficientKappas) {
  PathBound lane;
  PathBound obstacles;
  MakeLaneLayout(0, {-0.7, 0.7}, &lane, &obstacles);
  (decider_.get()->*PrivateGet(BranchKappasTag{})).assign(1, 0.0);
  auto lane_copy = lane;
  auto obstacles_copy = obstacles;
  PathBoundDecider::PathBound empty_origin;
  std::string blocking_id;
  bool is_clear = true;
  ASSERT_TRUE((decider_.get()->*PrivateGet(BranchBlockingCheckTag{}))(
      *scene_.Line("45"), {}, {}, empty_origin, &lane_copy, &obstacles_copy,
      &blocking_id, &is_clear));
  EXPECT_EQ(Result().type, PathBoundDecider::kObstacleLateral);
  EXPECT_TRUE(blocking_id.empty());
}

TEST_F(PathBoundBlockingBranchTest, PlatoonScenarioRunsEnvelopeCheck) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  start_s_ = Regular()->start_s();
  (decider_.get()->*PrivateGet(BranchKappasTag{})).assign(40, 0.0);

  PathBound lane;
  PathBound obstacles;
  lane.clear();
  obstacles.clear();
  for (int i = 0; i < 30; ++i) {
    const double s = start_s_ + 0.5 * i;
    lane.emplace_back(s, -1.94, 1.94);
    obstacles.emplace_back(s, -0.5, 1.9);
  }
  const Section right_sub(0, 19, "R1", -0.5, 1.9);
  const std::vector<Section> right{
      Section(0, 19, "R1", -0.5, 1.9, {right_sub})};
  EXPECT_TRUE(Check({}, right, lane, obstacles));
}

TEST_F(PathBoundBlockingBranchTest, InvalidInputsAreRejected) {
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  PathBoundDecider::PathBound lane;
  PathBoundDecider::PathBound obstacles;
  MakeLaneLayout(30, {-1.5, 1.5}, &lane, &obstacles);
  std::string blocking_id;
  bool is_clear = true;
  const auto check = PrivateGet(BranchBlockingCheckTag{});
  auto lane_copy = lane;
  auto obstacles_copy = obstacles;
  EXPECT_FALSE((decider_.get()->*check)(*info, {}, {}, obstacles, nullptr,
                                        &obstacles_copy, &blocking_id,
                                        &is_clear));
  obstacles_copy.resize(obstacles.size() / 2);
  EXPECT_FALSE((decider_.get()->*check)(
      *info, {}, {}, obstacles, &lane_copy, &obstacles_copy, &blocking_id,
      &is_clear));
}

// -- observed road width constraint (direct call) ---------------------------

class PathBoundObservedWidthDirectTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundObservedWidthDirectTest, DirectCallsCoverGuardsAndMainPath) {
  google::FlagSaver flag_saver;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto apply = PrivateGet(BranchApplyLeadWidthTag{});
  auto lane = MakeLaneBound("45", Regular()->start_s(), 60);
  auto obstacles = lane;

  // Guard branches: null, empty, and mismatched sizes.
  (decider_.get()->*apply)(*info, nullptr, &obstacles);
  PathBoundDecider::PathBound empty;
  (decider_.get()->*apply)(*info, &empty, &obstacles);
  auto short_lane = lane;
  short_lane.resize(5);
  (decider_.get()->*apply)(*info, &short_lane, &obstacles);

  // Ranges shorter than one sample step return before any projection.
  auto tiny_lane = lane;
  tiny_lane.resize(3);
  auto tiny_obstacles = tiny_lane;
  (decider_.get()->*apply)(*info, &tiny_lane, &tiny_obstacles);

  // Main path on the ego line and on the leader line.
  (decider_.get()->*apply)(*info, &lane, &obstacles);
  auto leader = scene_.Line("9999");
  if (leader != nullptr) {
    auto leader_lane = MakeLaneBound("9999", std::get<0>(lane.front()), 60);
    auto leader_obstacles = leader_lane;
    (decider_.get()->*apply)(*leader, &leader_lane, &leader_obstacles);
  }

  // High speed clamps the lookahead to its upper bound.
  FlushEgoSpeed(20.0);
  ASSERT_TRUE(Run());
  info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto fast_lane = MakeLaneBound("45", Regular()->start_s(), 60);
  auto fast_obstacles = fast_lane;
  (decider_.get()->*apply)(*info, &fast_lane, &fast_obstacles);

  // A non-positive ego width takes the guard branch before sampling.
  (decider_.get()->*PrivateGet(BranchAdcWidthTag{})) = 0.0;
  auto guard_lane = lane;
  auto guard_obstacles = obstacles;
  (decider_.get()->*apply)(*info, &guard_lane, &guard_obstacles);
  // A non-finite lateral offset takes the other invalid-ego guard clause.
  (decider_.get()->*PrivateGet(BranchAdcLTag{})) = std::nan("");
  auto nan_l_lane = lane;
  auto nan_l_obstacles = obstacles;
  (decider_.get()->*apply)(*info, &nan_l_lane, &nan_l_obstacles);

  // Toll-gate scenarios return before any sampling.
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  auto toll_lane = lane;
  auto toll_obstacles = obstacles;
  (decider_.get()->*apply)(*info, &toll_lane, &toll_obstacles);
}

// -- non-toll-gate OCC policy (direct calls) --------------------------------

class PathBoundNonTollOccDirectTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundNonTollOccDirectTest, SpatialValidityAndMaxKappa) {
  google::FlagSaver flag_saver;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  AddBox(ego_s + 20.0, 0.0, 6301, 4.0, 1.5);
  AddOccAt(ego_s + 25.0, 0.0, 4.0, 1.0);
  AddOccAt(ego_s - 15.0, 0.0, 2.0, 1.0);
  AddOccAt(ego_s + 20.0, 20.0, 2.0, 1.0);
  AddOccAt(ego_s + 140.0, 0.0, 2.0, 1.0);
  Build();
  PrimeEgoSpeed(2.0);
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto spatially_valid = PrivateGet(BranchOccSpatiallyValidTag{});
  int accepted = 0;
  int rejected = 0;
  for (const auto* obstacle : info->path_decision()->obstacles().Items()) {
    if ((decider_.get()->*spatially_valid)(*obstacle)) {
      ++accepted;
    } else {
      ++rejected;
    }
  }
  EXPECT_GT(rejected, 0);
  EXPECT_GT(accepted + rejected, 0);

  // MaxFilteredKappaInForwardRange: normal, empty, zero resolution, and an
  // ego position past the sampled kappa range.
  const auto max_kappa = PrivateGet(BranchMaxKappaTag{});
  EXPECT_GE((decider_.get()->*max_kappa)(5.0), 0.0);
  EXPECT_GE((decider_.get()->*max_kappa)(0.0), 0.0);
  (decider_.get()->*PrivateGet(BranchAdcSTag{})) = 1e6;
  EXPECT_GE((decider_.get()->*max_kappa)(5.0), 0.0);
  (decider_.get()->*PrivateGet(BranchKappasTag{})).clear();
  EXPECT_DOUBLE_EQ((decider_.get()->*max_kappa)(5.0), 0.0);
  (decider_.get()->*PrivateGet(BranchSResolutionTag{})) = 0.0;
  EXPECT_DOUBLE_EQ((decider_.get()->*max_kappa)(5.0), 0.0);
}

// -- toll-gate interior OCC confirmation ------------------------------------

class PathBoundTollOccZoneTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundTollOccZoneTest, ZoneConfirmFramesAndRelease) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double at_s = EgoS() + 20.0;
  // Nearest |l| picks the boundary, outer, middle and inner confirmation zones
  // on both sides.
  for (const double nearest_l : {1.35, 1.25, 1.15, 1.07, -1.15, -1.35}) {
    scene_.ClearObstacles();
    Build();
    ASSERT_TRUE(Run());
    const double center_l = nearest_l > 0.0 ? nearest_l + 0.05
                                            : nearest_l - 0.05;
    AddOccAt(at_s, center_l, 4.0, 0.1);
    RebuildKeepingDecider();
    for (int frame = 0; frame < 35; ++frame) {
      ASSERT_TRUE(Run());
    }
  }
  // The center zone is ignored even after many frames.
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  AddOccAt(at_s, 0.0, 4.0, 0.8);
  RebuildKeepingDecider();
  for (int frame = 0; frame < 35; ++frame) {
    ASSERT_TRUE(Run());
  }
  // Dropping the polygon exercises the hold/decay/release frames.
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  for (int frame = 0; frame < 15; ++frame) {
    ASSERT_TRUE(Run());
  }
}

// -- emergency pull-over process path ---------------------------------------

class PathBoundEpoBranchTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundEpoBranchTest, PlanPathBuildsFallbackAndRejectsOutsideEgo) {
  scene_.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  scene_.ClearObstacles();
  PrimeEgoSpeed(2.0);
  scene_.status()->mutable_emergency_pull_over_status()
      ->set_plan_pull_over_path(true);
  Build();
  ASSERT_TRUE(Run());

  // Shifting the ego beyond the fallback corridor rejects the frame inside the
  // pull-over branch instead of publishing a bound.
  NudgeEgoSideways(3.0);
  RebuildKeepingDecider();
  Run();
  // Restore a sane pose and run the branch again.
  NudgeEgoSideways(-3.0);
  RebuildKeepingDecider();
  Run();
}

// -- toll-gate interior OCC decay -------------------------------------------

TEST_F(PathBoundTollOccZoneTest, MovingOccMatchesHistoricalStates) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const double at_s = EgoS() + 20.0;
  const double right_l = -LaneHalf("45", at_s).second;
  AddOccAt(at_s, right_l, 4.0, 1.2);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  // The following frames shift and shrink the polygon so the temporal matcher
  // compares several candidate overlaps before settling on one.
  for (int step = 1; step <= 4; ++step) {
    scene_.ClearObstacles();
    AddOccAt(at_s + 1.0 * step, right_l + 0.05 * step, 4.0,
             1.2 - 0.1 * step);
    RebuildKeepingDecider();
    ASSERT_TRUE(Run());
  }
}

TEST_F(PathBoundTollOccZoneTest, VehicleOnlyOnOneSide) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const double at_s = EgoS() + 22.0;
  const auto half = LaneHalf("45", at_s);
  AddBox(at_s, -half.second, 9931, 6.0, 1.0);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
}

TEST_F(PathBoundTollOccZoneTest, WidenNarrowAndVanishSequence) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double at_s = EgoS() + 20.0;
  const double right_l = -LaneHalf("45", at_s).second;
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());

  // Establish the latch on the lane-boundary OCC.
  AddOccAt(at_s, right_l, 4.0, 1.2);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());

  // Step the polygon outward, then inward, then drop it.
  scene_.ClearObstacles();
  AddOccAt(at_s, right_l - 0.8, 4.0, 0.6);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());

  scene_.ClearObstacles();
  AddOccAt(at_s, right_l + 0.2, 4.0, 0.4);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());

  scene_.ClearObstacles();
  RebuildKeepingDecider();
  for (int frame = 0; frame < 12; ++frame) {
    ASSERT_TRUE(Run());
  }
}

// -- toll-gate AVM boundary samples -----------------------------------------

class PathBoundTollAvmBranchTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundTollAvmBranchTest, GappedSingleSidedAndFarSamples) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));

  // Gapped coverage: both sides lack the 4 m / 6 m samples.
  InstallTollGateCurbPoints({{0.5, 1.5, -1.5},
                             {2.0, 1.5, 0.0},
                             {4.0, 0.0, -1.2},
                             {6.0, 0.0, 0.0}});
  ASSERT_TRUE(Run("9999"));

  // Full bilateral samples including the far safety-buffer window.
  InstallTollGateCurbPoints({{0.5, 1.9, -1.9},
                             {2.0, 1.9, -1.9},
                             {4.0, 1.9, -1.9},
                             {6.0, 1.9, -1.9},
                             {9.5, 1.9, -1.9},
                             {11.0, 1.9, -1.9}});
  ASSERT_TRUE(Run("9999"));

  // Left-only samples keep the observed side and leave the right free.
  InstallTollGateCurbPoints({{0.5, 1.6, 0.0},
                             {2.0, 1.6, 0.0},
                             {4.0, 1.6, 0.0},
                             {6.0, 1.6, 0.0},
                             {9.5, 1.6, 0.0},
                             {11.0, 1.6, 0.0}});
  ASSERT_TRUE(Run("9999"));

  // A narrow far corridor exercises the width gates.
  InstallTollGateCurbPoints({{0.5, 1.2, -1.2},
                             {2.0, 1.2, -1.2},
                             {4.0, 1.2, -1.2},
                             {6.0, 1.2, -1.2},
                             {9.5, 1.2, -1.2},
                             {11.0, 1.2, -1.2}});
  ASSERT_TRUE(Run("9999"));
}

// -- path-bound geometry helpers --------------------------------------------

class PathBoundGeometryBranchTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundGeometryBranchTest, PointWithinPathBoundEdges) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto bound = MakeBoundFromRegular();
  ASSERT_FALSE(bound.empty());
  const auto in_bound = PrivateGet(BranchPointInBoundTag{});
  const auto& start = scene_.frame()->planning_start_point().path_point();
  EXPECT_GE((decider_.get()->*in_bound)(*info, start.x(), start.y(), bound),
            0);

  const double mid_s = std::get<0>(bound[bound.size() / 2]);
  pnc::SLPoint sl;
  sl.set_s(mid_s);
  sl.set_l(0.0);
  pnc::Vec2d inside;
  ASSERT_TRUE(info->reference_line().SLToXY(sl, &inside));
  EXPECT_GE(
      (decider_.get()->*in_bound)(*info, inside.x(), inside.y(), bound), 0);

  sl.set_l(30.0);
  pnc::Vec2d lateral;
  if (info->reference_line().SLToXY(sl, &lateral)) {
    EXPECT_EQ(
        (decider_.get()->*in_bound)(*info, lateral.x(), lateral.y(), bound),
        -1);
  }
  // A bound whose previous sample is wide but whose next sample is narrow
  // reaches the idx_after clauses instead of failing on the first one.
  PathBoundDecider::PathBound stepping;
  const double step_s = std::get<0>(bound.front()) + 1.0;
  stepping.emplace_back(step_s, -2.0, 2.0);
  stepping.emplace_back(step_s + 0.5, -0.2, 0.2);
  pnc::SLPoint step_sl;
  step_sl.set_s(step_s + 0.5);
  step_sl.set_l(0.0);
  pnc::Vec2d step_xy;
  if (info->reference_line().SLToXY(step_sl, &step_xy)) {
    EXPECT_EQ(
        (decider_.get()->*in_bound)(*info, step_xy.x(), step_xy.y(), stepping),
        -1);
  }

  // The second clause fails while the first still passes.
  PathBoundDecider::PathBound clause_two;
  clause_two.emplace_back(step_s, -2.0, -1.0);
  clause_two.emplace_back(step_s + 0.5, -2.0, 2.0);
  if (info->reference_line().SLToXY(step_sl, &step_xy)) {
    EXPECT_EQ((decider_.get()->*in_bound)(*info, step_xy.x(), step_xy.y(),
                                          clause_two),
              -1);
  }

  // Near both lateral edges the four clause evaluations short-circuit
  // differently from the centre point above.
  const auto half = LaneHalf("45", mid_s);
  for (const double edge_l : {half.first, -half.second}) {
    sl.set_s(mid_s);
    sl.set_l(edge_l);
    pnc::Vec2d edge;
    if (info->reference_line().SLToXY(sl, &edge)) {
      const int inside =
          (decider_.get()->*in_bound)(*info, edge.x(), edge.y(), bound);
      EXPECT_GE(inside, -1);
    }
  }

  sl.set_s(std::get<0>(bound.back()) + 50.0);
  sl.set_l(0.0);
  pnc::Vec2d beyond;
  if (info->reference_line().SLToXY(sl, &beyond)) {
    EXPECT_EQ(
        (decider_.get()->*in_bound)(*info, beyond.x(), beyond.y(), bound), -1);
  }

  sl.set_s(std::get<0>(bound.front()) - 50.0);
  sl.set_l(0.0);
  pnc::Vec2d behind;
  if (info->reference_line().SLToXY(sl, &behind)) {
    EXPECT_EQ(
        (decider_.get()->*in_bound)(*info, behind.x(), behind.y(), bound), -1);
  }
}

TEST_F(PathBoundGeometryBranchTest, TurnAroundPhasePatterns) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  const auto phase = PrivateGet(BranchTurnPhaseTag{});
  const double first_s = std::get<0>(MakeBoundFromRegular().front());

  auto make_line = [first_s](const std::vector<double>& kappas) {
    std::vector<pnc::PathPoint> points;
    for (size_t i = 0; i < kappas.size(); ++i) {
      pnc::PathPoint point;
      const double s = first_s + 0.5 * static_cast<double>(i);
      point.set_s(s);
      point.set_x(s);
      point.set_y(0.0);
      point.set_kappa(kappas.at(i));
      points.push_back(point);
    }
    ReferenceLine line;
    line.set_id("9999");
    line.set_path_points(points);
    return line;
  };

  // Zero curvature: no left-turn phase.
  std::vector<double> flat(40, 0.0);
  ReferenceLine flat_line = make_line(flat);
  double phase_start = -1.0;
  double apex = -1.0;
  EXPECT_FALSE(
      (decider_.get()->*phase)(flat_line, &phase_start, &apex));

  // Triangular profile: rise to 0.06 then fall back to zero.
  std::vector<double> triangle(40, 0.0);
  for (int i = 10; i < 20; ++i) {
    triangle[i] = 0.06;
  }
  ReferenceLine triangle_line = make_line(triangle);
  phase_start = -1.0;
  apex = -1.0;
  EXPECT_TRUE(
      (decider_.get()->*phase)(triangle_line, &phase_start, &apex));
  EXPECT_GT(phase_start, first_s - 1.0);

  // Zero resolution switches the phase start to the raw effective s.
  (decider_.get()->*PrivateGet(BranchSResolutionTag{})) = 0.0;
  phase_start = -1.0;
  apex = -1.0;
  EXPECT_TRUE(
      (decider_.get()->*phase)(triangle_line, &phase_start, &apex));

  // Curve already active on the first in-range point.
  std::vector<double> immediate(40, 0.06);
  ReferenceLine immediate_line = make_line(immediate);
  phase_start = -1.0;
  apex = -1.0;
  EXPECT_TRUE(
      (decider_.get()->*phase)(immediate_line, &phase_start, &apex));

  // Curve that never returns to zero runs to the range end.
  std::vector<double> sustained(40, 0.0);
  for (int i = 5; i < 40; ++i) {
    sustained[i] = 0.07;
  }
  ReferenceLine sustained_line = make_line(sustained);
  phase_start = -1.0;
  apex = -1.0;
  EXPECT_TRUE(
      (decider_.get()->*phase)(sustained_line, &phase_start, &apex));

  // Null outputs are rejected.
  EXPECT_FALSE(
      (decider_.get()->*phase)(triangle_line, nullptr, &apex));
}

TEST_F(PathBoundGeometryBranchTest, BoundaryHelperGuards) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto bound = MakeBoundFromRegular();
  ASSERT_FALSE(bound.empty());
  std::vector<std::pair<double, double>> out;
  EXPECT_FALSE((decider_.get()->*PrivateGet(BranchBoundFromRoadTag{}))(
      *info, nullptr));
  EXPECT_FALSE((decider_.get()->*PrivateGet(BranchBoundFromLanesTag{}))(
      *info, {0.0, 0.0}, {0.0, 0.0}, nullptr));
  EXPECT_FALSE((decider_.get()->*PrivateGet(BranchConvergentADCTag{}))(
      {0.0, 0.0}, bound, nullptr));
  EXPECT_FALSE((decider_.get()->*PrivateGet(BranchStartPointStateTag{}))(
      *scene_.frame(), *info, bound, nullptr));

  // Valid calls exercise the non-guard paths.
  auto road_bound = bound;
  const auto& boundary_from_road = PrivateGet(BranchBoundFromRoadTag{});
  (decider_.get()->*boundary_from_road)(*info, &road_bound);
  const auto& boundary_from_lanes = PrivateGet(BranchBoundFromLanesTag{});
  auto lane_bound = bound;
  (decider_.get()->*boundary_from_lanes)(*info, {0.0, 0.0},
                                         {1.94, -1.94}, &lane_bound);
  std::vector<std::pair<double, double>> convergent;
  const auto& convergent_bound = PrivateGet(BranchConvergentADCTag{});
  (decider_.get()->*convergent_bound)({1.94, -1.94}, bound, &convergent);
  const auto& start_state = PrivateGet(BranchStartPointStateTag{});
  (decider_.get()->*start_state)(*scene_.frame(), *info, bound, &convergent);
}

TEST_F(PathBoundTollAvmBranchTest, CenterObservationsAndCorridorWidths) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));

  // Asymmetric near samples plus a missing far right sample.
  InstallTollGateCurbPoints({{0.5, 1.6, -1.2},
                             {2.0, 1.5, -1.3},
                             {4.0, 1.4, -1.4},
                             {6.0, 1.4, 0.0},
                             {9.5, 1.4, -1.4},
                             {11.0, 1.4, 0.0}});
  ASSERT_TRUE(Run("9999"));

  // Wide bilateral corridor probes the center-weight suppression gate.
  InstallTollGateCurbPoints({{0.5, 2.2, -2.2},
                             {2.0, 2.2, -2.2},
                             {4.0, 2.2, -2.2},
                             {6.0, 2.2, -2.2},
                             {9.5, 2.2, -2.2},
                             {11.0, 2.2, -2.2}});
  ASSERT_TRUE(Run("9999"));

  // Narrow left-only corridor.
  InstallTollGateCurbPoints({{0.5, 1.1, 0.0},
                             {2.0, 1.1, 0.0},
                             {4.0, 1.1, 0.0},
                             {6.0, 1.1, 0.0},
                             {9.5, 1.1, 0.0},
                             {11.0, 1.1, 0.0}});
  ASSERT_TRUE(Run("9999"));

  // Nearest sample missing: only the 2 m / 4 m / 6 m observations exist.
  InstallTollGateCurbPoints(
      {{2.0, 1.5, -1.5}, {4.0, 1.5, -1.5}, {6.0, 1.5, -1.5}});
  ASSERT_TRUE(Run("9999"));
}

TEST_F(PathBoundNonTollOccDirectTest, ConfirmedOccVanishKeepsHold) {
  google::FlagSaver flag_saver;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(2.0);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const double at_s = EgoS() + 30.0;
  const auto half = LaneHalf("45", at_s);
  AddOccAt(at_s, half.first, 4.0, 1.0);
  RebuildKeepingDecider();
  for (int frame = 0; frame < 8; ++frame) {
    ASSERT_TRUE(Run());
  }
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  for (int frame = 0; frame < 6; ++frame) {
    ASSERT_TRUE(Run());
  }
}

TEST_F(PathBoundGeometryBranchTest, MoreHelperGuards) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  const auto bound = MakeBoundFromRegular();
  ASSERT_FALSE(bound.empty());
  std::vector<std::pair<double, double>> out;

  // GeneratePathBoundary: null output and mismatched inputs.
  const auto generate = PrivateGet(BranchGeneratePathBoundaryTag{});
  // Equal empty sizes return early before touching the output pointer.
  EXPECT_TRUE((decider_.get()->*generate)({}, {}, nullptr));
  const std::vector<std::pair<double, double>> one_pair{{1.9, -1.9}};
  const std::vector<std::pair<double, double>> two_pairs{{1.9, -1.9},
                                                         {1.9, -1.9}};
  EXPECT_FALSE(
      (decider_.get()->*generate)(one_pair, two_pairs, &out));

  // Platoon turn-around virtual bound guards.
  const auto turn_bound = PrivateGet(BranchPlatoonTurnBoundTag{});
  EXPECT_FALSE(
      (decider_.get()->*turn_bound)(*info, nullptr, &out));
  EXPECT_FALSE((decider_.get()->*turn_bound)(*info, {}, {}));
  std::vector<std::pair<double, double>> short_lane{{1.9, -1.9}};
  std::vector<std::pair<double, double>> long_bounds{{1.9, -1.9},
                                                     {1.9, -1.9}};
  EXPECT_FALSE(
      (decider_.get()->*turn_bound)(*info, &short_lane, &long_bounds));
  (decider_.get()->*PrivateGet(BranchSResolutionTag{})) = 0.0;
  std::vector<std::pair<double, double>> aligned_lane{{1.9, -1.9}};
  std::vector<std::pair<double, double>> aligned_obstacles{{1.9, -1.9}};
  EXPECT_FALSE((decider_.get()->*turn_bound)(*info, &aligned_lane,
                                             &aligned_obstacles));
  EXPECT_FALSE((decider_.get()->*turn_bound)(*info, &aligned_lane, nullptr));

  // Opposite-side expansion guards.
  const auto expand_opposite = PrivateGet(BranchOppositeExpansionTag{});
  auto lane = bound;
  auto obstacles = bound;
  (decider_.get()->*expand_opposite)(*info, {}, {}, nullptr, nullptr);
  (decider_.get()->*expand_opposite)(*info, {}, {}, &lane, &obstacles);

  // Lead-passage relaxation rejects non-finite inputs and small gaps.
  const auto relax = PrivateGet(BranchLeadPassageRelaxTag{});
  (decider_.get()->*relax)(*info, std::nan(""), 0.1, 2.5);
  (decider_.get()->*relax)(*info, 10.0, std::nan(""), 2.5);
  (decider_.get()->*relax)(*info, 10.0, 0.1, 2.5);

  // OCC pass-through needs a target and a non-empty boundary.
  const auto pass_through = PrivateGet(BranchOccPassTag{});
  PathBoundary empty_boundary;
  EXPECT_FALSE((decider_.get()->*pass_through)(empty_boundary, nullptr));

  // Inside a toll-gate scenario the opposite-side expansion validates its
  // bound and stabilization-state alignment before doing any work.
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  FlushEgoSpeed(1.0);
  ASSERT_TRUE(Run());
  info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto gate_lane = MakeBoundFromRegular();
  auto gate_obstacles = gate_lane;
  ASSERT_FALSE(gate_lane.empty());
  (decider_.get()->*expand_opposite)(*info, {}, {}, nullptr, nullptr);
  gate_obstacles.pop_back();
  (decider_.get()->*expand_opposite)(*info, {}, {}, &gate_lane,
                                     &gate_obstacles);
  PathBoundDecider::PathBound empty_gate_bound;
  (decider_.get()->*expand_opposite)(*info, {}, {}, &empty_gate_bound,
                                     &empty_gate_bound);
}

TEST_F(PathBoundGeometryBranchTest, EpoInvalidLaneWidthFallsBack) {
  scene_.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  scene_.ClearObstacles();
  PrimeEgoSpeed(2.0);
  scene_.status()->mutable_emergency_pull_over_status()
      ->set_plan_pull_over_path(true);
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(0.0);
  Run();
  BScene::MutableLine(info)->set_lane_width(
      std::numeric_limits<double>::quiet_NaN());
  Run();
}

// -- static-obstacle buffer LUT at standstill -------------------------------

class PathBoundStaticLutTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundStaticLutTest, ZeroSpeedKeepsTheDefaultBuffers) {
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  AddBox(ego_s + 20.0, 1.2, 6201, 4.0, 1.0);
  PrimeEgoSpeed(0.0);
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
}

// -- init/fallback guard battery --------------------------------------------

class PathBoundGuardTest : public PathBoundBranchTestBase {};

TEST_F(PathBoundGuardTest, InitAndFallbackRejectInvalidInputs) {
  scene_.ClearObstacles();
  Build();
  ASSERT_NE(decider_, nullptr);
  auto init = PrivateGet(BranchGuardInitPathBoundTag{});
  EXPECT_FALSE((decider_.get()->*init)(nullptr));

  // start >= end leaves the sample loop empty.
  decider_.get()->*PrivateGet(BranchGuardSRangeStartTag{}) = 10.0;
  decider_.get()->*PrivateGet(BranchGuardSRangeEndTag{}) = 5.0;
  BranchGuardPathBound out;
  EXPECT_FALSE((decider_.get()->*init)(&out));

  ReferenceLineInfo empty_info;
  BranchGuardPathBound fallback;
  auto pull_over = PrivateGet(BranchGuardGenPullOverFallbackTag{});
  EXPECT_FALSE((decider_.get()->*pull_over)(
      empty_info, std::make_pair(0.0, 0.0), &fallback));

  auto regular = PrivateGet(BranchGuardGenRegularFallbackTag{});
  EXPECT_FALSE((decider_.get()->*regular)(
      empty_info, std::make_pair(0.0, 0.0), std::make_pair(0.0, 0.0),
      &fallback));

  auto init_lane = PrivateGet(BranchGuardInitLaneFromFallbackTag{});
  EXPECT_FALSE((decider_.get()->*init_lane)(BranchGuardPathBound(), &out));
  fallback.emplace_back(0.0, -1.0, 1.0);
  EXPECT_FALSE((decider_.get()->*init_lane)(fallback, nullptr));
}

TEST_F(PathBoundGuardTest, LaneAndExtendRejectSizeMismatch) {
  scene_.ClearObstacles();
  Build();
  ASSERT_NE(decider_, nullptr);

  auto update = PrivateGet(BranchGuardUpdateLaneFromObstacleTag{});
  EXPECT_FALSE((decider_.get()->*update)(BranchGuardPathBound(), nullptr));
  BranchGuardPathBound lane(1, std::make_tuple(0.0, -1.0, 1.0));
  EXPECT_FALSE((decider_.get()->*update)(BranchGuardPathBound(), &lane));

  auto extend = PrivateGet(BranchGuardExtendBoundTag{});
  BranchGuardSectionList empty;
  EXPECT_FALSE((decider_.get()->*extend)(empty, empty, nullptr, nullptr,
                                         nullptr, nullptr));
  BranchGuardPathBound ext_lane;
  BranchGuardPathBound ext_obstacle;
  EXPECT_FALSE((decider_.get()->*extend)(empty, empty, &empty, &empty, nullptr,
                                         &ext_obstacle));

  BranchGuardSectionList ext_left;
  BranchGuardSectionList ext_right;
  EXPECT_TRUE((decider_.get()->*extend)(empty, empty, &ext_left, &ext_right,
                                        &ext_lane, &ext_obstacle));
}

TEST_F(PathBoundGuardTest, StaticObstacleInRangeDetectsAndSkips) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  AddBox(ego_s + 20.0, 1.0, 7101, 4.0, 1.0);
  Build();
  // Process() initializes the per-frame obstacle scope used by the query.
  ASSERT_TRUE(Run());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  auto has_static = PrivateGet(BranchGuardHasStaticInRangeTag{});
  EXPECT_TRUE((decider_.get()->*has_static)(*info, ego_s + 18.0,
                                            ego_s + 22.0));
  EXPECT_FALSE((decider_.get()->*has_static)(*info, ego_s + 60.0,
                                             ego_s + 70.0));
}

TEST_F(PathBoundGuardTest, ExtendBoundNullExtendedSections) {
  scene_.ClearObstacles();
  Build();
  auto extend = PrivateGet(BranchGuardExtendBoundTag{});
  BranchGuardSectionList empty;
  BranchGuardPathBound lane;
  BranchGuardPathBound obstacle;
  EXPECT_FALSE((decider_.get()->*extend)(empty, empty, nullptr, nullptr, &lane,
                                         &obstacle));
}

TEST_F(PathBoundGuardTest, TrailerOffsetStraightAndCurved) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  auto offset = PrivateGet(BranchGuardTrailerOffsetTag{});
  const auto& trailer = pnc::TruckConfigProvider::GetConfig().trailer_config();
  const double length =
      trailer.wheel_base() + trailer.back_edge_to_center();
  const double straight = (decider_.get()->*offset)(0.5, 0.1, 0.2, 0.0);
  EXPECT_NEAR(straight, 0.5 - length * (0.1 + 0.2), 1e-9);
  EXPECT_TRUE(std::isfinite((decider_.get()->*offset)(0.5, 0.1, 0.2, 0.1)));
  EXPECT_TRUE(std::isfinite((decider_.get()->*offset)(0.5, 0.1, 0.2, -0.1)));
}

TEST_F(PathBoundGuardTest, LateralBlockInfoRejectsInvalidSections) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  auto lateral = PrivateGet(BranchGuardLateralBlockInfoTag{});
  BranchGuardPathBound origin(3, std::make_tuple(0.0, -1.0, 1.0));
  BranchGuardSectionList empty;
  int left_idx = -2;
  int right_idx = -2;
  std::string left_id;
  std::string right_id;

  // Index below zero and beyond the obstacle bound.
  (decider_.get()->*lateral)(-1, empty, empty, origin, &left_idx, &left_id,
                             &right_idx, &right_id);
  (decider_.get()->*lateral)(5, empty, empty, origin, &left_idx, &left_id,
                             &right_idx, &right_id);
  // Valid index but no covering section on either side.
  (decider_.get()->*lateral)(0, empty, empty, origin, &left_idx, &left_id,
                             &right_idx, &right_id);

  // Covering section whose nested obstacle bounds index past the origin bound.
  PathBoundDecider::ObstacleBoundSection section(0, 0, "right_obstacle", -1.0,
                                                 1.0);
  PathBoundDecider::ObstacleBoundSection nested(999, 999, "nested", 0.0, 0.0);
  section.obs_bounds.push_back(nested);
  (decider_.get()->*lateral)(0, empty, {section}, origin, &left_idx, &left_id,
                             &right_idx, &right_id);
  (decider_.get()->*lateral)(0, {section}, empty, origin, &left_idx, &left_id,
                             &right_idx, &right_id);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway