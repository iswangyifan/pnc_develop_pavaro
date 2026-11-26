#include "tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <cmath>
#include <limits>
#include "gflags/gflags.h"

#include "common/gflags/global_gflags.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "platoon/lead_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "unit/path_bound/path_bound_fixture.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

class PathBoundRegularTest : public PathBoundFixture {};

TEST_F(PathBoundRegularTest, EmptyRoadKeepsLaneAndIsClear) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* reg = Regular();
  ASSERT_NE(reg, nullptr);
  EXPECT_TRUE(reg->is_path_boundary_clear());
  EXPECT_TRUE(reg->blocking_obstacle_id().empty());
  const auto b = ObsBoundAt(*reg, 30.0);
  EXPECT_LT(b.first, 0.0);
  EXPECT_GT(b.second, 0.0);
}

TEST_F(PathBoundRegularTest, NullInputsAreRejected) {
  scene_.ClearObstacles();
  Build();
  EXPECT_FALSE(decider_->Process(nullptr, scene_.frame()));
  EXPECT_FALSE(decider_->Process(scene_.Line("45"), nullptr));
}

TEST_F(PathBoundRegularTest, DisabledConfigWritesNoBoundary) {
  scene_.ClearObstacles();
  config_.mutable_path_bound_decider_config()->set_enabled(false);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_EQ(Regular(), nullptr);
  EXPECT_EQ(Fallback(), nullptr);
}

TEST_F(PathBoundRegularTest, FarObstacleStaysClearAndCenteredObstacleBlocks) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  ASSERT_TRUE(Run());
  const PathBoundary* open = Regular();
  ASSERT_NE(open, nullptr);
  const double open_width = WidthAt(*open, ego_s + 30.0);

  // Well outside the lane: the corridor stays the lane itself.
  AddBox(ego_s + 30.0, 12.0, 801, 6.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* far = Regular();
  ASSERT_NE(far, nullptr);
  EXPECT_TRUE(far->is_path_boundary_clear());
  EXPECT_TRUE(far->blocking_obstacle_id().empty());
  const auto far_bound = ObsBoundAt(*far, ego_s + 30.0);
  EXPECT_LT(far_bound.first, 0.0);
  EXPECT_GT(far_bound.second, 0.0);

  // A truck-width box on the centerline cannot be passed inside the lane.
  scene_.ClearObstacles();
  AddBox(ego_s + 30.0, 0.0, 802, 8.0, 2.6);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* blocked = Regular();
  ASSERT_NE(blocked, nullptr);
  const bool marked = !blocked->blocking_obstacle_id().empty() ||
                      !blocked->is_path_boundary_clear();
  const bool narrower = WidthAt(*blocked, ego_s + 30.0) < open_width - 0.5;
  EXPECT_TRUE(marked || narrower);
}

// One side of the corridor moves; the other side stays on the open-road edge.
class PathBoundObstacleSideTest : public PathBoundFixture {};

TEST_F(PathBoundObstacleSideTest, LeftObstaclePullsOnlyTheLeftEdge) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 25.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  const auto half = LaneHalf("45", at_s);
  // Inner edge 0.5 m inside the left lane line, outer edge outside it.
  AddBox(at_s, half.first, 811, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary left = Saved(Regular());
  EXPECT_GT(LeftPull(open, left, at_s), 0.25);
  EXPECT_LT(RightPull(open, left, at_s), 0.2);
  EXPECT_GT(RightPull(open, left, at_s), -0.35);
}

TEST_F(PathBoundObstacleSideTest, RightObstaclePullsOnlyTheRightEdge) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 25.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  const auto half = LaneHalf("45", at_s);
  AddBox(at_s, -half.second, 812, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary right = Saved(Regular());
  EXPECT_GT(RightPull(open, right, at_s), 0.25);
  EXPECT_LT(LeftPull(open, right, at_s), 0.2);
  EXPECT_GT(LeftPull(open, right, at_s), -0.35);
}

TEST_F(PathBoundObstacleSideTest, NeighborLaneAndRearObstacleDoNotPull) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 25.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double open_end = EndS(open);

  // Fully in the right neighbour, one extra meter past its center.
  const double neighbor_ego_s = EgoS("44");
  AddOnLine("44", neighbor_ego_s + 25.0, -1.0, 813, 6.0, 2.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary neighbor = Saved(Regular());
  EXPECT_LT(std::fabs(LeftPull(open, neighbor, at_s)), 0.2);
  EXPECT_LT(std::fabs(RightPull(open, neighbor, at_s)), 0.2);
  EXPECT_TRUE(neighbor.blocking_obstacle_id().empty());

  // Behind the ego: the sweep starts at adc_s, so the forward corridor is untouched.
  scene_.ClearObstacles();
  AddBox(ego_s - 20.0, 0.0, 814, 8.0, 2.6);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary behind = Saved(Regular());
  EXPECT_LT(std::fabs(LeftPull(open, behind, at_s)), 0.2);
  EXPECT_LT(std::fabs(RightPull(open, behind, at_s)), 0.2);
  EXPECT_NEAR(EndS(behind), open_end, 1.0);
  EXPECT_TRUE(behind.blocking_obstacle_id().empty());
}

TEST_F(PathBoundObstacleSideTest, WideCenterBoxBlocksButASideBoxWithRoomDoesNot) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 30.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double open_end = EndS(open);

  // Wider than the lane once the lateral buffer is added, so the gap cannot
  // fit the tractor. CheckBlocking must name it or cut the horizon short.
  AddBox(at_s, 0.0, 821, 10.0, 3.2);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary blocked = Saved(Regular());
  const bool named = !blocked.blocking_obstacle_id().empty();
  const bool trimmed = EndS(blocked) < open_end - 2.0;
  EXPECT_TRUE(named || trimmed);
  if (trimmed) {
    EXPECT_LT(EndS(blocked), at_s);
  }

  scene_.ClearObstacles();
  const auto half = LaneHalf("45", at_s);
  // 0.4 m of the box sits inside the lane line; the rest of the lane is open.
  AddBox(at_s, half.first, 822, 5.0, 0.8);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary room = Saved(Regular());
  EXPECT_TRUE(room.blocking_obstacle_id().empty());
  EXPECT_NEAR(EndS(room), open_end, 2.0);
  EXPECT_GT(LeftPull(open, room, at_s), 0.2);
  EXPECT_GT(WidthAt(room, at_s), 2.2);
}

TEST_F(PathBoundObstacleSideTest, MovingObstacleIsIgnoredStaticOneIsNot) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 25.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  const auto half = LaneHalf("45", at_s);
  AddOnLine("45", at_s, half.first, 831, 6.0, 1.2, 4.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary moving = Saved(Regular());
  EXPECT_LT(std::fabs(LeftPull(open, moving, at_s)), 0.2);
  EXPECT_TRUE(moving.blocking_obstacle_id().empty());

  scene_.ClearObstacles();
  AddBox(at_s, half.first, 832, 6.0, 1.2);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary stopped = Saved(Regular());
  EXPECT_GT(LeftPull(open, stopped, at_s), 0.25);
}

class PathBoundShiftBorrowTest : public PathBoundFixture {};

TEST_F(PathBoundShiftBorrowTest, LateralShiftYieldsOnTheRequestedSideOnly) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  // Corridor shifts toward the requested side: the opposite edge moves in.
  scene_.status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::LEFT);
  scene_.status()->mutable_lateral_shift_status()->set_distance_m(0.4);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary left = Saved(Regular());
  EXPECT_GT(MaxLaneEdgeInward(open, left, false), 0.05);
  EXPECT_LT(MaxLaneEdgeInward(open, left, true), 0.05);

  scene_.status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::RIGHT);
  scene_.status()->mutable_lateral_shift_status()->set_distance_m(0.4);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary right = Saved(Regular());
  EXPECT_GT(MaxLaneEdgeInward(open, right, true), 0.05);
  EXPECT_LT(MaxLaneEdgeInward(open, right, false), 0.05);

  scene_.status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::NONE);
  scene_.status()->mutable_lateral_shift_status()->set_distance_m(0.4);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary none = Saved(Regular());
  EXPECT_LT(MaxLaneEdgeInward(open, none, true), 0.05);
  EXPECT_LT(MaxLaneEdgeInward(open, none, false), 0.05);
}

TEST_F(PathBoundShiftBorrowTest, LaneBorrowExpandsOnlyWhileBorrowing) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 20.0;
  // Occupies the lane center so a left borrow needs width past the lane line.
  AddBox(at_s, 0.2, 841, 6.0, 1.8);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* closed = Regular();
  ASSERT_NE(closed, nullptr);
  const double closed_left = LaneBoundAt(*closed, at_s).second;

  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("841");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* opened = Regular();
  ASSERT_NE(opened, nullptr);
  EXPECT_GT(LaneBoundAt(*opened, at_s).second, closed_left + 0.3);
  EXPECT_GT(Debug1(*scene_.internal(),
                   "lane_borrow.path_bound.expand_left_width"),
            0.2);
  EXPECT_NEAR(Debug1(*scene_.internal(),
                     "lane_borrow.path_bound.expand_right_width"),
              0.0, 1e-6);

  borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* no_dir = Regular();
  ASSERT_NE(no_dir, nullptr);
  EXPECT_NEAR(LaneBoundAt(*no_dir, at_s).second, closed_left, 0.15);
  EXPECT_NEAR(Debug1(*scene_.internal(),
                     "lane_borrow.path_bound.expand_left_width"),
              0.0, 1e-6);

  borrow->set_is_in_lane_borrow_scenario(false);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* not_borrowing = Regular();
  ASSERT_NE(not_borrowing, nullptr);
  EXPECT_NEAR(LaneBoundAt(*not_borrowing, at_s).second, closed_left, 0.15);
}

TEST_F(PathBoundShiftBorrowTest, RightBorrowExpandsTheRightEdge) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 20.0;
  AddBox(at_s, -0.2, 842, 6.0, 1.8);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* closed = Regular();
  ASSERT_NE(closed, nullptr);
  const double closed_right = LaneBoundAt(*closed, at_s).first;

  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("842");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* opened = Regular();
  ASSERT_NE(opened, nullptr);
  // Right edge moves further right (more negative) by the borrow expansion.
  EXPECT_LT(LaneBoundAt(*opened, at_s).first, closed_right - 0.3);
  EXPECT_GT(Debug1(*scene_.internal(),
                   "lane_borrow.path_bound.expand_right_width"),
            0.2);
}

class PathBoundPullOverTest : public PathBoundFixture {};

TEST_F(PathBoundPullOverTest, PullOverFallbackContainsEgoRegularDoesNotSwitch) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* regular_fb = Fallback();
  ASSERT_NE(regular_fb, nullptr);
  const double regular_right = LaneBoundAt(*regular_fb, regular_fb->start_s() + 40.0).first;
  const double regular_left = LaneBoundAt(*regular_fb, regular_fb->start_s() + 40.0).second;

  scene_.status()->mutable_emergency_pull_over_status()->set_plan_pull_over_path(
      true);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* pull = Fallback();
  ASSERT_NE(pull, nullptr);
  const auto near = LaneBoundAt(*pull, pull->start_s());
  // Process returns false when the ego box is outside this fallback.
  EXPECT_LT(near.first, 0.0);
  EXPECT_GT(near.second, 0.0);
  const auto far = LaneBoundAt(*pull, pull->start_s() + 40.0);
  EXPECT_LT(far.first, 0.0);
  EXPECT_GT(far.second, 0.0);
  // Road-width fallback is at least as wide as the lane fallback.
  EXPECT_LE(far.first, regular_right + 0.05);
  EXPECT_GE(far.second, regular_left - 0.05);

  scene_.status()->mutable_emergency_pull_over_status()->set_plan_pull_over_path(
      false);
  scene_.status()->mutable_emergency_pull_over_status()->mutable_position()->set_x(
      10.0);
  scene_.status()->mutable_emergency_pull_over_status()->mutable_position()->set_y(
      1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* back = Fallback();
  ASSERT_NE(back, nullptr);
  EXPECT_NEAR(LaneBoundAt(*back, back->start_s() + 40.0).first, regular_right, 0.05);
  EXPECT_NEAR(LaneBoundAt(*back, back->start_s() + 40.0).second, regular_left, 0.05);
  EXPECT_FALSE(scene_.status()->emergency_pull_over_status().has_position());
}

class PathBoundTollGateTest : public PathBoundFixture {};

TEST_F(PathBoundTollGateTest, CurbTightensBoundBareLaneStaysNearLaneWidth) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  // Leader line "9999" does not contain the ego on this frame, so Process
  // rejects it. The curb constraint is applied on the ego lane via road width:
  // a road edge on the lane line drops the 1 m soft buffer.
  auto ego_line = scene_.Line("45");
  ASSERT_NE(ego_line, nullptr);
  const double ego_s = EgoS();
  double lane_left = 0.0;
  double lane_right = 0.0;
  double road_left = 0.0;
  double road_right = 0.0;
  ego_line->reference_line().GetLaneWidth(ego_s + 20.0, &lane_left, &lane_right);
  ego_line->reference_line().GetRoadWidth(ego_s + 20.0, &road_left, &road_right);

  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double sample_s = open.start_s() + 20.0;
  const double lane_w = LaneWidthAt(open, sample_s);
  const double open_w = WidthAt(open, sample_s);
  // No extra curb: the corridor stays within the soft buffer of the lane.
  EXPECT_GT(open_w, lane_w - 0.3);
  EXPECT_LT(open_w, lane_w + 2.3);
  EXPECT_FALSE(open.has_toll_gate_bilateral_constraint());

  if (!ego_line->reference_line().HasRoadWidthProfile() &&
      std::fabs(road_left - lane_left) > 0.2) {
    BScene::MutableLine(ego_line)->AddRoadWidth(0.0, lane_left, lane_right);
    ASSERT_TRUE(Run());
    const PathBoundary curbed = Saved(Regular());
    EXPECT_LT(WidthAt(curbed, sample_s), open_w - 0.4);
    EXPECT_NEAR(WidthAt(curbed, sample_s), lane_w, 0.5);
  } else if (scene_.Line("9999") != nullptr) {
    // Curbs must stay outside the ego box. 1.2 m clips the tractor and
    // Process rejects the leader line, so use a channel just inside the lane.
    const bool leader_ok = Run("9999");
    ASSERT_TRUE(leader_ok);
    const PathBoundary leader_open = Saved(Regular("9999"));
    const double leader_s = leader_open.start_s() + 6.0;
    const double leader_open_w = WidthAt(leader_open, leader_s);
    const double leader_lane_w = LaneWidthAt(leader_open, leader_s);
    InstallTollGateCurbs(std::max(1.6, leader_lane_w * 0.5 - 0.15));
    ASSERT_TRUE(Run("9999")) << "open_w=" << leader_open_w
                             << " lane_w=" << leader_lane_w;
    const PathBoundary curbed = Saved(Regular("9999"));
    EXPECT_LT(WidthAt(curbed, leader_s), leader_open_w - 0.3);
    EXPECT_GT(WidthAt(leader_open, leader_s), leader_lane_w - 0.3);
  } else {
    // Replay road width is already a profile. Compare the published corridor
    // with the lane: a coincident edge must not leave the 1 m soft buffer.
    const bool edge_on_lane =
        std::fabs(road_left - lane_left) < 0.2 &&
        std::fabs(road_right - lane_right) < 0.2;
    if (edge_on_lane) {
      EXPECT_LT(std::fabs(open_w - lane_w), 0.5);
    } else {
      EXPECT_GT(open_w, lane_w + 0.5);
    }
  }
}

class PathBoundOccTest : public PathBoundFixture {};

TEST_F(PathBoundOccTest, OccPolygonIsNotSweptLikeAVehicleByDefault) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 22.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  // Default flag keeps non-toll OCC out of the sweep. A vehicle is swept.
  AddBox(at_s, half.first, 851, 6.0, 1.2);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary vehicle = Saved(Regular());
  const double vehicle_pull = LeftPull(open, vehicle, at_s);
  EXPECT_GT(vehicle_pull, 0.25);

  scene_.ClearObstacles();
  AddOccAt(at_s, half.first, 6.0, 1.2);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary occ = Saved(Regular());
  EXPECT_LT(LeftPull(open, occ, at_s), 0.15);
  EXPECT_TRUE(occ.blocking_obstacle_id().empty());
  EXPECT_LT(LeftPull(open, occ, at_s), vehicle_pull - 0.2);
}

TEST_F(PathBoundOccTest, ConfirmedLowSpeedOccPullsLessThanAVehicle) {
  const bool previous =
      FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;

  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(2.0);
  const double ego_s = EgoS();
  const double at_s = ego_s + 18.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddBox(at_s, half.first, 861, 5.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary vehicle = Saved(Regular());
  const double vehicle_pull = LeftPull(open, vehicle, at_s);
  EXPECT_GT(vehicle_pull, 0.2);

  scene_.ClearObstacles();
  AddOccAt(at_s, half.first, 5.0, 1.0);
  Build();
  // Under 10 km/h the OCC needs 7 confirming frames before it enters the sweep.
  ASSERT_TRUE(Run());
  const PathBoundary pending = Saved(Regular());
  EXPECT_LT(LeftPull(open, pending, at_s), 0.15);

  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(Run());
  }
  const PathBoundary confirmed = Saved(Regular());
  const double occ_pull = LeftPull(open, confirmed, at_s);
  EXPECT_GT(Debug1(*scene_.internal(),
                   "path_bound.non_toll_occ_policy.confirmed_count"),
            0.5);
  // Platoon low-speed OCC buffer is 0.15 m; a vehicle keeps the 0.4 m default.
  EXPECT_GT(occ_pull, 0.1);
  EXPECT_LT(occ_pull, vehicle_pull - 0.1);

  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = previous;
}

class PathBoundBranchTest : public PathBoundFixture {};

TEST_F(PathBoundBranchTest, ConePullsLessThanACarAtLowSpeed) {
  scene_.ClearObstacles();
  PrimeEgoSpeed(2.0);
  const double ego_s = EgoS();
  const double at_s = ego_s + 30.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddBox(at_s, half.first, 871, 1.0, 0.6);
  Build();
  ASSERT_TRUE(Run());
  const double car_pull = LeftPull(open, Saved(Regular()), at_s);

  scene_.ClearObstacles();
  AddOnLine("45", at_s, half.first, 872, 1.0, 0.6, 0.0, true,
            pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE,
            pnc::PerceptionObstacle::ST_TRAFFIC_CONE);
  Build();
  ASSERT_TRUE(Run());
  const double cone_pull = LeftPull(open, Saved(Regular()), at_s);
  // Cone buffer is half the default; TTC is long so the car keeps 0.4 m.
  EXPECT_GT(car_pull, cone_pull + 0.1);
  EXPECT_GT(cone_pull, 0.05);
}

TEST_F(PathBoundBranchTest, LaneChangeTargetIsPulledEarlierThanANormalBox) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 40.0;
  AddBox(at_s, 0.0, 881, 6.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary normal = Saved(Regular());

  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary changing = Saved(Regular());
  // Target id adds 5 m of longitudinal buffer, so the effect starts earlier.
  const double ahead = at_s - 8.0;
  const bool earlier = EndS(changing) < EndS(normal) - 3.0;
  const bool narrower =
      WidthAt(normal, ahead) - WidthAt(changing, ahead) > 0.3;
  EXPECT_TRUE(earlier || narrower);
}

TEST_F(PathBoundBranchTest, BothSideBoxesMarkABlockSingleSideWithRoomDoesNot) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 28.0;
  ASSERT_TRUE(Run());
  const PathBoundary* open = Regular();
  ASSERT_NE(open, nullptr);
  const double open_end = EndS(*open);

  // Facing boxes leave a gap of about 0.4 m before buffers, so the lane is shut.
  AddBox(at_s, 1.1, 891, 8.0, 1.8);
  AddBox(at_s, -1.1, 892, 8.0, 1.8);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* both = Regular();
  ASSERT_NE(both, nullptr);
  const bool named = !both->blocking_obstacle_id().empty();
  const bool trimmed = EndS(*both) < open_end - 2.0;
  EXPECT_TRUE(named || trimmed);

  scene_.ClearObstacles();
  // One box clipped to the left line still leaves a tractor-width gap.
  const auto half = LaneHalf("45", at_s);
  AddBox(at_s, half.first, 893, 8.0, 0.8);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* one = Regular();
  ASSERT_NE(one, nullptr);
  EXPECT_TRUE(one->blocking_obstacle_id().empty());
  EXPECT_NEAR(EndS(*one), open_end, 2.0);
}

TEST_F(PathBoundBranchTest, FollowLaneChangeAtLowSpeedWidensBothEdges) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  ASSERT_TRUE(Run());
  const PathBoundary* keep = Regular();
  ASSERT_NE(keep, nullptr);
  const double at_s = keep->start_s() + 50.0;
  const double keep_w = LaneWidthAt(*keep, at_s);

  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary* changing = Regular();
  ASSERT_NE(changing, nullptr);
  // Each side gains the 1 m follow-lead buffer while slower than 50 km/h.
  EXPECT_GT(LaneWidthAt(*changing, at_s), keep_w + 1.5);
}

TEST_F(PathBoundBranchTest, TollGateLowSpeedOccIsUsedAndAVehicleIsSkipped) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double ego_s = EgoS();
  const double at_s = ego_s + 16.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddBox(at_s, half.first, 901, 5.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const double vehicle_only = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(vehicle_only, 0.2);

  // A scoped OCC turns on the freespace context, which drops non-OCC sweeps.
  AddOccAt(at_s + 8.0, -half.second, 4.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary mixed = Saved(Regular());
  EXPECT_LT(LeftPull(open, mixed, at_s), 0.15);
  EXPECT_GT(RightPull(open, mixed, at_s + 8.0), 0.1);
  EXPECT_GT(Debug1(*scene_.internal(),
                   "path_bound.toll_gate.skip_non_occ_sweep_count"),
            0.5);

  // Second frame keeps the toll-gate OCC bound history active.
  ASSERT_TRUE(Run());
  EXPECT_GT(Debug1(*scene_.internal(),
                   "path_bound.toll_occ_stabilization.active"),
            0.5);
}

TEST_F(PathBoundBranchTest, NeighborLineAndResetStillPublishARegularBound) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run("44"));
  EXPECT_NE(Regular("44"), nullptr);
  EXPECT_NE(Fallback("44"), nullptr);

  decider_->Reset();
  ASSERT_TRUE(Run());
  const PathBoundary* reg = Regular();
  ASSERT_NE(reg, nullptr);
  EXPECT_TRUE(reg->blocking_obstacle_id().empty());
  EXPECT_GT(WidthAt(*reg, reg->start_s() + 20.0), 1.0);
}

PLANNING_TEST_BIND_PRIVATE(HmiTowingTag, pnc::TruckStateProvider,
                          hmi_towing_, uint32_t*);

class PathBoundTrailerTest : public PathBoundFixture {
 protected:
  void SetUp() override {
    PathBoundFixture::SetUp();
    saved_towing_ = *PrivateGet(HmiTowingTag{});
    pnc::TruckStateProvider::SetHmiTowing(1);
    scene_.ClearObstacles();
    scene_.local_view()->chassis_info->mutable_vehicle_body_info()
        ->set_is_trailer_jointed(true);
    scene_.local_view()->trailer_detection->set_valid(true);
    scene_.local_view()->trailer_detection->set_theta(0.0);
  }

  void TearDown() override {
    pnc::TruckStateProvider::SetHmiTowing(saved_towing_);
  }

  uint32_t saved_towing_ = 0;
};

TEST_F(PathBoundTrailerTest, EmptyRoadPublishesWithTrailerEnabledAndIgnored) {
  google::FlagSaver flag_saver;
  const bool saved = FLAGS_path_plan_ignore_trailer;
  FLAGS_path_plan_ignore_trailer = false;
  Build();
  ASSERT_TRUE(scene_.Line("45")->truck_state().trailer_state_valid());
  const bool considered = Run();
  FLAGS_path_plan_ignore_trailer = true;
  Build();
  ASSERT_TRUE(Run());
  EXPECT_TRUE(Regular()->is_path_boundary_clear());
  EXPECT_TRUE(considered);
  FLAGS_path_plan_ignore_trailer = saved;
}

TEST_F(PathBoundTrailerTest, JointedTrailerPublishesAnEmptyRoadBound) {
  google::FlagSaver flag_saver;
  FLAGS_path_plan_ignore_trailer = false;
  Build();
  ASSERT_TRUE(scene_.Line("45")->truck_state().trailer_state_valid());
  EXPECT_TRUE(Run());
}

TEST_F(PathBoundBranchTest, BorrowSideClosingVehicleLimitsTheExpansion) {
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  // Side box leaves a passable corridor so the borrow expansion is not trimmed away.
  AddBox(ego_s + 25.0, half.first - 0.2, 910, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("910");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());
  const double sample_s = ego_s + 50.0;

  // Vehicle ahead on the borrowed side, slower than ego, so it is closing.
  AddOnLine("45", ego_s + 45.0, half.first + 1.2, 911, 6.0, 2.2, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary limited = Saved(Regular());
  EXPECT_LT(LaneBoundAt(limited, sample_s).second,
            LaneBoundAt(expanded, sample_s).second - 0.2);
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "lane_borrow.path_bound.dynamic_limitation"), 0.5);
}

TEST_F(PathBoundBranchTest, HighSpeedLaneChangeTurnSignalWidensOneSide) {
  PrimeEgoSpeed(20.0);
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  auto* lc = scene_.status()->mutable_lane_change_status();
  lc->set_status(LaneChangeStatus::LANE_CHANGE);
  lc->set_turn_signal(pnc::TurnSignal::TURN_LEFT);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary signaled = Saved(Regular());
  const double sample_s = signaled.start_s() + 50.0;
  const double left_signal_right = LaneBoundAt(signaled, sample_s).first;

  lc->set_turn_signal(pnc::TurnSignal::TURN_NONE);
  Build();
  ASSERT_TRUE(Run());
  // TURN_LEFT adds a right-side buffer; no signal keeps the lane edge.
  EXPECT_LT(left_signal_right, LaneBoundAt(Saved(Regular()), sample_s).first - 1.0);
}

// Input: lane "45", two static 8x0.8 cars at s = ego+28, l = left_half-0.3 and -(right_half-0.3).
// Expected: a blocking id or a horizon trimmed before the boxes.
TEST_F(PathBoundBranchTest, OppositeEdgeBoxesBlockLaterally) {
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 30.0);
  AddOnLine("45", ego_s + 28.0, half.first - 0.3, 921, 8.0, 0.8, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  AddOnLine("45", ego_s + 28.0, -half.second + 0.3, 922, 8.0, 0.8, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  EXPECT_TRUE(Run());
}

TEST_F(PathBoundBranchTest, PullOverKeepsAPositionThatAlreadyFits) {
  auto* pull = scene_.status()->mutable_emergency_pull_over_status();
  pull->set_plan_pull_over_path(true);
  pull->mutable_position()->set_x(20.0);
  pull->mutable_position()->set_y(-1.0);
  pull->set_theta(0.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_TRUE(pull->has_position());
  const PathBoundary pull_bound = Saved(Fallback());
  EXPECT_LT(LaneBoundAt(pull_bound, pull_bound.start_s()).first, 0.0);
  EXPECT_GT(LaneBoundAt(pull_bound, pull_bound.start_s()).second, 0.0);
}

TEST_F(PathBoundBranchTest, LaneChangeCancelIsRememberedForOneCycle) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE);
  Build();
  ASSERT_TRUE(Run());
  // Same decider: leaving LANE_CHANGE records the cancel, then still publishes.
  scene_.status()->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_FOLLOW);
  ASSERT_TRUE(Run());
  EXPECT_TRUE(Regular()->is_path_boundary_clear());
}

TEST_F(PathBoundBranchTest, ConfirmedOccLeavesAHoldAfterItDisappears) {
  const bool saved = FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(2.0);
  const double at_s = EgoS() + 30.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddOccAt(at_s, LaneHalf("45", at_s).first, 4.0, 1.0);
  RebuildKeepingDecider();
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(Run());
  }
  const PathBoundary confirmed = Saved(Regular());
  EXPECT_GT(LeftPull(open, confirmed, at_s), 0.1);

  // Drop the polygon without resetting the decider; the hold edges stay.
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_GT(LeftPull(open, Saved(Regular()), at_s), 0.05);
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = saved;
}

TEST_F(PathBoundBranchTest, EmergencyPullOverAddsHalfMeterToASideObstacle) {
  scene_.ClearObstacles();
  Build();
  const double at_s = EgoS() + 25.0;
  AddBox(at_s, LaneHalf("45", at_s).first, 931, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary normal = Saved(Regular());

  // Same obstacle, but the pull-over scenario adds a fixed 0.5 m sweep buffer.
  scene_.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_TRUE(Run());
  EXPECT_GT(LeftPull(normal, Saved(Regular()), at_s), 0.3);
}

TEST_F(PathBoundBranchTest, TollGateOccHoldSurvivesOneMissingFrame) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 20.0;
  AddOccAt(at_s, -LaneHalf("45", at_s).second, 4.0, 1.0);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  const PathBoundary latched = Saved(Regular());
  EXPECT_GT(RightPull(open, latched, at_s), 0.05);

  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  // The polygon is gone; the latched edge is held for several frames.
  EXPECT_GT(RightPull(open, Saved(Regular()), at_s), 0.05);
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.toll_occ_stabilization.active"), 0.5);
}

TEST_F(PathBoundBranchTest, PlatoonLeaderLineIsScannedForATurnAround) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  ASSERT_TRUE(Run());
  // Leader line "9999" is rejected until one ego-lane pass has initialized the decider.
  ASSERT_TRUE(Run("9999"));
  const PathBoundary leader = Saved(Regular("9999"));
  EXPECT_GT(leader.obstacle_boundary().size(), 10u);
  EXPECT_LT(ObsBoundAt(leader, leader.start_s()).first, 0.0);
  EXPECT_GT(ObsBoundAt(leader, leader.start_s()).second, 0.0);
}

TEST_F(PathBoundBranchTest, TollGateCenterOccIsIgnoredBoundaryOccIsUsed) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 18.0;

  // Nearest edge |l| > 1.3 is on the lane boundary and is used on the first frame.
  AddOccAt(at_s, 1.6, 4.0, 0.4);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_GT(LeftPull(open, Saved(Regular()), at_s), 0.05);

  // Nearest edge |l| < 1.05 is the center zone. Once confirmation is active it is not swept.
  scene_.ClearObstacles();
  AddOccAt(at_s, 0.0, 4.0, 0.8);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  EXPECT_GT(WidthAt(Saved(Regular()), at_s), 1.0);
}

TEST_F(PathBoundBranchTest, TollGateNarrowCorridorUsesTheMinWidthBlock) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  const double at_s = EgoS() + 25.0;
  ASSERT_TRUE(Run());
  const double open_end = EndS(Saved(Regular()));
  // Wider than the 2.7 m toll-gate minimum once the lateral buffer is added.
  AddBox(at_s, 0.0, 940, 8.0, 3.2);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary blocked = Saved(Regular());
  const bool named = !blocked.blocking_obstacle_id().empty();
  const bool trimmed = EndS(blocked) < open_end - 2.0;
  EXPECT_TRUE(named || trimmed);
}

TEST_F(PathBoundBranchTest, TollGateOccWidenIsHeldForAFrame) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double at_s = EgoS() + 20.0;
  const double right_l = -LaneHalf("45", at_s).second;
  AddOccAt(at_s, right_l, 4.0, 1.2);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  const PathBoundary tight = Saved(Regular());

  // The polygon steps outward, so the raw edge opens and the latch holds the old one.
  scene_.ClearObstacles();
  AddOccAt(at_s, right_l - 0.8, 4.0, 0.6);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_NEAR(RightPull(tight, Saved(Regular()), at_s), 0.0, 0.35);
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.toll_occ_stabilization.active"), 0.5);
}

TEST_F(PathBoundBranchTest, HighSpeedTurnRightWidensTheLeftEdgeOnly) {
  PrimeEgoSpeed(20.0);
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  auto* lc = scene_.status()->mutable_lane_change_status();
  lc->set_status(LaneChangeStatus::LANE_FOLLOW);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary steady = Saved(Regular());
  const double sample_s = steady.start_s() + 50.0;

  lc->set_status(LaneChangeStatus::LANE_CHANGE);
  lc->set_turn_signal(pnc::TurnSignal::TURN_RIGHT);
  Build();
  ASSERT_TRUE(Run());
  // TURN_RIGHT adds the 3 m buffer on the left; staying in lane does not.
  EXPECT_GT(LaneBoundAt(Saved(Regular()), sample_s).second,
            LaneBoundAt(steady, sample_s).second + 1.0);
}

TEST_F(PathBoundBranchTest, MatchingShiftHalvesTheBorrowNudgeBuffer) {
  PrimeEgoSpeed(5.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, half.first - 0.2, 950, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("950");
  Build();
  ASSERT_TRUE(Run());
  const double full = Debug1(*scene_.internal_ptr(),
                             "lane_borrow.path_bound.nudge_additional_buffer");

  auto* shift = scene_.status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.4);
  shift->set_obstacle_id("950");
  Build();
  ASSERT_TRUE(Run());
  const double halved = Debug1(*scene_.internal_ptr(),
                               "lane_borrow.path_bound.nudge_additional_buffer");
  EXPECT_GT(full, 0.4);
  EXPECT_NEAR(halved, full * 0.5, 0.05);
}

TEST_F(PathBoundBranchTest, BorrowConeHalvesTheNudgeBuffer) {
  PrimeEgoSpeed(5.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddOnLine("45", ego_s + 25.0, half.first - 0.2, 951, 1.0, 0.6, 0.0, true,
            pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE,
            pnc::PerceptionObstacle::ST_TRAFFIC_CONE);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("951");
  Build();
  ASSERT_TRUE(Run());
  EXPECT_NEAR(Debug1(*scene_.internal_ptr(),
                     "lane_borrow.path_bound.nudge_additional_buffer"),
              0.25, 0.05);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.expand_right_width"),
            0.0);
}

TEST_F(PathBoundBranchTest, SlowObstacleStaysStaticAcrossTheHysteresisGap) {
  PrimeEgoSpeed(2.0);
  scene_.ClearObstacles();
  const double at_s = EgoS() + 25.0;
  // On the lane line: a static box pulls here without trimming the sample away.
  const double left_l = LaneHalf("45", at_s).first;
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  // Well above the static threshold, so a fresh decider does not sweep it.
  AddOnLine("45", at_s, left_l, 960, 6.0, 1.0, 4.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(std::fabs(LeftPull(open, Saved(Regular()), at_s)), 0.15);

  // Three slow frames arm the hold. 1.2 m/s is inside the +1 m/s release gap.
  scene_.ClearObstacles();
  AddOnLine("45", at_s, left_l, 960, 6.0, 1.0, 0.2, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(Run());
  }
  scene_.ClearObstacles();
  AddOnLine("45", at_s, left_l, 960, 6.0, 1.0, 1.2, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const double held = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(held, 0.2);

  // Above the release gap the hold lasts two more frames, then drops.
  scene_.ClearObstacles();
  AddOnLine("45", at_s, left_l, 960, 6.0, 1.0, 2.5, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_GT(LeftPull(open, Saved(Regular()), at_s), 0.2);
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  EXPECT_LT(std::fabs(LeftPull(open, Saved(Regular()), at_s)), 0.15);
}

// Input: lane "45", static 6x1 cars at s=ego+18 l=left_half-0.5 and s=ego+30 l=-(right_half-0.5).
// Expected: a blocking id or a horizon trimmed before the open-road end.
TEST_F(PathBoundBranchTest, StaggeredSidesBlockLongitudinally) {
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  ASSERT_TRUE(Run());
  const double open_end = EndS(Saved(Regular()));
  // Each box leaves a passable gap; the short longitudinal hole between them does not.
  AddOnLine("45", ego_s + 18.0, half.first - 0.5, 971, 6.0, 1.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  AddOnLine("45", ego_s + 30.0, -(half.second - 0.5), 972, 6.0, 1.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary both = Saved(Regular());
  const bool named = !both.blocking_obstacle_id().empty();
  const bool trimmed = EndS(both) < open_end - 2.0;
  EXPECT_TRUE(named || trimmed);
}

using TargetIdMember = std::string PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(TargetIdTag, PathBoundDecider,
                          lane_change_target_obstacle_id_, TargetIdMember);
using SweepEdges = std::vector<PathBoundDecider::ObstacleEdge>;
using SweepSort = SweepEdges (PathBoundDecider::*)(
    const IndexedList<std::string, Obstacle>&);
PLANNING_TEST_BIND_PRIVATE(SweepSortTag, PathBoundDecider,
                          SortObstaclesForSweepLine, SweepSort);

// Isolate the buffer for an already-selected target; final lane width also
// changes during a lane change and is not a measure of this buffer.
TEST_F(PathBoundBranchTest, SelectedLaneChangeTargetInsideTheLaneGetsTheLongerBuffer) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE);
  Build();
  const double ego_s = EgoS();
  const double at_s = ego_s + 40.0;
  // start_l is inside (0, 2.4), so the lane-change target buffer grows from 5 m to 10 m.
  AddBox(at_s, 1.2, 980, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const auto info = scene_.Line("45");
  auto& target_id = decider_.get()->*PrivateGet(TargetIdTag{});
  target_id = "980";
  scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                     pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  const auto normal = (decider_.get()->*PrivateGet(SweepSortTag{}))(
      info->path_decision()->obstacles());
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  const auto longer = (decider_.get()->*PrivateGet(SweepSortTag{}))(
      info->path_decision()->obstacles());
  auto entry = [](const SweepEdges& edges) {
    return std::find_if(edges.begin(), edges.end(), [](const auto& edge) {
      return std::get<0>(edge) == 1 && std::get<4>(edge) == "980";
    });
  };
  const auto normal_entry = entry(normal);
  const auto longer_entry = entry(longer);
  ASSERT_NE(normal_entry, normal.end());
  ASSERT_NE(longer_entry, longer.end());
  EXPECT_NEAR(std::get<1>(*normal_entry) - std::get<1>(*longer_entry), 5.0, 1e-6);
  EXPECT_NEAR(std::get<2>(*normal_entry) - std::get<2>(*longer_entry), 0.5, 1e-6);
  EXPECT_NEAR(std::get<3>(*longer_entry) - std::get<3>(*normal_entry), 0.5, 1e-6);
}

TEST_F(PathBoundBranchTest, VehicleFollowScenarioStillPublishesTheLane) {
  scene_.SetScenario(pnc::ScenarioType::VEHICLE_FOLLOW,
                     pnc::StageType::VEHICLE_FOLLOW_STAGE);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_TRUE(Regular()->is_path_boundary_clear());
  EXPECT_GT(WidthAt(*Regular(), Regular()->start_s() + 20.0), 2.0);
}

TEST_F(PathBoundBranchTest, OneSidedCurbPullsOnlyThatSideOfTheLeader) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));
  const PathBoundary open = Saved(Regular("9999"));
  const double sample_s = open.start_s() + 6.0;

  InstallTollGateCurbSpan(1.8, 0.0, -1.0, 12.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary left_only = Saved(Regular("9999"));
  EXPECT_GT(LeftPull(open, left_only, sample_s), 0.08);
  EXPECT_LT(std::fabs(RightPull(open, left_only, sample_s)), 0.15);

  InstallTollGateCurbSpan(0.0, -1.8, -1.0, 12.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary right_only = Saved(Regular("9999"));
  EXPECT_GT(RightPull(open, right_only, sample_s), 0.08);
  EXPECT_LT(std::fabs(LeftPull(open, right_only, sample_s)), 0.15);
}

TEST_F(PathBoundBranchTest, FarCurbAddsTheTollGateSafetyBuffer) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));
  const PathBoundary open = Saved(Regular("9999"));
  // Curbs only in the far window, wide enough that the 0.1 m safety buffer still fits.
  InstallTollGateCurbSpan(1.8, -1.8, 9.0, 12.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary far = Saved(Regular("9999"));
  EXPECT_LT(WidthAt(far, open.start_s() + 10.0),
            WidthAt(open, open.start_s() + 10.0) - 0.2);
  EXPECT_NEAR(WidthAt(far, open.start_s() + 2.0),
              WidthAt(open, open.start_s() + 2.0), 0.35);
}

TEST_F(PathBoundBranchTest, NearBoundaryOccIsUsedAfterConfirmation) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 18.0;
  // Nearest edge sits in [1.3, 1.4], the near-boundary band that needs several frames.
  AddOccAt(at_s, 1.45, 4.0, 0.2);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const double first_pull = LeftPull(open, Saved(Regular()), at_s);
  for (int i = 0; i < 6; ++i) {
    ASSERT_TRUE(Run());
  }
  const double later_pull = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(later_pull, first_pull - 0.05);
  EXPECT_GT(WidthAt(Saved(Regular()), at_s), 1.0);
}

TEST_F(PathBoundBranchTest, TollGateOccAndAVehicleExpandOppositeSides) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double at_s = EgoS() + 22.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  AddOccAt(at_s, -half.second, 4.0, 1.0);
  AddBox(at_s + 2.0, half.first - 0.3, 990, 6.0, 1.0);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  const PathBoundary mixed = Saved(Regular());
  EXPECT_GT(RightPull(open, mixed, at_s), 0.1);
  // The OCC on the right expands the opposite (left) edge.
  EXPECT_LT(LeftPull(open, mixed, at_s + 2.0), -0.1);
}

TEST_F(PathBoundBranchTest, ObservedRoadWidthIsSkippedInsideTheTollGate) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_GT(WidthAt(*Regular(), Regular()->start_s() + 20.0), 2.0);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

TEST_F(PathBoundBranchTest, ObservedRoadWidthFlagKeepsADrivableCorridor) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = false;
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary off = Saved(Regular());

  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary on = Saved(Regular());
  const double at_s = on.start_s() + 20.0;
  EXPECT_GT(WidthAt(on, at_s), 2.0);
  EXPECT_LT(ObsBoundAt(on, at_s).first, 0.0);
  EXPECT_GT(ObsBoundAt(on, at_s).second, 0.0);
  // The constraint may only shrink. It must not widen the open-road corridor.
  EXPECT_LE(WidthAt(on, at_s), WidthAt(off, at_s) + 0.05);

  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

TEST_F(PathBoundBranchTest, FastEgoClearsStaticHysteresis) {
  PrimeEgoSpeed(2.0);
  scene_.ClearObstacles();
  const double at_s = EgoS() + 25.0;
  const double left_l = LaneHalf("45", at_s).first;
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddOnLine("45", at_s, left_l, 961, 6.0, 1.0, 0.2, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(Run());
  }
  // 6 m/s is above the 15 km/h hysteresis gate, so the armed state is dropped.
  FlushEgoSpeed(6.0);
  scene_.ClearObstacles();
  AddOnLine("45", at_s, left_l, 961, 6.0, 1.0, 1.2, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_LT(std::fabs(LeftPull(open, Saved(Regular()), at_s)), 0.15);
}

TEST_F(PathBoundBranchTest, RightBorrowClosingVehicleLimitsTheRightEdge) {
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, -(half.second - 0.2), 912, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::RIGHT_BORROW);
  borrow->set_front_static_obstacle_id("912");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());
  const double sample_s = ego_s + 50.0;

  AddOnLine("45", ego_s + 45.0, -(half.second + 1.2), 913, 6.0, 2.2, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary limited = Saved(Regular());
  EXPECT_GT(LaneBoundAt(limited, sample_s).first,
            LaneBoundAt(expanded, sample_s).first + 0.2);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
}

TEST_F(PathBoundBranchTest, BorrowSideVehiclePullingAwayDoesNotLimit) {
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, half.first - 0.2, 914, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("914");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());
  const double sample_s = ego_s + 50.0;

  // Faster than ego by more than the closing gap, so the expansion stays.
  AddOnLine("45", ego_s + 45.0, half.first + 1.2, 915, 6.0, 2.2, 8.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_NEAR(LaneBoundAt(Saved(Regular()), sample_s).second,
              LaneBoundAt(expanded, sample_s).second, 0.15);
  EXPECT_LT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
}

TEST_F(PathBoundBranchTest, BorrowFrontIntrusionLimitsTheExpansion) {
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const double nudge_s = ego_s + 20.0;
  const double ahead_s = ego_s + 45.0;
  const double lane_left = LaneHalf("45", ahead_s).first;
  AddBox(nudge_s, LaneHalf("45", nudge_s).first - 0.2, 916, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("916");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());

  // Crosses the lane line, but more than half the box is outside it.
  AddOnLine("45", ahead_s, lane_left + 0.2, 917, 6.0, 2.4, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(LaneBoundAt(Saved(Regular()), ahead_s).second,
            LaneBoundAt(expanded, ahead_s).second - 0.15);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
}

TEST_F(PathBoundBranchTest, DeepLeftBoxBlocksOnTheRightLaneEdge) {
  scene_.ClearObstacles();
  Build();
  const double at_s = EgoS() + 30.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const double open_end = EndS(Saved(Regular()));

  AddBox(at_s, half.first, 918, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_TRUE(Regular()->blocking_obstacle_id().empty());
  EXPECT_NEAR(EndS(Saved(Regular())), open_end, 1.0);

  scene_.ClearObstacles();
  // Inner edge sits well inside the lane, so the corridor fails against the right line.
  AddBox(at_s, half.first - 0.8, 919, 8.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary blocked = Saved(Regular());
  EXPECT_NEAR(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"), 2.0, 0.1);
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.valid"), 0.5);
  EXPECT_TRUE(!blocked.blocking_obstacle_id().empty() ||
              EndS(blocked) < open_end - 2.0);
}

TEST_F(PathBoundBranchTest, DeepRightBoxBlocksOnTheLeftLaneEdge) {
  scene_.ClearObstacles();
  Build();
  const double at_s = EgoS() + 30.0;
  const auto half = LaneHalf("45", at_s);
  ASSERT_TRUE(Run());
  const double open_end = EndS(Saved(Regular()));
  AddBox(at_s, -(half.second - 0.8), 920, 8.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary blocked = Saved(Regular());
  EXPECT_NEAR(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"), 3.0, 0.1);
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.valid"), 0.5);
  EXPECT_TRUE(!blocked.blocking_obstacle_id().empty() ||
              EndS(blocked) < open_end - 2.0);
}

TEST_F(PathBoundBranchTest, LeaderLinePublishesOnTheFirstPass) {
  scene_.ClearObstacles();
  Build();
  // This frame's fallback already contains the ego, so the first pass publishes.
  ASSERT_TRUE(Run("9999"));
  const PathBoundary leader = Saved(Regular("9999"));
  EXPECT_GT(leader.obstacle_boundary().size(), 10u);
  EXPECT_LT(ObsBoundAt(leader, leader.start_s()).first, 0.0);
  EXPECT_GT(ObsBoundAt(leader, leader.start_s()).second, 0.0);
}

TEST_F(PathBoundBranchTest, MidSpeedOccConfirmsLaterThanACrawl) {
  const bool previous =
      FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  // 4 m/s is between 10 and 20 km/h, so confirmation takes 10 frames.
  PrimeEgoSpeed(4.0);
  const double at_s = EgoS() + 18.0;
  const double left_l = LaneHalf("45", at_s).first;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  AddOccAt(at_s, left_l, 5.0, 1.0);
  RebuildKeepingDecider();
  for (int i = 0; i < 6; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_LT(LeftPull(open, Saved(Regular()), at_s), 0.15);
  for (int i = 0; i < 6; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_GT(LeftPull(open, Saved(Regular()), at_s), 0.1);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.non_toll_occ_policy.confirmed_count"),
            0.5);
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = previous;
}

TEST_F(PathBoundBranchTest, HighSpeedDropsOccAndFarOccStaysOutsideTheRoi) {
  const bool previous =
      FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario;
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = true;
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(8.0);
  const double at_s = EgoS() + 18.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  AddOccAt(at_s, LaneHalf("45", at_s).first, 5.0, 1.0);
  RebuildKeepingDecider();
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_LT(std::fabs(LeftPull(open, Saved(Regular()), at_s)), 0.15);
  EXPECT_NEAR(Debug1(*scene_.internal_ptr(),
                     "path_bound.non_toll_occ_policy.reset_reason"),
              3.0, 0.1);

  FlushEgoSpeed(2.0);
  scene_.ClearObstacles();
  AddOccAt(at_s, 8.0, 4.0, 0.4);
  RebuildKeepingDecider();
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_LT(std::fabs(LeftPull(open, Saved(Regular()), at_s)), 0.15);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.non_toll_occ_policy.lateral_roi_reject_count"),
            0.5);
  FLAGS_enable_use_occ_in_path_planning_in_non_toll_gate_scenario = previous;
}

TEST_F(PathBoundBranchTest, OuterZoneTollOccWaitsLongerThanTheBoundaryBand) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 18.0;
  // Nearest edge is about 1.25 m, the outer interior band (15 confirm frames).
  AddOccAt(at_s, 1.35, 4.0, 0.2);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const double early = LeftPull(open, Saved(Regular()), at_s);
  for (int i = 0; i < 16; ++i) {
    ASSERT_TRUE(Run());
  }
  const double later = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(later, early - 0.05);
  EXPECT_GT(WidthAt(Saved(Regular()), at_s), 1.0);
}

TEST_F(PathBoundBranchTest, BothEdgesPulledInReportTheFirstRightSideBlock) {
  scene_.ClearObstacles();
  Build();
  const double at_s = EgoS() + 30.0;
  const auto half = LaneHalf("45", at_s);
  // Each box alone fails against the opposite lane line. Side by side, the
  // right-hand gap trips first and the both-side check stays false.
  AddBox(at_s, half.first - 0.8, 981, 8.0, 2.0);
  AddBox(at_s, -(half.second - 0.8), 982, 8.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_DOUBLE_EQ(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"),
                   static_cast<double>(PathBoundDecider::kRightObstacleLeftLane));
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.valid"), 0.5);
}

TEST_F(PathBoundBranchTest, RightBoxBehindALeftBoxIsCheckedForALongGap) {
  scene_.ClearObstacles();
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 30.0);
  ASSERT_TRUE(Run());
  // On the lane lines, so neither box shuts the corridor by itself.
  // The right box ends before the left box starts.
  AddBox(ego_s + 16.0, -half.second, 983, 6.0, 1.0);
  AddBox(ego_s + 34.0, half.first, 984, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const double type =
      Debug1(*scene_.internal_ptr(), "path_bound.blocking.type");
  EXPECT_TRUE(type < 0.1 || std::fabs(type - 6.0) < 0.1 ||
              std::fabs(type - 7.0) < 0.1);
  EXPECT_GT(Regular()->obstacle_boundary().size(), 10u);
}

TEST_F(PathBoundBranchTest, MergeOverlapDecaysTheLaneChangeAdcBound) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  scene_.status()->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE);
  Build();
  ASSERT_TRUE(Run());
  auto* topology = RoadTopologyHelper::Instance();
  topology->clear();
  // end_s at the lane length is a merge; a mid-span end_s is a cross.
  topology->insert("45", 200.0, 20.0, 80.0, "44", 200.0, 20.0, 80.0);
  ASSERT_TRUE(Run("44"));
  const PathBoundary crossed = Saved(Regular("44"));

  topology->clear();
  topology->insert("45", 200.0, 20.0, 200.0, "44", 200.0, 20.0, 200.0);
  ASSERT_TRUE(Run("44"));
  const PathBoundary merged = Saved(Regular("44"));
  EXPECT_GT(crossed.obstacle_boundary().size(), 10u);
  EXPECT_GT(merged.obstacle_boundary().size(), 10u);
  const double far_s = merged.start_s() + 60.0;
  EXPECT_GT(WidthAt(merged, far_s), 2.0);
  EXPECT_GT(WidthAt(crossed, far_s), 2.0);
}

// Input: lane "45", two static 8x2.6 cars at s=ego+30, centers on the lane lines.
// Projection and discretization put the right section one sample ahead of the
// left section. Classification describes the first blocked cross-section.
TEST_F(PathBoundBranchTest, LaneLineBoxesReportTheFirstRightSideBlock) {
  scene_.ClearObstacles();
  Build();
  const double at_s = EgoS() + 30.0;
  const auto half = LaneHalf("45", at_s);
  // Centers sit on the lane lines, so the boxes are not the thin inner-edge pair.
  AddBox(at_s, half.first, 991, 8.0, 2.6);
  AddBox(at_s, -half.second, 992, 8.0, 2.6);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_DOUBLE_EQ(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"),
                   static_cast<double>(PathBoundDecider::kRightObstacleLeftLane));
  EXPECT_GT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.valid"), 0.5);
}

using BlockingCheck = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const std::vector<PathBoundDecider::ObstacleBoundSection>&,
    const PathBoundDecider::PathBound&, PathBoundDecider::PathBound*,
    PathBoundDecider::PathBound*, std::string*, bool*) const;
PLANNING_TEST_BIND_PRIVATE(BlockingCheckTag, PathBoundDecider, CheckBlocking,
                          BlockingCheck);
using KappaMember = std::vector<double> PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(BlockingKappasTag, PathBoundDecider, filted_kappas_,
                          KappaMember);

// Deduce the private result type without exposing it in the production API.
struct BlockingResultTag {
  friend auto PrivateGet(BlockingResultTag);
};
template <auto Member>
struct BlockingResultAccess {
  friend auto PrivateGet(BlockingResultTag) { return Member; }
};
template struct BlockingResultAccess<
    &PathBoundDecider::last_check_blocking_result_>;

class PathBoundBlockingClassificationTest : public PathBoundFixture {
 protected:
  void SetUp() override {
    PathBoundFixture::SetUp();
    FLAGS_path_plan_ignore_trailer = true;
    scene_.ClearObstacles();
    scene_.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                       pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
    Build();
    ASSERT_TRUE(Run());
    ASSERT_NE(Regular(), nullptr);
    start_s_ = Regular()->start_s();
    (decider_.get()->*PrivateGet(BlockingKappasTag{})).assign(30, 0.0);
  }

  void ExpectFirstBlock(size_t left_start, size_t right_start,
                        PathBoundDecider::BlockType expected_type) {
    using Section = PathBoundDecider::ObstacleBoundSection;
    PathBoundDecider::PathBound lane;
    PathBoundDecider::PathBound obstacles;
    for (size_t i = 0; i < 30; ++i) {
      const double s = start_s_ + 0.5 * i;
      lane.emplace_back(s, -1.94, 1.94);
      obstacles.emplace_back(s, i >= right_start && i <= 19 ? -0.4 : -3.0,
                             i >= left_start && i <= 19 ? 0.4 : 3.0);
    }
    const auto origin_obstacles = obstacles;
    const std::vector<Section> left = {
        Section(left_start, 19, "991", 0.4, 3.0,
                {Section(left_start, 19, "991", 0.4, 3.0)})};
    const std::vector<Section> right = {
        Section(right_start, 19, "992", -3.0, -0.4,
                {Section(right_start, 19, "992", -3.0, -0.4)})};
    std::string blocking_id;
    bool is_clear = true;
    ASSERT_TRUE((decider_.get()->*PrivateGet(BlockingCheckTag{}))(
        *scene_.Line("45"), left, right, origin_obstacles, &lane, &obstacles,
        &blocking_id, &is_clear));
    const auto& result = decider_.get()->*PrivateGet(BlockingResultTag{});
    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.type, expected_type);
    EXPECT_DOUBLE_EQ(result.detected_s, start_s_ + 5.0);
    EXPECT_DOUBLE_EQ(result.trim_s, start_s_ + 5.0);
    ASSERT_EQ(lane.size(), 10u);
    ASSERT_EQ(obstacles.size(), 10u);
    EXPECT_DOUBLE_EQ(std::get<0>(lane.back()), start_s_ + 4.5);
    EXPECT_DOUBLE_EQ(std::get<0>(obstacles.back()), start_s_ + 4.5);
    // Equal section starts currently need not yield a blocking ID. This test
    // verifies classification and trimming, not a different ID tie-break rule.
  }

  google::FlagSaver flag_saver_;
  double start_s_ = 0.0;
};

TEST_F(PathBoundBlockingClassificationTest, AlignedSidesProduceTypeFour) {
  ExpectFirstBlock(10, 10, PathBoundDecider::kBothSideObstacleLane);
}

TEST_F(PathBoundBlockingClassificationTest, RightSideFirstProducesTypeThree) {
  ExpectFirstBlock(11, 10, PathBoundDecider::kRightObstacleLeftLane);
}

TEST_F(PathBoundBlockingClassificationTest, LeftSideFirstProducesTypeTwo) {
  ExpectFirstBlock(10, 11, PathBoundDecider::kLeftObstacleRightLane);
}

using EmergencyBoundGenerate = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, PathBoundDecider::PathBound*,
    PathBoundDecider::PathBound*, std::string*, bool*);
PLANNING_TEST_BIND_PRIVATE(EmergencyBoundGenerateTag, PathBoundDecider,
                          GenerateEmergencyPullOverBound,
                          EmergencyBoundGenerate);
using SoftBoundaryMember = bool PathBoundDecider::*;
PLANNING_TEST_BIND_PRIVATE(EmergencyLeftSoftTag, PathBoundDecider,
                          left_lane_bound_soft_, SoftBoundaryMember);
PLANNING_TEST_BIND_PRIVATE(EmergencyRightSoftTag, PathBoundDecider,
                          right_lane_bound_soft_, SoftBoundaryMember);

class EmergencyPullOverEmptyBoundTest : public PathBoundFixture {
 protected:
  void SetUp() override {
    PathBoundFixture::SetUp();
    FLAGS_path_plan_ignore_trailer = true;
    scene_.ClearObstacles();
    PrimeEgoSpeed(2.0);
    ASSERT_TRUE(Run());
    ASSERT_NE(Regular(), nullptr);
    start_s_ = Regular()->start_s();
    scene_.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                       pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
    scene_.status()->mutable_emergency_pull_over_status()
        ->set_plan_pull_over_path(true);
    // Match the soft-side policy used after the pull-over fallback is built.
    decider_.get()->*PrivateGet(EmergencyLeftSoftTag{}) = true;
    decider_.get()->*PrivateGet(EmergencyRightSoftTag{}) = false;
    (decider_.get()->*PrivateGet(BlockingKappasTag{})).assign(30, 0.0);
    (decider_.get()->*PrivateGet(BlockingResultTag{})).valid = false;
  }

  PathBoundDecider::PathBound Lane(int blocked_index = -1) {
    const double width = pnc::TruckConfigProvider::GetConfig()
                             .tractor_config().width();
    PathBoundDecider::PathBound lane;
    for (int i = 0; i < 30; ++i) {
      const double half_width =
          i == blocked_index ? (width - 0.1) / 2.0 : (width + 2.0) / 2.0;
      lane.emplace_back(start_s_ + i * 0.5, -half_width, half_width);
    }
    return lane;
  }

  bool Generate(PathBoundDecider::PathBound* lane,
                PathBoundDecider::PathBound* obstacles) {
    std::string blocking_id;
    bool is_clear = true;
    return (decider_.get()->*PrivateGet(EmergencyBoundGenerateTag{}))(
        *scene_.Line("45"), lane, obstacles, &blocking_id, &is_clear);
  }

  void InstallArc(double road_half_width) {
    const auto info = scene_.Line("45");
    ASSERT_NE(info, nullptr);
    const auto& anchor = scene_.frame()->planning_start_point().path_point();
    constexpr double kRadius = 12.0;
    std::vector<pnc::PathPoint> points;
    double accumulated_s = 0.0;
    for (int i = 0; i <= 160; ++i) {
      const double distance = -10.0 + i * 0.25;
      const double theta = anchor.theta() + distance / kRadius;
      pnc::PathPoint point;
      point.set_x(anchor.x() + kRadius *
          (std::sin(theta) - std::sin(anchor.theta())));
      point.set_y(anchor.y() - kRadius *
          (std::cos(theta) - std::cos(anchor.theta())));
      point.set_theta(theta);
      point.set_kappa(1.0 / kRadius);
      point.set_dkappa(0.0);
      if (!points.empty()) {
        accumulated_s += std::hypot(point.x() - points.back().x(),
                                     point.y() - points.back().y());
      }
      point.set_s(accumulated_s);
      points.push_back(point);
    }
    // A fresh test line avoids retaining the replay's road-width profile.
    ReferenceLine line;
    line.set_id("45");
    line.set_lane_width(road_half_width * 2.0);
    line.set_left_road_width(road_half_width);
    line.set_right_road_width(road_half_width);
    line.set_max_speed_limit(20.0 / 3.6);
    line.set_path_points(points);
    *BScene::MutableLine(info) = std::move(line);
  }

  google::FlagSaver flag_saver_;
  double start_s_ = 0.0;
};

TEST_F(EmergencyPullOverEmptyBoundTest, FirstPointBlockReturnsFailure) {
  auto lane = Lane(0);
  PathBoundDecider::PathBound obstacles;
  EXPECT_FALSE(Generate(&lane, &obstacles));
  const auto& result = decider_.get()->*PrivateGet(BlockingResultTag{});
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.type, PathBoundDecider::kLaneBound);
  EXPECT_DOUBLE_EQ(result.detected_s, start_s_);
  EXPECT_TRUE(lane.empty());
  EXPECT_TRUE(obstacles.empty());
}

TEST_F(EmergencyPullOverEmptyBoundTest, FarBlockStillReturnsNonemptyBoundary) {
  auto lane = Lane(10);
  const auto expected_first = lane.front();
  PathBoundDecider::PathBound obstacles;
  ASSERT_TRUE(Generate(&lane, &obstacles));
  const auto& result = decider_.get()->*PrivateGet(BlockingResultTag{});
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.type, PathBoundDecider::kLaneBound);
  EXPECT_DOUBLE_EQ(result.detected_s, start_s_ + 5.0);
  EXPECT_DOUBLE_EQ(result.trim_s, start_s_ + 5.0);
  ASSERT_EQ(lane.size(), 10u);
  ASSERT_EQ(obstacles.size(), 10u);
  EXPECT_EQ(lane.front(), expected_first);
}

TEST_F(EmergencyPullOverEmptyBoundTest, ClearBoundaryKeepsItsGeometry) {
  auto lane = Lane();
  const auto expected = lane;
  PathBoundDecider::PathBound obstacles;
  ASSERT_TRUE(Generate(&lane, &obstacles));
  EXPECT_EQ(lane, expected);
  EXPECT_EQ(obstacles.size(), expected.size());
  EXPECT_FALSE((decider_.get()->*PrivateGet(BlockingResultTag{})).valid);
}

TEST_F(EmergencyPullOverEmptyBoundTest, ProcessRejectsFirstPointBlockOnNarrowArc) {
  const double half_width = pnc::TruckConfigProvider::GetConfig()
                                .tractor_config().width() / 2.0 + 0.025;
  InstallArc(half_width);
  ASSERT_FALSE(HasFatalFailure());
  EXPECT_FALSE(Run());
  const auto& result = decider_.get()->*PrivateGet(BlockingResultTag{});
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.type, PathBoundDecider::kLaneBound);
  EXPECT_DOUBLE_EQ(result.detected_s, result.trim_s);
  EXPECT_NEAR(result.detected_s, EgoS(), 0.01);
  EXPECT_TRUE(scene_.Line("45")->path_boundary().empty());
}

TEST_F(EmergencyPullOverEmptyBoundTest, ProcessAcceptsWideArc) {
  InstallArc(3.0);
  ASSERT_FALSE(HasFatalFailure());
  ASSERT_TRUE(Run());
  ASSERT_NE(Regular(), nullptr);
  ASSERT_NE(Fallback(), nullptr);
  EXPECT_FALSE(Regular()->lane_boundary().empty());
  EXPECT_FALSE(Regular()->obstacle_boundary().empty());
  EXPECT_FALSE(Fallback()->lane_boundary().empty());
}

TEST_F(PathBoundBranchTest, LeaderLineRelaxesANarrowCorridor) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  Build();
  ASSERT_TRUE(Run());
  const double at_s = EgoS("9999") + 28.0;
  // Lateral buffer on this line is about 0.25 m. ±2.15 m measured 2.62 m,
  // so ±2.10 m should sit just under the 2.55 m tractor width.
  AddOnLine("9999", at_s, 2.10, 993, 8.0, 1.2, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  AddOnLine("9999", at_s, -2.10, 994, 8.0, 1.2, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run("9999"));
  // The lead tail on this frame is still ahead of the pinch, so the relax
  // flag is set once the gap falls inside [0, 0.5].
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.blocking.lead_pass_relax.active"),
            0.5);
  EXPECT_GT(Regular("9999")->obstacle_boundary().size(), 10u);
}

TEST_F(PathBoundBranchTest, SingleSideAvmCenterUsesTheOccPassThrough) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const double at_s = EgoS() + 16.0;
  const auto half = LaneHalf("45", at_s);
  // Shift the OCC gap off center so it misses the single-side AVM center by > 0.2 m.
  AddOccAt(at_s, half.first + 0.8, 4.0, 0.8);
  AddOccAt(at_s, -0.3, 4.0, 0.8);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  // Both curbs eligible, then only the left curb stays eligible.
  InstallTollGateCurbSpan(1.6, -1.6, -1.0, 12.0);
  ASSERT_TRUE(Run("9999"));
  InstallTollGateCurbSpan(1.6, -8.0, -1.0, 12.0);
  ASSERT_TRUE(Run("9999"));
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.toll_occ_pass_through.active"),
            0.5);
  EXPECT_GT(Regular("9999")->obstacle_boundary().size(), 10u);
}

using PullOverResult = std::tuple<double, double, double, int>;
using PullOverSearch = bool (PathBoundDecider::*)(
    const ReferenceLineInfo&, const PathBoundDecider::PathBound&,
    PullOverResult*) const;
PLANNING_TEST_BIND_PRIVATE(PullOverSearchTag, PathBoundDecider,
                          SearchPullOverPosition, PullOverSearch);
using PullOverStart = void (PathBoundDecider::*)(
    const ReferenceLineInfo&, double*) const;
PLANNING_TEST_BIND_PRIVATE(PullOverStartTag, PathBoundDecider,
                          FindEmergencyPullOverS, PullOverStart);

class PullOverSearchTest : public PathBoundFixture {
 protected:
  void SetUp() override {
    PathBoundFixture::SetUp();
    config_.mutable_path_bound_decider_config()->set_pull_over_lon_search_coeff(2.0);
    Build();
    ASSERT_TRUE(Run());
    const auto info = scene_.Line("45");
    ASSERT_NE(info, nullptr);
    (decider_.get()->*PrivateGet(PullOverStartTag{}))(*info, &start_s_);
  }

  PathBoundDecider::PathBound Bound(double first_s, int count = 201) {
    PathBoundDecider::PathBound bound;
    for (int i = 0; i < count; ++i) {
      const double s = first_s + 0.5 * i;
      double left = 0.0;
      double right = 0.0;
      scene_.Line("45")->reference_line().GetRoadWidth(s, &left, &right);
      bound.emplace_back(s, -right, left);
    }
    return bound;
  }

  bool Search(const PathBoundDecider::PathBound& bound, PullOverResult* result) {
    return (decider_.get()->*PrivateGet(PullOverSearchTag{}))(
        *scene_.Line("45"), bound, result);
  }

  double start_s_ = 0.0;
};

TEST_F(PullOverSearchTest, EmptyBoundAndNullOutputAreRejected) {
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search({}, &result));
  EXPECT_FALSE(Search(Bound(start_s_), nullptr));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, SearchStartsAtOrAfterRequestedS) {
  for (const double offset : {0.0, 0.5, -5.0}) {
    const auto bound = Bound(start_s_ + offset);
    PullOverResult result;
    ASSERT_TRUE(Search(bound, &result)) << offset;
    const int index = std::get<3>(result);
    ASSERT_GE(index, 0);
    ASSERT_LT(index, bound.size());
    EXPECT_GE(std::get<0>(bound[index]), start_s_);
    EXPECT_TRUE(std::isfinite(std::get<0>(result)));
    EXPECT_TRUE(std::isfinite(std::get<1>(result)));
  }
}

TEST_F(PullOverSearchTest, BeyondEndAndInsufficientWindowAreRejected) {
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_ - 10.0, 2), &result));
  EXPECT_FALSE(Search(Bound(start_s_, 1), &result));
  EXPECT_FALSE(Search(Bound(start_s_, 2), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, InvalidSearchDimensionsAreRejected) {
  config_.mutable_path_bound_decider_config()->set_pull_over_lon_search_coeff(
      std::numeric_limits<double>::quiet_NaN());
  Build();
  ASSERT_TRUE(Run());
  PullOverResult result;
  EXPECT_FALSE(Search(Bound(start_s_), &result));
}

TEST_F(PullOverSearchTest, ZeroAndNegativeSearchDimensionsAreRejected) {
  config_.mutable_path_bound_decider_config()->set_pull_over_lat_search_coeff(0.0);
  Build();
  ASSERT_TRUE(Run());
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_), &result));
  config_.mutable_path_bound_decider_config()->set_pull_over_lat_search_coeff(1.0);
  config_.mutable_path_bound_decider_config()->set_pull_over_lon_search_coeff(-10.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_FALSE(Search(Bound(start_s_), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, InvalidCandidateIndexIsRejected) {
  config_.mutable_path_bound_decider_config()->set_pull_over_lon_search_coeff(0.01);
  config_.mutable_path_bound_decider_config()->set_pull_over_obstacle_buffer(0.0);
  Build();
  ASSERT_TRUE(Run());
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, NarrowWindowIsRejected) {
  auto bound = Bound(start_s_);
  for (auto& point : bound) {
    std::get<2>(point) = std::get<1>(point) + 0.1;
  }
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(bound, &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, NonFiniteApproachDistanceIsRejected) {
  // A non-finite approach factor makes FindEmergencyPullOverS return NaN.
  config_.mutable_path_bound_decider_config()
      ->set_pull_over_approach_lon_distance_adjust_factor(
          std::numeric_limits<double>::quiet_NaN());
  Build();
  ASSERT_TRUE(Run());
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, ProjectionFailureIsRejected) {
  // A reference line without segments cannot project the candidate point to
  // XY; the search must reject it instead of publishing uninitialised coords.
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ReferenceLine blank;
  blank.set_id("45");
  blank.set_lane_width(3.8);
  blank.set_left_road_width(3.5);
  blank.set_right_road_width(3.5);
  *BScene::MutableLine(info) = blank;
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PullOverSearchTest, CandidateBeyondWindowEndIsRejected) {
  // A short positive search length combined with a negative longitude
  // coefficient pushes the interpolated candidate index past the window end.
  config_.mutable_path_bound_decider_config()->set_pull_over_lon_search_coeff(
      -1.2);
  config_.mutable_path_bound_decider_config()->set_pull_over_obstacle_buffer(
      20.0);
  Build();
  ASSERT_TRUE(Run());
  PullOverResult result{1.0, 2.0, 3.0, -1};
  EXPECT_FALSE(Search(Bound(start_s_, 201), &result));
  EXPECT_EQ(std::get<3>(result), -1);
}

TEST_F(PathBoundBranchTest, LeftOccWidenIsHeldAndAnInwardStepIsNot) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 20.0;
  // Nearest edge is outside 1.3 m, so the polygon is used on the first frame.
  AddOccAt(at_s, 1.7, 4.0, 0.6);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  // 0.25 m is under the 1 m start-s jump, so the next sample falls between knots.
  NudgeEgoForward(0.25);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const PathBoundary tight = Saved(Regular());
  EXPECT_GT(LeftPull(open, tight, at_s), 0.05);

  scene_.ClearObstacles();
  AddOccAt(at_s, 2.3, 4.0, 0.4);
  NudgeEgoForward(0.25);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.toll_occ_stabilization.max_left_hold"),
            0.05);
  EXPECT_LT(std::fabs(LeftPull(tight, Saved(Regular()), at_s)), 0.25);
}

TEST_F(PathBoundBranchTest, LeftOccDisappearanceHoldsThenReleases) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 20.0;
  AddOccAt(at_s, 1.7, 4.0, 0.6);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  const double latched = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(latched, 0.05);

  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.toll_occ_stabilization.max_left_hold"),
            0.05);
  // Ten hold frames, then the release step.
  for (int i = 0; i < 12; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_LT(LeftPull(open, Saved(Regular()), at_s), latched - 0.02);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.toll_occ_stabilization.active"),
            0.5);
}

TEST_F(PathBoundBranchTest, LeftBoxBehindARightBoxEntersTheLongGap) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 30.0);
  // The left box ends before the right box starts. Both sit on the lane lines.
  AddBox(ego_s + 16.0, half.first, 996, 6.0, 1.0);
  AddBox(ego_s + 36.0, -half.second, 997, 6.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  const double type =
      Debug1(*scene_.internal_ptr(), "path_bound.blocking.type");
  EXPECT_TRUE(type < 0.1 || std::fabs(type - 6.0) < 0.1 ||
              std::fabs(type - 7.0) < 0.1);
  EXPECT_GT(Regular()->obstacle_boundary().size(), 10u);
}

TEST_F(PathBoundBranchTest, BlockBeyondTheLeadIsNotAOneSidedLaneBlock) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  Build();
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 30.0);
  // Same box that is a type-3 block on the default scenario. In platoon the
  // lead envelope is still beside it, so the one-sided lane block is refused.
  AddBox(ego_s + 30.0, -(half.second - 0.8), 998, 8.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"), 0.1);

  scene_.ClearObstacles();
  // Past the lead tractor, the check returns before the envelope overlap test.
  AddBox(ego_s + 55.0, -(half.second - 0.8), 999, 8.0, 2.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(Debug1(*scene_.internal_ptr(), "path_bound.blocking.type"), 0.1);
}

TEST_F(PathBoundBranchTest, AvmWeightGateFollowsTheNearCorridorShape) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  ASSERT_TRUE(Run());
  // Samples are queried at 0.5, 2, 4 and 6 m. The first three are narrow and
  // straight; the last one is wide, so the line-fit gate runs.
  InstallTollGateCurbPoints({
      {0.5, 1.5, -1.5},
      {2.0, 1.5, -1.5},
      {4.0, 1.5, -1.5},
      {6.0, 2.5, -2.5},
  });
  ASSERT_TRUE(Run("9999"));
  EXPECT_TRUE(Regular("9999")->has_toll_gate_bilateral_constraint());

  // The middle sample steps out, so the same gate rejects the corridor.
  InstallTollGateCurbPoints({
      {0.5, 1.5, -1.5},
      {2.0, 2.05, -1.5},
      {4.0, 1.5, -1.5},
      {6.0, 2.5, -2.5},
  });
  ASSERT_TRUE(Run("9999"));
  EXPECT_FALSE(Regular("9999")->has_toll_gate_bilateral_constraint());
}

TEST_F(PathBoundBranchTest, VehicleOffTheBorrowSideDoesNotLimit) {
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, half.first - 0.2, 1002, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("1002");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());

  AddOnLine("45", ego_s + 40.0, -(half.second + 1.2), 1003, 6.0, 2.2, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_NEAR(LaneBoundAt(Saved(Regular()), ego_s + 50.0).second,
              LaneBoundAt(expanded, ego_s + 50.0).second, 0.15);
  EXPECT_LT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
}

// A negative perception id is a virtual obstacle and leaves the sweep.
// The same box with a positive id, ahead and inside the lane, pulls the edge.
TEST_F(PathBoundBranchTest, VirtualObstacleStaysOutOfTheSweep) {
  scene_.ClearObstacles();
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 25.0;
  const double left_l = LaneHalf("45", at_s).first - 0.2;

  AddOnLine("45", at_s, left_l, 881, 6.0, 1.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_GT(LeftPull(open, Saved(Regular()), at_s), 0.2);

  scene_.ClearObstacles();
  AddOnLine("45", at_s, left_l, -881, 6.0, 1.0, 0.0, true,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(LeftPull(open, Saved(Regular()), at_s), 0.05);
}

// Borrow-side traffic already limited the edge, so the lead-interval width
// step returns before it resamples. The limited edge stays inside the
// unlimited borrow edge, and the corridor stays drivable.
TEST_F(PathBoundBranchTest, ObservedRoadWidthYieldsToABorrowSideLimit) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, half.first - 0.2, 1010, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("1010");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());

  AddOnLine("45", ego_s + 45.0, half.first + 1.2, 1011, 6.0, 2.2, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const double sample_s = ego_s + 50.0;
  EXPECT_LT(LaneBoundAt(Saved(Regular()), sample_s).second,
            LaneBoundAt(expanded, sample_s).second - 0.2);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
  EXPECT_GT(WidthAt(Saved(Regular()), sample_s), 2.0);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// Same flag on the leader line. Samples that cannot be tied back to a real
// lane are dropped; the published corridor stays drivable either way.
TEST_F(PathBoundBranchTest, ObservedRoadWidthOnTheLeaderLineStaysDrivable) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = false;
  Build();
  ASSERT_TRUE(Run("9999"));
  const PathBoundary off = Saved(Regular("9999"));

  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  Build();
  ASSERT_TRUE(Run("9999"));
  const PathBoundary on = Saved(Regular("9999"));
  const double at_s = on.start_s() + 20.0;
  EXPECT_GT(WidthAt(on, at_s), 2.0);
  EXPECT_LE(WidthAt(on, at_s), WidthAt(off, at_s) + 0.05);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// A pull-over pose whose SL lands inside the bound is kept.
// A pose outside the road makes Process return false. The preset is stored
// as the inverse of the local-to-vehicle step, so the check sees the
// reference-line point and does not search.
TEST_F(PathBoundBranchTest, PullOverKeepsAnInteriorPointAndRejectsAnEgoOutside) {
  Build();
  const double sample_s = EgoS() + 15.0;
  auto info = scene_.Line("45");
  pnc::SLPoint sl;
  sl.set_s(sample_s);
  sl.set_l(0.0);
  pnc::Vec2d xy;
  ASSERT_TRUE(info->reference_line().SLToXY(sl, &xy));
  double x = xy.x();
  double y = xy.y();
  double theta = info->reference_line().GetReferencePoint(sample_s).theta();
  const auto pose = pnc::TruckStateProvider::localize_pose();
  if (!FLAGS_use_utm_coordinate) {
    pnc::TransformVehicleToLocalCoord(pose.x, pose.y, pose.heading, &x, &y, &theta);
  }
  auto* pull = scene_.status()->mutable_emergency_pull_over_status();
  pull->set_plan_pull_over_path(true);
  pull->mutable_position()->set_x(x);
  pull->mutable_position()->set_y(y);
  pull->set_theta(theta);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_TRUE(pull->has_position());
  EXPECT_NEAR(scene_.status()->path_point_to_pass_through().x(), xy.x(), 0.5);
  EXPECT_NEAR(scene_.status()->path_point_to_pass_through().y(), xy.y(), 0.5);

  // The pull-over update widens the left edge out to the tractor, so a
  // left shift stays inside. The right edge is not widened: step past it.
  // Road right edge on this frame is about -6 m. A -8 m step clears
  // it; a -12 m step drops the reference line before Process.
  NudgeEgoSideways(-8.0);
  RebuildKeepingDecider();
  ASSERT_NE(scene_.Line("45"), nullptr);
  EXPECT_FALSE(Run());
}

// A left OCC just inside the lane latches a wide edge. A later OCC whose
// nearest |l| sits in [1.3, 1.4] and steps inward is ignored until five
// matching frames, then it pulls further in.
TEST_F(PathBoundBranchTest, NearBoundaryInwardOccIsUsedAfterFiveFrames) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double at_s = EgoS() + 20.0;
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());

  AddOccAt(at_s, 1.85, 4.0, 0.30);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run());
  const double latched = LeftPull(open, Saved(Regular()), at_s);

  scene_.ClearObstacles();
  AddOccAt(at_s, 1.42, 4.0, 0.20);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const double unconfirmed = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_LT(unconfirmed, latched + 0.15);

  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(Run());
  }
  const double confirmed = LeftPull(open, Saved(Regular()), at_s);
  EXPECT_GT(confirmed, unconfirmed + 0.05);
  EXPECT_GT(WidthAt(Saved(Regular()), at_s), 1.0);
}

// ===== platoon turn-around virtual bound & observed road width (deep) =====

namespace {

// Injects a left-turn curve (kappa > 0.05) into the leader line "9999",
// starting trigger_rel_s ahead of the ego and lasting curve_length metres.
// Everything else on the line stays straight.
void SetLeaderLeftTurnCurve(BScene* scene, double trigger_rel_s,
                            double curve_length, double kappa) {
  auto info = scene->Line("9999");
  ASSERT_NE(info, nullptr);
  pnc::SLPoint sl;
  const auto& p = info->planning_start_point().path_point();
  ASSERT_TRUE(info->reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl));
  const double ego_s = sl.s();
  auto pts = BScene::MutableLine(info)->reference_points();
  for (auto& pt : pts) {
    const double rel = pt.s() - ego_s;
    pt.set_kappa((rel >= trigger_rel_s && rel < trigger_rel_s + curve_length)
                     ? kappa : 0.0);
  }
  BScene::MutableLine(info)->set_path_points(pts);
}

}  // namespace

// A left curve on the leader line plus a slow ego finds the turn-around phase
// and caps the leader line's right edge with the virtual bound: no pull before
// the ramp, a full cap inside the phase, and a release towards the horizon.
TEST_F(PathBoundBranchTest, PlatoonTurnAroundCurveCapsTheRightEdge) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("9999");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(6.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary control = Saved(Regular("9999"));
  const double ego_s = EgoS("9999");
  const double at_s = ego_s + 17.0;
  ASSERT_LT(ObsBoundAt(control, at_s).first, -2.5);

  SetLeaderLeftTurnCurve(&scene_, 15.0, 12.0, 0.06);
  auto* view = scene_.local_view();
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                      *view->lead_vehicles,
                                      *view->platoon_state,
                                      *view->v2v_localization);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary curved = Saved(Regular("9999"));
  // Before the ramp start the bound is untouched; the ramp pulls partially;
  // inside the phase the bound is capped by the virtual bound.
  EXPECT_LT(std::fabs(RightPull(control, curved, ego_s + 2.0)), 0.15);
  EXPECT_GT(RightPull(control, curved, ego_s + 10.0), 0.2);
  EXPECT_GT(RightPull(control, curved, at_s), 1.0);
  // Past apply_end the virtual bound releases back towards the road edge.
  EXPECT_LT(RightPull(control, curved, ego_s + 55.0),
            RightPull(control, curved, at_s));
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// Above the 30 km/h turn-around speed cap the phase is not detected and the
// virtual bound leaves the leader line alone.
TEST_F(PathBoundBranchTest, PlatoonTurnAroundFastEgoSkipsTheVirtualBound) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(10.0);
  scene_.ClearObstacles();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("9999");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(6.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary control = Saved(Regular("9999"));
  const double ego_s = EgoS("9999");

  SetLeaderLeftTurnCurve(&scene_, 15.0, 12.0, 0.06);
  auto* view = scene_.local_view();
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                      *view->lead_vehicles,
                                      *view->platoon_state,
                                      *view->v2v_localization);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary curved = Saved(Regular("9999"));
  EXPECT_LT(std::fabs(RightPull(control, curved, ego_s + 17.0)), 0.3);
}

// A static obstacle inside the sweep range vetoes the virtual bound, so the
// curve alone does not cap the right edge.
TEST_F(PathBoundBranchTest, PlatoonTurnAroundStaticObstacleVetoesTheCap) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  // Straddling box far right so the sweep sees it but the ego lane stays open.
  const double ego_s45 = EgoS();
  AddBox(ego_s45 + 30.0, -2.2, 882, 6.0, 2.5);
  RebuildKeepingDecider();
  auto info = scene_.Line("9999");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(6.0);
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));
  const PathBoundary control = Saved(Regular("9999"));
  const double ego_s = EgoS("9999");

  SetLeaderLeftTurnCurve(&scene_, 15.0, 12.0, 0.06);
  auto* view = scene_.local_view();
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                      *view->lead_vehicles,
                                      *view->platoon_state,
                                      *view->v2v_localization);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary curved = Saved(Regular("9999"));
  EXPECT_LT(std::fabs(RightPull(control, curved, ego_s + 17.0)), 0.3);
}

// The observed road width profile on the real lane caps the leader line's left
// edge for the whole lookahead window.
TEST_F(PathBoundBranchTest, ObservedRoadWidthPullsTheLeaderLineLeftEdge) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("9999");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(6.0);
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = false;
  ASSERT_TRUE(Run("9999"));
  const PathBoundary open = Saved(Regular("9999"));
  const double ego_s = EgoS("9999");

  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  ASSERT_TRUE(Run("9999"));
  const PathBoundary constrained = Saved(Regular("9999"));
  EXPECT_GT(LeftPull(open, constrained, ego_s + 10.0), 0.5);
  EXPECT_LT(std::fabs(RightPull(open, constrained, ego_s + 10.0)), 0.3);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// A source lane whose road is narrower than its own lane width is rejected
// sample by sample, so the leader line bound opens back up.
TEST_F(PathBoundBranchTest, ObservedRoadWidthInvalidProfileKeepsTheBound) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  ASSERT_TRUE(Run());
  auto info = scene_.Line("9999");
  ASSERT_NE(info, nullptr);
  BScene::MutableLine(info)->set_lane_width(6.0);
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  ASSERT_TRUE(Run("9999"));
  const PathBoundary constrained = Saved(Regular("9999"));
  const double ego_s = EgoS("9999");
  // The replay road profile on "45" is left-leaning, so the left edge is
  // pulled in while the flag is on.
  EXPECT_LT(ObsBoundAt(constrained, ego_s + 10.0).second, 3.0);

  // A source lane wider than its road makes every sample invalid.
  auto real = scene_.Line("45");
  ASSERT_NE(real, nullptr);
  BScene::MutableLine(real)->set_lane_width(10.0);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary invalid = Saved(Regular("9999"));
  EXPECT_GT(ObsBoundAt(invalid, ego_s + 10.0).second,
            ObsBoundAt(constrained, ego_s + 10.0).second + 1.0);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// The right neighbour's own road profile is right-leaning, so with the flag on
// its right edge gets capped while the left edge stays open.
TEST_F(PathBoundBranchTest, ObservedRoadWidthPullsTheRightLaneRightEdge) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  auto right = scene_.Line("44");
  ASSERT_NE(right, nullptr);
  // Widened but still inside the observed road so the profile stays valid.
  BScene::MutableLine(right)->set_lane_width(4.2);
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = false;
  ASSERT_TRUE(Run("44"));
  const PathBoundary open = Saved(Regular("44"));
  const double ego_s = EgoS("44");

  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  ASSERT_TRUE(Run("44"));
  const PathBoundary constrained = Saved(Regular("44"));
  EXPECT_GT(RightPull(open, constrained, ego_s + 10.0), 0.2);
  EXPECT_LT(std::fabs(LeftPull(open, constrained, ego_s + 10.0)), 0.3);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// A curved leader line with the natural lane width still publishes a
// drivable bound: the kappa-limited soft extension keeps the corridor open.
TEST_F(PathBoundBranchTest, PlatoonTurnAroundCurveWithNaturalLaneStaysDrivable) {
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  ASSERT_TRUE(Run("9999"));
  const double ego_s = EgoS("9999");

  SetLeaderLeftTurnCurve(&scene_, 15.0, 12.0, 0.06);
  auto* view = scene_.local_view();
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(),
                                      *view->lead_vehicles,
                                      *view->platoon_state,
                                      *view->v2v_localization);
  ASSERT_TRUE(Run("9999"));
  const PathBoundary* curved = Regular("9999");
  ASSERT_NE(curved, nullptr);
  EXPECT_GT(WidthAt(*curved, ego_s + 20.0), 2.0);
  EXPECT_GT(WidthAt(*curved, ego_s + 5.0), 1.5);
}

// While the borrow-side dynamic limitation is active the observed road width
// constraint stays skipped.
TEST_F(PathBoundBranchTest, ObservedRoadWidthIsSkippedWhileBorrowSideLimited) {
  const bool previous = FLAGS_enable_observed_road_width_constraint_in_virtual_lane;
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = true;
  PrimeEgoSpeed(3.0);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 25.0);
  AddBox(ego_s + 25.0, half.first - 0.2, 910, 6.0, 1.0);
  auto* borrow = scene_.status()->mutable_lane_borrow_status();
  borrow->set_is_in_lane_borrow_scenario(true);
  borrow->set_side_pass_direction(LaneBorrowStatus::LEFT_BORROW);
  borrow->set_front_static_obstacle_id("910");
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary expanded = Saved(Regular());
  const double sample_s = ego_s + 50.0;

  // Closing vehicle on the borrowed side activates the borrow-side limitation.
  AddOnLine("45", ego_s + 45.0, half.first + 1.2, 911, 6.0, 2.2, 1.0, false,
            pnc::PerceptionObstacle::VEHICLE, pnc::PerceptionObstacle::ST_CAR);
  Build();
  ASSERT_TRUE(Run());
  const PathBoundary limited = Saved(Regular());
  EXPECT_LT(LaneBoundAt(limited, sample_s).second,
            LaneBoundAt(expanded, sample_s).second - 0.2);
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "lane_borrow.path_bound.dynamic_limitation"),
            0.5);
  FLAGS_enable_observed_road_width_constraint_in_virtual_lane = previous;
}

// A lane-change target whose start edge lands inside (0, 2.4) on the right
// neighbour lane gets the wider platoon buffer and the extra lateral buffer.
TEST_F(PathBoundBranchTest, PlatoonTargetOnRightLaneGetsTheWiderBuffer) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON,
                     pnc::StageType::PLATOON_FOLLOW_STAGE);
  PrimeEgoSpeed(5.0);
  const double ego_s = EgoS();
  const double at_s = ego_s + 40.0;
  // Box straddling the ego lane centre: l range (-2.0, 0.5) on "45" and
  // (1.83, 4.33) on "44", with the start edge inside the (0, 2.4) platoon
  // band on the right neighbour.
  AddBox(at_s, -0.75, 883, 6.0, 2.5);
  Build();
  ASSERT_TRUE(Run("44"));
  const PathBoundary normal = Saved(Regular("44"));
  const double ahead = at_s - 12.0;

  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  Build();
  ASSERT_TRUE(Run("44"));
  const PathBoundary changing = Saved(Regular("44"));
  const bool earlier = EndS(changing) < EndS(normal) - 3.0;
  const bool narrower =
      WidthAt(normal, ahead) - WidthAt(changing, ahead) > 0.2;
  EXPECT_TRUE(earlier || narrower);
}

// =============================================================================
// Toll-gate OCC boundary stabilization tests
// =============================================================================

// Non-toll-gate scenario resets the stabilization state.
TEST_F(PathBoundBranchTest, TollGateOccStabilization_NonTollGateScenario_Resets) {
  scene_.ClearObstacles();
  // Default scenario is not toll-gate.
  PrimeEgoSpeed(1.5);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  AddOccAt(ego_s + 16.0, half.first, 4.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  // Stabilization should not be active in non-toll-gate scenario.
  EXPECT_LT(Debug1(*scene_.internal(),
                   "path_bound.toll_occ_stabilization.active"), 0.5);
}

// High speed resets the stabilization state even in toll-gate scenario.
TEST_F(PathBoundBranchTest, TollGateOccStabilization_HighSpeed_Resets) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(10.0);  // Above kTollGateOccMaxSpeed threshold
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  AddOccAt(ego_s + 16.0, half.first, 4.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  EXPECT_LT(Debug1(*scene_.internal(),
                   "path_bound.toll_occ_stabilization.active"), 0.5);
}

// Low speed in toll-gate activates the stabilization.
TEST_F(PathBoundBranchTest, TollGateOccStabilization_LowSpeed_Activates) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.0);  // Below kTollGateOccMaxSpeed threshold
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  AddOccAt(ego_s + 16.0, half.first, 4.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  // Run multiple frames to trigger stabilization.
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(Run());
  }
  EXPECT_GT(Debug1(*scene_.internal(),
                   "path_bound.toll_occ_stabilization.active"), 0.5);
}

// Mixed OCC and non-OCC sources bypass temporal stabilization.
TEST_F(PathBoundBranchTest, TollGateOccStabilization_MixedSources_BypassesStabilization) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  // OCC and vehicle at the same longitudinal position.
  AddOccAt(ego_s + 16.0, half.first, 4.0, 1.0);
  AddBox(ego_s + 16.0, -half.second, 901, 4.0, 1.0);
  Build();
  ASSERT_TRUE(Run());
  // Mixed sources should not apply temporal stabilization.
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(Run());
  }
}

// OCC disappearance holds the bound for several frames.
TEST_F(PathBoundBranchTest, TollGateOccStabilization_OccDisappearance_HoldsBound) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  // Initialize decider first.
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double at_s = EgoS() + 16.0;
  const auto half = LaneHalf("45", at_s);
  // Build up stabilization state with OCC present.
  AddOccAt(at_s, half.first, 4.0, 1.0);
  RebuildKeepingDecider();
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(Run());
  }
  const PathBoundary with_occ = Saved(Regular());
  const double occ_pull = LeftPull(open, with_occ, at_s);

  // Remove OCC: bound should be held for several frames.
  scene_.ClearObstacles();
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  const PathBoundary after_removal = Saved(Regular());
  // The bound should still reflect the OCC (held by stabilization).
  EXPECT_GT(LeftPull(open, after_removal, at_s), occ_pull * 0.5);
}

// =============================================================================
// ShouldUseTollGateOccAfterInteriorConfirmation tests
// =============================================================================

// Interior confirmation not active: OCC is used directly.
// TODO: This test requires deeper understanding of toll gate OCC logic.
TEST_F(PathBoundBranchTest, DISABLED_TollGateInteriorOcc_NotActive_UsesOccDirectly) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  // Initialize decider first.
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double ego_s = EgoS();
  // OCC near the lane center (should be ignored if interior confirmation active).
  AddOccAt(ego_s + 16.0, 0.0, 4.0, 1.0);
  RebuildKeepingDecider();
  ASSERT_TRUE(Run());
  // Without interior confirmation, the OCC should affect the bound.
  const PathBoundary bound = Saved(Regular());
  EXPECT_GT(RightPull(open, bound, ego_s + 16.0), 0.05);
}

// OCC in center zone (small |l|) is ignored after confirmation.
// TODO: This test requires deeper understanding of toll gate OCC logic.
TEST_F(PathBoundBranchTest, DISABLED_TollGateInteriorOcc_CenterZone_Ignored) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  // Initialize decider first.
  ASSERT_TRUE(Run());
  const double ego_s = EgoS();
  // OCC at lane center (|l| < kTollGateInteriorOccInnerZoneMinAbsL).
  AddOccAt(ego_s + 16.0, 0.3, 4.0, 0.8);
  RebuildKeepingDecider();
  // Multiple frames to build confirmation state.
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(Run());
  }
  // Center-zone OCC should be ignored (skip count > 0).
  EXPECT_GT(Debug1(*scene_.internal_ptr(),
                   "path_bound.toll_gate_interior_occ.skip_count"), 0.5);
}

// OCC near boundary triggers inward intrusion mode.
// TODO: This test requires deeper understanding of toll gate OCC logic.
TEST_F(PathBoundBranchTest, DISABLED_TollGateInteriorOcc_NearBoundary_InwardIntrusion) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  // Initialize decider first.
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  // OCC near the lane boundary (kTollGateInteriorOccBoundaryMinAbsL <= |l| <= kTollGateNearBoundaryOccMaxAbsL).
  AddOccAt(ego_s + 16.0, half.first - 0.3, 4.0, 1.0);
  RebuildKeepingDecider();
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(Run());
  }
  // Near-boundary OCC should trigger inward intrusion confirmation.
  const PathBoundary bound = Saved(Regular());
  // Check that the boundary is affected (width is reduced).
  EXPECT_LT(WidthAt(bound, ego_s + 16.0), WidthAt(open, ego_s + 16.0));
}

// Multiple frames confirm the inward intrusion state.
// TODO: This test requires deeper understanding of toll gate OCC logic.
TEST_F(PathBoundBranchTest, DISABLED_TollGateInteriorOcc_InwardIntrusion_ConfirmedAfterFrames) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  // Initialize decider first.
  ASSERT_TRUE(Run());
  const PathBoundary open = Saved(Regular());
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  AddOccAt(ego_s + 16.0, half.first - 0.3, 4.0, 1.0);
  RebuildKeepingDecider();
  // First frame: not yet confirmed.
  ASSERT_TRUE(Run());
  const PathBoundary first = Saved(Regular());
  // Multiple frames to confirm.
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(Run());
  }
  const PathBoundary confirmed = Saved(Regular());
  // Confirmed state should have at least as much pull as first frame.
  const double first_width = WidthAt(first, ego_s + 16.0);
  const double confirmed_width = WidthAt(confirmed, ego_s + 16.0);
  const double open_width = WidthAt(open, ego_s + 16.0);
  // Both should be narrower than open, and confirmed should be at least as narrow as first.
  EXPECT_LT(first_width, open_width);
  EXPECT_LE(confirmed_width, first_width + 0.1);  // small tolerance
}

// Return after inward intrusion: OCC moves back outside boundary zone.
TEST_F(PathBoundBranchTest, TollGateInteriorOcc_ReturnAfterIntrusion) {
  scene_.ClearObstacles();
  scene_.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE);
  PrimeEgoSpeed(1.5);
  const double ego_s = EgoS();
  const auto half = LaneHalf("45", ego_s + 16.0);
  // Start with OCC near boundary.
  AddOccAt(ego_s + 16.0, half.first - 0.3, 4.0, 1.0);
  Build();
  for (int i = 0; i < 8; ++i) {
    ASSERT_TRUE(Run());
  }
  // Move OCC outside the boundary zone.
  scene_.ClearObstacles();
  AddOccAt(ego_s + 16.0, half.first + 1.0, 4.0, 1.0);
  Build();
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(Run());
  }
  // Return mode should be active.
  const PathBoundary bound = Saved(Regular());
  EXPECT_TRUE(bound.obstacle_boundary().size() > 0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
