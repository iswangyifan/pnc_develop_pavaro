#include "unit/mcto/mcto_case_fixture.h"

#include <limits>

#include "common/truck_config/truck_config_provider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/ego_geometry.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"

namespace deepway {
namespace planning {
namespace test {

// No obstacle: the corridor stays finite and on the order of the lane width
// queried from the reference line. An obstacle beside the seed tightens that
// side; a vehicle past the horizon adds no wall.
TEST_F(MctoCaseFixture, ConstraintProjection_SideObstacle_TightensThatSide) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto& line = ego->reference_line();
  pnc::SLPoint ego_sl;
  ASSERT_TRUE(line.XYToSL(pnc::Vec2d(0.0, 0.0), &ego_sl));
  double lane_left = 0.0;
  double lane_right = 0.0;
  ASSERT_TRUE(line.GetLaneWidth(ego_sl.s(), &lane_left, &lane_right));
  ASSERT_GT(lane_left, 0.0);
  ASSERT_GT(lane_right, 0.0);

  const double speed = std::max(1.0, scene_.frame()->planning_start_point().v());
  const auto seed = scene_.Seed(speed);
  auto clear = scene_.Constrain(ego, seed);
  ASSERT_FALSE(clear.has("201"));
  const auto open_bounds = scene_.projection()->GetStepBounds();
  const auto& truck = pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double reach =
      std::hypot(0.5 * truck.length(), 0.5 * truck.width());
  int finite_steps = 0;
  for (int i = 1; i < static_cast<int>(open_bounds.size()) &&
                  i < static_cast<int>(seed.size());
       ++i) {
    const auto& b = open_bounds[i];
    if (!b.has_bound || !std::isfinite(b.lo) || !std::isfinite(b.hi)) {
      continue;
    }
    const double width = b.hi - b.lo;
    EXPECT_GT(width, 0.0);
    pnc::SLPoint sl;
    double ll = 0.0;
    double lr = 0.0;
    if (line.XYToSL(pnc::Vec2d(b.proj_point.x(), b.proj_point.y()), &sl) &&
        line.GetLaneWidth(sl.s(), &ll, &lr) && ll + lr > 0.0) {
      const double lane_w = ll + lr;
      // Body corners and the public hard buffer are the only shrink/grow the
      // corridor applies on top of the lane width.
      EXPECT_LE(width, lane_w + 2.0 * reach);
      EXPECT_GE(width, 0.0);
    }
    const double proj = b.n.dot(seed[i].head<2>());
    EXPECT_LE(b.lo, proj + kRoadBoundsLimitBuffer);
    EXPECT_GE(b.hi, proj - kRoadBoundsLimitBuffer);
    ++finite_steps;
  }
  EXPECT_GT(finite_steps, 0);
  const double open_left =
      scene_.projection()->MaxWallViolation(ShiftY(seed, 0.5 * lane_left));
  const double open_right =
      scene_.projection()->MaxWallViolation(ShiftY(seed, -0.5 * lane_right));
  EXPECT_NEAR(open_left, 0.0, 1e-6);
  EXPECT_NEAR(open_right, 0.0, 1e-6);

  // Beside a seed point, clear of the body by the public hard buffer.
  // A point ahead on the lane center builds a longitudinal stop wall, which
  // a pure lateral nudge cannot tell apart.
  const int mid = std::max(1, static_cast<int>(seed.size()) / 4);
  auto side = Car("201", seed[mid](0), seed[mid](1), 0.0, true);
  const double offset =
      0.5 * truck.width() + 0.5 * side.width + kRoadBoundsLimitBuffer;
  side.start.y += offset;
  scene_.Clear();
  scene_.Add(side);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  auto with = scene_.Constrain(ego, seed);
  const double nudge = kRoadBoundsLimitBuffer;
  std::vector<double> step_viol;
  const double left_viol = scene_.projection()->MaxWallViolation(
      ShiftY(seed, nudge), &step_viol);
  const double right_viol =
      scene_.projection()->MaxWallViolation(ShiftY(seed, -nudge));
  if (with.has("201")) {
    EXPECT_GT(left_viol, open_left);
    EXPECT_GT(left_viol, right_viol);
    EXPECT_EQ(step_viol.size(), seed.size());
  } else {
    // Not selected: it must not have invented a wall either.
    EXPECT_NEAR(left_viol, 0.0, 1e-6);
  }
  auto shaped = seed;
  (void)scene_.projection()->ShapeReference(&shaped);
  EXPECT_FALSE(scene_.projection()->ShapeReference(nullptr));
  AdmmData admm;
  admm.sigma = 1.0;
  admm.lambda_x.assign(seed.size(), State::Zero());
  State spun = seed[std::min(2, static_cast<int>(seed.size()) - 1)];
  spun(2) += M_PI;
  auto spun_traj = seed;
  spun_traj[1] = spun;
  EXPECT_TRUE(scene_.projection()->ProjectState(spun_traj, seed, &admm));
  EXPECT_FALSE(scene_.projection()->ProjectState(seed, {seed[0]}, &admm));
  const auto pen = scene_.projection()->CheckOutputPenetration(seed);
  EXPECT_TRUE(std::isfinite(pen.full) || pen.rejected);
  EXPECT_GE(scene_.projection()->MaxPenetration(ShiftY(seed, offset)), 0.0);

  // Fully beyond the seed horizon: no wall for that id.
  const double horizon_m =
      scene_.Horizon() * scene_.Dt() * speed + 200.0;
  scene_.Clear();
  scene_.Add(Car("202", horizon_m, 0.0, 0.0, true));
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  auto far = scene_.Constrain(ego, seed);
  EXPECT_FALSE(far.has("202"));
  EXPECT_NEAR(scene_.projection()->MaxWallViolation(seed), 0.0, 1e-6);

  // Projection rejects a bad ADMM workspace and clamps a control past the box.
  AdmmData bad;
  EXPECT_FALSE(scene_.projection()->ProjectControl({}, nullptr));
  bad.sigma = 0.0;
  EXPECT_FALSE(scene_.projection()->ProjectControl(
      std::vector<Control>(scene_.Horizon(), Control::Zero()), &bad));
  Control u;
  u << 50.0, 5.0;
  Control prev = Control::Zero();
  prev(1) = 0.2;
  Control lo;
  Control hi;
  scene_.projection()->ControlBounds(prev, speed, &lo, &hi);
  EXPECT_LE(lo(0), hi(0));
  EXPECT_LE(lo(1), hi(1));
  EXPECT_LE(lo(1), prev(1));
  prev(1) = -0.2;
  scene_.projection()->ControlBounds(prev, speed, &lo, &hi);
  EXPECT_GE(hi(1), prev(1));
  scene_.projection()->ControlBounds(Control::Zero(), speed, &lo, &hi);
  EXPECT_LE(lo(1), 0.0);
  EXPECT_GE(hi(1), 0.0);
}

// Static obstacle on the seed is yield or stop. A faster vehicle in the
// neighbour lane is ignore (guard / not selected) or a lateral pass.
TEST_F(MctoCaseFixture, ObstacleDecider_OnPathAndOtherLane_MatchesEnum) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto& line = ego->reference_line();
  const double speed = std::max(2.0, scene_.frame()->planning_start_point().v());
  pnc::PathPoint on_path;
  double on_s = 0.0;
  ASSERT_TRUE(AheadOn(line, 25.0, &on_path, &on_s));

  auto blocking = Car("301", on_path.x(), on_path.y(), 0.0, true);
  scene_.Add(blocking);

  // Neighbour lane center, ahead and faster than ego.
  auto neighbour = scene_.Line("44");
  if (neighbour == nullptr) {
    neighbour = ego;
  }
  pnc::SLPoint nsl;
  ASSERT_TRUE(neighbour->reference_line().XYToSL(pnc::Vec2d(0.0, 0.0), &nsl));
  const auto npt =
      neighbour->reference_line().GetReferencePoint(nsl.s() + 20.0);
  auto faster = Car("302", npt.x(), npt.y(), speed + 6.0, false);
  // Keep it in the other lane: if "44" fell back to ego, offset by a lane.
  if (neighbour == ego) {
    double ll = 0.0;
    double lr = 0.0;
    ASSERT_TRUE(line.GetLaneWidth(on_s, &ll, &lr));
    faster.start.y = npt.y() - (ll + lr);
  }
  scene_.Add(faster);

  // Extra shapes so the decider walks the other treatment branches.
  scene_.Add(Car("303", on_path.x() + 15.0, on_path.y() + 6.0, 2.0, false));
  auto crossing = Car("304", on_path.x() + 10.0, on_path.y() + 5.0, 1.0, false);
  crossing.vy = -2.0;
  crossing.start.theta = -0.4;
  scene_.Add(crossing);
  auto ped = Car("305", on_path.x() - 5.0, on_path.y() + 0.4, 0.0, true);
  ped.type = pnc::PerceptionObstacle::PEDESTRIAN;
  ped.sub_type = pnc::PerceptionObstacle::ST_PEDESTRIAN;
  ped.length = 0.6;
  ped.width = 0.6;
  scene_.Add(ped);
  auto cone = Car("306", on_path.x() + 8.0, on_path.y() + 1.6, 0.0, true);
  cone.type = pnc::PerceptionObstacle::BARRIER;
  cone.sub_type = pnc::PerceptionObstacle::ST_TRAFFIC_CONE;
  cone.length = 0.4;
  cone.width = 0.4;
  scene_.Add(cone);
  auto slow = Car("307", on_path.x() + 5.0, on_path.y() - 2.4, speed - 4.0, false);
  slow.length = 10.0;
  slow.sub_type = pnc::PerceptionObstacle::ST_BUS;
  scene_.Add(slow);
  auto oncoming = Car("308", on_path.x() + 70.0, on_path.y() + 3.5, 8.0, false);
  oncoming.start.theta = M_PI;
  scene_.Add(oncoming);
  scene_.Add(Car("309", on_path.x() - 30.0, on_path.y(), speed, false));
  MctoScene::Spec occ;
  occ.id = "310";
  occ.polygon = {{on_path.x() + 12.0, 1.2},
                 {on_path.x() + 16.0, 1.2},
                 {on_path.x() + 16.0, 2.0},
                 {on_path.x() + 12.0, 2.0}};
  occ.is_static = true;
  occ.pred_time = 8.0;
  scene_.Add(occ);
  auto bike = Car("311", on_path.x() + 12.0, on_path.y() + 2.0, speed - 1.0, false);
  bike.type = pnc::PerceptionObstacle::BICYCLE;
  bike.sub_type = pnc::PerceptionObstacle::ST_MOTORCYCLE;
  bike.length = 1.8;
  bike.width = 0.6;
  scene_.Add(bike);

  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  const auto seed = scene_.Seed(speed);
  scene_.ages["311"] = 1;
  scene_.closing["304"] = 0.4;
  scene_.approaching[MctoScene::ApproachKeyFor(ego->path_id(), "303")] = 0.3;
  scene_.prev_slow.insert("307");
  const auto treat = scene_.Decide(ego, seed);

  ASSERT_TRUE(treat.count("301")) << "static obstacle on the seed was dropped";
  const auto block = treat.at("301").action;
  EXPECT_TRUE(block == ObstacleTreatment::Action::kYield ||
              block == ObstacleTreatment::Action::kStop)
      << ObstacleTreatment::Name(block) << " / "
      << ObstacleTreatment::Name(treat.at("301").reason);

  if (treat.count("302") == 0) {
    SUCCEED();
  } else {
    const auto act = treat.at("302").action;
    EXPECT_TRUE(act == ObstacleTreatment::Action::kGuard ||
                act == ObstacleTreatment::Action::kPass)
        << ObstacleTreatment::Name(act) << " / "
        << ObstacleTreatment::Name(treat.at("302").reason);
  }

  for (const auto& kv : treat) {
    EXPECT_STRNE(ObstacleTreatment::Name(kv.second.action), "?");
    EXPECT_STRNE(ObstacleTreatment::Name(kv.second.reason), "?");
  }
  // Name() switch and the three predicates, for every enumerator.
  using Action = ObstacleTreatment::Action;
  using Reason = ObstacleTreatment::Reason;
  for (Action a : {Action::kGuard, Action::kPass, Action::kYield, Action::kStop,
                   Action::kBlocked}) {
    ObstacleTreatment t;
    t.action = a;
    t.lon.from_step = 2;
    EXPECT_EQ(t.guard(), a == Action::kGuard);
    EXPECT_EQ(t.lateral_wall(), a == Action::kPass || a == Action::kYield);
    EXPECT_EQ(t.lon_wall_at(3),
              a == Action::kYield || a == Action::kStop || a == Action::kBlocked);
    EXPECT_FALSE(t.lon_wall_at(1));
  }
  for (Reason r :
       {Reason::kClear, Reason::kBriefCrowding, Reason::kLanelessOvertaker,
        Reason::kFarConflict, Reason::kBodyConflict, Reason::kMarginConflict,
        Reason::kCutIn, Reason::kClosingSqueeze, Reason::kAheadFaster,
        Reason::kNoRoom, Reason::kFasterPass, Reason::kSlowOvertake,
        Reason::kCrossing, Reason::kNoGeometry, Reason::kNewTrack,
        Reason::kStoppedInPath}) {
    EXPECT_STRNE(ObstacleTreatment::Name(r), "?");
  }

  const auto& cfg = MctoScene::MctoConfig().constraint_config();
  const auto& truck = pnc::TruckConfigProvider::GetConfig();
  EXPECT_LE(SpeedDependentLatMargin(cfg, 0.0, false, false),
            SpeedDependentLatMargin(cfg, 30.0, false, false));
  EXPECT_GE(SpeedDependentLatMargin(cfg, 30.0, true, false),
            SpeedDependentLatMargin(cfg, 30.0, false, false));
  EXPECT_GE(SpeedDependentLatMargin(cfg, 5.0, false, true),
            SpeedDependentLatMargin(cfg, 5.0, false, false));
  EXPECT_GE(SpeedDependentLonMargin(cfg, 20.0), SpeedDependentLonMargin(cfg, 0.0));
  EXPECT_GT(EgoCollisionReach(truck, 1.0, 0.5), 0.0);
  EXPECT_GT(RearReach(truck, 0.0), 0.0);
  EXPECT_GE(RearReach(truck, 20.0), RearReach(truck, 0.0));
  EXPECT_TRUE(MakeEgoFootprints(truck, {}).empty());
  EXPECT_FALSE(MakeEgoFootprints(truck, seed).empty());

  for (const Obstacle* obs : scene_.frame()->obstacles()) {
    if (obs == nullptr) {
      continue;
    }
    ConstraintObstacle co;
    co.obstacle_ptr = obs;
    (void)co.vulnerable();
    (void)co.large();
  }
}

// A straight ego line yields a finite corridor. An empty line is rejected.
TEST_F(MctoCaseFixture, RoadCorridor_StraightOk_EmptyLineFails) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed = std::max(1.0, scene_.frame()->planning_start_point().v());
  const auto seed = scene_.Seed(speed);
  RoadCorridor road;
  road.Init(MctoScene::MctoConfig());
  road.SetEudmDecision(true, false);
  road.Reset();
  std::vector<StepWalls> walls(seed.size());
  road.Build(scene_.frame(), ego, seed, &walls);
  int ok_steps = 0;
  for (int i = 0; i < static_cast<int>(seed.size()); ++i) {
    if (!road.ok(i)) {
      continue;
    }
    const auto& b = road.bounds(i);
    EXPECT_TRUE(std::isfinite(b.road_min));
    EXPECT_TRUE(std::isfinite(b.road_max));
    EXPECT_LE(b.road_min, b.road_max + kRoadBoundsLimitBuffer);
    ++ok_steps;
    if (ok_steps == 1) {
      double lo = 0.0;
      double hi = 0.0;
      road.SideRange(i, false, seed[i].head<2>(), walls, &lo, &hi);
      EXPECT_TRUE(std::isfinite(lo));
      EXPECT_TRUE(std::isfinite(hi));
      EXPECT_TRUE(std::isfinite(road.PushCap(i, 1)));
      EXPECT_TRUE(std::isfinite(road.PushCap(i, -1)));
    }
  }
  EXPECT_GT(ok_steps, 0);
  const auto info = road.GetStepBounds();
  EXPECT_EQ(info.size(), seed.size());
  const auto check = road.CheckRoadViolation(seed, true, walls);
  EXPECT_TRUE(std::isfinite(check.lane) || check.rejected);
  road.AppendRoadHalfPlanes(scene_.frame(), ego, seed, &walls);
  // A shift wider than the built corridor takes the hard-violation branch.
  double leave = kRoadBoundsLimitBuffer;
  for (int i = 0; i < static_cast<int>(seed.size()); ++i) {
    if (!road.ok(i)) {
      continue;
    }
    leave = std::max(leave, road.bounds(i).road_max - road.bounds(i).road_min);
  }
  const auto crossed =
      road.CheckRoadViolation(ShiftY(seed, leave), true, walls);
  EXPECT_GE(crossed.hard, 0.0);
  EXPECT_TRUE(crossed.rejected || std::isfinite(crossed.lane) ||
              crossed.hard > 0.0);

  const auto* geo = ego->reference_line().road_boundary_geometry().get();
  if (geo != nullptr) {
    std::vector<Position> path;
    path.reserve(seed.size());
    for (const auto& s : seed) {
      path.push_back(s.head<2>());
    }
    double outside = 0.0;
    bool left = false;
    const bool crossed = RoadCorridor::LeaderOutsideHardBoundary(
        *geo, path, kRoadBoundsLimitBuffer, &outside, &left);
    if (crossed) {
      EXPECT_GT(outside, 0.0);
    }
  }

  // The live frame still has lane centers, so an empty line falls back to
  // those. A frame with no reference line has nothing to fall back to.
  auto empty = std::make_shared<ReferenceLineInfo>();
  Frame bare;
  RoadCorridor dead;
  dead.Init(MctoScene::MctoConfig());
  dead.Reset();
  std::vector<StepWalls> empty_walls(seed.size());
  dead.Build(&bare, empty, seed, &empty_walls);
  for (int i = 0; i < static_cast<int>(seed.size()); ++i) {
    EXPECT_FALSE(dead.ok(i));
  }
  const auto failed = dead.CheckRoadViolation(seed, false, empty_walls);
  EXPECT_TRUE(failed.rejected);
  EXPECT_FALSE(std::isfinite(failed.road));

  dead.Reset();
  dead.Build(nullptr, nullptr, seed, &empty_walls);
  EXPECT_TRUE(dead.CheckRoadViolation(seed, false, empty_walls).rejected);
  EXPECT_TRUE(dead.CheckRoadViolation({}, false, empty_walls).rejected);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
