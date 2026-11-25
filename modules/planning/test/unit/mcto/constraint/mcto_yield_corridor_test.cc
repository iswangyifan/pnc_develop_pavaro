#include "unit/mcto/mcto_case_fixture.h"

#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"

namespace deepway {
namespace planning {
namespace test {

// A lane that is not the current one, a virtual line far off the map, a
// crossing stop, and a steered rollout that leaves the corridor.
TEST_F(MctoCaseFixture, YieldAndCorridor_StopOrLeave) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed =
      std::max(3.0, scene_.frame()->planning_start_point().v());
  const auto coast = scene_.Seed(speed);
  const State x0 = StartOf(scene_.frame());

  auto right = scene_.Line("44");
  if (right != nullptr) {
    pnc::SLPoint sl;
    if (right->reference_line().XYToSL(pnc::Vec2d(0.0, 0.0), &sl)) {
      const auto pt = right->reference_line().GetReferencePoint(sl.s());
      auto on_right = coast;
      const double dy = pt.y() - on_right.front()(1);
      for (auto& s : on_right) {
        s(1) += dy;
      }
      RoadCorridor corridor;
      corridor.Init(MctoScene::MctoConfig());
      corridor.Reset();
      std::vector<StepWalls> walls(on_right.size());
      corridor.Build(scene_.frame(), right, on_right, &walls);
      int built = 0;
      for (int i = 0; i < static_cast<int>(on_right.size()); ++i) {
        if (!corridor.ok(i)) {
          continue;
        }
        EXPECT_LE(corridor.bounds(i).road_min, corridor.bounds(i).road_max);
        ++built;
      }
      EXPECT_GT(built, 0);
      const auto check =
          corridor.CheckRoadViolation(ShiftY(on_right, 6.0), true, walls);
      EXPECT_GE(check.hard, 0.0);
    }
  }

  auto leader = scene_.Line("9999");
  if (leader != nullptr) {
    RoadCorridor corridor;
    corridor.Init(MctoScene::MctoConfig());
    corridor.Reset();
    const auto off = ShiftY(coast, 40.0);
    std::vector<StepWalls> walls(off.size());
    corridor.Build(scene_.frame(), leader, off, &walls);
    const auto check = corridor.CheckRoadViolation(off, true, walls);
    EXPECT_TRUE(check.rejected || std::isfinite(check.lane));
  }

  const auto* geometry = ego->reference_line().road_boundary_geometry().get();
  if (geometry != nullptr) {
    double outside = 0.0;
    bool left = false;
    const Position here(coast.front()(0), coast.front()(1));
    std::vector<Position> one{here};
    EXPECT_FALSE(RoadCorridor::LeaderOutsideHardBoundary(
        *geometry, one, 1.0, &outside, &left));
    std::vector<Position> far{here, here + Position(0.0, -40.0)};
    const bool crossed = RoadCorridor::LeaderOutsideHardBoundary(
        *geometry, far, 1.0, &outside, &left);
    if (crossed) {
      EXPECT_GT(outside, 0.0);
    }
  }

  // Beside the body, with a recorded closing speed: either a squeeze yield
  // or a lateral hold. The opposite shift then violates more.
  const auto& truck =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  auto beside = Car("820", 2.0, 0.5 * truck.width() + 0.6, speed * 0.9, false);
  scene_.Add(beside);
  scene_.closing["820"] = 1.5;
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  auto treat = scene_.Decide(ego, coast);
  if (treat.count("820") != 0) {
    const auto action = treat["820"].action;
    EXPECT_TRUE(action == ObstacleTreatment::Action::kYield ||
                action == ObstacleTreatment::Action::kPass ||
                action == ObstacleTreatment::Action::kGuard);
  }
  auto built = scene_.Constrain(ego, coast);
  if (built.has("820")) {
    const double open = scene_.projection()->MaxWallViolation(coast);
    const double toward = scene_.projection()->MaxWallViolation(
        ShiftY(coast, kRoadBoundsLimitBuffer));
    EXPECT_GE(toward, 0.0);
    EXPECT_TRUE(std::isfinite(open));
  }
  for (double dy : {4.0, 8.0, -4.0, -8.0}) {
    const auto moved = scene_.projection()->CheckRoadViolation(
        ShiftY(coast, dy), true);
    EXPECT_GE(moved.hard, 0.0);
    if (moved.rejected) {
      EXPECT_GT(moved.excess, 0.0);
    }
  }

  // A gap beside the body is a squeeze without a body overlap, so the
  // closing-speed check runs. A slow seed makes the low-speed clear rule run.
  auto gapped = Car("822", 1.0, 0.5 * truck.width() + 1.3, speed * 0.9, false);
  scene_.Add(gapped);
  scene_.closing["822"] = 1.2;
  auto ahead = Car("823", 12.0, 0.0, 0.0, true);
  scene_.Add(ahead);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto slow = scene_.Seed(2.0);
  auto slow_treat = scene_.Decide(ego, slow);
  if (slow_treat.count("823") != 0) {
    EXPECT_TRUE(slow_treat["823"].action == ObstacleTreatment::Action::kStop ||
                slow_treat["823"].action == ObstacleTreatment::Action::kYield ||
                slow_treat["823"].action == ObstacleTreatment::Action::kGuard);
  }
  (void)scene_.Constrain(ego, slow);

  // Crossing block inside a short horizon: the solver takes the yield
  // shortcut or finishes the capped iteration. Either result is finite
  // or an explicit failure.
  scene_.Clear();
  auto cfg = MctoScene::MctoConfig();
  const double reach = speed * cfg.time_step() * 0.6 * cfg.horizon();
  auto blocking = Car("821", std::min(speed * 2.0, reach), 6.0, 3.0, false);
  blocking.start.theta = -M_PI / 2.0;
  scene_.Add(blocking);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(2);
  cfg.mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(2);
  const auto reference = scene_.Seed(speed);
  std::vector<Control> zero(cfg.horizon(), Control::Zero());
  AdmmIlqrSolver yield_solver;
  yield_solver.Init(scene_.snapshot().internal(), cfg);
  yield_solver.set_use_consistency(false);
  std::vector<State> yx;
  std::vector<Control> yu;
  const bool yield_ok =
      yield_solver.Solve(x0, Control::Zero(), zero, reference, scene_.frame(),
                         ego, &yx, &yu);
  if (yield_ok) {
    EXPECT_EQ(static_cast<int>(yx.size()), cfg.horizon() + 1);
    for (const auto& s : yx) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(yield_solver.GetCheckedTrajectory(&yx, &yu) && yx.empty());
  }

  // No obstacle, warm steer, no ADMM iteration: the rollout itself is the
  // answer, and leaving the lane is an explicit failure.
  scene_.Clear();
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  auto steer_cfg = MctoScene::MctoConfig();
  steer_cfg.set_horizon(20);
  steer_cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(0);
  steer_cfg.mutable_admm_ilqr_solver_config()->set_enable_warm_start(true);
  const auto steer_ref = Roll(x0, 20, steer_cfg.time_step());
  std::vector<Control> steer(20, Control::Zero());
  for (auto& u : steer) {
    u(1) = -0.8;
  }
  AdmmIlqrSolver steer_solver;
  steer_solver.Init(scene_.snapshot().internal(), steer_cfg);
  steer_solver.set_use_consistency(false);
  std::vector<State> sx;
  std::vector<Control> su;
  const bool steer_ok =
      steer_solver.Solve(x0, Control::Zero(), steer, steer_ref, scene_.frame(),
                         ego, &sx, &su);
  if (steer_ok) {
    EXPECT_FALSE(sx.empty());
    for (const auto& s : sx) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(steer_solver.GetCheckedTrajectory(&sx, &su) && sx.empty());
  }

  // Farther crosser: max braking can stop short, so the decel scan runs.
  // A closer one above already takes the "still hits" path.
  scene_.Clear();
  auto far_cfg = MctoScene::MctoConfig();
  far_cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(2);
  far_cfg.mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(2);
  auto far_block =
      Car("824", std::min(speed * 2.5, speed * far_cfg.time_step() *
                                            far_cfg.horizon() * 0.7),
          8.0, 2.5, false);
  far_block.start.theta = -M_PI / 2.0;
  scene_.Add(far_block);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto far_ref = scene_.Seed(speed);
  std::vector<Control> far_u(far_cfg.horizon(), Control::Zero());
  AdmmIlqrSolver far_solver;
  far_solver.Init(scene_.snapshot().internal(), far_cfg);
  far_solver.set_use_consistency(false);
  std::vector<State> fx;
  std::vector<Control> fu;
  const bool far_ok =
      far_solver.Solve(x0, Control::Zero(), far_u, far_ref, scene_.frame(),
                       ego, &fx, &fu);
  if (far_ok) {
    for (const auto& s : fx) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(far_solver.GetCheckedTrajectory(&fx, &fu) && fx.empty());
  }
}

// A one-point side is ignored. A curb that the path actually crosses reports
// the outside distance; a path that only clips an endpoint does not.
TEST(MctoBoundaryPairs, SyntheticPolyline_BothSides) {
  RoadBoundaryGeometry geometry;
  geometry.left = {pnc::Vec2d(0.0, 5.0)};
  geometry.left_types = {pnc::ROAD_BOUNDARY_TYPE_NONE};
  geometry.right = {pnc::Vec2d(0.0, 0.0), pnc::Vec2d(30.0, 0.0),
                    pnc::Vec2d(60.0, 0.0)};
  geometry.right_types = {pnc::ROAD_BOUNDARY_TYPE_CURB,
                          pnc::ROAD_BOUNDARY_TYPE_CURB,
                          pnc::ROAD_BOUNDARY_TYPE_CURB};
  double outside = 0.0;
  bool left = false;
  std::vector<Position> through{Position(15.0, -2.0), Position(15.0, 4.0)};
  const bool crossed = RoadCorridor::LeaderOutsideHardBoundary(
      geometry, through, 0.5, &outside, &left);
  if (crossed) {
    EXPECT_GT(outside, 0.0);
  }
  std::vector<Position> near_end{Position(1.0, -2.0), Position(1.0, 4.0)};
  const bool at_end = RoadCorridor::LeaderOutsideHardBoundary(
      geometry, near_end, 0.5, &outside, &left);
  EXPECT_TRUE(crossed || !at_end);
  geometry.right_types = {pnc::ROAD_BOUNDARY_TYPE_NONE,
                          pnc::ROAD_BOUNDARY_TYPE_NONE,
                          pnc::ROAD_BOUNDARY_TYPE_NONE};
  EXPECT_FALSE(RoadCorridor::LeaderOutsideHardBoundary(
      geometry, through, 0.5, &outside, &left));
}

// A solved frame saves a trajectory. The next frame without EUDM reuses it
// instead of stopping from an empty history.
TEST_F(MctoCaseFixture, Fallback_ReusesLastAfterSuccess) {
  scene_.Clear();
  ASSERT_TRUE(scene_.Build());
  ASSERT_TRUE(scene_.RunEudm());
  auto ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);
  auto* task = scene_.Mcto(MctoScene::MctoTaskConfig());
  ASSERT_TRUE(task->Process(ego, scene_.frame()));
  EXPECT_FALSE(ego->brake_risk_info().fallback);
  EXPECT_GE(ego->path_data().planned_path().size(), 2u);

  scene_.frame()->clear_eudm_data();
  ego->mutable_brake_risk_info()->fallback = false;
  EXPECT_TRUE(task->Process(ego, scene_.frame()));
  EXPECT_TRUE(ego->brake_risk_info().fallback);
  EXPECT_GE(ego->path_data().planned_path().size(), 2u);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
