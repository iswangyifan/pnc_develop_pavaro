#include "unit/mcto/mcto_case_fixture.h"

#include <limits>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_config/truck_config_provider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/constraint_params.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/cost_function.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/visualization/debug_visualization.h"

namespace deepway {
namespace planning {
namespace test {

class MctoBranchPairs : public MctoCaseFixture {
 protected:
  static pnc::TaskConfig ShortTask() {
    pnc::TaskConfig cfg = MctoScene::MctoTaskConfig();
    auto* m = cfg.mutable_multi_candi_traj_optimizer_config();
    m->set_horizon(8);
    m->mutable_admm_ilqr_solver_config()->set_max_admm_iter(4);
    m->mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(6);
    return cfg;
  }
};

// Squeeze, a cross-heading block, a short solver that either converges or
// fails, and both sides of the projection / cost size checks.
TEST_F(MctoBranchPairs, ConstraintAndSolver) {
  const bool saved_poly = FLAGS_use_polygon_for_sized_obstacle;
  FLAGS_use_polygon_for_sized_obstacle = true;

  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed =
      std::max(3.0, scene_.frame()->planning_start_point().v());
  const auto coast = scene_.Seed(speed);
  const auto& truck =
      pnc::TruckConfigProvider::GetConfig().tractor_config();
  const double body = 0.5 * truck.width() + 0.95;

  // Alongside, just outside the body: a lateral wall, and a squeeze if the
  // gap is inside the margin.
  auto squeeze = Car("801", 1.5, body + kRoadBoundsLimitBuffer, speed * 0.8,
                     false);
  scene_.Add(squeeze);
  auto slow = Car("802", 4.0, -(body + 1.2), speed - 3.0, false);
  scene_.Add(slow);
  scene_.prev_slow.insert("802");

  auto faster = Car("803", 28.0, 2.0, speed + 4.0, false);
  scene_.Add(faster);

  // Same placement the decider classifies as a no-room stop.
  auto blocking = Car("804", speed * 2.0, 3.0 * 2.0, 3.0, false);
  blocking.start.theta = -M_PI / 2.0;
  scene_.Add(blocking);

  const double horizon_t = scene_.Horizon() * scene_.Dt();
  const double brake = speed / std::max(scene_.Dt(), 0.4 * horizon_t);
  const auto stopping = scene_.Seed(speed, -brake);
  auto parked = Car("805", 0.15 * speed * horizon_t, 0.0, 0.0, true);
  scene_.Add(parked);

  auto oncoming = Car(
      "806", FLAGS_longitudinal_range_oncoming_vehicle + 5.0, 8.0, 8.0, false);
  oncoming.start.theta = M_PI;
  scene_.Add(oncoming);
  auto bike = Car("807", FLAGS_longitudinal_range_oncoming_vehicle, 10.0, 5.0,
                  false);
  bike.start.theta = M_PI;
  bike.type = pnc::PerceptionObstacle::BICYCLE;
  scene_.Add(bike);

  auto tiny = Car("808", -12.0, 0.0, 0.0, true);
  tiny.length = 0.4;
  tiny.width = 0.4;
  scene_.Add(tiny);

  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  EXPECT_LT(stopping.back()(3), kStationarySpeed);

  auto coast_treat = scene_.Decide(ego, coast);
  if (coast_treat.count("804") != 0) {
    EXPECT_EQ(coast_treat["804"].action, ObstacleTreatment::Action::kStop);
    EXPECT_EQ(coast_treat["804"].reason, ObstacleTreatment::Reason::kNoRoom);
  }
  if (coast_treat.count("801") != 0) {
    const auto action = coast_treat["801"].action;
    EXPECT_TRUE(action == ObstacleTreatment::Action::kPass ||
                action == ObstacleTreatment::Action::kYield ||
                action == ObstacleTreatment::Action::kGuard);
  }
  if (coast_treat.count("803") != 0) {
    EXPECT_EQ(coast_treat["803"].reason, ObstacleTreatment::Reason::kAheadFaster);
  }

  auto built = scene_.Constrain(ego, coast);
  const double open =
      scene_.projection()->MaxWallViolation(coast);
  const double toward = scene_.projection()->MaxWallViolation(
      ShiftY(coast, kRoadBoundsLimitBuffer));
  const double away = scene_.projection()->MaxWallViolation(
      ShiftY(coast, -kRoadBoundsLimitBuffer));
  if (built.has("801")) {
    EXPECT_GT(toward, away);
    EXPECT_GE(toward, open);
  }
  auto drifted = coast;
  for (int i = 0; i < static_cast<int>(drifted.size()); ++i) {
    drifted[i](1) +=
        0.05 * static_cast<double>(i);
  }
  EXPECT_FALSE(scene_.projection()->ShapeReference(nullptr));
  const bool shaped = scene_.projection()->ShapeReference(&drifted);
  if (shaped) {
    for (const auto& s : drifted) {
      EXPECT_TRUE(s.allFinite());
    }
  }
  scene_.projection()->UpdateHardBoundaryPlanes(ShiftY(coast, 6.0));
  auto outside = ShiftY(coast, 6.0);
  (void)scene_.projection()->ShapeReference(&outside);
  const auto road_check =
      scene_.projection()->CheckRoadViolation(ShiftY(coast, 12.0), true);
  EXPECT_GE(road_check.hard, 0.0);
  if (road_check.rejected) {
    EXPECT_GT(road_check.excess, 0.0);
  }

  auto leader = scene_.Line("9999");
  if (leader != nullptr) {
    RoadCorridor corridor;
    corridor.Init(MctoScene::MctoConfig());
    corridor.Reset();
    std::vector<StepWalls> walls(coast.size());
    const auto off = ShiftY(coast, 15.0);
    corridor.Build(scene_.frame(), leader, off, &walls);
    const auto failed = corridor.CheckRoadViolation(off, true, walls);
    if (failed.rejected) {
      EXPECT_GT(failed.excess, 0.0);
    } else {
      EXPECT_TRUE(std::isfinite(failed.road));
    }
    for (int i = 0; i < static_cast<int>(off.size()); ++i) {
      if (!corridor.ok(i)) {
        continue;
      }
      EXPECT_LE(corridor.bounds(i).road_min,
                corridor.bounds(i).road_max + kRoadBoundsLimitBuffer);
    }
  }

  auto stop_treat = scene_.Decide(ego, stopping);
  if (stop_treat.count("805") != 0) {
    EXPECT_TRUE(stop_treat["805"].action == ObstacleTreatment::Action::kStop ||
                stop_treat["805"].action == ObstacleTreatment::Action::kYield);
  }

  // Short horizon: an on-path stop takes the yield shortcut; a beside
  // obstacle with adaptive sigma takes the stall path. Either may fail.
  auto cfg = MctoScene::MctoConfig();
  cfg.set_horizon(8);
  cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(4);
  cfg.mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(4);
  cfg.mutable_admm_ilqr_solver_config()->set_enable_adjust_sigma(true);
  const State x0 = StartOf(scene_.frame());
  const auto reference = Roll(x0, 8, cfg.time_step());
  Control u_prev = Control::Zero();
  std::vector<Control> steer(8, Control::Zero());
  for (auto& u : steer) {
    u(1) = -0.3;
  }
  AdmmIlqrSolver beside;
  beside.Init(scene_.snapshot().internal(), cfg);
  beside.set_use_consistency(false);
  std::vector<State> opt_x;
  std::vector<Control> opt_u;
  const bool beside_ok =
      beside.Solve(x0, u_prev, steer, reference, scene_.frame(), ego, &opt_x,
                   &opt_u);
  if (beside_ok) {
    EXPECT_FALSE(opt_x.empty());
    for (const auto& s : opt_x) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(beside.GetCheckedTrajectory(&opt_x, &opt_u) && opt_x.empty());
  }

  auto shifted = reference;
  for (auto& s : shifted) {
    s(1) -= 10.0;
  }
  AdmmIlqrSolver offroad;
  offroad.Init(scene_.snapshot().internal(), cfg);
  offroad.set_use_consistency(false);
  const bool off_ok =
      offroad.Solve(x0, u_prev, steer, shifted, scene_.frame(), ego, nullptr,
                    nullptr);
  if (off_ok) {
    EXPECT_TRUE(std::isfinite(offroad.GetFinalCost()));
  }

  CostFunction cost_fn;
  cost_fn.Init(cfg.trajectory_weights());
  double cost = 0.0;
  AdmmData admm;
  admm.sigma = 1.0;
  const int n = 4;
  std::vector<State> xs(n + 1, x0);
  std::vector<Control> us(n, Control::Zero());
  admm.z_x = xs;
  admm.z_u = us;
  admm.lambda_x.assign(n + 1, State::Zero());
  admm.lambda_u.assign(n, Control::Zero());
  EXPECT_FALSE(cost_fn.ComputeTotalCost({}, xs, us, u_prev, admm, n, {},
                                        &cost));
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, {x0}, us, u_prev, admm, n, {},
                                        &cost));
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, {}, u_prev, admm, n, {},
                                        &cost));
  admm.z_x.clear();
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                        &cost));
  admm.z_x = xs;
  admm.z_u.clear();
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                        &cost));
  admm.z_u = us;
  admm.lambda_x.clear();
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                        &cost));
  admm.lambda_x.assign(n + 1, State::Zero());
  admm.lambda_u.clear();
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                        &cost));
  admm.lambda_u.assign(n, Control::Zero());
  EXPECT_FALSE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {{}},
                                        &cost));
  // One step weight leaves later steps on the default matrices.
  cost_fn.SetStepWeights({cfg.trajectory_weights()});
  EXPECT_TRUE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                       &cost));
  EXPECT_TRUE(std::isfinite(cost));
  std::vector<TrajectoryWeights> full(n + 1, cfg.trajectory_weights());
  cost_fn.SetStepWeights(full);
  EXPECT_TRUE(cost_fn.ComputeTotalCost(xs, xs, us, u_prev, admm, n, {},
                                       &cost));
  GradientX lx = GradientX::Zero();
  GradientU lu = GradientU::Zero();
  HessianXX lxx = HessianXX::Zero();
  HessianUU luu = HessianUU::Zero();
  HessianUX lux = HessianUX::Zero();
  StepAdmmData step_admm(admm.sigma, x0, Control::Zero(), State::Zero(),
                         Control::Zero());
  cost_fn.ComputeDerivatives(-1, x0, x0, Control::Zero(), u_prev, step_admm,
                             LateralAnchor(), &lx, &lu, &lxx, &luu, &lux);
  cost_fn.ComputeDerivatives(n + 3, x0, x0, Control::Zero(), u_prev, step_admm,
                             LateralAnchor(), &lx, &lu, &lxx, &luu, &lux);
  EXPECT_TRUE(lx.allFinite());
  EXPECT_TRUE(lu.allFinite());

  std::vector<State> nan_states = coast;
  if (!nan_states.empty()) {
    nan_states[0](0) = std::numeric_limits<double>::quiet_NaN();
  }
  DrawEudmMctoDebugInfo(scene_.snapshot().internal(), nan_states,
                        scene_.frame(), "nan");
  DrawMctoDebugInfo(scene_.snapshot().internal(), nan_states, ego, {}, {},
                    scene_.Dt());
  DrawEudmTopCandidatesDebugInfo(scene_.snapshot().internal(), nullptr, 2);

  FLAGS_use_polygon_for_sized_obstacle = saved_poly;
}

// Repeated frames promote a closing vehicle. A backup-only EUDM future and a
// chart-backed path-speed pass cover the degrade and debug branches.
TEST_F(MctoBranchPairs, DegradeAndSelect) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed =
      std::max(3.0, scene_.frame()->planning_start_point().v());

  auto tiny = Car("808", -15.0, 0.2, 0.0, true);
  tiny.length = 0.4;
  tiny.width = 0.4;
  scene_.Add(tiny);
  auto keeper = Car("809", 10.0, 0.0, speed, false);
  scene_.Add(keeper);
  // On the left, moving toward the ego lane. Three frames promote it.
  auto closer = Car("810", 8.0, 3.0, speed, false);
  closer.vy = -1.0;
  scene_.Add(closer);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);

  const auto keep = scene_.Seed(speed);
  auto leaving = ShiftY(keep, 3.5);
  std::vector<Control> calm(keep.size() > 0 ? keep.size() - 1 : 0,
                            Control::Zero());
  auto pack = [&](const std::vector<State>& states, const std::string& lane) {
    EvaluatorCandidate c;
    c.lane_id = lane;
    c.states = states;
    c.controls = calm;
    c.reference = keep;
    c.eudm_cost = 1.0;
    c.cost = std::numeric_limits<double>::infinity();
    return c;
  };
  auto leader = scene_.Line("9999");
  std::vector<EvaluatorCandidate> pair;
  pair.push_back(pack(keep, ego->path_id()));
  pair.push_back(pack(leaving, leader ? leader->path_id() : ego->path_id()));
  if (leader != nullptr) {
    auto on_line = keep;
    pnc::SLPoint origin;
    if (leader->reference_line().XYToSL(pnc::Vec2d(0.0, 0.0), &origin)) {
      for (int i = 0; i < static_cast<int>(on_line.size()); ++i) {
        const auto pt = leader->reference_line().GetReferencePoint(
            origin.s() + speed * i * scene_.Dt());
        on_line[i](0) = pt.x();
        on_line[i](1) = pt.y();
        on_line[i](2) = pt.theta();
      }
      // A point the leader line cannot project leaves a NaN in the profile.
      if (on_line.size() > 4) {
        on_line[4](0) = 1.0e8;
        on_line[4](1) = 1.0e8;
      }
      pair[0] = pack(on_line, leader->path_id());
    }
  }
  TrajectoryEvaluator evaluator;
  auto eval_cfg = MctoScene::MctoConfig();
  eval_cfg.set_evaluator_use_eudm_prediction(false);
  evaluator.Init(eval_cfg);
  const int best = evaluator.Evaluate(
      scene_.frame(), ego, scene_.frame()->obstacles(),
      leader ? leader->path_id() : "", speed, nullptr,
      /*is_lane_cruise=*/false, &pair);
  EXPECT_GE(best, -1);
  if (best >= 0) {
    EXPECT_TRUE(std::isfinite(pair[best].cost));
    for (int i = 0; i < static_cast<int>(pair.size()); ++i) {
      if (i == best) {
        continue;
      }
      EXPECT_GE(pair[i].cost, pair[best].cost);
    }
  }

  auto* task = scene_.Mcto(ShortTask());
  bool saw_fallback = false;
  for (int i = 0; i < 4; ++i) {
    ego->mutable_brake_risk_info()->fallback = false;
    const bool ok = task->Process(ego, scene_.frame());
    if (ok && ego->brake_risk_info().fallback) {
      saw_fallback = true;
      EXPECT_GE(ego->path_data().planned_path().size(), 2u);
    }
  }
  EXPECT_TRUE(saw_fallback);

  ASSERT_TRUE(scene_.RunEudm());
  ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);
  auto* eudm = scene_.frame()->mutable_eudm_data();
  if (eudm != nullptr) {
    for (int i = 0; i < eudm->opt_future_size(); ++i) {
      eudm->mutable_opt_future(i)->set_cost(
          std::numeric_limits<double>::quiet_NaN());
    }
  }
  auto* backup_task = scene_.Mcto(ShortTask());
  ego->mutable_brake_risk_info()->fallback = false;
  const bool backup_ok = backup_task->Process(ego, scene_.frame());
  if (backup_ok) {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().size() >= 2u);
  }

  auto* debug = scene_.snapshot().internal()->mutable_debug_info();
  for (const char* title :
       {"s-theta", "s-kappa", "x-y", "v-t", "a-t", "jerk-t"}) {
    debug->add_charts()->set_title(title);
  }
  auto post = ShortTask();
  post.mutable_multi_candi_traj_optimizer_config()->set_optimization_mode(
      MultiCandiTrajOptimizerConfig::TRACK_PATH_SPEED_POST_OPT);
  auto* shift = scene_.snapshot().internal()->mutable_planning_status()
                    ->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.5);
  const State x0 = StartOf(scene_.frame());
  std::vector<pnc::PathPoint> path;
  for (int i = 0; i <= 30; ++i) {
    pnc::PathPoint pt;
    pt.set_s(i * speed * 0.2);
    pt.set_x(x0(0) + i * speed * 0.2);
    pt.set_y(x0(1));
    pt.set_theta(x0(2));
    pt.set_kappa(0.0);
    path.push_back(pt);
  }
  ego->mutable_path_data()->set_planned_path(path);
  ego->mutable_speed_data()->clear();
  for (int i = 0; i <= 30; ++i) {
    ego->mutable_speed_data()->AppendSpeedPoint(i * 0.2, path[i].s(), speed,
                                                0.0, 0.0);
  }
  auto* post_task = scene_.Mcto(post);
  EXPECT_TRUE(post_task->Process(ego, scene_.frame()));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
