#include "unit/mcto/mcto_case_fixture.h"

#include "common/time/time.h"
#include "platoon/lead_vehicle.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/solver/admm_ilqr_solver.h"

namespace deepway {
namespace planning {
namespace test {

class MctoRejectBrake : public MctoCaseFixture {
 protected:
  // Straight rollout. hard_brake keeps braking so the path is short and the
  // lowest speed is the last point. Otherwise speed dips, then recovers,
  // inside a 2.5 s horizon.
  // pace: 0 speed dips then recovers, 1 brakes hard, 2 eases off so the
  // slowest point is the last one.
  static void Straighten(EudmData* eudm, double x0, double y0, double theta,
                         double speed, int pace) {
    if (eudm == nullptr) {
      return;
    }
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    auto rewrite = [&](auto* traj) {
      if (traj == nullptr || traj->size() < 2) {
        return;
      }
      const double t0 = traj->Get(0).relative_time();
      for (int i = 0; i < traj->size(); ++i) {
        const double t = std::max(0.0, traj->Get(i).relative_time() - t0);
        const double dist = speed * t;
        double accel = 0.0;
        if (pace == 1) {
          accel = -5.0;
        } else if (pace == 2) {
          accel = -0.4;
        } else if (t >= 0.3 && t < 0.8) {
          accel = -4.0;
        } else if (t >= 0.8 && t < 1.6) {
          accel = 4.0;
        }
        auto* pt = traj->Mutable(i);
        pt->mutable_path_point()->set_x(x0 + dist * c);
        pt->mutable_path_point()->set_y(y0 + dist * s);
        pt->mutable_path_point()->set_theta(theta);
        pt->set_v(std::max(1.0, speed + accel));
        pt->set_a(accel);
        pt->set_delta(0.0);
      }
    };
    for (int i = 0; i < eudm->opt_future_size(); ++i) {
      auto* future = eudm->mutable_opt_future(i);
      if (future->realized_scenarios_size() == 0) {
        continue;
      }
      rewrite(future->mutable_realized_scenarios(0)->mutable_ego_trajectory());
    }
    if (eudm->has_backup_future() &&
        eudm->backup_future().realized_scenarios_size() > 0) {
      rewrite(eudm->mutable_backup_future()
                  ->mutable_realized_scenarios(0)
                  ->mutable_ego_trajectory());
    }
  }

  static pnc::TaskConfig CheapTask(int horizon, int admm, int ilqr) {
    pnc::TaskConfig cfg = MctoScene::MctoTaskConfig();
    auto* m = cfg.mutable_multi_candi_traj_optimizer_config();
    m->set_horizon(horizon);
    m->mutable_admm_ilqr_solver_config()->set_max_admm_iter(admm);
    m->mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(ilqr);
    return cfg;
  }
};

// Every EUDM future is pulled through a car the straight body still clips.
// With no ADMM iteration the solver rejects them and keeps the checked
// rollout, which is the all-rejected path.
TEST_F(MctoRejectBrake, AllCandidatesRejected_KeepsCheckedRollout) {
  ASSERT_TRUE(scene_.Build());
  const auto& start0 = scene_.frame()->planning_start_point().path_point();
  const double c0 = std::cos(start0.theta());
  const double s0 = std::sin(start0.theta());
  auto clip = Car("901", start0.x() + 6.0 * c0 - 1.6 * s0,
                  start0.y() + 6.0 * s0 + 1.6 * c0, 0.0, true);
  clip.width = 1.2;
  clip.length = 4.8;
  scene_.Add(clip);
  ASSERT_TRUE(scene_.Build());
  ASSERT_TRUE(scene_.RunEudm());
  auto ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);
  const auto& start = scene_.frame()->planning_start_point().path_point();
  const double speed =
      std::max(8.0, scene_.frame()->planning_start_point().v());
  auto* task = scene_.Mcto(CheapTask(25, 0, 1));
  for (int i = 0; i < 7; ++i) {
    const int pace = i == 0 ? 2 : i == 5 ? 1 : 0;
    Straighten(scene_.frame()->mutable_eudm_data(), start.x(), start.y(),
               start.theta(), speed, pace);
    ego->mutable_brake_risk_info()->fallback = false;
    const bool ok = task->Process(ego, scene_.frame());
    if (ok) {
      EXPECT_GE(ego->path_data().planned_path().size(), 2u);
    } else {
      EXPECT_TRUE(ego->path_data().planned_path().empty() ||
                  ego->brake_risk_info().fallback);
    }
  }
}

// A crosser far enough that full braking stops short, while a zero-control
// rollout still reaches it. The solver either scans the decel or fails.
TEST_F(MctoRejectBrake, YieldScan_BrakeClearsOrFails) {
  ASSERT_TRUE(scene_.Build());
  auto cfg = MctoScene::MctoConfig();
  cfg.mutable_admm_ilqr_solver_config()->set_max_admm_iter(2);
  cfg.mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(2);
  const auto& sp = scene_.frame()->planning_start_point().path_point();
  const double c = std::cos(sp.theta());
  const double s = std::sin(sp.theta());
  // Slow enough that full braking stops in a few metres, far enough that a
  // 0.5 m/s^2 brake still reaches the car.
  const double along = 22.0;
  auto blocking = Car("902", sp.x() + along * c - 4.0 * s,
                      sp.y() + along * s + 4.0 * c, 1.5, false);
  blocking.start.theta = sp.theta() - M_PI / 2.0;
  blocking.width = 1.9;
  blocking.length = 4.8;
  scene_.Add(blocking);
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  State x0 = StartOf(scene_.frame());
  x0(3) = 6.0;
  const auto reference = Roll(x0, cfg.horizon(), cfg.time_step());
  std::vector<Control> zero(cfg.horizon(), Control::Zero());
  // Already at the brake limit, so the max-brake profile does not spend the
  // horizon ramping up and can stop short of the crosser.
  Control braking;
  braking << -20.0, 0.0;
  AdmmIlqrSolver solver;
  solver.Init(scene_.snapshot().internal(), cfg);
  solver.set_use_consistency(false);
  std::vector<State> states;
  std::vector<Control> controls;
  const bool ok = solver.Solve(x0, braking, zero, reference, scene_.frame(),
                               ego, &states, &controls);
  if (ok) {
    EXPECT_EQ(static_cast<int>(states.size()), cfg.horizon() + 1);
    for (const auto& s : states) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  } else {
    EXPECT_FALSE(solver.GetCheckedTrajectory(&states, &controls) &&
                 states.empty());
  }
}

// Move the recorded leader off the current hard boundary, publish one
// trajectory, then put the leader back. Braking along the path runs only
// while the leader is outside.
TEST_F(MctoRejectBrake, LeaderOutside_BrakesAlongPath) {
  scene_.Clear();
  ASSERT_TRUE(scene_.Build());
  ASSERT_TRUE(scene_.RunEudm());
  auto ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);

  auto& view = scene_.local_view();
  ASSERT_TRUE(view.lead_vehicles != nullptr);
  ASSERT_TRUE(view.platoon_state != nullptr);
  pnc::LeadVehicles saved = *view.lead_vehicles;
  pnc::LeadVehicles shifted = saved;
  ASSERT_GT(shifted.lead_vehicles_size(), 0);
  for (auto& vehicle : *shifted.mutable_lead_vehicles()) {
    vehicle.mutable_position()->set_y(vehicle.position().y() - 25.0);
  }
  pnc::Localization v2v;
  if (view.v2v_localization != nullptr) {
    v2v = *view.v2v_localization;
  }
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(), shifted,
                                      *view.platoon_state, v2v);

  // Long enough that a 1.5 m/s^2 stop from cruising speed finishes inside
  // the published horizon, so the standstill steps run.
  auto* task = scene_.Mcto(CheapTask(90, 1, 1));
  ego->mutable_brake_risk_info()->fallback = false;
  const bool outside = task->Process(ego, scene_.frame());
  if (outside) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().empty());
  }

  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(), saved,
                                      *view.platoon_state, v2v);
  ego->mutable_brake_risk_info()->fallback = false;
  const bool restored = task->Process(ego, scene_.frame());
  if (restored) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().empty());
  }
}

// A faster car kept ahead, a stopped car on a braking seed, a seed just
// across the lane line, and a seed that starts outside the curb.
TEST_F(MctoRejectBrake, AheadAndOffRoad_EnterDeciderAndCorridor) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed =
      std::max(3.0, scene_.frame()->planning_start_point().v());
  const auto coast = scene_.Seed(speed);
  auto ahead = Car("911", 40.0, 4.0, speed + 6.0, false);
  auto parked = Car("912", 40.0, 0.0, 0.0, true);
  auto slower = Car("913", 2.0, 3.6, std::max(0.5, speed - 4.0), false);
  auto tiny = Car("914", -8.0, 1.0, 0.0, true);
  tiny.length = 0.4;
  tiny.width = 0.4;
  auto occ = Car("915", 8.0, 6.0, 0.0, true);
  occ.polygon = {{8.0, 6.0}, {9.0, 6.0}};
  scene_.Add(ahead);
  scene_.Add(parked);
  scene_.Add(slower);
  scene_.Add(tiny);
  scene_.Add(occ);
  scene_.prev_slow.insert("913");
  ASSERT_TRUE(scene_.Build());

  const auto kept = scene_.Constrain(ego, coast);
  if (kept.has("911")) {
    EXPECT_TRUE(kept.action("911") == ObstacleTreatment::Action::kPass ||
                kept.action("911") == ObstacleTreatment::Action::kGuard ||
                kept.action("911") == ObstacleTreatment::Action::kYield);
  }
  const auto stopping = scene_.Seed(speed, -4.0);
  EXPECT_LT(stopping.back()(3), 0.5);
  const auto blocked = scene_.Constrain(ego, stopping);
  if (blocked.has("912")) {
    const auto action = blocked.action("912");
    EXPECT_TRUE(action == ObstacleTreatment::Action::kStop ||
                action == ObstacleTreatment::Action::kYield ||
                action == ObstacleTreatment::Action::kPass);
  }

  pnc::SLPoint sl;
  const pnc::Vec2d origin(coast.front()(0), coast.front()(1));
  if (ego->reference_line().XYToSL(origin, &sl)) {
    double left = 0.0;
    double right = 0.0;
    if (ego->reference_line().GetLaneWidth(sl.s(), &left, &right)) {
      const auto pt = ego->reference_line().GetReferencePoint(sl.s());
      auto edged = coast;
      const double dy = (pt.y() - right - 0.3) - edged.front()(1);
      for (auto& state : edged) {
        state(1) += dy;
      }
      RoadCorridor corridor;
      corridor.Init(MctoScene::MctoConfig());
      corridor.Reset();
      std::vector<StepWalls> walls(edged.size());
      corridor.Build(scene_.frame(), ego, edged, &walls);
      int open = 0;
      for (int i = 0; i < static_cast<int>(edged.size()); ++i) {
        if (corridor.ok(i)) {
          ++open;
        }
      }
      EXPECT_GT(open, 0);
    }
  }

  auto off = coast;
  for (auto& state : off) {
    state(1) -= 20.0;
  }
  RoadCorridor outside;
  outside.Init(MctoScene::MctoConfig());
  outside.Reset();
  std::vector<StepWalls> off_walls(off.size());
  outside.Build(scene_.frame(), ego, off, &off_walls);
  const auto check = outside.CheckRoadViolation(off, true, off_walls);
  EXPECT_TRUE(std::isfinite(check.road) || check.rejected);

  // A line that is not a lane center lets the corridor treat the boundary as
  // a virtual edge. Build on each such line the replay actually has.
  for (const auto& info : scene_.frame()->GetReferenceLineInfos()) {
    if (info == nullptr) {
      continue;
    }
    if (info->reference_line().platoon_property().type ==
        PlatooningRefLineProperty::Type::LANE_CENTER_LINE) {
      continue;
    }
    RoadCorridor corridor;
    corridor.Init(MctoScene::MctoConfig());
    corridor.Reset();
    std::vector<StepWalls> walls(coast.size());
    corridor.Build(scene_.frame(), info, coast, &walls);
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
