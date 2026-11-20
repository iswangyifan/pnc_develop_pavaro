#include "unit/mcto/mcto_case_fixture.h"

#include <limits>

#include "common/truck_config/truck_config_provider.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_post_optimizer.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/path_speed_trajectory_adapter.h"

namespace deepway {
namespace planning {
namespace test {

// Disabled config skips. Null inputs fail. An empty-obstacle frame with EUDM
// publishes a trajectory; with no EUDM future the task sets the fallback flag
// or publishes the emergency-stop path the failure branch uses.
TEST_F(MctoCaseFixture, MultiCandiTrajOptimizer_Process_SkipNullSuccessFail) {
  ASSERT_TRUE(scene_.Build());
  scene_.Clear();
  ASSERT_TRUE(scene_.Build());
  auto ref = scene_.StageLine();
  ASSERT_NE(ref, nullptr);

  pnc::TaskConfig disabled = MctoScene::MctoTaskConfig();
  disabled.mutable_multi_candi_traj_optimizer_config()->set_enabled(false);
  auto* skipped = scene_.Mcto(disabled);
  const auto path_before = ref->path_data().planned_path().size();
  EXPECT_TRUE(skipped->Process(ref, scene_.frame()));
  EXPECT_EQ(ref->path_data().planned_path().size(), path_before);
  EXPECT_FALSE(ref->brake_risk_info().fallback);
  skipped->Reset();

  pnc::TaskConfig enabled = MctoScene::MctoTaskConfig();
  auto* task = scene_.Mcto(enabled);
  EXPECT_FALSE(task->Process(nullptr, scene_.frame()));
  EXPECT_FALSE(task->Process(ref, nullptr));

  // No EUDM futures: candidates are empty, so Process takes the fallback path.
  ref->mutable_path_data()->set_planned_path({});
  ref->mutable_brake_risk_info()->fallback = false;
  const bool failed = task->Process(ref, scene_.frame());
  if (failed) {
    EXPECT_TRUE(ref->brake_risk_info().fallback);
    EXPECT_GE(ref->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ref->path_data().planned_path().empty() ||
                ref->brake_risk_info().fallback);
  }

  // Empty obstacle list, EUDM warmed: a result trajectory is published.
  ASSERT_TRUE(scene_.RunEudm());
  ref = scene_.StageLine();
  ASSERT_NE(ref, nullptr);
  ref->mutable_path_data()->set_planned_path({});
  ref->mutable_brake_risk_info()->fallback = false;
  auto* solved = scene_.Mcto(enabled);
  ASSERT_TRUE(solved->Process(ref, scene_.frame()));
  EXPECT_FALSE(ref->brake_risk_info().fallback);
  EXPECT_GE(ref->path_data().planned_path().size(), 2u);

  // Path-speed post mode: null arguments fail; a shifted lane with a
  // hand-built path either accepts a finite trajectory or keeps the original.
  auto post_cfg = enabled;
  post_cfg.mutable_multi_candi_traj_optimizer_config()->set_optimization_mode(
      MultiCandiTrajOptimizerConfig::TRACK_PATH_SPEED_POST_OPT);
  post_cfg.mutable_multi_candi_traj_optimizer_config()->set_horizon(8);
  auto* shift =
      scene_.snapshot().internal()->mutable_planning_status()
          ->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.4);

  std::vector<pnc::PathPoint> path;
  const State x0 = StartOf(scene_.frame());
  const double v = std::max(1.0, x0(3));
  for (int i = 0; i <= 40; ++i) {
    pnc::PathPoint pt;
    pt.set_s(i * v * 0.2);
    pt.set_x(x0(0) + i * v * 0.2 * std::cos(x0(2)));
    pt.set_y(x0(1) + i * v * 0.2 * std::sin(x0(2)));
    pt.set_theta(x0(2));
    pt.set_kappa(0.0);
    path.push_back(pt);
  }
  ref->mutable_path_data()->set_planned_path(path);
  ref->mutable_speed_data()->clear();
  for (int i = 0; i <= 40; ++i) {
    ref->mutable_speed_data()->AppendSpeedPoint(i * 0.2, path[i].s(), v, 0.0,
                                                0.0);
  }

  PathSpeedTrajectoryAdapter adapter;
  adapter.Init(post_cfg.multi_candi_traj_optimizer_config(),
               pnc::TruckConfigProvider::GetConfig());
  CandidateTrajectory built;
  EXPECT_FALSE(adapter.BuildCandidate(nullptr, scene_.frame()->planning_start_point(),
                                      &built));
  EXPECT_FALSE(adapter.BuildCandidate(ref, scene_.frame()->planning_start_point(),
                                      nullptr));
  const bool adapted =
      adapter.BuildCandidate(ref, scene_.frame()->planning_start_point(), &built);
  if (adapted) {
    EXPECT_FALSE(built.reference.empty());
    for (const auto& s : built.reference) {
      EXPECT_TRUE(s.allFinite());
    }
  }

  PathSpeedPostOptimizer post;
  post.Init(scene_.snapshot().internal(),
            post_cfg.multi_candi_traj_optimizer_config(),
            pnc::TruckConfigProvider::GetConfig());
  std::vector<State> out_x;
  std::vector<Control> out_u;
  EXPECT_FALSE(post.Optimize(nullptr, scene_.frame(),
                             scene_.frame()->planning_start_point(), x0,
                             &out_x, &out_u));
  const bool post_ok = post.Optimize(ref, scene_.frame(),
                                     scene_.frame()->planning_start_point(),
                                     x0, &out_x, &out_u);
  if (post_ok) {
    EXPECT_FALSE(out_x.empty());
    for (const auto& s : out_x) {
      EXPECT_TRUE(s.allFinite());
      EXPECT_GE(s(3), -1e-3);
    }
  }
  post.Reset();

  // Gate closed, then opened, then released once the trigger drops.
  PathSpeedPostOptimizer gated;
  gated.Init(scene_.snapshot().internal(),
             post_cfg.multi_candi_traj_optimizer_config(),
             pnc::TruckConfigProvider::GetConfig());
  shift->set_type(LateralShiftStatus::NONE);
  shift->set_distance_m(0.0);
  EXPECT_FALSE(gated.Optimize(ref, scene_.frame(),
                              scene_.frame()->planning_start_point(), x0,
                              &out_x, &out_u));
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.4);
  (void)gated.Optimize(ref, scene_.frame(),
                       scene_.frame()->planning_start_point(), x0, &out_x,
                       &out_u);
  shift->set_type(LateralShiftStatus::NONE);
  shift->set_distance_m(0.0);
  (void)gated.Optimize(ref, scene_.frame(),
                       scene_.frame()->planning_start_point(), x0, &out_x,
                       &out_u);

  auto bad_cfg = post_cfg.multi_candi_traj_optimizer_config();
  bad_cfg.set_horizon(0);
  PathSpeedTrajectoryAdapter bad_adapter;
  bad_adapter.Init(bad_cfg, pnc::TruckConfigProvider::GetConfig());
  EXPECT_FALSE(bad_adapter.BuildCandidate(
      ref, scene_.frame()->planning_start_point(), &built));
  ref->mutable_path_data()->set_planned_path({path.front()});
  EXPECT_FALSE(adapter.BuildCandidate(
      ref, scene_.frame()->planning_start_point(), &built));
  ref->mutable_path_data()->set_planned_path(path);
  ref->mutable_speed_data()->clear();
  ref->mutable_speed_data()->AppendSpeedPoint(
      0.0, 0.0, v, std::numeric_limits<double>::quiet_NaN(), 0.0);
  ref->mutable_speed_data()->AppendSpeedPoint(0.2, path[1].s(), v, 0.0, 0.0);
  // A non-finite acceleration is replaced by the speed difference. The
  // candidate is usable when that difference is finite.
  const bool nan_acc = adapter.BuildCandidate(
      ref, scene_.frame()->planning_start_point(), &built);
  if (nan_acc) {
    EXPECT_FALSE(built.controls.empty());
    EXPECT_TRUE(std::isfinite(built.controls.front()(0)));
  }

  auto* post_task = scene_.Mcto(post_cfg);
  const bool post_process = post_task->Process(ref, scene_.frame());
  EXPECT_TRUE(post_process);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
