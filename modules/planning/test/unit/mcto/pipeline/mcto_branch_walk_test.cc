#include "unit/mcto/mcto_case_fixture.h"

#include "common/planning_gflags/planning_gflags.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/obstacle_selector.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/visualization/debug_visualization.h"

namespace deepway {
namespace planning {
namespace test {

// Walks selector skips, a reuse-then-estop fallback, and the debug drawers.
// Required outcomes stay boolean: a decision is recorded, a path exists, or
// the task reports fallback.
TEST_F(MctoCaseFixture, SelectorAndFallback_CoverSkipAndReuse) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const double speed = std::max(1.0, scene_.frame()->planning_start_point().v());
  const auto seed = scene_.Seed(speed);

  pnc::PathPoint ahead;
  double ahead_s = 0.0;
  ASSERT_TRUE(AheadOn(ego->reference_line(), 25.0, &ahead, &ahead_s));

  scene_.Clear();
  scene_.Add(Car("510", ahead.x(), ahead.y(), 0.0, true));
  scene_.Add(Car("511", ahead.x(), ahead.y() + 1.0, speed, false));
  scene_.Add(Car("512", ahead.x() + 8.0, ahead.y(), speed * 0.5, false));
  scene_.Add(Car("513", -50.0, 0.0, speed, false));
  auto oncoming = Car(
      "514", FLAGS_longitudinal_range_oncoming_vehicle + ahead.x(), ahead.y(),
      8.0, false);
  oncoming.start.theta = M_PI;
  oncoming.type = pnc::PerceptionObstacle::VEHICLE;
  scene_.Add(oncoming);
  auto bike = Car("515",
                  0.5 * FLAGS_longitudinal_range_oncoming_vehicle + ahead.x(),
                  ahead.y() + 2.0, 4.0, false);
  bike.start.theta = M_PI;
  bike.type = pnc::PerceptionObstacle::BICYCLE;
  scene_.Add(bike);
  auto moving_occ = Car("516", ahead.x(), ahead.y() + 4.0, 2.0, false);
  moving_occ.polygon = {{0.0, 0.0}, {1.0, 0.2}, {0.2, 1.0}};
  scene_.Add(moving_occ);
  auto bad_occ = Car("517", ahead.x() + 5.0, ahead.y() + 4.0, 0.0, true);
  bad_occ.polygon = {{0.0, 0.0}, {1.0, 0.0}};
  scene_.Add(bad_occ);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  auto* decision = ego->path_decision();
  ASSERT_NE(decision, nullptr);
  if (auto* ignored = decision->Find("510")) {
    ignored->mutable_longitudinal_decision()->mutable_ignore();
  }
  if (auto* stopped = decision->Find("511")) {
    stopped->mutable_longitudinal_decision()->mutable_stop();
  }
  if (auto* followed = decision->Find("512")) {
    followed->mutable_longitudinal_decision()->mutable_follow();
  }

  ObstacleSelector selector;
  selector.Init(MctoScene::MctoConfig());
  std::vector<ConstraintObstacle> picked;
  EXPECT_FALSE(selector.Select(nullptr, ego, seed, 3.0, &picked));
  EXPECT_FALSE(selector.Select(scene_.frame(), nullptr, seed, 3.0, &picked));
  EXPECT_FALSE(selector.Select(scene_.frame(), ego, {seed.front()}, 3.0, &picked));
  EXPECT_FALSE(selector.Select(scene_.frame(), ego, seed, 3.0, nullptr));
  EXPECT_TRUE(selector.Select(scene_.frame(), ego, seed, 3.0, &picked));

  if (const auto* obs = decision->Find("512")) {
    State prev = State::Zero();
    prev(3) = speed;
    const State extra =
        ObstacleSelector::RawPredictionAt(*obs, 20.0, scene_.Dt(), 0.5, &prev);
    EXPECT_TRUE(extra.allFinite());
    const State raw =
        ObstacleSelector::RawPredictionAt(*obs, 0.0, scene_.Dt(), 8.0, nullptr);
    EXPECT_TRUE(raw.allFinite());
    EXPECT_GE(ObstacleSelector::RawPredictionLastStep(*obs, 0.0, scene_.Dt(),
                                                      scene_.Horizon()),
              0);
    (void)ObstacleSelector::UseShortPrediction(*ego, *obs, seed.front());
  }

  auto built = scene_.Constrain(ego, seed);
  EXPECT_FALSE(built.has("510"));
  EXPECT_FALSE(built.has("513"));

  auto empty_line = std::make_shared<ReferenceLineInfo>();
  auto on_empty = scene_.Decide(empty_line, seed);
  for (const auto& item : on_empty) {
    EXPECT_NE(ObstacleTreatment::Name(item.second.action), nullptr);
    EXPECT_NE(ObstacleTreatment::Name(item.second.reason), nullptr);
  }

  // Success fills last_states_. Clearing EUDM then forces the reuse branch,
  // and past the consecutive limit the emergency-stop branch.
  ASSERT_TRUE(scene_.RunEudm());
  ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);
  auto* task = scene_.Mcto(MctoScene::MctoTaskConfig());
  ASSERT_TRUE(task->Process(ego, scene_.frame()));
  EXPECT_GE(ego->path_data().planned_path().size(), 2u);

  const auto& internal = scene_.snapshot().internal();
  DrawEudmMctoDebugInfo(nullptr, seed, nullptr, "");
  DrawEudmMctoDebugInfo(internal, seed, scene_.frame(), "keep");
  DrawEudmTopCandidatesDebugInfo(nullptr, nullptr, 0);
  DrawEudmTopCandidatesDebugInfo(internal, scene_.frame(), 1);
  DrawMctoDebugInfo(nullptr, seed, nullptr, {}, {}, scene_.Dt());
  DrawMctoDebugInfo(internal, seed, ego, {}, {}, scene_.Dt());

  scene_.frame()->clear_eudm_data();
  bool saw_path = false;
  for (int i = 0; i < 6; ++i) {
    ego->mutable_brake_risk_info()->fallback = false;
    const bool ok = task->Process(ego, scene_.frame());
    EXPECT_TRUE(ok);
    EXPECT_TRUE(ego->brake_risk_info().fallback);
    if (ego->path_data().planned_path().size() >= 2u) {
      saw_path = true;
    }
  }
  EXPECT_TRUE(saw_path);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
