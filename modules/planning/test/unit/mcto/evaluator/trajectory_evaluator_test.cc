#include "unit/mcto/mcto_case_fixture.h"

#include <limits>

#include "common/trajectory/discretized_trajectory.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/evaluator/trajectory_evaluator.h"

namespace deepway {
namespace planning {
namespace test {

// A candidate that drives through an obstacle, or that leaves the lane, costs
// more than a clear keep-lane candidate. Ordering only; no absolute cost.
TEST_F(MctoCaseFixture, TrajectoryEvaluator_CollisionOrOffLane_CostsMore) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto& line = ego->reference_line();
  const double speed = std::max(3.0, scene_.frame()->planning_start_point().v());
  pnc::SLPoint ego_sl;
  ASSERT_TRUE(line.XYToSL(pnc::Vec2d(0.0, 0.0), &ego_sl));
  double lane_left = 0.0;
  double lane_right = 0.0;
  ASSERT_TRUE(line.GetLaneWidth(ego_sl.s(), &lane_left, &lane_right));

  pnc::PathPoint hit;
  double hit_s = 0.0;
  ASSERT_TRUE(AheadOn(line, 18.0, &hit, &hit_s));
  // Parked beside the lane so the keep-lane seed misses it and a shifted
  // seed drives through it.
  scene_.Add(Car("401", hit.x(), hit.y() + lane_left + 0.3, 0.0, true));
  scene_.Add(Car("402", hit.x() - 80.0, hit.y(), speed, false));
  auto far_side = Car("403", hit.x(), hit.y() + 20.0, speed, false);
  scene_.Add(far_side);
  auto oncoming = Car("404", hit.x() + 90.0, hit.y() + 3.0, 12.0, false);
  oncoming.start.theta = M_PI;
  scene_.Add(oncoming);
  // Tiny vehicle behind the ego, and an oncoming bicycle past the range.
  auto tiny = Car("405", hit.x() - 30.0, hit.y() + 6.0, 0.0, true);
  tiny.length = 0.4;
  tiny.width = 0.4;
  scene_.Add(tiny);
  auto bike = Car("406", 80.0, hit.y() + 1.2, 6.0, false);
  bike.type = pnc::PerceptionObstacle::BICYCLE;
  bike.start.theta = M_PI;
  scene_.Add(bike);
  auto beside_behind = Car("407", hit.x() - 15.0, hit.y() + 6.0, 4.0, false);
  scene_.Add(beside_behind);
  ASSERT_TRUE(scene_.Build());
  ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  // The rebuild above freed the ReferenceLineInfo captured before it; the
  // old line reference is dangling, so re-take it before later use.
  const auto& rebuilt_line = ego->reference_line();

  const auto keep = scene_.Seed(speed);
  const double off = lane_left + lane_right;
  const auto through = ShiftY(keep, off);
  auto leaving = keep;
  for (int i = 0; i < static_cast<int>(leaving.size()); ++i) {
    const double ramp =
        static_cast<double>(i) / static_cast<double>(leaving.size());
    leaving[i](1) += ramp * off;
  }
  std::vector<Control> calm(keep.size() > 0 ? keep.size() - 1 : 0,
                            Control::Zero());
  std::vector<Control> harsh = calm;
  for (int i = 0; i < static_cast<int>(harsh.size()); ++i) {
    harsh[i](0) = (i % 2 == 0) ? 1.5 : -1.5;
    harsh[i](1) = 0.05 * ((i % 3) - 1);
  }

  DiscretizedTrajectory prev;
  for (int i = 0; i < static_cast<int>(keep.size()); ++i) {
    pnc::TrajectoryPoint pt;
    pt.mutable_path_point()->set_x(keep[i](0));
    pt.mutable_path_point()->set_y(keep[i](1));
    pt.mutable_path_point()->set_theta(keep[i](2));
    pt.set_relative_time(i * scene_.Dt());
    prev.push_back(pt);
  }

  auto pack = [&](const std::vector<State>& states,
                  const std::vector<Control>& controls) {
    EvaluatorCandidate c;
    c.lane_id = ego->path_id();
    c.states = states;
    c.controls = controls;
    c.reference = keep;
    c.eudm_cost = 1.0;
    c.cost = 0.0;
    return c;
  };

  TrajectoryEvaluator evaluator;
  auto cfg = MctoScene::MctoTaskConfig().multi_candi_traj_optimizer_config();
  cfg.set_evaluator_use_eudm_prediction(false);
  evaluator.Init(cfg);

  auto obstacles = scene_.frame()->obstacles();
  obstacles.push_back(nullptr);
  std::vector<EvaluatorCandidate> collide_pair;
  collide_pair.push_back(pack(keep, calm));
  collide_pair.push_back(pack(through, calm));
  const int collide_best = evaluator.Evaluate(
      scene_.frame(), ego, obstacles, ego->path_id(), speed, &prev,
      /*is_lane_cruise=*/false, &collide_pair);
  EXPECT_GE(collide_best, 0);
  EXPECT_LT(collide_pair[0].cost, collide_pair[1].cost);

  std::vector<EvaluatorCandidate> leave_pair;
  leave_pair.push_back(pack(keep, calm));
  leave_pair.push_back(pack(leaving, harsh));
  const int leave_best = evaluator.Evaluate(
      scene_.frame(), ego, scene_.frame()->obstacles(), "", speed, &prev,
      /*is_lane_cruise=*/false, &leave_pair);
  EXPECT_GE(leave_best, 0);
  EXPECT_LT(leave_pair[0].cost, leave_pair[1].cost);

  // Empty, backward, a heading flip, and a non-finite state are not
  // selectable. The one finite on-lane trajectory is.
  auto backward = keep;
  for (auto& s : backward) {
    s(3) = -5.0;
  }
  auto spun = keep;
  if (spun.size() > 2) {
    spun[2](2) += M_PI;
  }
  auto jerked = keep;
  if (jerked.size() > 2) {
    jerked[2](2) += M_PI / 3.0;
  }
  auto nonfinite = keep;
  if (nonfinite.size() > 3) {
    nonfinite[3](0) = std::numeric_limits<double>::quiet_NaN();
    nonfinite[3](3) = std::numeric_limits<double>::quiet_NaN();
  }
  std::vector<EvaluatorCandidate> invalid;
  invalid.push_back(pack({}, calm));
  invalid.push_back(pack(backward, calm));
  invalid.push_back(pack(spun, calm));
  invalid.push_back(pack(jerked, calm));
  invalid.push_back(pack(nonfinite, calm));
  invalid.push_back(pack(keep, calm));
  const int only = evaluator.Evaluate(scene_.frame(), ego, obstacles,
                                      ego->path_id(), speed, nullptr,
                                      /*is_lane_cruise=*/false, &invalid);
  EXPECT_EQ(only, 5);
  EXPECT_TRUE(std::isfinite(invalid[5].cost));

  const auto lateral =
      TrajectoryEvaluator::LateralProfile(rebuilt_line, keep);
  EXPECT_EQ(lateral.size(), keep.size());
  EXPECT_TRUE(TrajectoryEvaluator::LateralProfile(rebuilt_line, {}).empty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
