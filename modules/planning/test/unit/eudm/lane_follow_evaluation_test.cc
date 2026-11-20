#include "tasks/deciders/eudm/evaluation/lane_follow_evaluation.h"

#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

class LaneFollowEvaluationTest : public ::testing::Test {
 protected:
  static CandidateTrajectoryPoint Point(double x, double y, double v, double t) {
    CandidateTrajectoryPoint point;
    point.mutable_path_point()->set_x(x);
    point.mutable_path_point()->set_y(y);
    point.mutable_path_point()->set_theta(0.0);
    point.mutable_path_point()->set_s(x);
    point.set_v(v);
    point.set_a(0.0);
    point.set_relative_time(t);
    point.set_delta(0.0);
    return point;
  }

  static void FillObstacle(KeyObstacle* obstacle, const std::string& id, double y,
                           double length, double width) {
    obstacle->set_id(id);
    obstacle->mutable_obstacle()->set_length(length);
    obstacle->mutable_obstacle()->set_width(width);
    obstacle->mutable_obstacle()->set_sub_type(pnc::PerceptionObstacle::ST_CAR);
    for (int i = 0; i < 4; ++i) {
      obstacle->add_trajectory()->CopyFrom(Point(5.0 * i, y, 5.0, 1.0 * i));
    }
  }

  static Future MakeFuture(int id, EudmLatAction lat, bool collide, bool cancel) {
    Future future;
    future.set_id(id);
    auto* sequence = future.mutable_action_sequence();
    sequence->set_main_lat_action(lat);
    sequence->set_main_lon_action(EudmLonAction::MODERATE);
    sequence->set_target_lane_id("45");
    for (int i = 0; i < 4; ++i) {
      auto* action = sequence->add_dcp_actions();
      EudmLatAction layer = lat;
      if (cancel && i >= 2) {
        layer = EudmLatAction::LANE_KEEPING;
      }
      action->set_lat_action(layer);
      action->set_lon_action(EudmLonAction::MODERATE);
      action->set_during_time(1.0);
    }
    auto* scenario = future.add_realized_scenarios();
    scenario->set_probability(1.0);
    scenario->set_ego_policy_label(lat);
    for (int i = 0; i < 4; ++i) {
      scenario->add_ego_trajectory()->CopyFrom(Point(5.0 * i, 0.0, 8.0, 1.0 * i));
    }
    // A 20 m box on the ego samples overlaps; y = 40 m is another lane.
    FillObstacle(scenario->add_key_obstacles(), "901", collide ? 0.0 : 40.0,
                 collide ? 20.0 : 4.5, collide ? 8.0 : 2.0);
    return future;
  }

  static const Future* Find(const EudmData& data, int id) {
    for (const auto& future : data.simulated_futures()) {
      if (future.id() == id) {
        return &future;
      }
    }
    return nullptr;
  }
};

TEST_F(LaneFollowEvaluationTest, CollisionAndLaneChange_CostMoreThanClearKeep) {
  BScene scene;
  ASSERT_TRUE(E2Scene::Warm(&scene));
  E2Scene::UseLaneFollow(&scene);
  // No leader, so platoon cost stays zero and the ranking is safety/navigation.
  LeadVehicle::Instance()->reset();
  auto* data = scene.frame()->mutable_eudm_data();
  data->clear_simulated_futures();
  data->add_simulated_futures()->CopyFrom(
      MakeFuture(1, EudmLatAction::LANE_KEEPING, false, false));
  data->add_simulated_futures()->CopyFrom(
      MakeFuture(2, EudmLatAction::LANE_KEEPING, true, false));
  data->add_simulated_futures()->CopyFrom(
      MakeFuture(3, EudmLatAction::LANE_CHANGE_LEFT, false, false));
  data->add_simulated_futures()->CopyFrom(
      MakeFuture(4, EudmLatAction::LANE_CHANGE_LEFT, false, true));
  const pnc::TaskConfig config = E2Scene::EudmConfig(true);
  LaneFollowEvaluation evaluation(config.eudm_config().evaluation_config(),
                                  scene.internal_ptr());
  ASSERT_TRUE(evaluation.Evaluate(scene.frame()));
  const Future* keep = Find(*scene.frame()->eudm_data(), 1);
  const Future* collision = Find(*scene.frame()->eudm_data(), 2);
  const Future* change = Find(*scene.frame()->eudm_data(), 3);
  const Future* cancel = Find(*scene.frame()->eudm_data(), 4);
  ASSERT_NE(keep, nullptr);
  ASSERT_NE(collision, nullptr);
  ASSERT_NE(change, nullptr);
  ASSERT_NE(cancel, nullptr);
  // Overlap sets a positive safety cost; a lane change adds the unit penalties.
  EXPECT_GT(collision->cost(), keep->cost());
  EXPECT_GT(change->cost(), keep->cost());
  EXPECT_GT(cancel->cost(), keep->cost());
  EXPECT_GT(scene.frame()->eudm_data()->opt_future_size(), 0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
