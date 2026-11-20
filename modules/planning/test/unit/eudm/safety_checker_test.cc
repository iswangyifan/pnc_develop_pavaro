#include <string>
#include <unordered_map>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "gtest/gtest.h"
#include "support/a_truck_state_helper.h"
#include "tasks/deciders/eudm/safety_checker/safety_checker.h"

namespace deepway {
namespace planning {
namespace test {

// StrictSafetyCheck is the collision oracle. Check() itself only sets safe.
class SafetyCheckerTest : public ::testing::Test {
 protected:
  static CandidateTrajectoryPoint Point(double x, double y, double v, double t,
                                        double s) {
    CandidateTrajectoryPoint point;
    auto* path = point.mutable_path_point();
    path->set_x(x);
    path->set_y(y);
    path->set_theta(0.0);
    path->set_s(s);
    point.set_v(v);
    point.set_a(0.0);
    point.set_relative_time(t);
    point.set_delta(0.0);
    point.set_is_lead(false);
    return point;
  }

  static void AddObstacle(EudmScenario* scenario, const std::string& id,
                          pnc::PerceptionObstacle::SubType sub_type, double length,
                          double width, const std::vector<CandidateTrajectoryPoint>& points) {
    auto* obstacle = scenario->add_key_obstacles();
    obstacle->set_id(id);
    obstacle->mutable_obstacle()->set_length(length);
    obstacle->mutable_obstacle()->set_width(width);
    obstacle->mutable_obstacle()->set_sub_type(sub_type);
    for (const auto& point : points) {
      obstacle->add_trajectory()->CopyFrom(point);
    }
  }

  // Index 0 stays clear of the tractor and the trailer. A coincident first
  // sample is dropped by the trailer-only skip and never reaches the counter.
  static EudmScenario OverlapScene(int count, double v) {
    EudmScenario scenario;
    std::vector<CandidateTrajectoryPoint> points;
    for (int i = 0; i < count; ++i) {
      scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, v, 0.2 * i, 0.2 * i));
      const double x = i == 0 ? -40.0 : 0.0;
      points.push_back(Point(x, 0.0, v, 0.2 * i, 0.2 * i));
    }
    AddObstacle(&scenario, "overlap", pnc::PerceptionObstacle::ST_CAR, 20.0, 8.0, points);
    return scenario;
  }

  // Index 0 stays clear. From hit_from onward the obstacle is at (0, y).
  static EudmScenario WindowOverlap(int count, int hit_from, const std::string& id,
                                    pnc::PerceptionObstacle::SubType sub_type, double length,
                                    double width, double y, double heading, double v) {
    EudmScenario scenario;
    std::vector<CandidateTrajectoryPoint> points;
    for (int i = 0; i < count; ++i) {
      scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, v, 0.2 * i, 0.0));
      auto point = Point(i < hit_from ? -40.0 : 0.0, i < hit_from ? 0.0 : y, v, 0.2 * i, 0.0);
      point.mutable_path_point()->set_theta(i < hit_from ? 0.0 : heading);
      points.push_back(point);
    }
    AddObstacle(&scenario, id, sub_type, length, width, points);
    return scenario;
  }

  SafetyChecker checker_{SafetyCheckerConfig(), nullptr};
};

TEST_F(SafetyCheckerTest, Check_AlwaysReportsSafe) {
  bool safe = false;
  checker_.Check(&safe);
  EXPECT_TRUE(safe);
}

TEST_F(SafetyCheckerTest, EmptyEgoTrajectory_IsUnsafe) {
  EudmScenario scenario;
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 5, &scenario));
}

TEST_F(SafetyCheckerTest, OverlappingBoxes_AreUnsafe) {
  // Two hits are required. A coincident box is exempt while the ego was the
  // leader; the gap-rear id cancels that exemption, so the overlap is unsafe.
  EudmScenario scenario = OverlapScene(4, 5.0);
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 3, &scenario, "overlap"));
}

TEST_F(SafetyCheckerTest, FarVehicleInAnotherLane_IsSafe) {
  EudmScenario scenario;
  for (int i = 0; i < 4; ++i) {
    scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, 5.0, 0.2 * i, 0.0));
  }
  // One lane is about 3.5 m; 30 m is several lanes away.
  std::vector<CandidateTrajectoryPoint> points;
  for (int i = 0; i < 4; ++i) {
    points.push_back(Point(0.0, 30.0, 5.0, 0.2 * i, 0.0));
  }
  AddObstacle(&scenario, "far", pnc::PerceptionObstacle::ST_CAR, 4.5, 2.0, points);
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario));
}

TEST_F(SafetyCheckerTest, StoppedEgoOverlap_IsNotACollision) {
  // v <= 0.1 is ignored, so a stopped overlap is not an unsafe hit.
  EudmScenario scenario = OverlapScene(4, 0.0);
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario));
}

TEST_F(SafetyCheckerTest, ConeOverlap_IsNotACollision) {
  EudmScenario scenario;
  for (int i = 0; i < 4; ++i) {
    scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, 5.0, 0.2 * i, 0.0));
  }
  std::vector<CandidateTrajectoryPoint> points;
  for (int i = 0; i < 4; ++i) {
    points.push_back(Point(0.0, 0.0, 0.0, 0.2 * i, 0.0));
  }
  AddObstacle(&scenario, "cone", pnc::PerceptionObstacle::ST_TRAFFIC_CONE, 0.5, 0.5, points);
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario));
}

TEST_F(SafetyCheckerTest, OverlapBeyondPrediction_IsNotACollision) {
  EudmScenario scenario = OverlapScene(4, 5.0);
  for (int i = 0; i < scenario.key_obstacles(0).trajectory_size(); ++i) {
    scenario.mutable_key_obstacles(0)->mutable_trajectory(i)->mutable_path_point()->set_s(10.0);
  }
  std::unordered_map<std::string, double> lengths{{"overlap", 1.0}};
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario, "", nullptr, nullptr, false, &lengths));
}

TEST_F(SafetyCheckerTest, EmptyObstacleTrajectory_IsSkipped) {
  EudmScenario scenario;
  scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, 5.0, 0.0, 0.0));
  scenario.add_key_obstacles()->set_id("empty");
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario));
}

TEST_F(SafetyCheckerTest, AlreadySkippedId_StaysSafe) {
  EudmScenario scenario = OverlapScene(4, 5.0);
  std::vector<std::string> skipped{"overlap"};
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario, "", &skipped));
}

TEST_F(SafetyCheckerTest, LastHalfSecondOverlap_CanBeIgnored) {
  // Only the last two of 30 samples overlap. skip_last_half_second drops j > 27.
  EudmScenario scenario;
  std::vector<CandidateTrajectoryPoint> points;
  for (int i = 0; i < 30; ++i) {
    const bool hit = i > 27;
    scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, 5.0, 0.2 * i, 0.0));
    points.push_back(Point(hit ? 0.0 : -40.0, hit ? 0.0 : 0.0, 5.0, 0.2 * i, 0.0));
  }
  AddObstacle(&scenario, "late", pnc::PerceptionObstacle::ST_CAR, 20.0, 8.0, points);
  // gap rear forces the overlap to count, instead of the "ego was ahead" skip.
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 29, &scenario, "late", nullptr, nullptr, false));
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 29, &scenario, "late", nullptr, nullptr, true));
}

TEST_F(SafetyCheckerTest, DebugPrint_StillFlagsOverlap) {
  FLAGS_enable_eudm_debug_print = true;
  EudmScenario scenario = OverlapScene(4, 5.0);
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 3, &scenario, "overlap"));
  FLAGS_enable_eudm_debug_print = false;
}

TEST_F(SafetyCheckerTest, NoSharedIndexRange_IsSafe) {
  EudmScenario scenario = OverlapScene(4, 5.0);
  EXPECT_TRUE(checker_.StrictSafetyCheck(10, 12, &scenario, "overlap"));
}

TEST_F(SafetyCheckerTest, LeadConeOverlap_IsUnsafe) {
  // A cone is ignored unless the sample is marked as the lead.
  EudmScenario scenario;
  std::vector<CandidateTrajectoryPoint> points;
  for (int i = 0; i < 6; ++i) {
    scenario.add_ego_trajectory()->CopyFrom(Point(0.0, 0.0, 5.0, 0.2 * i, 0.0));
    auto point = Point(i == 0 ? -40.0 : 0.0, 0.0, 0.0, 0.2 * i, 0.0);
    point.set_is_lead(true);
    points.push_back(point);
  }
  AddObstacle(&scenario, "lead_cone", pnc::PerceptionObstacle::ST_TRAFFIC_CONE, 20.0, 8.0,
              points);
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 5, &scenario, "lead_cone"));
}

TEST_F(SafetyCheckerTest, OtherCone_IsNotACollision) {
  EudmScenario scenario = OverlapScene(4, 5.0);
  scenario.mutable_key_obstacles(0)->mutable_obstacle()->set_sub_type(
      pnc::PerceptionObstacle::ST_OTHER_CONE);
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 3, &scenario, "overlap"));
}

TEST_F(SafetyCheckerTest, CollisionHits_RecordTheOverlap) {
  EudmScenario scenario = OverlapScene(4, 5.0);
  std::vector<SafetyCollisionHit> hits;
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 3, &scenario, "overlap", nullptr, &hits));
  ASSERT_FALSE(hits.empty());
  EXPECT_GE(hits.front().first_overlap_index, 0);
}

TEST_F(SafetyCheckerTest, LateWindow_FullOverlapStaysUnsafe) {
  // check_start == 11 shrinks the obstacle by 0.1 m. A 20 m box still overlaps.
  EudmScenario scenario = WindowOverlap(16, 11, "late", pnc::PerceptionObstacle::ST_CAR, 20.0,
                                        8.0, 0.0, 0.0, 5.0);
  EXPECT_FALSE(checker_.StrictSafetyCheck(11, 15, &scenario, "late"));
}

TEST_F(SafetyCheckerTest, LateWindow_GrazingOverlapIsReleased) {
  // 4 cm of lateral overlap is less than the 0.1 m width release at check_start 11.
  pnc::PathPoint path;
  path.set_x(0.0);
  path.set_y(0.0);
  path.set_theta(0.0);
  const pnc::Box2d tractor = pnc::TruckHelper::TractorBox(path);
  const double y = tractor.center_y() + tractor.half_width() + 1.0 - 0.04;
  EudmScenario scenario = WindowOverlap(16, 11, "graze", pnc::PerceptionObstacle::ST_CAR, 4.0,
                                        2.0, y, 0.0, 5.0);
  EXPECT_TRUE(checker_.StrictSafetyCheck(11, 15, &scenario, "graze"));
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 15, &scenario, "graze"));
}

TEST_F(SafetyCheckerTest, CheckStart21_ShrinksMoreButHugeBoxStaysUnsafe) {
  // check_start == 21 shrinks length by 0.05 m and width by 0.2 m.
  EudmScenario scenario = WindowOverlap(26, 21, "late21", pnc::PerceptionObstacle::ST_CAR, 20.0,
                                        8.0, 0.0, 0.0, 5.0);
  EXPECT_FALSE(checker_.StrictSafetyCheck(21, 25, &scenario, "late21"));
}

TEST_F(SafetyCheckerTest, HaulerFrontOverlap_IsStillUnsafe) {
  // A freight hauler turning away is ignored only when the overlap is behind
  // both rear edges. A box on the tractor front is a real collision.
  pnc::PathPoint path;
  path.set_x(0.0);
  path.set_y(0.0);
  path.set_theta(0.0);
  const pnc::Box2d tractor = pnc::TruckHelper::TractorBox(path);
  const double y = tractor.center_y() + 0.4;
  EudmScenario scenario =
      WindowOverlap(6, 1, "hauler", pnc::PerceptionObstacle::ST_FREIGHT_HAULER, 8.0, 2.5, y,
                    0.2, 5.0);
  for (int i = 1; i < scenario.key_obstacles(0).trajectory_size(); ++i) {
    auto* point = scenario.mutable_key_obstacles(0)->mutable_trajectory(i);
    point->mutable_path_point()->set_x(tractor.center_x() + 2.0);
    point->mutable_path_point()->set_y(y);
  }
  EXPECT_FALSE(checker_.StrictSafetyCheck(0, 5, &scenario, "hauler"));
}

TEST_F(SafetyCheckerTest, TrailerOnlyOverlap_IsNotATractorCollision) {
  ATruckStateHelper::Ego ego;
  ego.trailer_jointed = true;
  ego.trailer_valid = true;
  ASSERT_TRUE(ATruckStateHelper::Apply(ego));
  // Behind the tractor, on the trailer. v < 1.5 takes the false-positive release.
  EudmScenario scenario = WindowOverlap(6, 1, "trailer", pnc::PerceptionObstacle::ST_CAR, 6.0,
                                        2.4, 0.0, 0.0, 1.0);
  for (int i = 1; i < scenario.key_obstacles(0).trajectory_size(); ++i) {
    scenario.mutable_key_obstacles(0)->mutable_trajectory(i)->mutable_path_point()->set_x(-12.0);
  }
  EXPECT_TRUE(checker_.StrictSafetyCheck(0, 5, &scenario, "trailer"));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
