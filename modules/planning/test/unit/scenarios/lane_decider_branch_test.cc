#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "scenarios/common/lane_decider.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Lane-decider decisions driven by editing the warmed L4-37376 frame.
class LaneDeciderBranchTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(6));
    ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &base_));
  }

  // Turn off the gates that return before the decision under test.
  static void OpenLaterChecks(LaneDeciderConfig* config) {
    config->set_enable_lane_change(true);
    config->set_enable_lane_change_ego_speed(false);
    config->set_enable_lane_change_traffic_light(false);
    config->set_enable_lane_change_reference_line_short(false);
    config->set_enable_lane_change_away_death_lane(false);
    config->set_enable_lane_change_away_emergency_lane(false);
    config->set_enable_lane_change_static_obstacle(false);
    config->set_enable_lane_change_low_speed_obstacle(false);
    config->set_enable_lane_change_recommended_lane(false);
    config->set_enable_lane_change_non_right_road(false);
    config->set_ignore_lane_change_space_check(true);
    config->set_static_obs_speed_counter_thr(0);
    config->set_curv_radius_thr(1.0);
    config->set_front_low_speed_obst_dis_thr(200.0);
    config->set_front_low_speed_obst_counter_ratio(1.0);
    config->mutable_lane_follow_keep_time()->set_highway(0.0);
    config->mutable_lane_follow_keep_time()->set_city(0.0);
    // Stay in prepare. A completed change overwrites cruise for a near static.
    config->mutable_lane_change_prepare_keep_time()->set_highway(1000.0);
    config->mutable_lane_change_prepare_keep_time()->set_city(1000.0);
    config->mutable_front_low_speed_ratio_level_one()->set_highway(2.0);
    config->mutable_front_low_speed_ratio_level_one()->set_city(2.0);
    config->mutable_front_low_speed_ratio_level_two()->set_highway(2.0);
    config->mutable_front_low_speed_ratio_level_two()->set_city(2.0);
    config->mutable_front_low_speed_ratio_level_three()->set_highway(2.0);
    config->mutable_front_low_speed_ratio_level_three()->set_city(2.0);
    config->mutable_front_low_speed_level_one_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_one_counter_thr()->set_city(1.0);
    config->mutable_front_low_speed_level_two_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_two_counter_thr()->set_city(1.0);
    config->mutable_front_low_speed_level_three_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_three_counter_thr()->set_city(1.0);
  }

  // Rebuild, then push every obstacle off its lane except `keep`.
  void Arm(const std::vector<std::string>& keep = {}) {
    ASSERT_TRUE(scn_.Build());
    auto* status = scn_.internal()
                       ->mutable_planning_status()
                       ->mutable_lane_change_status();
    status->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->set_timestamp(0.0);
    ScnStage::PushObstaclesOffLanes(scn_.frame(), keep);
  }

  // Fresh frame, paddle cleared, obstacles pushed off the lanes.
  void Prepare() {
    scn_.view()->lane_change_by_paddle->lane_change_trigger = false;
    scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 0;
    Arm();
  }

  bool Has(const std::string& id) {
    for (const auto* obstacle : scn_.frame()->obstacles()) {
      if (obstacle && obstacle->id() == id) {
        return true;
      }
    }
    return false;
  }

  // The recorded ego lane has no left neighbor. Reorder the nearest right
  // lane so the next frames expose it as the left line.
  void MakeLeftNeighbor() {
    ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
    Arm();
    ASSERT_NE(scn_.frame()->GetLeftReferenceLineInfo(), nullptr);
  }

  // A short death or emergency lane on the right makes the ego the rightmost,
  // which is what allows a left change.
  void MarkRightSideUnusable() {
    auto* frame = scn_.frame();
    if (auto right = frame->GetRightReferenceLineInfo()) {
      ScnStage::MutableLine(right)->set_is_emergency_lane(true);
    }
    if (auto right_right = frame->GetRightRightReferenceLineInfo()) {
      ScnStage::MutableLine(right_right)->set_is_emergency_lane(true);
    }
  }

  // Negative travel makes the lane-mark check pass without a dashed section.
  void AllowMarks() {
    auto current = scn_.frame()->GetCurrentReferenceLineInfo();
    ASSERT_NE(current, nullptr);
    ScnStage::MutableLine(current)->set_travel_direction(
        pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  }

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  ScnStage scn_;
  LaneDeciderConfig base_;
};

TEST_F(LaneDeciderBranchTest, DeathLane_ShortEnd_PreparesRight) {
  // A death lane ending inside 140 m, with a usable right lane, changes right
  // at once because the change is reckless.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_lane_type(pnc::LaneType::LAT_NORMA);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderBranchTest, DeathLane_LongEnd_StaysFollow) {
  // The same flag with an end beyond 140 m is not a death-lane change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 200.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderBranchTest, DeathLane_StaticOnRight_StaysFollow) {
  // A slow vehicle on the right within 40 m blocks the death-lane change.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 10.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 91001, s, 0.0, 1.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"91001"});
  ASSERT_TRUE(Has("91001"));
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderBranchTest, DeathLane_FarRightVehicle_StillPrepares) {
  // A vehicle beyond the 40 m static window does not block the death change,
  // and it is far enough that the gap check still passes.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double ahead = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 91002, ahead + 80.0, 0.0, 15.0, 0.0,
      0.0, false, pnc::PerceptionObstacle::VEHICLE));
  std::vector<std::string> keep{"91002"};
  if (auto left = scn_.frame()->GetLeftReferenceLineInfo()) {
    ASSERT_TRUE(ScnStage::PlaceOnLine(
        scn_.view(), scn_.frame(), left, 91003, ahead + 80.0, 0.0, 15.0, 0.0,
        0.0, false, pnc::PerceptionObstacle::VEHICLE));
    keep.push_back("91003");
  }
  Arm(keep);
  ASSERT_TRUE(Has("91002"));
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderBranchTest, DeathLane_CloseRightVehicle_SearchesSpace) {
  // A fast neighbor inside the safe gap fails the space check, so the speed
  // search runs and writes a prepare speed.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 91004, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"91004"});
  ASSERT_TRUE(Has("91004"));
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  current->set_cruise_speed(12.0);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_speed_decider(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_GT(scn_.internal()->planning_status().lane_change_status().prepare_speed(),
            0.0);
}

TEST_F(LaneDeciderBranchTest, Pedestrian_AlongLane_Prepares) {
  // A slow pedestrian walking along the lane is a blocking static obstacle.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame()) + 15.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91011, s, 0.0, 0.4, 0.0, 0.0, true,
      pnc::PerceptionObstacle::PEDESTRIAN));
  Arm({"91011"});
  ASSERT_TRUE(Has("91011"));
  AllowMarks();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderBranchTest, Pedestrian_Jaywalking_StaysFollow) {
  // Lateral speed above 0.5 m/s is jaywalking and is not a lane-change reason.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame()) + 15.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91012, s, 0.0, 0.0, 1.0, 0.0, true,
      pnc::PerceptionObstacle::PEDESTRIAN));
  Arm({"91012"});
  ASSERT_TRUE(Has("91012"));
  AllowMarks();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderBranchTest, Efficiency_EmptyLeft_Prepares) {
  // A vehicle well below the judge speed, with an empty allowed left lane,
  // requests a left change on the first cycle.
  Prepare();
  MakeLeftNeighbor();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame()) + 20.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91021, s, 0.0, 5.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"91021"});
  ASSERT_TRUE(Has("91021"));
  AllowMarks();
  MarkRightSideUnusable();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderBranchTest, Efficiency_SlowerLeft_StaysFollow) {
  // The front vehicle is slow, but the left lane is slower still, so neither
  // side is the more efficient lane.
  Prepare();
  MakeLeftNeighbor();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame()) + 20.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91022, s, 0.0, 5.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 91023, s, 0.0, 2.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"91022", "91023"});
  ASSERT_TRUE(Has("91022"));
  ASSERT_TRUE(Has("91023"));
  AllowMarks();
  MarkRightSideUnusable();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderBranchTest, Efficiency_FastFront_StaysFollow) {
  // A front vehicle faster than every low-speed ratio is not a reason.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 20.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91024, s, 0.0, 80.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"91024"});
  ASSERT_TRUE(Has("91024"));
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderBranchTest, Oncoming_AlignedHeading_KeepsCruise) {
  // Heading within 120 deg of the ego is not oncoming, so cruise is untouched.
  // The static counter has to pass 20 before that check runs.
  Prepare();
  MakeLeftNeighbor();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  // Beyond 20 m so the prepare-stage cruise cap does not hide the oncoming cut.
  const double s = ScnStage::EgoEndS(scn_.frame()) + 30.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91031, s, 0.0, 0.0, 0.0, 0.0, true,
      pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 91033, s + 5.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"91031", "91033"});
  ASSERT_TRUE(Has("91031"));
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(left)->set_travel_direction(
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  current->set_cruise_speed(33.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  for (int i = 0; i < 22; ++i) {
    EXPECT_TRUE(decider.Process(scn_.frame()));
  }
  EXPECT_DOUBLE_EQ(current->cruise_speed(), 33.0);
}

TEST_F(LaneDeciderBranchTest, Oncoming_OppositeHeading_CutsCruise) {
  // An opposite heading with the front vehicle inside 60 m cuts cruise to
  // ego speed minus 6 m/s, and not below 0.
  Prepare();
  MakeLeftNeighbor();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame()) + 30.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 91041, s, 0.0, 0.0, 0.0, 0.0, true,
      pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 91043, s + 25.0, 0.0, 8.0, 0.0, M_PI,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"91041", "91043"});
  ASSERT_TRUE(Has("91041"));
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(left)->set_travel_direction(
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  current->set_cruise_speed(33.0);
  const Obstacle* oncoming = nullptr;
  for (const auto* obstacle : scn_.frame()->obstacles()) {
    if (obstacle && obstacle->id() == "91043") {
      oncoming = obstacle;
    }
  }
  ASSERT_NE(oncoming, nullptr);
  const double heading_diff = std::fabs(pnc::NormalizeAngle(
      oncoming->perception_obstacle().heading() -
      pnc::TruckStateProvider::tractor_heading()));
  EXPECT_GT(heading_diff, M_PI * 2.0 / 3.0) << heading_diff;
  pnc::SLPoint block_sl;
  const Obstacle* block = nullptr;
  for (const auto* obstacle : scn_.frame()->obstacles()) {
    if (obstacle && obstacle->id() == "91041") {
      block = obstacle;
    }
  }
  ASSERT_NE(block, nullptr);
  current->reference_line().XYToSL(
      pnc::Vec2d(block->perception_obstacle().position().x(),
                 block->perception_obstacle().position().y()),
      &block_sl);
  const double gap = block_sl.s() - ScnStage::EgoEndS(scn_.frame());
  EXPECT_GT(gap, 3.0) << block_sl.s() << " l=" << block_sl.l();
  EXPECT_LT(gap, 60.0) << block_sl.s() << " l=" << block_sl.l();
  EXPECT_LT(std::fabs(block_sl.l()), 0.8) << block_sl.l();
  EXPECT_EQ(left->reference_line().travel_direction(),
            pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  EXPECT_GT(oncoming->speed(),
            base_.static_obstacle_speed_threshold());
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  for (int i = 0; i < 22; ++i) {
    EXPECT_TRUE(decider.Process(scn_.frame()));
  }
  const double expected =
      std::max(ScnStage::EgoSpeed(scn_.frame()) - 6.0, 0.0);
  EXPECT_NEAR(current->cruise_speed(), expected, 1e-6);
}

TEST_F(LaneDeciderBranchTest, EmergencyLane_LaneFollow_PreparesLeft) {
  // Lane-follow on an emergency lane changes left once the ego is rightmost.
  Prepare();
  MakeLeftNeighbor();
  MarkRightSideUnusable();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(current)->set_is_emergency_lane(true);
  ScnStage::MutableLine(current)->set_lane_type(pnc::LaneType::LAT_EMERGENCY);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_emergency_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderBranchTest, EmergencyLane_OtherScenario_StaysFollow) {
  // The emergency-lane change is only for the lane-follow scenario.
  Prepare();
  MarkRightSideUnusable();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ScnStage::MutableLine(current)->set_is_emergency_lane(true);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_scenario_type(pnc::ScenarioType::PLATOON);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_emergency_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
