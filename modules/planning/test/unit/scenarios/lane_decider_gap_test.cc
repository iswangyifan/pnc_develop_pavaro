#include <cmath>
#include <memory>
#include <shared_mutex>
#include <string>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "gtest/gtest.h"
#include "scenarios/common/lane_decider.h"
#include "support/scn2_view.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Front-obstacle, short-line, neighbor-gap, and lane-order pairs.
class LaneDeciderGapTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(6));
    ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &base_));
  }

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
    config->set_traffic_efficiency_ratio(1.2);
    config->mutable_lane_follow_keep_time()->set_highway(0.0);
    config->mutable_lane_follow_keep_time()->set_city(0.0);
    config->mutable_lane_change_prepare_keep_time()->set_highway(1000.0);
    config->mutable_lane_change_prepare_keep_time()->set_city(1000.0);
    config->mutable_front_low_speed_ratio_level_one()->set_highway(0.8);
    config->mutable_front_low_speed_ratio_level_one()->set_city(0.8);
    config->mutable_front_low_speed_ratio_level_two()->set_highway(0.4);
    config->mutable_front_low_speed_ratio_level_two()->set_city(0.4);
    config->mutable_front_low_speed_ratio_level_three()->set_highway(0.2);
    config->mutable_front_low_speed_ratio_level_three()->set_city(0.2);
    config->mutable_front_low_speed_level_one_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_one_counter_thr()->set_city(1.0);
    config->mutable_front_low_speed_level_two_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_two_counter_thr()->set_city(1.0);
    config->mutable_front_low_speed_level_three_counter_thr()->set_highway(1.0);
    config->mutable_front_low_speed_level_three_counter_thr()->set_city(1.0);
  }

  void HoldControl() {
    ASSERT_NE(scn_.view()->HNP_status, nullptr);
    scn_.view()->HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  }

  void Arm(const std::vector<std::string>& keep = {}) {
    HoldControl();
    ASSERT_TRUE(scn_.Build());
    auto* status = scn_.internal()
                       ->mutable_planning_status()
                       ->mutable_lane_change_status();
    status->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->set_timestamp(0.0);
    ScnStage::PushObstaclesOffLanes(scn_.frame(), keep);
  }

  void Prepare() {
    scn_.view()->lane_change_by_paddle->lane_change_trigger = false;
    scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 0;
    Arm();
  }

  void AllowMarks() {
    auto current = scn_.frame()->GetCurrentReferenceLineInfo();
    ASSERT_NE(current, nullptr);
    ScnStage::MutableLine(current)->set_travel_direction(
        pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  }

  static void SetRemaining(const std::shared_ptr<ReferenceLineInfo>& info,
                           double remain) {
    auto* line = ScnStage::MutableLine(info);
    auto points = line->reference_points();
    ASSERT_FALSE(points.empty());
    points.back().set_s(info->tractor_sl_boundary().end_s() + remain);
    line->set_path_points(points);
  }

  static void SetRoutingLaneIds(LocalView* view,
                                const std::vector<std::string>& ids) {
    std::unique_lock<std::shared_mutex> lock(LocalView::routing_mutex);
    view->routing->clear_lane_ids();
    for (const auto& id : ids) {
      view->routing->add_lane_ids(id);
    }
  }

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  ScnStage scn_;
  LaneDeciderConfig base_;
};

TEST_F(LaneDeciderGapTest, NearFront_Static_Prepares) {
  // A blocking static just ahead is recorded on the current lane and the
  // empty right lane is the way out.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 95001, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  Arm({"95001"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, EmptyRoad_NoFront_StaysFollow) {
  // No predicted obstacle, so the near-obstacle list stays empty and a
  // static-obstacle change is not requested.
  {
    std::unique_lock<std::shared_mutex> lock(
        LocalView::prediction_obstacles_mutex);
    scn_.view()->prediction_obstacles->clear_prediction_obstacle();
  }
  Prepare();
  EXPECT_TRUE(scn_.frame()->obstacles().empty());
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, Static_FastRightFront_Prepares) {
  // The front vehicle is static and the right-front neighbor is moving, so
  // the right lane is accepted.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  EXPECT_EQ(right->reference_line().id(), "44");
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 95011, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 95012, s + 18.0, -1.5, 12.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"95011", "95012"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, MovingFront_NotStatic_StaysFollow) {
  // A vehicle ahead at normal speed is not a static blocker.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 95021, s + 20.0, 0.0, 12.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"95021"});
  AllowMarks();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, LowFront_PreparesRight) {
  // The vehicle ahead is below the level-one ratio. Routing recommends the
  // faster right lane, so the low-speed check requests a right change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_FALSE(right->reference_line().GetHdMapLaneIds().empty());
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 95031, s + 20.0, 0.0, 10.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 95032, s + 15.0, -1.5, 20.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  SetRoutingLaneIds(scn_.view(), right->reference_line().GetHdMapLaneIds());
  Arm({"95031", "95032"});
  AllowMarks();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  current->set_cruise_speed(30.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, FastFront_NotLow_StaysFollow) {
  // The vehicle ahead is above every low-speed ratio, so the check is false.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 95041, s + 20.0, 0.0, 40.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"95041"});
  AllowMarks();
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

TEST_F(LaneDeciderGapTest, ShortLine_NotEnough_Prepares) {
  // Remaining length under the short-line threshold, with a longer right
  // line, requests a right change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  SetRemaining(current, 20.0);
  SetRemaining(right, 400.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, ShortLine_LongEnough_StaysFollow) {
  // Remaining length above the threshold does not request a change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  SetRemaining(current, 500.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, RightGap_Occupied_StaysFollow) {
  // Lane 44 has a vehicle just ahead and one just behind, so the gap is
  // too small for a death-lane change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  EXPECT_EQ(right->reference_line().id(), "44");
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 95051, s + 6.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 95052, s - 8.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"95051", "95052"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_speed_decider(false);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, RightGap_Empty_Prepares) {
  // The same death lane with lane 44 empty has room to prepare a change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  EXPECT_EQ(right->reference_line().id(), "44");
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_speed_decider(false);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, LeftEfficiency_NoLeftLine_Skipped) {
  // l4_45312 has a real left lane. Recommending that lane and clearing it
  // makes JudgeLeftLaneEfficiencyToEgoSpeed accept the change. With the left
  // line removed, that check is not reached and the status stays follow.
  LocalView captured;
  ASSERT_TRUE(Scn2View::Capture("replay/l4_45312_left_lane.rec.gz", 8, &captured));
  *scn_.view() = captured;
  HoldControl();
  ASSERT_TRUE(scn_.Build());
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  ASSERT_NE(current, nullptr);
  const auto left_ids = left->reference_line().GetHdMapLaneIds();
  ASSERT_FALSE(left_ids.empty());
  SetRoutingLaneIds(scn_.view(), left_ids);
  ASSERT_TRUE(scn_.Build());
  left = scn_.frame()->GetLeftReferenceLineInfo();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  ASSERT_NE(current, nullptr);
  EXPECT_FALSE(scn_.frame()->recommended_lane_ids().empty());
  ScnStage::MutableLine(current)->set_travel_direction(
      pnc::TravelDirection::IN_POSITIVE_DIRECTION);
  ScnStage::MutableLine(current)->set_lane_type(pnc::LaneType::LAT_ON_RAMP);
  ScnStage::MutableLine(current)->set_lane_order(pnc::LaneOrder::SECOND_LANE);
  ScnStage::MutableLine(left)->set_lane_order(pnc::LaneOrder::FORTH_LANE);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  ScnStage::PushObstaclesOffLanes(scn_.frame());
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_recommended_lane(true);
  config.mutable_not_on_recommended_lane_running_time()->set_highway(-1.0);
  config.mutable_not_on_recommended_lane_running_time()->set_city(-1.0);
  auto* lane_status = scn_.internal()
                          ->mutable_planning_status()
                          ->mutable_lane_change_status();
  lane_status->set_status(LaneChangeStatus::LANE_FOLLOW);
  lane_status->set_timestamp(0.0);
  auto internal = scn_.internal();
  LaneDecider with_left(config, internal);
  EXPECT_TRUE(with_left.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  ScnStage::KeepNearestLane(scn_.view());
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(scn_.frame()->GetLeftReferenceLineInfo(), nullptr);
  lane_status = scn_.internal()
                    ->mutable_planning_status()
                    ->mutable_lane_change_status();
  lane_status->set_status(LaneChangeStatus::LANE_FOLLOW);
  lane_status->set_timestamp(0.0);
  LaneDecider no_left(config, internal);
  EXPECT_TRUE(no_left.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, LaneOrder_NotRightmost_Prepares) {
  // A usable right lane makes the ego non-rightmost, so the non-right timer
  // requests a right change.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  AllowMarks();
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  FLAGS_use_lane_level_routing = true;
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, LaneOrder_RightEmergency_StaysFollow) {
  // An emergency right lane is dropped from the order, the ego becomes the
  // rightmost, and the non-right check does not fire.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(true);
  AllowMarks();
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  FLAGS_use_lane_level_routing = true;
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, FollowKeep_NotElapsed_StaysFollow) {
  // The non-right reason is already true, but the follow keep time has not
  // elapsed, so the status stays follow.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  AllowMarks();
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(pnc::Time::NowInSeconds());
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);
  config.mutable_lane_follow_keep_time()->set_highway(1000.0);
  config.mutable_lane_follow_keep_time()->set_city(1000.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  FLAGS_use_lane_level_routing = true;
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, FollowKeep_Elapsed_Prepares) {
  // The same reason with a zero keep time prepares immediately.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  AllowMarks();
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  FLAGS_use_lane_level_routing = true;
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderGapTest, ChangeArrived_ReturnsFollow) {
  // Once the bumper test says the change has landed on a new line and no
  // start point was stored, the status returns to follow.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.mutable_lane_change_prepare_keep_time()->set_highway(0.0);
  config.mutable_lane_change_prepare_keep_time()->set_city(0.0);
  config.set_lane_change_sucess_judge_buffer(100.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_path_id(right->reference_line().id());
  status->clear_change_start_point();
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderGapTest, ChangeNotArrived_StaysChange) {
  // The bumper is still inside the lane, so a free gap keeps lane change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.mutable_lane_change_prepare_keep_time()->set_highway(0.0);
  config.mutable_lane_change_prepare_keep_time()->set_city(0.0);
  config.set_lane_change_sucess_judge_buffer(-100.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
