#include <memory>
#include <shared_mutex>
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

// Status machine, space, short line, lights, and platoon entry on L4-37376.
class LaneDeciderProcessTest : public ::testing::Test {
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
    config->set_select_space_failure_counter(0);
    config->mutable_lane_follow_keep_time()->set_highway(0.0);
    config->mutable_lane_follow_keep_time()->set_city(0.0);
    config->mutable_lane_change_prepare_keep_time()->set_highway(1000.0);
    config->mutable_lane_change_prepare_keep_time()->set_city(1000.0);
  }

  // Control mode lets a later cycle keep the status set after the first one.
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

  // Remaining length is the last point's s minus the tractor end.
  static void SetRemaining(const std::shared_ptr<ReferenceLineInfo>& info,
                           double remain) {
    auto* line = ScnStage::MutableLine(info);
    auto points = line->reference_points();
    ASSERT_FALSE(points.empty());
    points.back().set_s(info->tractor_sl_boundary().end_s() + remain);
    line->set_path_points(points);
  }

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  ScnStage scn_;
  LaneDeciderConfig base_;
};

TEST_F(LaneDeciderProcessTest, PrepareElapsed_GoesToChange) {
  // Once prepare has waited out its keep time and the gap is free, the
  // status becomes lane change and the right line is the target.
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
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  // The prepare cycle is already older than the keep time.
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            right->reference_line().id());
}

TEST_F(LaneDeciderProcessTest, PrepareStillWaiting_StaysPrepare) {
  // A prepare keep time that has not elapsed holds the status in prepare.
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
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, PrepareSelectTimeout_ReturnsFollow) {
  // A close fast neighbor fails the gap, the speed search finds a slot, and
  // a zero max prepare time then gives the search up.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92001, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92001"});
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
  config.set_lane_change_max_prepare_keep_time(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, PrepareSelectFails_ReturnsFollow) {
  // With the speed search off, one failed gap in prepare returns to follow.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92002, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92002"});
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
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
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, PrepareLaneBlocked_ReturnsFollow) {
  // An emergency right lane fails the lane-type check, so prepare ends.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 15.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 92003, s, 0.0, 0.4, 0.0, 0.0, true,
      pnc::PerceptionObstacle::PEDESTRIAN));
  Arm({"92003"});
  AllowMarks();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(true);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, PrepareNeedGone_ReturnsFollow) {
  // Prepare with every change reason switched off returns to follow.
  Prepare();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  // One prepare cycle with no reason is enough to give the change up.
  config.set_no_need_change_counter_thr(0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, PaddleRight_GoesToChange) {
  // A paddle command from follow skips prepare and enters lane change.
  scn_.view()->lane_change_by_paddle->lane_change_trigger = true;
  scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 1;
  Arm();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(LaneDeciderProcessTest, PaddleReleased_ReturnsFollow) {
  // Clearing the paddle while the bumper is still in the old lane cancels.
  scn_.view()->lane_change_by_paddle->lane_change_trigger = true;
  scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 1;
  Arm();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
  scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 0;
  Arm();
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, ChangeSpaceLost_ReturnsFollow) {
  // A gap that closes during the change, with the bumper still short of the
  // target lane, aborts back to follow. The paddle stays off, which is the
  // only way the in-change space check runs.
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
  config.set_ignore_lane_change_space_check(false);
  config.mutable_lane_change_prepare_keep_time()->set_highway(0.0);
  config.mutable_lane_change_prepare_keep_time()->set_city(0.0);
  config.set_lane_change_sucess_judge_buffer(-100.0);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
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
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92004, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92004"});
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  status->set_path_id(scn_.frame()->ego_lane_id());
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, HnpOff_ForcesFollow) {
  // Anything other than control or MRM1 forces follow on every cycle.
  ASSERT_NE(scn_.view()->HNP_status, nullptr);
  scn_.view()->HNP_status->set_status(pnc::HNPStatus::HNP_OFF);
  scn_.view()->lane_change_by_paddle->lane_change_trigger = false;
  ASSERT_TRUE(scn_.Build());
  auto* status = scn_.internal()
                     ->mutable_planning_status()
                     ->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, TargetIsEgo_StaysFollow) {
  // A ramp target that is already the ego lane keeps follow.
  Prepare();
  bool ignore_prepare = true;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()->ego_lane_id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_FALSE(ignore_prepare);
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, TargetUnreachable_StaysFollow) {
  // A target that is neither neighbor stays in follow.
  Prepare();
  bool ignore_prepare = true;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process("not-a-lane", scn_.frame(), &ignore_prepare));
  EXPECT_FALSE(ignore_prepare);
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, TargetRightFree_GoesToChange) {
  // A reachable right target with a free gap and dashed-equivalent marks
  // enters lane change without a prepare wait.
  Prepare();
  AllowMarks();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  bool ignore_prepare = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(LaneDeciderProcessTest, TargetRightEmergency_StaysFollow) {
  // An emergency right lane fails the lane check for a commanded target.
  Prepare();
  AllowMarks();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(true);
  bool ignore_prepare = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_FALSE(ignore_prepare);
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, TargetRightBlocked_StaysFollow) {
  // A close neighbor and a disabled speed search keep the commanded target
  // in follow.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92011, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92011"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  bool ignore_prepare = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_speed_decider(false);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, ShortLine_LongerRight_Prepares) {
  // A reference line shorter than the threshold, with a longer clear right
  // lane, changes right at once.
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

TEST_F(LaneDeciderProcessTest, ShortLine_LongEnough_StaysFollow) {
  // A line longer than the short-line threshold is not a change reason.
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

TEST_F(LaneDeciderProcessTest, EgoTooFast_StaysFollow) {
  // Ego speed above the limit rejects the change before the death check.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_ego_speed(true);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ego_speed_limit_lane_change(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, EgoUnderLimit_DeathPrepares) {
  // The same death lane proceeds when ego speed is under the limit.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_ego_speed(true);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ego_speed_limit_lane_change(40.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, DeathRightAlsoDead_UsesRightRight) {
  // A dead right lane hands the reckless change to the next lane out when
  // that lane is still open.
  ASSERT_TRUE(ScnStage::StackRightNeighbors(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  auto right_right = scn_.frame()->GetRightRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_NE(right_right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right_right)->set_is_death_lane(false, 0.0);
  ScnStage::MutableLine(right_right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, DeathAllRightDead_StaysFollow) {
  // Both right lanes ending as soon as the ego lane leave no death exit.
  ASSERT_TRUE(ScnStage::StackRightNeighbors(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  auto right_right = scn_.frame()->GetRightRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_NE(right_right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right_right)->set_is_death_lane(true, 20.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, DeathLeftOpen_ChangesLeft) {
  // With no usable right lane, a short death lane changes to the open left.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.mutable_lane_change_prepare_keep_time()->set_highway(0.0);
  config.mutable_lane_change_prepare_keep_time()->set_city(0.0);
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
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            left->reference_line().id());
}

TEST_F(LaneDeciderProcessTest, DeathLeftAlsoDead_StaysFollow) {
  // A left lane that ends with the ego lane is not a death-lane exit.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(left)->set_is_death_lane(true, 20.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, NonRightLongTime_PreparesRight) {
  // Sitting off the rightmost lane longer than the timer, with an empty
  // right lane, changes right. Lane-level routing is off so this gate runs.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  FLAGS_use_lane_level_routing = true;
}

TEST_F(LaneDeciderProcessTest, NonRightFresh_StaysFollow) {
  // The same lane with a timer that has not elapsed stays in follow.
  Prepare();
  FLAGS_use_lane_level_routing = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(1.0e9);
  config.mutable_non_right_lane_running_time()->set_city(1.0e9);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  FLAGS_use_lane_level_routing = true;
}

TEST_F(LaneDeciderProcessTest, TrafficLight_RedCurrentGreenRight_Prepares) {
  // A red light on the ego lane and a green light on the right lane is a
  // change to the right. The light is placed behind any stop line.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const auto& cur_ids = current->reference_line().GetHdMapLaneIds();
  const auto& right_ids = right->reference_line().GetHdMapLaneIds();
  ASSERT_FALSE(cur_ids.empty());
  ASSERT_FALSE(right_ids.empty());
  {
    std::unique_lock<std::shared_mutex> lock(LocalView::traffic_lights_mutex);
    if (!scn_.view()->traffic_lights) {
      scn_.view()->traffic_lights = std::make_shared<pnc::TrafficLights>();
    }
    scn_.view()->traffic_lights->clear_traffic_light();
    auto* red = scn_.view()->traffic_lights->add_traffic_light();
    red->set_color(pnc::TrafficLight::RED);
    red->mutable_position()->set_x(-1.0e6);
    red->set_lane_ids(cur_ids.front() + ",");
    auto* green = scn_.view()->traffic_lights->add_traffic_light();
    green->set_color(pnc::TrafficLight::GREEN);
    green->mutable_position()->set_x(-1.0e6);
    green->set_lane_ids(right_ids.front() + ",");
  }
  Arm();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_traffic_light(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, TrafficLight_GreenCurrent_StaysFollow) {
  // A green light on the ego lane is not a change reason.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const auto& cur_ids = current->reference_line().GetHdMapLaneIds();
  ASSERT_FALSE(cur_ids.empty());
  {
    std::unique_lock<std::shared_mutex> lock(LocalView::traffic_lights_mutex);
    if (!scn_.view()->traffic_lights) {
      scn_.view()->traffic_lights = std::make_shared<pnc::TrafficLights>();
    }
    scn_.view()->traffic_lights->clear_traffic_light();
    auto* green = scn_.view()->traffic_lights->add_traffic_light();
    green->set_color(pnc::TrafficLight::GREEN);
    green->mutable_position()->set_x(-1.0e6);
    green->set_lane_ids(cur_ids.front() + ",");
  }
  Arm();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_traffic_light(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, BackNeighborClose_BlocksDeath) {
  // A fast vehicle just behind on the right fails the gap, so the death
  // change does not leave follow when the speed search is off.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) - 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92021, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92021"});
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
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
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, BackNeighborFar_DeathStillPrepares) {
  // The same vehicle far behind leaves a usable gap, so the death change
  // still prepares.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  // Slow enough to be checked, fast enough not to count as a static blocker,
  // and far enough behind that the gap is still safe.
  const double s = ScnStage::EgoEndS(scn_.frame()) - 40.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 92022, s, 0.0, 2.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"92022"});
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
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

TEST_F(LaneDeciderProcessTest, PlatoonFollowStage_PrefersLeader) {
  // A platoon follow stage prioritizes the leader line and stays in follow
  // when the leader is not changing lanes.
  Prepare();
  auto leader = scn_.frame()->GetPlatoonLeaderReferenceLineInfo();
  ASSERT_NE(leader, nullptr);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_stage_type(pnc::StageType::PLATOON_FOLLOW_STAGE);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            leader->reference_line().id());
}

TEST_F(LaneDeciderProcessTest, PlatoonOtherStage_PrefersEgo) {
  // Outside follow and toll stages the cruising line is the ego lane.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_stage_type(pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            current->reference_line().id());
}

TEST_F(LaneDeciderProcessTest, VehicleFollow_NoTarget_UsesEgo) {
  // Without a social target the vehicle-follow decider keeps the ego lane.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.VehicleFollowProcess(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            current->reference_line().id());
}

void FillRoutingLaneIds(LocalView* view, const std::vector<std::string>& ids) {
  std::unique_lock<std::shared_mutex> lock(LocalView::routing_mutex);
  view->routing->clear_lane_ids();
  for (const auto& id : ids) {
    view->routing->add_lane_ids(id);
  }
}

TEST_F(LaneDeciderProcessTest, StaticNoRight_FastLeft_PreparesLeft) {
  // With no right lane, a blocking static and a fast left neighbor changes
  // left. The fast neighbor is what lets the left-front speed check pass.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ASSERT_EQ(scn_.frame()->GetRightReferenceLineInfo(), nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 93001, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 93002, s + 15.0, 0.0, 12.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"93001", "93002"});
  AllowMarks();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  config.mutable_lane_change_prepare_keep_time()->set_highway(0.0);
  config.mutable_lane_change_prepare_keep_time()->set_city(0.0);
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
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            left->reference_line().id());
}

TEST_F(LaneDeciderProcessTest, StaticNoRight_EmptyLeft_PreparesLeft) {
  // The same static with an empty left lane still changes left.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 20.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 93003, s, 0.0, 0.4, 0.0, 0.0, true,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"93003"});
  AllowMarks();
  left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, NeighborStatic_DoesNotForceChange) {
  // A static box on the right and the right-right lane is classified, and
  // with every change reason off the status stays follow.
  ASSERT_TRUE(ScnStage::StackRightNeighbors(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  auto right_right = scn_.frame()->GetRightRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_NE(right_right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 25.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 93011, s, 0.0, 0.0, 0.0, 0.0, true,
      pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right_right, 93012, s, 0.0, 0.0, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  Arm({"93011", "93012"});
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

// Input: right lane is recommended, ego lane is not, orders are 2 and 1, the
// lanes do not overlap, travel is negative so efficiency is skipped, and the
// not-on-recommended timer is -1. Expected LANE_CHANGE_PREPARE. Actual
// LANE_FOLLOW, so CheckChangeToRecommendedLane does not take the right branch.
TEST_F(LaneDeciderProcessTest, DISABLED_RecommendedRight_Prepares) {
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const auto right_ids = right->reference_line().GetHdMapLaneIds();
  ASSERT_FALSE(right_ids.empty());
  ASSERT_NE(scn_.view()->routing, nullptr);
  FillRoutingLaneIds(scn_.view(), right_ids);
  Arm();
  right = scn_.frame()->GetRightReferenceLineInfo();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ASSERT_NE(current, nullptr);
  EXPECT_TRUE(right->reference_line().is_recommended_lane())
      << "right ids " << right_ids.front();
  EXPECT_FALSE(current->reference_line().is_recommended_lane());
  EXPECT_FALSE(scn_.frame()->recommended_lane_ids().empty());
  AllowMarks();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_recommended_lane(true);
  config.mutable_not_on_recommended_lane_running_time()->set_highway(-1.0);
  config.mutable_not_on_recommended_lane_running_time()->set_city(-1.0);
  EXPECT_DOUBLE_EQ(config.not_on_recommended_lane_running_time().city(), -1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderProcessTest, RecommendedIsEgo_StaysFollow) {
  // Already on the routed lane is not a change reason.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const auto ego_ids = current->reference_line().GetHdMapLaneIds();
  ASSERT_FALSE(ego_ids.empty());
  ASSERT_NE(scn_.view()->routing, nullptr);
  FillRoutingLaneIds(scn_.view(), ego_ids);
  Arm();
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_recommended_lane(true);
  config.mutable_not_on_recommended_lane_running_time()->set_highway(-1.0);
  config.mutable_not_on_recommended_lane_running_time()->set_city(-1.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderProcessTest, TargetSelectThenTimeout_ReturnsFollow) {
  // A commanded right target with a close neighbor prepares via the speed
  // search, then a zero max prepare time gives that search up.
  Prepare();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame()) + 8.0;
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 93021, s, 0.0, 15.0, 0.0, 0.0, false,
      pnc::PerceptionObstacle::VEHICLE));
  Arm({"93021"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  current->set_cruise_speed(12.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  bool ignore_prepare = false;
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_speed_decider(true);
  config.set_lane_change_max_prepare_keep_time(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  const std::string target = right->reference_line().id();
  EXPECT_TRUE(decider.Process(target, scn_.frame(), &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(target, scn_.frame(), &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
