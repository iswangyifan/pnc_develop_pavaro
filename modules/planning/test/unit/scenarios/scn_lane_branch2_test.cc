#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "scenarios/common/lane_decider.h"
#include "support/scn2_view.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Uncovered lane-decider branches: static versus moving traffic, a short or
// dead current line, neighbor gaps, and the ramp / platoon state machine.
class ScnLaneBranch2Test : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(6));
    ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &base_));
  }

  static void OpenOne(LaneDeciderConfig* config) {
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
    config->set_enable_lane_change_speed_decider(false);
    config->set_ignore_lane_change_space_check(true);
    config->set_static_obs_speed_counter_thr(0);
    config->set_curv_radius_thr(1.0);
    config->mutable_lane_follow_keep_time()->set_highway(0.0);
    config->mutable_lane_follow_keep_time()->set_city(0.0);
    config->mutable_lane_change_prepare_keep_time()->set_highway(0.0);
    config->mutable_lane_change_prepare_keep_time()->set_city(0.0);
  }

  void HoldControl() {
    scn_.view()->HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    scn_.view()->lane_change_by_paddle->lane_change_trigger = false;
    scn_.view()->lane_change_by_paddle->lane_change_command_from_panel = 0;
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

  void LoadLeft() {
    LocalView captured;
    ASSERT_TRUE(Scn2View::Capture("replay/l4_45312_left_lane.rec.gz", 8,
                                  &captured));
    *scn_.view() = captured;
    KeepEgoAndLeft(scn_.view());
  }

  void LoadFollow() {
    LocalView captured;
    ASSERT_TRUE(Scn2View::Capture("replay/l4_37376_lc_cancel.rec.gz", 10,
                                  &captured));
    *scn_.view() = captured;
  }

  // Drop the geometric right lane, then make ego the rightmost order so the
  // leader line is not treated as a right neighbor.
  static void KeepEgoAndLeft(LocalView* view) {
    auto* lanes = view->em_lanes->mutable_lane_info();
    struct Kept {
      double abs_y = 0.0;
      std::decay_t<decltype(lanes->Get(0))> lane;
    };
    std::vector<Kept> kept;
    for (int i = 0; i < lanes->size(); ++i) {
      const auto& points = lanes->Get(i).pts_center();
      if (points.empty()) {
        continue;
      }
      double nearest_x = std::numeric_limits<double>::infinity();
      double y_at_ego = 0.0;
      for (const auto& point : points) {
        if (std::fabs(point.x()) < nearest_x) {
          nearest_x = std::fabs(point.x());
          y_at_ego = point.y();
        }
      }
      if (y_at_ego > -1.5) {
        kept.push_back(Kept{std::fabs(y_at_ego), lanes->Get(i)});
      }
    }
    if (kept.empty()) {
      return;
    }
    int ego = 0;
    for (int i = 1; i < static_cast<int>(kept.size()); ++i) {
      if (kept[i].abs_y < kept[ego].abs_y) {
        ego = i;
      }
    }
    for (int i = 0; i < static_cast<int>(kept.size()); ++i) {
      kept[i].lane.set_lane_order(i == ego ? pnc::LaneOrder::FIRST_LANE
                                           : pnc::LaneOrder::SECOND_LANE);
    }
    lanes->Clear();
    for (const auto& item : kept) {
      *lanes->Add() = item.lane;
    }
  }

  static void AllowMarks(const std::shared_ptr<ReferenceLineInfo>& info) {
    ScnStage::MutableLine(info)->set_travel_direction(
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

  // The leader line is order 1, so the frame treats it as the right neighbor.
  // Marking it emergency drops it out of the left-change order check.
  void SealLeaderRight() {
    auto right = scn_.frame()->GetRightReferenceLineInfo();
    if (right && right->reference_line().id() == "9999") {
      ScnStage::MutableLine(right)->set_is_emergency_lane(true);
    }
  }

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  std::string FrontId() {
    const auto lines = scn_.frame()->GetPrioritizedReferenceLineInfos();
    if (lines.empty() || !lines.front()) {
      return "";
    }
    return lines.front()->reference_line().id();
  }

  ScnStage scn_;
  LaneDeciderConfig base_;
};

TEST_F(ScnLaneBranch2Test, AheadStatic_NearFrontAndBack_Prepares) {
  // A stopped vehicle just ahead, plus one behind, is recorded on the ego
  // line. The empty right lane is the way out.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 96001, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 96002, s - 15.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96001", "96002"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, AheadMoving_NearFront_StaysFollow) {
  // A vehicle at a normal speed is not a static blocker, so ego stays put.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 96011, s + 20.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96011"});
  AllowMarks(scn_.frame()->GetCurrentReferenceLineInfo());
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, AheadStatic_LeftOpen_Prepares) {
  // Ego is the rightmost lane, so a stopped vehicle ahead leaves to the left.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  EXPECT_EQ(scn_.frame()->GetRightReferenceLineInfo(), nullptr);
  EXPECT_EQ(left->reference_line().id(), "105");
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 96021, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96021"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  left = scn_.frame()->GetLeftReferenceLineInfo();
  AllowMarks(current);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, AheadMoving_LeftOpen_StaysFollow) {
  // The same left-only road with a moving front vehicle does not change.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 96031, s + 20.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96031"});
  AllowMarks(scn_.frame()->GetCurrentReferenceLineInfo());
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, ShortRemain_LeftLonger_Prepares) {
  // Remaining length under 120 m, with a longer left line, changes left.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  SetRemaining(current, 20.0);
  SetRemaining(left, 400.0);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  SealLeaderRight();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, ShortRemain_LongEnough_StaysFollow) {
  // Remaining length above the threshold does not request a change.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  SetRemaining(current, 500.0);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, DeathLane_LeftOpen_Prepares) {
  // A short death end on the current line, with a live left line, changes left.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  SealLeaderRight();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, DeathLane_NotDeath_StaysFollow) {
  // A live current line does not take the death-lane change.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, RightGap_CarsAheadAndBehind_StaysFollow) {
  // Lane 44 has a car just ahead and one just behind, so the gap is too small.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  EXPECT_EQ(right->reference_line().id(), "44");
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 96041, s + 6.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 96042, s - 8.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96041", "96042"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, RightGap_Empty_Prepares) {
  // The same death end with lane 44 empty is clear to prepare.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, LeftGap_CarsAheadAndBehind_StaysFollow) {
  // A left lane with cars just ahead and behind is not a usable gap.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 96051, s + 6.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 96052, s - 8.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96051", "96052"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  left = scn_.frame()->GetLeftReferenceLineInfo();
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  SealLeaderRight();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, LeftGap_Empty_Prepares) {
  // An empty left lane beside a short death end is clear to prepare.
  LoadLeft();
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ScnStage::MutableLine(current)->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(left)->set_is_emergency_lane(false);
  ScnStage::MutableLine(left)->set_is_death_lane(false, 0.0);
  SealLeaderRight();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_enable_lane_change_away_death_lane(true);
  config.set_ignore_lane_change_space_check(false);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(ScnLaneBranch2Test, PlatoonPrepare_Forward_ReturnsFollow) {
  // Follow stage prefers the leader line. A prepare with a forward decision
  // goes back to follow. An unset status still selects a cruise line.
  LoadFollow();
  HoldControl();
  ASSERT_TRUE(scn_.Build());
  auto leader = scn_.frame()->GetPlatoonLeaderReferenceLineInfo();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(leader, nullptr);
  ASSERT_NE(current, nullptr);
  auto internal = scn_.internal();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  internal->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_stage_type(pnc::StageType::PLATOON_FOLLOW_STAGE);
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider follow(config, internal);
  EXPECT_TRUE(follow.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(FrontId(), leader->reference_line().id());

  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  LaneDecider prepare(config, internal);
  EXPECT_TRUE(prepare.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);

  status->clear_status();
  LaneDecider unknown(config, internal);
  EXPECT_TRUE(unknown.PlatooningProcess(scn_.frame()));
  EXPECT_FALSE(FrontId().empty());
}

TEST_F(ScnLaneBranch2Test, PlatoonOtherStage_PrefersEgo) {
  // A lane-keep stage does not prioritize the leader line.
  LoadFollow();
  HoldControl();
  ASSERT_TRUE(scn_.Build());
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  auto internal = scn_.internal();
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  internal->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_stage_type(pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider cruise(config, internal);
  EXPECT_TRUE(cruise.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(FrontId(), current->reference_line().id());

  // Under 30 m remaining, the same stage prioritizes the leader line.
  auto leader = scn_.frame()->GetPlatoonLeaderReferenceLineInfo();
  ASSERT_NE(leader, nullptr);
  ASSERT_NE(leader->reference_line().id(), current->reference_line().id());
  SetRemaining(current, 20.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider short_line(config, internal);
  EXPECT_TRUE(short_line.PlatooningProcess(scn_.frame()));
  EXPECT_EQ(FrontId(), leader->reference_line().id());
}

TEST_F(ScnLaneBranch2Test, RampSpace_Open_GoesToChange) {
  // The right line is the target and the space check is ignored, so the
  // ramp entry goes straight to lane change.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(ScnLaneBranch2Test, RampSpace_Blocked_StaysFollow) {
  // A car on the target line fails the space check, and the speed decider
  // is off, so the ramp entry stays in follow.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 96061, s + 6.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96061"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_ignore_lane_change_space_check(false);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, RampPrepare_Ready_GoesToChange) {
  // After the first control cycle, a prepare whose space check is ignored
  // promotes to lane change.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  auto internal = scn_.internal();
  LaneDecider first(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(
      first.Process(current->reference_line().id(), scn_.frame(), &ignore_prepare));
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  LaneDecider second(config, internal);
  ignore_prepare = true;
  EXPECT_TRUE(second.Process(right->reference_line().id(), scn_.frame(),
                             &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(ScnLaneBranch2Test, RampPrepare_EmergencyTarget_ReturnsFollow) {
  // The first call records a rightward decision. Marking that lane emergency
  // makes the following prepare illegal, so it returns to follow.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
  ScnStage::MutableLine(right)->set_is_emergency_lane(true);
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->set_timestamp(0.0);
  ignore_prepare = true;
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, RampChange_OnTarget_ReturnsFollow) {
  // Shift the lines so the bumper is past the success band, then a change
  // whose target is the ego lane finishes back to follow.
  ScnStage::ShiftCenterY(scn_.view(), 1.6);
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_GT(std::fabs(ScnStage::CurrentL(scn_.frame())), 1.1);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  const std::string ego_id = scn_.frame()->ego_lane_id();
  EXPECT_TRUE(decider.Process(ego_id, scn_.frame(), &ignore_prepare));
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(ego_id, scn_.frame(), &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(ScnLaneBranch2Test, RampChange_OffTarget_StaysChange) {
  // The bumper is still inside the half-width success band, and the target
  // is the other lane, so the change stays in lane change.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_NE(scn_.frame()->ego_lane_id(), right->reference_line().id());
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(scn_.frame()->ego_lane_id(), scn_.frame(),
                              &ignore_prepare));
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(ScnLaneBranch2Test, RampChange_SpaceLost_ReturnsFollow) {
  // A rightward change that loses its gap before the bumper crosses the
  // success band returns to follow.
  Arm();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 96071, s + 6.0, 0.0, 8.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"96071"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  right = scn_.frame()->GetRightReferenceLineInfo();
  AllowMarks(current);
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenOne(&config);
  config.set_ignore_lane_change_space_check(false);
  config.mutable_space_min_safe_dist()->set_highway(100.0);
  config.mutable_space_min_safe_dist()->set_city(100.0);
  config.set_space_hysteresis_buffer(0.0);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  bool ignore_prepare = false;
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_CHANGE);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(right->reference_line().id(), scn_.frame(),
                              &ignore_prepare));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
