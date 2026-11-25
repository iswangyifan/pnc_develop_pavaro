#include <cmath>
#include <list>
#include <memory>
#include <shared_mutex>
#include <string>
#include <vector>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "scenarios/common/lane_decider.h"
#include "support/d_scene.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Neighbor-front, short-line, efficiency average, and platoon offset pairs.
class LaneDeciderDeepTest : public ::testing::Test {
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

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  static void SetRoutingLaneIds(LocalView* view,
                                const std::vector<std::string>& ids) {
    std::unique_lock<std::shared_mutex> lock(LocalView::routing_mutex);
    view->routing->clear_lane_ids();
    for (const auto& id : ids) {
      view->routing->add_lane_ids(id);
    }
  }

  ScnStage scn_;
  LaneDeciderConfig base_;
};

TEST_F(LaneDeciderDeepTest, Static_FastRight_PreparesRight) {
  // A blocking static with a fast right-front neighbor prepares a right change.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94001, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 94002, s + 25.0, 0.0, 12.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"94001", "94002"});
  AllowMarks();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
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

TEST_F(LaneDeciderDeepTest, Static_SlowRight_StaysFollow) {
  // The right-front vehicle is itself static, so the right lane is not a way out.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94011, s + 20.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 94012, s + 15.0, 0.0, 0.4, 0.0, 0.0,
      true, pnc::PerceptionObstacle::VEHICLE));
  Arm({"94011", "94012"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_static_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderDeepTest, ShortLine_LongerLeft_PreparesLeft) {
  // No right lane, current remaining 20 m, left remaining 400 m: change left.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  ASSERT_EQ(scn_.frame()->GetRightReferenceLineInfo(), nullptr);
  SetRemaining(current, 20.0);
  SetRemaining(left, 400.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderDeepTest, ShortLine_LeftAlsoShort_StaysFollow) {
  // Both the current line and the only neighbor are short, so stay in follow.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(left, nullptr);
  SetRemaining(current, 20.0);
  SetRemaining(left, 20.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_reference_line_short(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderDeepTest, Efficiency_FastLeftAverage_Prepares) {
  // The left-front vehicle and the left-lane average are both faster than
  // the slow vehicle ahead, so the left lane is the efficient one.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left, nullptr);
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94021, s + 20.0, 0.0, 5.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 94022, s + 15.0, 0.0, 15.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"94021", "94022"});
  AllowMarks();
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

TEST_F(LaneDeciderDeepTest, Efficiency_MixedLeftAverage_StaysFollow) {
  // The nearest left vehicle is fast, but a slower one ahead pulls the
  // left-lane average under the front vehicle, so the change is refused.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94031, s + 20.0, 0.0, 5.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 94032, s + 15.0, 0.0, 15.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), left, 94033, s + 40.0, 0.0, 1.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"94031", "94032", "94033"});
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

TEST_F(LaneDeciderDeepTest, RecommendedRight_FastRight_Prepares) {
  // Routing recommends the right lane. A slow front and a fast right neighbor
  // prepare a right change through the efficiency check.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  ASSERT_NE(right, nullptr);
  ASSERT_FALSE(right->reference_line().GetHdMapLaneIds().empty());
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94041, s + 20.0, 0.0, 5.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 94042, s + 15.0, 0.0, 20.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  SetRoutingLaneIds(scn_.view(), right->reference_line().GetHdMapLaneIds());
  Arm({"94041", "94042"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
}

TEST_F(LaneDeciderDeepTest, RecommendedRight_SlowRight_StaysFollow) {
  // The recommended right lane is slower than the vehicle ahead, so it is
  // not the efficient lane.
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  auto right = scn_.frame()->GetRightReferenceLineInfo();
  ASSERT_NE(right, nullptr);
  ASSERT_FALSE(right->reference_line().GetHdMapLaneIds().empty());
  const double s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 94051, s + 20.0, 0.0, 5.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), right, 94052, s + 15.0, 0.0, 2.0, 0.0, 0.0,
      false, pnc::PerceptionObstacle::VEHICLE));
  SetRoutingLaneIds(scn_.view(), right->reference_line().GetHdMapLaneIds());
  Arm({"94051", "94052"});
  AllowMarks();
  right = scn_.frame()->GetRightReferenceLineInfo();
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  ScnStage::MutableLine(right)->set_is_emergency_lane(false);
  current->set_cruise_speed(30.0);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_low_speed_obstacle(true);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(scn_.frame()));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderDeepTest, Platoon_MatchedOrder_FollowsLeader) {
  // Ego and leader share an order but not a lane. Five safe cycles keep the
  // leader line as the cruise target.
  ScnStage::ShiftCenterY(scn_.view(), 2.0);
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  Prepare();
  auto leader = scn_.frame()->GetPlatoonLeaderReferenceLineInfo();
  ASSERT_NE(leader, nullptr);
  ASSERT_LT(std::fabs(ScnStage::CurrentL(scn_.frame())), 3.5);
  scn_.internal()
      ->mutable_planning_status()
      ->mutable_scenario_status()
      ->set_stage_type(pnc::StageType::PLATOON_FOLLOW_STAGE);
  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(decider.PlatooningProcess(scn_.frame()));
  }
  const auto prioritized = scn_.frame()->GetPrioritizedReferenceLineInfos();
  ASSERT_FALSE(prioritized.empty());
  EXPECT_EQ(prioritized.front()->reference_line().id(),
            leader->reference_line().id());
}

namespace {

ReferenceLine MakeStraightRefLine(const std::string& id, double y_offset,
                                  pnc::LaneOrder order, double len = 300.0) {
  std::vector<pnc::PathPoint> pts;
  for (double s = 0.0; s <= len; s += 2.0) {
    pnc::PathPoint pt;
    pt.set_x(s - 40.0);
    pt.set_y(y_offset);
    pt.set_theta(0.0);
    pt.set_s(s);
    pt.set_kappa(0.0);
    pts.push_back(pt);
  }
  ReferenceLine line;
  line.set_path_points(pts);
  line.set_id(id);
  line.set_lane_order(order);
  line.set_lane_width(3.75);
  line.set_left_road_width(8.0);
  line.set_right_road_width(8.0);
  line.set_lane_type(pnc::LaneType::LAT_NORMA);
  line.set_travel_direction(pnc::TravelDirection::IN_POSITIVE_DIRECTION);
  line.set_left_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
  line.set_right_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
  line.set_left_lane_marking_type(
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  line.set_right_lane_marking_type(
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  line.set_is_matched_routing_links(true);
  line.set_is_emergency_lane(false);
  line.set_is_death_lane(false, 500.0);
  return line;
}

}  // namespace

TEST_F(LaneDeciderDeepTest, FiveLaneGrid_NearObstaclesAndBackFrontSpaces) {
  // Build a custom 5-lane Frame (LL, L, Cur, R, RR) with front/back obstacles
  // on every lane, exercising GetNearObstaclesInfo, CheckLeftLaneFrontSpace,
  // CheckLeftLaneBackSpace, CheckRightLaneFrontSpace, CheckRightLaneBackSpace.
  LocalView* view = scn_.view();
  ASSERT_TRUE(pnc::TruckStateProvider::Update(
      *view->localization, *view->chassis_info, *view->trailer_detection));
  pnc::TruckState truck = pnc::TruckStateProvider::GetTruckState();
  truck.mutable_tractor_state()->set_x(0.0);
  truck.mutable_tractor_state()->set_y(0.0);
  truck.mutable_tractor_state()->set_heading(0.0);
  truck.mutable_tractor_state()->set_linear_velocity(15.0);

  ReferenceLine rr =
      MakeStraightRefLine("10", -7.5, pnc::LaneOrder::FIRST_LANE);
  ReferenceLine r =
      MakeStraightRefLine("20", -3.75, pnc::LaneOrder::SECOND_LANE);
  ReferenceLine cur =
      MakeStraightRefLine("30", 0.0, pnc::LaneOrder::THIRD_LANE);
  ReferenceLine l =
      MakeStraightRefLine("40", 3.75, pnc::LaneOrder::FORTH_LANE);
  ReferenceLine ll =
      MakeStraightRefLine("50", 7.5, pnc::LaneOrder::FIFTH_LANE);

  std::list<ReferenceLine> lines{rr, r, cur, l, ll};
  std::vector<pnc::TrajectoryPoint> stitch(1);
  stitch[0].mutable_path_point()->set_x(0.0);
  stitch[0].mutable_path_point()->set_y(0.0);
  stitch[0].mutable_path_point()->set_theta(0.0);
  stitch[0].set_v(15.0);

  {
    std::unique_lock<std::shared_mutex> lock(
        LocalView::prediction_obstacles_mutex);
    view->prediction_obstacles->clear_prediction_obstacle();
  }
  auto internal = scn_.internal();
  Frame base_frame;
  ASSERT_TRUE(base_frame.Init(pnc::Time::NowInSeconds(), truck, lines, *view,
                              internal, true, &stitch));
  ASSERT_NE(base_frame.GetCurrentReferenceLineInfo(), nullptr);
  ASSERT_NE(base_frame.GetLeftReferenceLineInfo(), nullptr);
  ASSERT_NE(base_frame.GetLeftLeftReferenceLineInfo(), nullptr);
  ASSERT_NE(base_frame.GetRightReferenceLineInfo(), nullptr);
  ASSERT_NE(base_frame.GetRightRightReferenceLineInfo(), nullptr);

  const double ego_s =
      base_frame.GetCurrentReferenceLineInfo()->tractor_sl_boundary().end_s();
  // Place front & back obstacles on all 5 lanes
  const std::vector<std::shared_ptr<ReferenceLineInfo>> hosts = {
      base_frame.GetCurrentReferenceLineInfo(),
      base_frame.GetLeftReferenceLineInfo(),
      base_frame.GetLeftLeftReferenceLineInfo(),
      base_frame.GetRightReferenceLineInfo(),
      base_frame.GetRightRightReferenceLineInfo()};
  int obs_id = 97000;
  for (const auto& h : hosts) {
    ASSERT_TRUE(ScnStage::PlaceOnLine(view, &base_frame, h, ++obs_id,
                                      ego_s + 25.0, 0.0, 8.0, 0.0, 0.0, false,
                                      pnc::PerceptionObstacle::VEHICLE));
    ASSERT_TRUE(ScnStage::PlaceOnLine(view, &base_frame, h, ++obs_id,
                                      ego_s + 50.0, 0.0, 0.2, 0.0, 0.0, true,
                                      pnc::PerceptionObstacle::VEHICLE));
    ASSERT_TRUE(ScnStage::PlaceOnLine(view, &base_frame, h, ++obs_id,
                                      ego_s - 25.0, 0.0, 12.0, 0.0, 0.0, false,
                                      pnc::PerceptionObstacle::VEHICLE));
    ASSERT_TRUE(ScnStage::PlaceOnLine(view, &base_frame, h, ++obs_id,
                                      ego_s - 50.0, 0.0, 10.0, 0.0, 0.0, false,
                                      pnc::PerceptionObstacle::VEHICLE));
  }

  Frame frame;
  std::list<ReferenceLine> lines2{rr, r, cur, l, ll};
  ASSERT_TRUE(frame.Init(pnc::Time::NowInSeconds(), truck, lines2, *view,
                         internal, true, &stitch));

  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_away_death_lane(true);

  // 1) Check right lane space with death lane on current
  ScnStage::MutableLine(frame.GetCurrentReferenceLineInfo())
      ->set_is_death_lane(true, 20.0);
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(&frame));

  // 2) Seal right lanes as emergency so death lane checks left space
  ScnStage::MutableLine(frame.GetRightReferenceLineInfo())
      ->set_is_emergency_lane(true);
  ScnStage::MutableLine(frame.GetRightRightReferenceLineInfo())
      ->set_is_emergency_lane(true);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
}

TEST_F(LaneDeciderDeepTest, FiveLaneGrid_ShortAndDeathWithTopologyOverlaps) {
  // Exercise CheckCurrentRefLineShort and CheckCurrentLaneDeath on left_left,
  // right_right, and RoadTopologyHelper overlap branches.
  LocalView* view = scn_.view();
  ASSERT_TRUE(pnc::TruckStateProvider::Update(
      *view->localization, *view->chassis_info, *view->trailer_detection));
  pnc::TruckState truck = pnc::TruckStateProvider::GetTruckState();
  truck.mutable_tractor_state()->set_x(0.0);
  truck.mutable_tractor_state()->set_y(0.0);
  truck.mutable_tractor_state()->set_heading(0.0);
  truck.mutable_tractor_state()->set_linear_velocity(12.0);

  ReferenceLine rr =
      MakeStraightRefLine("10", -7.5, pnc::LaneOrder::FIRST_LANE, 280.0);
  ReferenceLine r =
      MakeStraightRefLine("20", -3.75, pnc::LaneOrder::SECOND_LANE, 60.0);
  ReferenceLine cur =
      MakeStraightRefLine("30", 0.0, pnc::LaneOrder::THIRD_LANE, 60.0);
  ReferenceLine l =
      MakeStraightRefLine("40", 3.75, pnc::LaneOrder::FORTH_LANE, 60.0);
  ReferenceLine ll =
      MakeStraightRefLine("50", 7.5, pnc::LaneOrder::FIFTH_LANE, 280.0);
  ReferenceLine ov =
      MakeStraightRefLine("60", 11.0, pnc::LaneOrder::UNKOWN_ORDER, 280.0);

  {
    std::unique_lock<std::shared_mutex> lock(
        LocalView::prediction_obstacles_mutex);
    view->prediction_obstacles->clear_prediction_obstacle();
  }
  std::vector<pnc::TrajectoryPoint> stitch(1);
  stitch[0].mutable_path_point()->set_x(0.0);
  stitch[0].mutable_path_point()->set_y(0.0);
  stitch[0].mutable_path_point()->set_theta(0.0);
  stitch[0].set_v(12.0);

  auto internal = scn_.internal();
  Frame frame;
  std::list<ReferenceLine> lines{rr, r, cur, l, ll, ov};
  ASSERT_TRUE(frame.Init(pnc::Time::NowInSeconds(), truck, lines, *view,
                         internal, true, &stitch));

  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_enable_lane_change_reference_line_short(true);

  // Case A: cur and r are short (remain ~20m), rr is long (240m) -> right_right
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  // Case B: r and rr are emergency, l is short, ll is long -> left_left short
  ScnStage::MutableLine(frame.GetRightReferenceLineInfo())
      ->set_is_emergency_lane(true);
  ScnStage::MutableLine(frame.GetRightRightReferenceLineInfo())
      ->set_is_emergency_lane(true);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  // Case C: ll is also short, but RoadTopologyHelper has a split overlap on l
  // ("40" -> "60") and on ll ("50" -> "60")
  SetRemaining(frame.GetLeftLeftReferenceLineInfo(), 15.0);
  RoadTopologyHelper::Instance()->clear();
  RoadTopologyHelper::Instance()->insert("40", 60.0, 0.0, 20.0, "60", 280.0,
                                         0.0, 20.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  RoadTopologyHelper::Instance()->clear();
  RoadTopologyHelper::Instance()->insert("50", 60.0, 0.0, 20.0, "60", 280.0,
                                         0.0, 20.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  // Case D: Death lane on cur, l, and ll, with overlap "60" alive
  config.set_enable_lane_change_reference_line_short(false);
  config.set_enable_lane_change_away_death_lane(true);
  ScnStage::MutableLine(frame.GetCurrentReferenceLineInfo())
      ->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(frame.GetLeftReferenceLineInfo())
      ->set_is_death_lane(true, 20.0);
  ScnStage::MutableLine(frame.GetLeftLeftReferenceLineInfo())
      ->set_is_death_lane(false, 200.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  // ll also death, hits overlap on l ("40" -> "60") and ll ("50" -> "60")
  ScnStage::MutableLine(frame.GetLeftLeftReferenceLineInfo())
      ->set_is_death_lane(true, 20.0);
  RoadTopologyHelper::Instance()->clear();
  RoadTopologyHelper::Instance()->insert("40", 60.0, 0.0, 20.0, "60", 280.0,
                                         0.0, 20.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);

  RoadTopologyHelper::Instance()->clear();
  RoadTopologyHelper::Instance()->insert("50", 60.0, 0.0, 20.0, "60", 280.0,
                                         0.0, 20.0);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE_PREPARE);
  RoadTopologyHelper::Instance()->clear();
}

TEST_F(LaneDeciderDeepTest, CheckAllowedAndLaneMarksAndTurnDistances) {
  // Exercise CheckIsLeftLaneAllowedEnter (orders 1..5, ramp, emergency),
  // CheckLaneLineMark (dashed/solid), CheckLateralSpaceByCurRefLine,
  // CheckAheadTurnRoad (turn & U-turn), and CheckRampDistance.
  LocalView* view = scn_.view();
  ASSERT_TRUE(pnc::TruckStateProvider::Update(
      *view->localization, *view->chassis_info, *view->trailer_detection));
  pnc::TruckState truck = pnc::TruckStateProvider::GetTruckState();
  truck.mutable_tractor_state()->set_x(0.0);
  truck.mutable_tractor_state()->set_y(0.0);
  truck.mutable_tractor_state()->set_heading(0.0);
  truck.mutable_tractor_state()->set_linear_velocity(12.0);

  ReferenceLine rr =
      MakeStraightRefLine("10", -7.5, pnc::LaneOrder::FIRST_LANE);
  ReferenceLine r =
      MakeStraightRefLine("20", -3.75, pnc::LaneOrder::SECOND_LANE);
  ReferenceLine cur =
      MakeStraightRefLine("30", 0.0, pnc::LaneOrder::THIRD_LANE);
  ReferenceLine l =
      MakeStraightRefLine("40", 3.75, pnc::LaneOrder::FORTH_LANE);
  ReferenceLine ll =
      MakeStraightRefLine("50", 7.5, pnc::LaneOrder::FIFTH_LANE);

  // Add right-turn and U-turn sections and narrow road width sections
  cur.AddLaneType(0.0, 45.0, pnc::LaneType::LAT_NORMA);
  cur.AddLaneType(45.0, 90.0, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  cur.AddLaneType(90.0, 140.0, pnc::LaneType::LAT_U_TURN_LANE);
  cur.AddRoadWidth(0.0, 2.0, 2.0);
  cur.AddRoadWidth(50.0, 2.0, 2.0);
  cur.AddLaneMarkingType(
      0.0, pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE,
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE);
  cur.AddLaneMarkingType(
      60.0, pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);

  std::vector<pnc::TrajectoryPoint> stitch(1);
  stitch[0].mutable_path_point()->set_x(0.0);
  stitch[0].mutable_path_point()->set_y(0.0);
  stitch[0].mutable_path_point()->set_theta(0.0);
  stitch[0].set_v(12.0);

  auto internal = scn_.internal();
  Frame frame;
  std::list<ReferenceLine> lines{rr, r, cur, l, ll};
  ASSERT_TRUE(frame.Init(pnc::Time::NowInSeconds(), truck, lines, *view,
                         internal, true, &stitch));

  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  config.set_ignore_lane_change_space_check(false);
  config.set_enable_lane_change_non_right_road(true);
  config.mutable_non_right_lane_running_time()->set_highway(-1.0);
  config.mutable_non_right_lane_running_time()->set_city(-1.0);

  FLAGS_use_lane_level_routing = false;
  auto* status =
      internal->mutable_planning_status()->mutable_lane_change_status();
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.Process(&frame));

  // Ramp lane type on current lane -> CheckIsLeftLaneAllowedEnter ramp branch
  ScnStage::MutableLine(frame.GetCurrentReferenceLineInfo())
      ->set_lane_type(pnc::LaneType::LAT_ON_RAMP);
  status->set_status(LaneChangeStatus::LANE_FOLLOW);
  status->set_timestamp(0.0);
  EXPECT_TRUE(decider.Process(&frame));
  FLAGS_use_lane_level_routing = true;
}

TEST_F(LaneDeciderDeepTest, VehicleFollow_WithSocialTargetLine) {
  // When social_target_vehicle_reference_line_info is present and
  // TargetVehicle::has_target_vehicle() is true, VehicleFollowProcess
  // prioritizes the social target line.
  DScene::DropLeader(scn_.view());
  Prepare();
  auto current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double ego_s = ScnStage::EgoEndS(scn_.frame());
  ASSERT_TRUE(ScnStage::PlaceOnLine(
      scn_.view(), scn_.frame(), current, 97101, ego_s + 25.0, 0.0, 12.0, 0.0,
      0.0, false, pnc::PerceptionObstacle::VEHICLE));
  Arm({"97101"});
  current = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  std::list<ReferenceLine> tlines{current->reference_line()};
  TargetVehicle::Instance()->Init(scn_.internal());
  TargetVehicle::Instance()->UpdateInfo(tlines, scn_.frame()->obstacles());

  LaneDeciderConfig config = base_;
  OpenLaterChecks(&config);
  auto internal = scn_.internal();
  LaneDecider decider(config, internal);
  EXPECT_TRUE(decider.VehicleFollowProcess(scn_.frame()));
  EXPECT_FALSE(scn_.frame()->GetPrioritizedReferenceLineInfos().empty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
