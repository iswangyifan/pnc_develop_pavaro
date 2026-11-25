#include "tasks/deciders/lane_borrow_decider/lane_borrow_decider.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "common/math/box2d.h"
#include "common/obstacle/obstacle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/truck_helper.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"

namespace deepway {
namespace planning {
namespace test {

// Replay frames are 0.1 s apart. l4_35989 enters lane keeping at about f21.
// l4_37376 keeps the ego in the leftmost lane. l4_45312 has a left neighbour.
class LaneBorrowReplayTest : public ::testing::Test {
 protected:
  static constexpr const char* kTail = "replay/l4_35989_tail_departure.rec.gz";
  static constexpr const char* kCancel = "replay/l4_37376_lc_cancel.rec.gz";
  static constexpr const char* kLeft = "replay/l4_45312_left_lane.rec.gz";
  static constexpr double kCarLength = 6.0;
  static constexpr double kCarWidth = 2.0;
  // Less than pass_obstacle_max_invade_to_nudge (1.5 m).
  static constexpr double kInvade = 0.8;

  struct World {
    PlanningReplayRunner runner;
    FrameSnapshot snapshot;
    pnc::TaskConfig config;
    std::unique_ptr<LaneBorrowDecider> decider;
    std::shared_ptr<ReferenceLineInfo> ego;
    double adc_s = 0.0;
  };

  static LocalView* View(World* w) { return w->runner.feeder()->mutable_local_view(); }

  static const LaneBorrowDeciderConfig& Cfg(const World& w) {
    return w.config.lane_borrow_decider_config();
  }

  static const LaneBorrowStatus& Borrow(const World& w) {
    return w.snapshot.internal()->planning_status().lane_borrow_status();
  }

  static const LateralShiftStatus& Shift(const World& w) {
    return w.snapshot.internal()->planning_status().lateral_shift_status();
  }

  static bool Borrowing(const World& w) { return Borrow(w).is_in_lane_borrow_scenario(); }

  static int NudgeHold(const World& w) { return Cfg(w).hold_on_nudge_count(); }

  static int CancelHold(const World& w) { return Cfg(w).hold_on_cancle_count(); }

  static int ObstacleHold(const World& w) { return Cfg(w).hold_on_nudge_obstacle_count(); }

  static std::shared_ptr<ReferenceLineInfo> LeftOf(World* w) {
    return w->snapshot.frame()->GetLeftReferenceLineInfo();
  }

  static std::shared_ptr<ReferenceLineInfo> RightOf(World* w) {
    return w->snapshot.frame()->GetRightReferenceLineInfo();
  }

  static double LineS(const ReferenceLineInfo& info) {
    const auto& p = info.planning_start_point().path_point();
    pnc::SLPoint sl;
    info.reference_line().XYToSL(pnc::Vec2d(p.x(), p.y()), &sl);
    return sl.s();
  }

  // Center l of a box whose inner edge invades the lane by `invade` metres.
  // Positive invade is into the lane. on_left selects the left lane line.
  static double CenterL(const ReferenceLine& line, double s, bool on_left, double invade,
                        double width) {
    double left_w = 1.875;
    double right_w = 1.875;
    line.GetLaneWidth(s, &left_w, &right_w);
    if (on_left) {
      return (left_w - invade) + width / 2.0;
    }
    return -((right_w - invade) + width / 2.0);
  }

  static void SyncPose(World* w) {
    auto* pred = View(w)->prediction_obstacles.get();
    const auto pose = pnc::TruckStateProvider::localize_pose();
    pred->mutable_localization_pose()->set_x(pose.x);
    pred->mutable_localization_pose()->set_y(pose.y);
    pred->mutable_localization_pose()->set_theta(pose.heading);
    // Drop the header so CreateObstacles does not time-align the injected box.
    pred->clear_header();
  }

  static void ClearObstacles(World* w) {
    View(w)->prediction_obstacles->clear_prediction_obstacle();
  }

  static void AddVehicle(World* w, int id, double x, double y, double heading, double length,
                         double width, double speed, bool is_static) {
    auto* pred = View(w)->prediction_obstacles->add_prediction_obstacle();
    auto* perception = pred->mutable_perception_obstacle();
    perception->set_id(id);
    perception->mutable_position()->set_x(x);
    perception->mutable_position()->set_y(y);
    perception->set_heading(heading);
    perception->mutable_velocity()->set_x(speed * std::cos(heading));
    perception->mutable_velocity()->set_y(speed * std::sin(heading));
    perception->set_length(length);
    perception->set_width(width);
    perception->set_height(1.5);
    perception->set_type(pnc::PerceptionObstacle::VEHICLE);
    perception->set_sub_type(pnc::PerceptionObstacle::ST_CAR);
    perception->set_is_debug_obstacle(1);
    perception->set_whole_ass_status(0);
    perception->set_message_source(0);
    if (length > 0.0 && width > 0.0) {
      pnc::Box2d box(x, y, heading, length, width);
      std::vector<pnc::Vec2d> corners;
      box.GetAllCorners(&corners);
      for (const auto& corner : corners) {
        auto* point = perception->add_polygon_point();
        point->set_x(corner.x());
        point->set_y(corner.y());
      }
    }
    pred->set_is_static(is_static);
    auto* traj = pred->add_prediction_trajectory();
    traj->set_probability(1.0);
    traj->set_maneuver_type(is_static ? 1 : 2);
    for (int i = 0; i <= 16; ++i) {
      const double t = 0.5 * i;
      auto* tp = traj->mutable_trajectory()->add_trajectory_point();
      tp->mutable_path_point()->set_x(x + speed * t * std::cos(heading));
      tp->mutable_path_point()->set_y(y + speed * t * std::sin(heading));
      tp->mutable_path_point()->set_z(0.0);
      tp->mutable_path_point()->set_theta(heading);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_da(0.0);
      tp->set_relative_time(t);
    }
  }

  // Polygon-only obstacle. A positive id stays non-virtual so the occ gate runs.
  static void AddOcc(World* w, int id, double x, double y, double half_length, double half_width) {
    auto* pred = View(w)->prediction_obstacles->add_prediction_obstacle();
    auto* perception = pred->mutable_perception_obstacle();
    perception->set_id(id);
    perception->mutable_position()->set_x(x);
    perception->mutable_position()->set_y(y);
    perception->mutable_velocity()->set_x(0.0);
    perception->mutable_velocity()->set_y(0.0);
    perception->set_length(0.0);
    perception->set_width(0.0);
    perception->set_height(0.0);
    perception->set_type(pnc::PerceptionObstacle::BARRIER);
    perception->set_sub_type(pnc::PerceptionObstacle::ST_BARRIER);
    perception->set_is_debug_obstacle(1);
    perception->set_whole_ass_status(0);
    const std::vector<std::pair<double, double>> corners = {
        {x - half_length, y - half_width},
        {x + half_length, y - half_width},
        {x + half_length, y + half_width},
        {x - half_length, y + half_width},
    };
    for (const auto& corner : corners) {
      auto* point = perception->add_polygon_point();
      point->set_x(corner.first);
      point->set_y(corner.second);
    }
    pred->set_is_static(true);
  }

  static bool AddAt(World* w, const ReferenceLine& line, double s, double l, int id, double speed,
                    bool is_static, double length = kCarLength, double width = kCarWidth) {
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return false;
    }
    const double heading = line.GetReferencePoint(s).theta();
    AddVehicle(w, id, xy.x(), xy.y(), heading, length, width, speed, is_static);
    return true;
  }

  static bool AddOccAt(World* w, const ReferenceLine& line, double s, double l, int id,
                       double half_length, double half_width) {
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return false;
    }
    AddOcc(w, id, xy.x(), xy.y(), half_length, half_width);
    return true;
  }

  // Side intruder on the ego line. on_left means the box sits on the left line.
  static bool AddSide(World* w, bool on_left, double s, int id, double invade = kInvade,
                      double speed = 0.0, bool is_static = true, double length = kCarLength,
                      double width = kCarWidth) {
    const double l = CenterL(w->ego->reference_line(), s, on_left, invade, width);
    return AddAt(w, w->ego->reference_line(), s, l, id, speed, is_static, length, width);
  }

  static bool Bind(World* w) {
    if (w->snapshot.frame() == nullptr) {
      return false;
    }
    w->ego = w->snapshot.frame()->GetCurrentReferenceLineInfo();
    if (w->ego == nullptr) {
      return false;
    }
    w->adc_s = LineS(*w->ego);
    return true;
  }

  static void NewDecider(World* w) {
    w->decider = std::make_unique<LaneBorrowDecider>(w->config, w->snapshot.internal());
  }

  static bool Rebuild(World* w) {
    SyncPose(w);
    if (!w->snapshot.Build(*View(w))) {
      return false;
    }
    return Bind(w);
  }

  static bool Open(World* w, const char* record, int frames) {
    if (!w->runner.Init(record)) {
      return false;
    }
    if (w->runner.Run(nullptr, frames) != frames) {
      return false;
    }
    if (!PlanningTestEnv::DefaultTaskConfig(pnc::LANE_BORROW_DECIDER, &w->config)) {
      return false;
    }
    ClearObstacles(w);
    if (!Rebuild(w)) {
      return false;
    }
    NewDecider(w);
    return w->decider != nullptr;
  }

  static bool Run(World* w, int n) {
    for (int i = 0; i < n; ++i) {
      if (!w->decider->Process(w->ego, w->snapshot.frame())) {
        return false;
      }
    }
    return true;
  }

  // Median-of-3 speed filter: three updates, then Build applies the same speed.
  static bool ForceSpeed(World* w, double speed) {
    auto* view = View(w);
    view->localization->mutable_linear_velocity()->set_x(speed);
    view->localization->mutable_linear_acceleration()->set_x(0.0);
    view->chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    for (int i = 0; i < 3; ++i) {
      if (!pnc::TruckStateProvider::Update(*view->localization, *view->chassis_info,
                                           *view->trailer_detection)) {
        return false;
      }
    }
    return true;
  }

  static void Disarm(World* w) {
    auto* status = w->snapshot.internal()->mutable_planning_status();
    auto* borrow = status->mutable_lane_borrow_status();
    borrow->set_is_in_lane_borrow_scenario(false);
    borrow->set_front_static_obstacle_id("");
    borrow->set_side_pass_direction(LaneBorrowStatus::NONE);
    borrow->set_path_id("");
    borrow->set_lane_borrow_start_time(w->snapshot.frame()->planning_start_time());
    auto* shift = status->mutable_lateral_shift_status();
    shift->set_type(LateralShiftStatus::NONE);
    shift->set_distance_m(0.0);
    shift->set_obstacle_id("");
    status->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->mutable_scenario_status()->set_stage_type(pnc::StageType::NO_STAGE);
    NewDecider(w);
  }

  static void PresetBorrow(World* w, LaneBorrowStatus::LaneBorrowDirection direction,
                           const std::string& obstacle_id, double start_time,
                           const std::string& path_id) {
    auto* borrow = w->snapshot.internal()->mutable_planning_status()->mutable_lane_borrow_status();
    borrow->set_is_in_lane_borrow_scenario(true);
    borrow->set_side_pass_direction(direction);
    borrow->set_front_static_obstacle_id(obstacle_id);
    borrow->set_lane_borrow_start_time(start_time);
    borrow->set_path_id(path_id);
  }

  static void SetMarkings(World* w, pnc::LaneMarkingType left, pnc::LaneMarkingType right) {
    auto* lanes = View(w)->em_lanes.get();
    for (auto& info : *lanes->mutable_lane_info()) {
      for (auto& mark : *lanes->mutable_lane_mark()) {
        if (mark.id() == info.leftline_id()) {
          mark.set_type(left);
        }
        if (mark.id() == info.rightline_id()) {
          mark.set_type(right);
        }
      }
      for (auto& unit : *info.mutable_hdmap_lane_data()) {
        unit.mutable_left_linemarking()->set_line_type(left);
        unit.mutable_right_linemarking()->set_line_type(right);
      }
    }
  }

  static void SetEgoLaneType(World* w, pnc::LaneType type) {
    const int id = std::stoi(w->ego->reference_line().id());
    for (auto& info : *View(w)->em_lanes->mutable_lane_info()) {
      if (info.lane_id() != id) {
        continue;
      }
      info.set_lane_type(type);
      for (auto& unit : *info.mutable_hdmap_lane_data()) {
        unit.set_lane_type(type);
      }
    }
  }

  static void DropLane(World* w, const std::string& id) {
    auto* infos = View(w)->em_lanes->mutable_lane_info();
    for (int i = infos->size() - 1; i >= 0; --i) {
      if (std::to_string(infos->Get(i).lane_id()) == id) {
        infos->DeleteSubrange(i, 1);
      }
    }
  }

  static void KeepOnlyLane(World* w, const std::string& id) {
    auto* infos = View(w)->em_lanes->mutable_lane_info();
    for (int i = infos->size() - 1; i >= 0; --i) {
      if (std::to_string(infos->Get(i).lane_id()) != id) {
        infos->DeleteSubrange(i, 1);
      }
    }
  }

  // lane_order is copied onto the reference line. FIRST has no order-1 neighbour.
  static void SetLaneOrder(World* w, const std::string& id, pnc::LaneOrder order) {
    const int lane_id = std::stoi(id);
    for (auto& info : *View(w)->em_lanes->mutable_lane_info()) {
      if (info.lane_id() == lane_id) {
        info.set_lane_order(order);
      }
    }
  }

  static bool IgnoreObstacle(World* w, const std::string& id) {
    Obstacle* obstacle = w->ego->path_decision()->Find(id);
    if (obstacle == nullptr) {
      return false;
    }
    ObjectDecisionType ignore;
    ignore.mutable_ignore();
    return obstacle->set_longitudinal_decision(ignore) && obstacle->set_lateral_decision(ignore);
  }

  static bool SearchSForX(const ReferenceLine& line, double l, double target_x, double* s,
                          double* x_got) {
    double best_s = 0.0;
    double best_x = 0.0;
    double best_err = 1e9;
    for (double cur = 0.0; cur <= line.length(); cur += 1.0) {
      pnc::SLPoint sl;
      sl.set_s(cur);
      sl.set_l(l);
      pnc::Vec2d xy;
      if (!line.SLToXY(sl, &xy)) {
        continue;
      }
      const double err = std::fabs(xy.x() - target_x);
      if (err < best_err) {
        best_err = err;
        best_s = cur;
        best_x = xy.x();
      }
    }
    if (best_err > 3.0) {
      return false;
    }
    *s = best_s;
    *x_got = best_x;
    return true;
  }
};

TEST_F(LaneBorrowReplayTest, InitResetAndDisabledClearBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kTail, 25));
  w.decider->Reset();
  w.config.mutable_lane_borrow_decider_config()->set_enabled(false);
  w.decider->Init(w.config);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::NONE);
}

// f21+ is lane keeping. No static intruder, so borrow stays off.
TEST_F(LaneBorrowReplayTest, LaneKeepEmptyRoadDoesNotBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kTail, 25));
  ASSERT_GT(w.snapshot.frame()->ReferenceLineInfoSize(), 1);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_TRUE(Borrow(w).front_static_obstacle_id().empty());
}

// Speed is compared with lane_borrow_max_speed. 40 m/s is over it, 10 m/s is under it.
TEST_F(LaneBorrowReplayTest, SpeedAboveMaxForbidsAndBelowAllowsRightBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_NE(RightOf(&w), nullptr);
  const double s = w.adc_s + 20.0;
  ASSERT_TRUE(AddSide(&w, true, s, 8101));
  ASSERT_TRUE(ForceSpeed(&w, 40.0));
  ASSERT_TRUE(Rebuild(&w));
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w) - 1));
  EXPECT_FALSE(Borrowing(w));
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8101");
  EXPECT_EQ(Borrow(w).path_id(), w.ego->path_id());
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), w.snapshot.frame()->planning_start_time(), 1e-6);
}

// A box on the right side of the ego lane asks for a left borrow. 45312 has that lane.
TEST_F(LaneBorrowReplayTest, RightSideIntruderBorrowsLeftWhenLeftLaneExists) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8102));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8102");

  // A left borrow clears a right shift and leaves a left shift alone.
  auto* shift = w.snapshot.internal()->mutable_planning_status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::RIGHT);
  shift->set_distance_m(0.4);
  shift->set_obstacle_id("old");
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::NONE);
  EXPECT_NEAR(Shift(w).distance_m(), 0.0, 1e-6);
  EXPECT_TRUE(Shift(w).obstacle_id().empty());

  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.4);
  shift->set_obstacle_id("same");
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
  EXPECT_NEAR(Shift(w).distance_m(), 0.4, 1e-6);
  EXPECT_EQ(Shift(w).obstacle_id(), "same");
}

// Lane keeping on 35989 borrows toward whichever neighbour the map still has.
TEST_F(LaneBorrowReplayTest, LaneKeepBorrowsTowardExistingNeighbour) {
  World w;
  ASSERT_TRUE(Open(&w, kTail, 25));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  const bool has_right = RightOf(&w) != nullptr;
  const bool has_left = LeftOf(&w) != nullptr;
  ASSERT_TRUE(has_right || has_left);
  const bool on_left = has_right;
  ASSERT_TRUE(AddSide(&w, on_left, w.adc_s + 20.0, 8103));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  const auto want = on_left ? LaneBorrowStatus::RIGHT_BORROW : LaneBorrowStatus::LEFT_BORROW;
  EXPECT_EQ(Borrow(w).side_pass_direction(), want);
}

// Target-lane static traffic inside the 30 m window blocks; outside it does not.
TEST_F(LaneBorrowReplayTest, TargetLaneStaticCarInsideWindowBlocksOutsideDoesNot) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_NE(RightOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 12.0));
  const double nudge_s = w.adc_s + 20.0;
  ASSERT_TRUE(AddSide(&w, true, nudge_s, 8110));
  const double right_s = LineS(*RightOf(&w));
  ASSERT_TRUE(AddAt(&w, RightOf(&w)->reference_line(), right_s + 20.0, 0.0, 8111, 0.0, true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8110));
  const double far_s = LineS(*RightOf(&w)) + 20.0 +
                       Cfg(w).front_check_distance_lane_borrow_direction() + 15.0;
  ASSERT_TRUE(AddAt(&w, RightOf(&w)->reference_line(), far_s, 0.0, 8112, 0.0, true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
}

// A static car beside the shared line blocks; one across the target center also blocks.
// A car further left than the target lane, still inside the s window, does not.
TEST_F(LaneBorrowReplayTest, TargetLaneBlockDependsOnLateralOverlap) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 12.0));
  const auto& left_line = LeftOf(&w)->reference_line();
  const double left_s = LineS(*LeftOf(&w));

  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8120));
  ASSERT_TRUE(AddAt(&w, left_line, left_s + 20.0, 0.0, 8121, 0.0, true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8120));
  ASSERT_TRUE(AddAt(&w, LeftOf(&w)->reference_line(), LineS(*LeftOf(&w)) + 20.0, -1.2, 8122, 0.0,
                    true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8120));
  ASSERT_TRUE(AddAt(&w, LeftOf(&w)->reference_line(), LineS(*LeftOf(&w)) + 20.0, 4.0, 8123, 0.0,
                    true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);
}

// Rear gap uses space_min_safe_dist. A moving car closer than that is unsafe.
// A static car behind is treated as safe, and a moving car well behind is safe.
TEST_F(LaneBorrowReplayTest, RearGapOnTargetLane) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_NE(RightOf(&w), nullptr);
  ASSERT_GT(w.adc_s, 40.0);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  const double right_s = LineS(*RightOf(&w));

  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8130));
  ASSERT_TRUE(AddAt(&w, RightOf(&w)->reference_line(), right_s - 3.0, 0.0, 8131, 8.0, false));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  // A static car behind the truck is safe. It must also sit outside the 30 m
  // window behind the nudge, or it blocks the target lane by crossing its center.
  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8130));
  ASSERT_TRUE(AddAt(&w, RightOf(&w)->reference_line(), LineS(*RightOf(&w)) - 40.0, 0.0, 8132, 0.0,
                    true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8130));
  ASSERT_TRUE(AddAt(&w, RightOf(&w)->reference_line(), LineS(*RightOf(&w)) - 30.0, 0.0, 8133, 8.0,
                    false));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
}

// max_lane_borrow_time is measured from the stored start time to this frame's clock.
TEST_F(LaneBorrowReplayTest, BorrowTimesOutOrStaysInsideTheLimit) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8140));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8140", now - (Cfg(w).max_lane_borrow_time() + 1.0),
               w.ego->path_id());
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::NONE);
  EXPECT_TRUE(Borrow(w).front_static_obstacle_id().empty());
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now, 1e-6);

  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8140", now - (Cfg(w).max_lane_borrow_time() - 1.0),
               w.ego->path_id());
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now - (Cfg(w).max_lane_borrow_time() - 1.0), 1e-6);
}

// Lane-change status cancels an active borrow on this frame, without the cancel hold.
TEST_F(LaneBorrowReplayTest, LaneChangeCancelsActiveBorrowImmediately) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8141));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8141", now, w.ego->path_id());
  w.snapshot.internal()->mutable_planning_status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_CHANGE);
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::NONE);

  w.snapshot.internal()->mutable_planning_status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_FOLLOW);
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8141", now, w.ego->path_id());
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
}

// Leaving borrow waits for hold_on_cancle_count frames, then clears it.
TEST_F(LaneBorrowReplayTest, CancelHoldKeepsBorrowThenExits) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8142", now, w.ego->path_id());
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, CancelHold(w) - 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8142");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now, 1e-6);
}

// A dead previous id is replaced on the first frame. Direction, path and start
// time stay. The next frame sees the new id and adopts the new direction only.
TEST_F(LaneBorrowReplayTest, DeadPreviousNudgeIdAdoptsNewDirectionNextFrame) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8143));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::LEFT_BORROW, "111", now - 1.0, "stale-path");
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8143");
  EXPECT_EQ(Borrow(w).path_id(), "stale-path");
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now - 1.0, 1e-6);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8143");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_EQ(Borrow(w).path_id(), "stale-path");
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now - 1.0, 1e-6);
}

// Same nudge id keeps the original start time and the stored path id.
TEST_F(LaneBorrowReplayTest, SameObstacleKeepsStartTimeAndPathId) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8144));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8144", now - 3.0, "kept-path");
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8144");
  EXPECT_EQ(Borrow(w).path_id(), "kept-path");
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now - 3.0, 1e-6);
}

// No left lane on 37376: a right-side intruder shifts left instead of borrowing.
// Turning the flag off leaves the shift at NONE.
TEST_F(LaneBorrowReplayTest, NoLeftLaneShiftsLeftUnlessResetIsDisabled) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_EQ(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8150));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
  EXPECT_EQ(Shift(w).obstacle_id(), "8150");
  EXPECT_GE(Shift(w).distance_m(), 0.0);

  w.config.mutable_lane_borrow_decider_config()->set_enable_lane_shift_reset(false);
  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8150));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  w.decider->Init(w.config);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::NONE);
  EXPECT_NEAR(Shift(w).distance_m(), 0.0, 1e-6);
}

// FIRST order has no right neighbour. The leader line keeps the frame multi-line
// without becoming that neighbour, so a left intruder shifts right.
TEST_F(LaneBorrowReplayTest, NoRightLaneShiftsRight) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  const std::string ego_id = w.ego->reference_line().id();
  KeepOnlyLane(&w, ego_id);
  SetLaneOrder(&w, ego_id, pnc::LaneOrder::FIRST_LANE);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8151));
  ASSERT_TRUE(Rebuild(&w));
  ASSERT_EQ(RightOf(&w), nullptr);
  ASSERT_GT(w.snapshot.frame()->ReferenceLineInfoSize(), 1);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::RIGHT);
  EXPECT_GE(Shift(w).distance_m(), 0.0);
}

// Size 1 returns before the obstacle scan, so an empty single lane is enough.
TEST_F(LaneBorrowReplayTest, SingleReferenceLineForbidsBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  const std::string ego_id = w.ego->reference_line().id();
  KeepOnlyLane(&w, ego_id);
  LeadVehicle::Instance()->reset();
  ClearObstacles(&w);
  ASSERT_TRUE(Rebuild(&w));
  ASSERT_EQ(w.snapshot.frame()->ReferenceLineInfoSize(), 1);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
}

// Overlap with the neighbour at the intruder rejects the borrow and shifts instead.
// An overlap that does not cover that s still allows the borrow.
TEST_F(LaneBorrowReplayTest, NeighbourOverlapAtIntruderBlocksBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8160));
  ASSERT_TRUE(Rebuild(&w));
  auto* topo = RoadTopologyHelper::Instance();
  topo->clear();
  const double len = w.ego->reference_line().length();
  const double left_len = LeftOf(&w)->reference_line().length();
  const double at = w.adc_s + 20.0;
  topo->insert(w.ego->path_id(), len, std::max(3.0, at - 5.0), len, LeftOf(&w)->path_id(),
               left_len, std::max(3.0, at - 5.0), left_len);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);

  topo->clear();
  topo->insert(w.ego->path_id(), len, 0.0, 1.0, LeftOf(&w)->path_id(), left_len, 0.0, 1.0);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);
}

// A merge recorded against another id still rejects when the neighbour pair is a merge.
TEST_F(LaneBorrowReplayTest, MergeWithOtherIdStillRejectsLeftBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8161));
  ASSERT_TRUE(Rebuild(&w));
  auto* topo = RoadTopologyHelper::Instance();
  topo->clear();
  const double len = w.ego->reference_line().length();
  const double left_len = LeftOf(&w)->reference_line().length();
  const double at = w.adc_s + 15.0;
  topo->insert(w.ego->path_id(), len, std::max(3.0, at - 5.0), len, "dummy-overlap", len,
               std::max(3.0, at - 5.0), len);
  topo->insert(w.ego->path_id(), len, std::max(3.0, at - 5.0), len, LeftOf(&w)->path_id(),
               left_len, std::max(3.0, at - 5.0), left_len);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_FALSE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
}

// The same overlap rules on the right neighbour of the leftmost bag.
TEST_F(LaneBorrowReplayTest, RightNeighbourOverlapAtIntruderBlocksBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_NE(RightOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8162));
  ASSERT_TRUE(Rebuild(&w));
  auto* topo = RoadTopologyHelper::Instance();
  topo->clear();
  const double len = w.ego->reference_line().length();
  const double right_len = RightOf(&w)->reference_line().length();
  const double at = w.adc_s + 20.0;
  // A different id is listed first, so the merge check is not short-circuited.
  topo->insert(w.ego->path_id(), len, std::max(3.0, at - 5.0), len, "dummy-overlap", len,
               std::max(3.0, at - 5.0), len);
  topo->insert(w.ego->path_id(), len, std::max(3.0, at - 5.0), len, RightOf(&w)->path_id(),
               right_len, std::max(3.0, at - 5.0), right_len);
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  topo->clear();
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
}

// Follow mode skips a static box whose front is past the leader's rear, and not one behind it.
// Outside follow stages the same box ahead of the leader is still a borrow target.
TEST_F(LaneBorrowReplayTest, FollowModelSkipsOnlyBoxesAheadOfTheLeader) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_NE(LeadVehicle::Instance()->obstacle_ptr(), nullptr);
  const auto& lead = *LeadVehicle::Instance()->obstacle_ptr();
  const double lead_x = lead.perception_obstacle().position().x();
  const double lead_rear = lead_x - lead.perception_obstacle().length() / 2.0;
  ASSERT_GT(lead_rear, 20.0);
  ASSERT_TRUE(ForceSpeed(&w, 20.0));
  const double l = CenterL(w.ego->reference_line(), w.adc_s + 20.0, true, kInvade, kCarWidth);

  double ahead_s = 0.0;
  double ahead_x = 0.0;
  ASSERT_TRUE(SearchSForX(w.ego->reference_line(), l, lead_x + 8.0, &ahead_s, &ahead_x));
  const double ahead_front = ahead_x + kCarLength / 2.0;
  ASSERT_GT(ahead_front, lead_rear - 0.5);
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), ahead_s, l, 8170, 0.0, true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));

  w.snapshot.internal()->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::PLATOON_FOLLOW_STAGE);
  Disarm(&w);
  w.snapshot.internal()->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  double behind_s = 0.0;
  double behind_x = 0.0;
  ASSERT_TRUE(SearchSForX(w.ego->reference_line(), l, 12.0, &behind_s, &behind_x));
  const double behind_front = behind_x + kCarLength / 2.0;
  ASSERT_LE(behind_front, lead_rear - 0.5);
  ASSERT_GT(behind_s, w.adc_s + 5.0);
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), behind_s, l, 8171, 0.0, true));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  w.snapshot.internal()->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::PLATOON_FOLLOW_STAGE);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
}

// Vehicle-follow with no social target does not apply the leader-front skip.
TEST_F(LaneBorrowReplayTest, VehicleFollowWithoutTargetStillBorrows) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8172));
  ASSERT_TRUE(Rebuild(&w));
  EXPECT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
  Disarm(&w);
  w.snapshot.internal()->mutable_planning_status()->mutable_scenario_status()->set_stage_type(
      pnc::StageType::VEHICLE_FOLLOW_STAGE);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
}

// check_lane_marker reads the marking on the borrow side. Dashed is allowed, solid is not.
TEST_F(LaneBorrowReplayTest, RightMarkerAllowsDashedAndRejectsSolid) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  w.config.mutable_lane_borrow_decider_config()->set_check_lane_marker(true);
  const std::vector<pnc::LaneMarkingType> allowed = {
      pnc::LaneMarkingType::LBR_MARKING_NONE,
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_RIGHT_SOLID_LINE_LEFT_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE,
  };
  for (const auto type : allowed) {
    ClearObstacles(&w);
    SetMarkings(&w, pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE, type);
    ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8180));
    ASSERT_TRUE(Rebuild(&w));
    Disarm(&w);
    w.decider->Init(w.config);
    ASSERT_TRUE(Run(&w, NudgeHold(w)));
    EXPECT_TRUE(Borrowing(w)) << "right marking " << static_cast<int>(type);
    EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  }
  ClearObstacles(&w);
  SetMarkings(&w, pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE,
              pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8181));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  w.decider->Init(w.config);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));
}

TEST_F(LaneBorrowReplayTest, LeftMarkerAllowsDashedAndRejectsSolid) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  w.config.mutable_lane_borrow_decider_config()->set_check_lane_marker(true);
  const std::vector<pnc::LaneMarkingType> allowed = {
      pnc::LaneMarkingType::LBR_MARKING_NONE,
      pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_LEFT_SOLID_LINE_RIGHT_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED_LINE,
      pnc::LaneMarkingType::LBR_MARKING_DOUBLE_DASHED_LINE,
  };
  for (const auto type : allowed) {
    ClearObstacles(&w);
    SetMarkings(&w, type, pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE);
    ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8182));
    ASSERT_TRUE(Rebuild(&w));
    Disarm(&w);
    w.decider->Init(w.config);
    ASSERT_TRUE(Run(&w, NudgeHold(w)));
    EXPECT_TRUE(Borrowing(w)) << "left marking " << static_cast<int>(type);
  }
  ClearObstacles(&w);
  SetMarkings(&w, pnc::LaneMarkingType::LBR_MARKING_SINGLE_SOLID_LINE,
              pnc::LaneMarkingType::LBR_MARKING_SINGLE_DASHED_LINE);
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8183));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  w.decider->Init(w.config);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));
}

// A second static box that crosses the ego center, inside the 30 m ego-lane window, blocks.
TEST_F(LaneBorrowReplayTest, EgoLaneBlockerPreventsBorrow) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 12.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8190));
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), w.adc_s + 28.0, 0.0, 8191, 0.0, true, 6.0, 2.4));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8190));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
}

// Of two adjacent boxes on the same side, the one with the smaller start_l is nudged.
// Farther apart than adjacent_obstacle_threshold, the closer box is nudged.
TEST_F(LaneBorrowReplayTest, AdjacentBoxesPreferTheLessLateralOne) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 15.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 16.0, 8201, 0.4));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 24.0, 8202, 1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8202");

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 16.0, 8203, 1.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 24.0, 8204, 0.4));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8203");

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 16.0, 8205, 0.4));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 52.0, 8206, 1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8205");
}

// Opposite sides are not an adjacent pair, so the closer box is the nudge target.
// The farther box stays inside the forward check and outside the 30 m block window.
TEST_F(LaneBorrowReplayTest, OppositeSideBoxesUseTheCloserOne) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_NE(RightOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 15.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 16.0, 8210, 0.8));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 70.0, 8211, 0.8));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8210");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
}

// Two adjacent boxes on the right: the one with the larger end_l is nudged.
TEST_F(LaneBorrowReplayTest, AdjacentRightBoxesPreferTheInnerOne) {
  World w;
  ASSERT_TRUE(Open(&w, kLeft, 10));
  ASSERT_NE(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 15.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 16.0, 8212, 0.4));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 24.0, 8213, 1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8213");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 16.0, 8214, 1.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 24.0, 8215, 0.4));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8214");
}

// Ignored, virtual, far, over-invading, and moving boxes are not nudge targets.
TEST_F(LaneBorrowReplayTest, FiltersThatRejectAFrontBox) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  const double s = w.adc_s + 20.0;
  ASSERT_TRUE(AddSide(&w, true, s, 8220));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));

  ASSERT_TRUE(IgnoreObstacle(&w, "8220"));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, s, 8221, kInvade, 5.0, false));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s - 25.0, 8222));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  const double min_check = Cfg(w).forward_check_min_distance();
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + min_check + 30.0, 8223));
  ASSERT_TRUE(ForceSpeed(&w, 0.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, s, 8224, 1.7));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, false, s, 8228, 1.7));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, s, 8225, -2.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), s, 0.0, 8226, 0.0, true, 6.0, 2.4));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  AddVehicle(&w, -7, 20.0, 1.5, 0.0, 6.0, 2.0, 0.0, true);
  ASSERT_TRUE(AddSide(&w, true, s, 8227));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8227");
}

// A polygon-only box is not a nudge target. Crossing the ego lane it still blocks.
TEST_F(LaneBorrowReplayTest, OccIsNotANudgeTargetButCanBlockTheEgoLane) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8230));
  ASSERT_TRUE(AddOccAt(&w, w.ego->reference_line(), w.adc_s + 28.0, 0.0, 8231, 2.0, 1.2));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8230));
  const double far_l = CenterL(w.ego->reference_line(), w.adc_s + 28.0, true, -3.0, 1.0);
  ASSERT_TRUE(AddOccAt(&w, w.ego->reference_line(), w.adc_s + 28.0, far_l, 8232, 1.0, 0.4));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8230");
}

// Boxes that end within 2 m of the tractor front are ignored unless they are the active nudge id.
TEST_F(LaneBorrowReplayTest, BoxCloseToTractorFrontIsKeptOnlyAsLastNudge) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  pnc::PathPoint origin;
  origin.set_x(0.0);
  origin.set_y(0.0);
  origin.set_theta(0.0);
  SLBoundary ego_sl;
  ASSERT_TRUE(w.ego->reference_line().GetSLBoundary(pnc::TruckHelper::TractorBox(origin), &ego_sl));
  const double end_s = w.adc_s + 0.4;
  ASSERT_LT(end_s, ego_sl.end_s() + 2.0);
  const double center_s = end_s - 0.5;
  const double l = CenterL(w.ego->reference_line(), center_s, true, kInvade, 1.0);
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), center_s, l, 8240, 0.0, true, 1.0, 1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  // Cancel hold would have dropped the borrow by this frame if the box were not a target.
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::RIGHT_BORROW, "8240", now, w.ego->path_id());
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, CancelHold(w)));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8240");
}

// While the previous id is still present, the hold keeps the old id and direction.
// The next frame publishes the new id, direction, path and start time.
TEST_F(LaneBorrowReplayTest, LivePreviousNudgeIdIsKeptDuringHold) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 15.0));
  // 8251 is closer and further into the lane, so it would replace 8250.
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 16.0, 8251, 1.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 24.0, 8250, 0.4));
  ASSERT_TRUE(Rebuild(&w));
  const double now = w.snapshot.frame()->planning_start_time();
  PresetBorrow(&w, LaneBorrowStatus::LEFT_BORROW, "8250", now - 1.0, "stale-path");
  NewDecider(&w);
  ASSERT_TRUE(Run(&w, ObstacleHold(w) - 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8250");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::LEFT_BORROW);
  EXPECT_EQ(Borrow(w).path_id(), "stale-path");
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now - 1.0, 1e-6);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Borrow(w).front_static_obstacle_id(), "8251");
  EXPECT_EQ(Borrow(w).side_pass_direction(), LaneBorrowStatus::RIGHT_BORROW);
  EXPECT_EQ(Borrow(w).path_id(), w.ego->path_id());
  EXPECT_NEAR(Borrow(w).lane_borrow_start_time(), now, 1e-6);
}

// Opposite lateral shift is cleared once a borrow in the other direction is active.
TEST_F(LaneBorrowReplayTest, BorrowClearsOppositeShiftAndKeepsSameShift) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 20.0, 8260));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  ASSERT_TRUE(Borrowing(w));
  auto* shift = w.snapshot.internal()->mutable_planning_status()->mutable_lateral_shift_status();
  shift->set_type(LateralShiftStatus::LEFT);
  shift->set_distance_m(0.4);
  shift->set_obstacle_id("old");
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_TRUE(Borrowing(w));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::NONE);
  EXPECT_NEAR(Shift(w).distance_m(), 0.0, 1e-6);
  EXPECT_TRUE(Shift(w).obstacle_id().empty());

  shift->set_type(LateralShiftStatus::RIGHT);
  shift->set_distance_m(0.4);
  shift->set_obstacle_id("same");
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::RIGHT);
  EXPECT_NEAR(Shift(w).distance_m(), 0.4, 1e-6);
  EXPECT_EQ(Shift(w).obstacle_id(), "same");
}

// Invalid markings and a right-turn lane both cap the fallback shift at 0.3 m.
TEST_F(LaneBorrowReplayTest, ShiftDistanceIsCappedOnInvalidMarkingOrRightTurn) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_EQ(LeftOf(&w), nullptr);
  ASSERT_TRUE(ForceSpeed(&w, 10.0));
  ASSERT_TRUE(AddSide(&w, false, w.adc_s + 20.0, 8270));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  ASSERT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
  const double uncapped = Shift(w).distance_m();

  FLAGS_set_current_lane_mark_invalid = true;
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
  EXPECT_LE(Shift(w).distance_m(), 0.3);
  EXPECT_LE(Shift(w).distance_m(), uncapped + 1e-9);
  FLAGS_set_current_lane_mark_invalid = false;

  SetEgoLaneType(&w, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  ASSERT_TRUE(Rebuild(&w));
  ASSERT_TRUE(w.ego->reference_line().is_right_turn_lane());
  Disarm(&w);
  ASSERT_TRUE(Run(&w, 1));
  EXPECT_EQ(Shift(w).type(), LateralShiftStatus::LEFT);
  EXPECT_LE(Shift(w).distance_m(), 0.3);
}

// An ego-lane box that invades past the block threshold stops the borrow.
// One that invades too much to nudge, but not enough to block, does not.
TEST_F(LaneBorrowReplayTest, EgoLaneInvadeBlockThreshold) {
  World w;
  ASSERT_TRUE(Open(&w, kCancel, 20));
  ASSERT_TRUE(ForceSpeed(&w, 12.0));
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8280));
  double left_w = 1.875;
  double right_w = 1.875;
  w.ego->reference_line().GetLaneWidth(w.adc_s + 30.0, &left_w, &right_w);
  const double block_l = (left_w - 1.5 - 0.5) + 0.5;
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), w.adc_s + 30.0, block_l, 8281, 0.0, true, 4.0,
                    1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_FALSE(Borrowing(w));

  ClearObstacles(&w);
  ASSERT_TRUE(AddSide(&w, true, w.adc_s + 18.0, 8280));
  const double pass_l = (left_w - 1.5 - 0.05) + 0.5;
  ASSERT_TRUE(AddAt(&w, w.ego->reference_line(), w.adc_s + 30.0, pass_l, 8282, 0.0, true, 4.0,
                    1.0));
  ASSERT_TRUE(Rebuild(&w));
  Disarm(&w);
  ASSERT_TRUE(Run(&w, NudgeHold(w)));
  EXPECT_TRUE(Borrowing(w));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
