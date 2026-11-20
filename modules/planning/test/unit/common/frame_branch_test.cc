#include "common/frame/frame.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include "common/planning_gflags/planning_gflags.h"
#include "common/projection_tool/projection_tool.h"
#include "common/util/coordinate.h"
#include "gtest/gtest.h"
#include "patterns/pattern_fsm.h"
#include "platoon/lead_vehicle.h"
#include "support/frame_snapshot.h"
#include "support/planning_replay_runner.h"

namespace deepway {
namespace planning {
namespace test {

// Replay-warmed LocalView, then FrameSnapshot. Expectations follow frame.cc
// (stop-line type 5, toll type 301, destination 70 m / road width, light counter).
class FrameBranchTest : public ::testing::Test {
 protected:
  static constexpr int kWarmFrames = 4;
  static constexpr int kTrafficStopType = 5;
  static constexpr int kTollStopType = 301;
  static constexpr int kStopId = 17;
  static constexpr int kYieldId = 19;
  static constexpr double kNearAheadM = 25.0;
  static constexpr double kStopAheadM = 30.0;
  static constexpr double kCloseAheadM = 8.0;
  static constexpr double kYieldAheadM = 30.0;
  static constexpr double kFarAheadM = 80.0;

  static LocalView toll_view_;
  static LocalView pullover_view_;
  static LocalView estop_view_;

  static void SetUpTestSuite() {
    ASSERT_TRUE(Warm(&toll_view_, "replay/l4_43440_toll_gate.rec.gz"));
    ASSERT_TRUE(Warm(&pullover_view_, "replay/l4_39150_mrm_pullover.rec.gz"));
    ASSERT_TRUE(Warm(&estop_view_, "replay/l4_38335_mrm_estop.rec.gz"));
  }

  static bool Warm(LocalView* out, const char* record) {
    PlanningReplayRunner runner;
    if (!runner.Init(record) || runner.Run(nullptr, kWarmFrames) != kWarmFrames) {
      return false;
    }
    *out = runner.feeder()->local_view();
    return out->localization && out->chassis_info && out->trailer_detection &&
           out->prediction_obstacles && out->em_lanes && out->routing &&
           out->HNP_status;
  }

  static LocalView CopyOf(const LocalView& src) {
    LocalView view;
    view = src;
    if (!view.follow_vehicle) {
      view.follow_vehicle = std::make_shared<pnc::FollowVehicle>();
    }
    if (!view.traffic_lights) {
      view.traffic_lights = std::make_shared<pnc::TrafficLights>();
    }
    if (!view.lane_change_by_paddle) {
      view.lane_change_by_paddle = std::make_shared<LaneChangeByPaddle>();
    }
    return view;
  }

  static void ClearRoadMarks(pnc::EmLanes* lanes) {
    for (auto& lane : *lanes->mutable_lane_info()) {
      lane.mutable_road_mark()->set_roadmark_id(0);
      lane.mutable_road_mark()->set_roadmark_type(0);
    }
  }

  static pnc::LaneInfo* MutableLane(pnc::EmLanes* lanes, const std::string& id) {
    for (auto& lane : *lanes->mutable_lane_info()) {
      if (std::to_string(lane.lane_id()) == id) {
        return &lane;
      }
    }
    return nullptr;
  }

  static void SetMark(pnc::LaneInfo* lane, int id, int type, double x, double y) {
    lane->mutable_road_mark()->set_roadmark_id(id);
    lane->mutable_road_mark()->set_roadmark_type(type);
    lane->mutable_road_mark()->mutable_mark_center()->set_x(x);
    lane->mutable_road_mark()->mutable_mark_center()->set_y(y);
  }

  // Vehicle-frame point `ahead` metres past the tractor nose, on the line.
  static bool PointAhead(Frame& frame, double ahead, double lateral, double* x,
                         double* y) {
    auto cur = frame.GetCurrentReferenceLineInfo();
    if (!cur) {
      return false;
    }
    const auto& line = cur->reference_line();
    const double s = cur->tractor_sl_boundary().end_s() + ahead;
    if (!(s > 0.0 && s < line.length())) {
      return false;
    }
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(lateral);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return false;
    }
    *x = xy.x();
    *y = xy.y();
    return true;
  }

  static bool PlaceStop(LocalView* view, Frame& frame, double ahead, int id,
                        int type) {
    double x = 0.0;
    double y = 0.0;
    if (!PointAhead(frame, ahead, 0.0, &x, &y)) {
      return false;
    }
    auto* lane = MutableLane(view->em_lanes.get(), frame.ego_lane_id());
    if (!lane) {
      return false;
    }
    ClearRoadMarks(view->em_lanes.get());
    SetMark(lane, id, type, x, y);
    return true;
  }

  static void TagHdMap(pnc::LaneInfo* lane) {
    auto* unit = lane->add_hdmap_lane_data();
    unit->set_lane_id(700001);
  }

  static void SetLight(LocalView* view, const std::string& lane_id,
                      pnc::TrafficLight::Color color, double x) {
    view->traffic_lights->clear_traffic_light();
    auto* light = view->traffic_lights->add_traffic_light();
    light->set_lane_ids(lane_id + ",");
    light->set_color(color);
    light->mutable_position()->set_x(x);
    light->mutable_position()->set_y(0.0);
  }

  static void AddLight(LocalView* view, const std::string& lane_id,
                       pnc::TrafficLight::Color color, double x) {
    auto* light = view->traffic_lights->add_traffic_light();
    light->set_lane_ids(lane_id + ",");
    light->set_color(color);
    light->mutable_position()->set_x(x);
  }

  static void ClearLights(LocalView* view) {
    view->traffic_lights->clear_traffic_light();
  }

  static void SetSpeed(LocalView* view, double speed) {
    view->localization->mutable_linear_velocity()->set_x(speed);
    view->localization->mutable_linear_velocity()->set_y(0.0);
    view->chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
  }

  // Stopping distance used by the non-blink red path (min acc -6, min jerk -8).
  static double RedStopDistance(double speed, double acc) {
    const double min_acc = -6.0;
    const double min_jerk = -8.0;
    if (speed < 0.2) {
      return 0.0;
    }
    if (acc <= min_acc) {
      return -(speed * speed) / (2.0 * min_acc);
    }
    const double t1 = (min_acc - acc) / min_jerk;
    const double v1 = speed + acc * t1 + min_jerk * t1 * t1 / 2.0;
    if (v1 < 0.0) {
      const double disc = acc * acc - 2.0 * min_jerk * speed;
      if (disc < 0.0) {
        return std::numeric_limits<double>::infinity();
      }
      const double t2 = (-acc - std::sqrt(disc)) / min_jerk;
      return speed * t2 + acc * t2 * t2 / 2.0 + min_jerk * t2 * t2 * t2 / 6.0;
    }
    const double s1 =
        speed * t1 + acc * t1 * t1 / 2.0 + min_jerk * t1 * t1 * t1 / 6.0;
    const double s3 = -(v1 * v1) / (2.0 * min_acc);
    return s1 + s3;
  }

  // Nose-to-buffered-rear gap used to split front-stop and rear-stop.
  static double RearGapExtra(const ReferenceLineInfo& info) {
    const double front = info.tractor_sl_boundary().end_s();
    const double rear = (info.trailer_sl_boundary_vailed()
                             ? info.trailer_sl_boundary().start_s()
                             : info.tractor_sl_boundary().start_s()) -
                        5.0;
    return front - rear;
  }

  // Three builds flush TruckStateProvider's 3-sample speed median.
  static bool SettleSpeed(FrameSnapshot* snapshot, const LocalView& view) {
    for (int i = 0; i < 3; ++i) {
      if (!snapshot->Build(view)) {
        return false;
      }
    }
    return true;
  }

  static void SetScenario(FrameSnapshot* snapshot, pnc::ScenarioType type) {
    snapshot->internal()
        ->mutable_planning_status()
        ->mutable_scenario_status()
        ->set_scenario_type(type);
  }

  static bool HasWall(const Frame& frame, const std::string& id) {
    for (const auto* obstacle : frame.obstacles()) {
      if (obstacle && obstacle->id() == id) {
        return true;
      }
    }
    return false;
  }

  static std::string TrafficWall(const Frame& frame) {
    return "8500000" + frame.ego_lane_id();
  }

  static std::string YieldWall(const Frame& frame) {
    return "8600000" + frame.ego_lane_id();
  }

  // Inverse of DestinationConvert / DistToChangePoint's UTM-to-vehicle step.
  static void VehicleToRouting(const LocalView& view, double* x, double* y) {
    if (FLAGS_use_utm_coordinate) {
      return;
    }
    double utm_x = 0.0;
    double utm_y = 0.0;
    ProjectionTool::convert_lonlat2utm(view.localization->longitude(),
                                       view.localization->latitude(), utm_x,
                                       utm_y);
    const double heading = view.localization->gloal_localize().theta();
    pnc::TransformVehicleToLocalCoord(utm_x, utm_y, heading, x, y);
  }

  static void SetDestinationVehicle(LocalView* view, double veh_x, double veh_y) {
    view->routing->set_valid(true);
    VehicleToRouting(*view, &veh_x, &veh_y);
    view->routing->mutable_destination()->set_x(veh_x);
    view->routing->mutable_destination()->set_y(veh_y);
  }

  static void SetChangePointVehicle(LocalView* view, double veh_x, double veh_y) {
    VehicleToRouting(*view, &veh_x, &veh_y);
    view->routing->mutable_change_point()->set_x(veh_x);
    view->routing->mutable_change_point()->set_y(veh_y);
  }

  static void SetLaneType(pnc::LaneInfo* lane, pnc::LaneType type) {
    lane->set_lane_type(type);
    for (auto& unit : *lane->mutable_hdmap_lane_data()) {
      unit.set_lane_type(type);
    }
  }

  // Prefer a warmed bag that actually produces an ego reference line.
  static bool OpenWithEgo(LocalView* view, FrameSnapshot* snapshot) {
    const LocalView* sources[] = {&estop_view_, &pullover_view_, &toll_view_};
    for (const LocalView* src : sources) {
      *view = CopyOf(*src);
      if (snapshot->Build(*view) && !snapshot->frame()->ego_lane_id().empty() &&
          snapshot->frame()->GetCurrentReferenceLineInfo() != nullptr) {
        return true;
      }
    }
    return false;
  }

  static bool PrepareEgo(LocalView* view, FrameSnapshot* snapshot, Frame** frame) {
    ClearRoadMarks(view->em_lanes.get());
    ClearLights(view);
    if (!snapshot->Build(*view) || snapshot->frame()->ego_lane_id().empty()) {
      return false;
    }
    if (!MutableLane(view->em_lanes.get(), snapshot->frame()->ego_lane_id())) {
      return false;
    }
    *frame = snapshot->frame();
    return (*frame)->GetCurrentReferenceLineInfo() != nullptr;
  }

  // Lane token GetNearestTrafficLight matches as "<id>,". Uses a bag id, or
  // tags the ego lane when the reference line has none.
  static bool EnsureLightLane(LocalView* view, FrameSnapshot* snapshot,
                              std::string* lane_token) {
    auto cur = snapshot->frame()->GetCurrentReferenceLineInfo();
    if (cur) {
      const auto& ids = cur->reference_line().GetHdMapLaneIds();
      if (!ids.empty()) {
        *lane_token = ids.front();
        return true;
      }
    }
    auto* lane = MutableLane(view->em_lanes.get(), snapshot->frame()->ego_lane_id());
    if (!lane) {
      return false;
    }
    TagHdMap(lane);
    if (!snapshot->Build(*view) || !snapshot->frame()->GetCurrentReferenceLineInfo()) {
      return false;
    }
    const auto& ids =
        snapshot->frame()->GetCurrentReferenceLineInfo()->reference_line().GetHdMapLaneIds();
    if (ids.empty()) {
      return false;
    }
    *lane_token = ids.front();
    return true;
  }
};

LocalView FrameBranchTest::toll_view_;
LocalView FrameBranchTest::pullover_view_;
LocalView FrameBranchTest::estop_view_;

// Type 5 on the ego lane is the nearest stop line; a cleared mark is not.
TEST_F(FrameBranchTest, StopLine_OnEgoLaneIsNearest_ClearedMarkIsInfinite) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  ASSERT_TRUE(PlaceStop(&view, *probed, kStopAheadM, kStopId, kTrafficStopType));
  ASSERT_TRUE(snapshot.Build(view));
  Frame* with_line = snapshot.frame();
  const auto marked = with_line->nearest_stop_line();
  EXPECT_TRUE(std::get<0>(marked));
  EXPECT_EQ(std::get<1>(marked), kStopId);
  EXPECT_TRUE(std::isfinite(with_line->nearest_stop_line_distance()));
  EXPECT_GT(with_line->nearest_stop_line_distance(), 0.0);

  ClearRoadMarks(view.em_lanes.get());
  ASSERT_TRUE(snapshot.Build(view));
  Frame* cleared = snapshot.frame();
  EXPECT_FALSE(std::get<0>(cleared->nearest_stop_line()));
  EXPECT_TRUE(std::isinf(cleared->nearest_stop_line_distance()));
  EXPECT_FALSE(HasWall(*cleared, TrafficWall(*cleared)));
}

// Barrier raised/lowered is the toll status; type 301 is a toll stop line.
TEST_F(FrameBranchTest, TollGate_BarrierOpenAndClosed_Type301Collected) {
  LocalView view = CopyOf(toll_view_);
  FrameSnapshot snapshot;
  ASSERT_TRUE(snapshot.Build(view));
  ASSERT_GT(view.em_lanes->lane_info_size(), 0);

  view.toll_access.reset();
  ClearRoadMarks(view.em_lanes.get());
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->GetTollGateStatus().barrier_arm_raised(), 0);
  EXPECT_EQ(snapshot.frame()->GetTollGateStatus().in_plaza(), 0);
  EXPECT_TRUE(snapshot.frame()->toll_gate_stop_lines().empty());

  view.toll_access = std::make_shared<pnc::TollAccess>();
  view.toll_access->mutable_toll_gate_status()->set_in_plaza(1);
  view.toll_access->mutable_toll_gate_status()->set_barrier_arm_raised(0);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->GetTollGateStatus().in_plaza(), 1);
  EXPECT_EQ(snapshot.frame()->GetTollGateStatus().barrier_arm_raised(), 0);

  view.toll_access->mutable_toll_gate_status()->set_barrier_arm_raised(1);
  auto* any_lane = view.em_lanes->mutable_lane_info(0);
  SetMark(any_lane, kTollStopType, kTollStopType, 10.0, 0.0);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->GetTollGateStatus().barrier_arm_raised(), 1);
  const auto toll_lines = snapshot.frame()->toll_gate_stop_lines();
  ASSERT_FALSE(toll_lines.empty());
  for (const auto& mark : toll_lines) {
    EXPECT_EQ(mark.roadmark_type(), kTollStopType);
  }
  // Type 301 is not a traffic-light stop line (type 5).
  EXPECT_FALSE(std::get<0>(snapshot.frame()->nearest_stop_line()));
}

// Red held past the counter threshold builds "8500000"+lane; green releases it.
TEST_F(FrameBranchTest, TrafficLight_RedWallThenGreenReleases) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  std::string light_lane;
  ASSERT_TRUE(EnsureLightLane(&view, &snapshot, &light_lane));
  SetSpeed(&view, 0.0);
  ClearRoadMarks(view.em_lanes.get());
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));

  SetLight(&view, light_lane, pnc::TrafficLight::RED, kStopAheadM);
  Frame* red_frame = nullptr;
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
    red_frame = snapshot.frame();
  }
  ASSERT_NE(red_frame, nullptr);
  EXPECT_LT(red_frame->planning_start_point().v(), 1.0);
  EXPECT_TRUE(HasWall(*red_frame, TrafficWall(*red_frame)));

  const bool saved_flag = FLAGS_drive_off_must_see_green_light;
  // Flag on: only a valid green decrements. No light leaves counter at 3.
  FLAGS_drive_off_must_see_green_light = true;
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));

  // One green drops 3 to the threshold, so the wall is not rebuilt.
  SetLight(&view, light_lane, pnc::TrafficLight::GREEN, kStopAheadM);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));

  // A frame with no stop line zeroes the static counter before the other flag.
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  SetLight(&view, light_lane, pnc::TrafficLight::RED, kStopAheadM);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
  }
  EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
  // Flag off: a frame with no valid light also decrements 3 down to 2.
  FLAGS_drive_off_must_see_green_light = false;
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
  FLAGS_drive_off_must_see_green_light = saved_flag;
}

// Two lights: green wins inside 10 m; the nearer light wins beyond 10 m.
TEST_F(FrameBranchTest, TrafficLight_CloseGreenBeatsRed_FarRedBeatsGreen) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  std::string light_lane;
  ASSERT_TRUE(EnsureLightLane(&view, &snapshot, &light_lane));
  SetSpeed(&view, 0.0);

  auto RunPair = [&](double red_x, double green_x, bool expect_wall) -> bool {
    ClearRoadMarks(view.em_lanes.get());
    ClearLights(&view);
    if (!SettleSpeed(&snapshot, view)) {
      return false;
    }
    if (!PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId, kTrafficStopType)) {
      return false;
    }
    view.traffic_lights->clear_traffic_light();
    AddLight(&view, light_lane, pnc::TrafficLight::RED, red_x);
    AddLight(&view, light_lane, pnc::TrafficLight::GREEN, green_x);
    for (int i = 0; i < 3; ++i) {
      if (!snapshot.Build(view)) {
        return false;
      }
    }
    EXPECT_EQ(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())),
              expect_wall);
    return true;
  };

  // |35-30| < 10 m and colors differ: green has priority, counter stays down.
  ASSERT_TRUE(RunPair(30.0, 35.0, false));
  // |40-10| > 10 m: the nearer red is kept and the wall is built.
  ASSERT_TRUE(RunPair(10.0, 40.0, true));

  // Same color keeps the smaller x. Farther red is added first, then the near one.
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  AddLight(&view, light_lane, pnc::TrafficLight::RED, 40.0);
  AddLight(&view, light_lane, pnc::TrafficLight::RED, 10.0);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
  }
  EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));

  // Gap >= 10 m and the nearer red is second, so it replaces the far green.
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  AddLight(&view, light_lane, pnc::TrafficLight::GREEN, 40.0);
  AddLight(&view, light_lane, pnc::TrafficLight::RED, 10.0);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
  }
  EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
}

// Green blink uses the comfortable stop. A 2 m gap at speed cannot; 30 m at rest can.
TEST_F(FrameBranchTest, TrafficLight_GreenBlinkStopsOnlyWhenAble) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  std::string light_lane;
  ASSERT_TRUE(EnsureLightLane(&view, &snapshot, &light_lane));

  auto Blink = [&](double speed, double ahead, bool expect_wall) -> bool {
    SetSpeed(&view, speed);
    ClearRoadMarks(view.em_lanes.get());
    ClearLights(&view);
    if (!SettleSpeed(&snapshot, view)) {
      return false;
    }
    if (!PlaceStop(&view, *snapshot.frame(), ahead, kStopId, kTrafficStopType)) {
      return false;
    }
    // One green, six non-green, one green: CheckGreenLightBlinking's gap test.
    SetLight(&view, light_lane, pnc::TrafficLight::GREEN, ahead);
    if (!snapshot.Build(view)) {
      return false;
    }
    for (int i = 0; i < 6; ++i) {
      ClearLights(&view);
      if (!snapshot.Build(view)) {
        return false;
      }
    }
    SetLight(&view, light_lane, pnc::TrafficLight::GREEN, ahead);
    if (!snapshot.Build(view)) {
      return false;
    }
    EXPECT_EQ(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())),
              expect_wall);
    return true;
  };

  ASSERT_TRUE(Blink(0.0, kStopAheadM, true));
  ASSERT_TRUE(Blink(25.0, 2.0, false));
  EXPECT_GT(snapshot.frame()->planning_start_point().v(), 8.0);
}

// Platoon treats any yellow as continuous and does not hold. Lane-follow yellow does.
TEST_F(FrameBranchTest, TrafficLight_YellowPlatoonDoesNotHold_LaneFollowDoes) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  std::string light_lane;
  ASSERT_TRUE(EnsureLightLane(&view, &snapshot, &light_lane));
  SetSpeed(&view, 0.0);
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));

  SetScenario(&snapshot, pnc::ScenarioType::PLATOON);
  SetLight(&view, light_lane, pnc::TrafficLight::YELLOW, kStopAheadM);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
  }
  EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));

  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  ASSERT_TRUE(snapshot.Build(view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  SetLight(&view, light_lane, pnc::TrafficLight::YELLOW, kStopAheadM);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(snapshot.Build(view));
  }
  EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));

  // Yellow, four other samples, yellow: blinking, but the blink counter is under 20.
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  SetLight(&view, light_lane, pnc::TrafficLight::YELLOW, kStopAheadM);
  ASSERT_TRUE(snapshot.Build(view));
  for (int i = 0; i < 4; ++i) {
    ClearLights(&view);
    ASSERT_TRUE(snapshot.Build(view));
  }
  SetLight(&view, light_lane, pnc::TrafficLight::YELLOW, kStopAheadM);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
}

// Invalid routing latches "not near". A later on-road destination within 70 m is near
// only after a far/outside sample clears that latch. Entering HNP while near suppresses it.
TEST_F(FrameBranchTest, Destination_InvalidSuppressesNear_OnRoadWithin70IsNear) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  Frame* probed = snapshot.frame();
  ASSERT_NE(probed->GetCurrentReferenceLineInfo(), nullptr);

  double near_x = 0.0;
  double near_y = 0.0;
  ASSERT_TRUE(PointAhead(*probed, kNearAheadM, 0.0, &near_x, &near_y));
  auto cur = probed->GetCurrentReferenceLineInfo();
  const double nose = cur->tractor_sl_boundary().end_s();
  double left = 5.0;
  double right = 5.0;
  cur->reference_line().GetRoadWidth(nose + 10.0, &left, &right);
  left = std::max(left, 5.0);
  double out_x = 0.0;
  double out_y = 0.0;
  ASSERT_TRUE(PointAhead(*probed, 10.0, left + 10.0, &out_x, &out_y));

  const auto hnp = view.HNP_status->status();
  SetDestinationVehicle(&view, out_x, out_y);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->is_near_destination());

  view.routing->set_valid(false);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->is_near_destination());

  SetDestinationVehicle(&view, near_x, near_y);
  ASSERT_TRUE(snapshot.Build(view));
  // Latch set by the invalid routing forces the flag off.
  EXPECT_FALSE(snapshot.frame()->is_near_destination());

  SetDestinationVehicle(&view, out_x, out_y);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->is_near_destination());

  SetDestinationVehicle(&view, near_x, near_y);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(snapshot.frame()->is_near_destination());
  EXPECT_TRUE(std::isfinite(snapshot.frame()->destination().x()));

  view.HNP_status->set_status(pnc::HNPStatus::HNP_OFF);
  SetDestinationVehicle(&view, out_x, out_y);
  ASSERT_TRUE(snapshot.Build(view));
  view.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  SetDestinationVehicle(&view, near_x, near_y);
  ASSERT_TRUE(snapshot.Build(view));
  // Starting HNP while already near records the latch and clears the flag.
  EXPECT_FALSE(snapshot.frame()->is_near_destination());
  view.HNP_status->set_status(hnp);

  double far_x = 0.0;
  double far_y = 0.0;
  if (PointAhead(*probed, kFarAheadM, 0.0, &far_x, &far_y)) {
    SetDestinationVehicle(&view, far_x, far_y);
    view.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    ASSERT_TRUE(snapshot.Build(view));
    EXPECT_FALSE(snapshot.frame()->is_near_destination());
  }
}

// Right-turn yield wall at >= 20 m. Inside 20 m at rest the line is remembered and skipped.
TEST_F(FrameBranchTest, RightTurn_YieldWallThenRememberedStopIsSkipped) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  auto* lane = MutableLane(view.em_lanes.get(), probed->ego_lane_id());
  ASSERT_NE(lane, nullptr);
  // Empty sections plus the lane type make DistanceToTurn return 0.
  lane->clear_hdmap_lane_data();
  SetLaneType(lane, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  SetSpeed(&view, 0.0);
  ClearRoadMarks(view.em_lanes.get());
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  EXPECT_TRUE(snapshot.frame()->has_right_turn_lane());
  EXPECT_FALSE(HasWall(*snapshot.frame(), YieldWall(*snapshot.frame())));

  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kYieldAheadM, kYieldId,
                        kTrafficStopType));
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(snapshot.frame()->has_right_turn_lane());
  EXPECT_TRUE(HasWall(*snapshot.frame(), YieldWall(*snapshot.frame())));

  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kCloseAheadM, kStopId,
                        kTrafficStopType));
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), YieldWall(*snapshot.frame())));
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(HasWall(*snapshot.frame(), YieldWall(*snapshot.frame())));

  SetLaneType(lane, pnc::LaneType::LAT_NORMA);
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kYieldAheadM, kYieldId,
                        kTrafficStopType));
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->has_right_turn_lane());
  EXPECT_FALSE(HasWall(*snapshot.frame(), YieldWall(*snapshot.frame())));
}

// Death-lane cruise is written only when remaining length is >= 0 and pattern is not platoon.
TEST_F(FrameBranchTest, DeathLane_PositiveLengthSetsCruise_NegativeDoesNot) {
  LocalView view = CopyOf(estop_view_);
  FrameSnapshot snapshot;
  ASSERT_TRUE(snapshot.Build(view));
  const std::string ego = snapshot.frame()->ego_lane_id();
  auto* ego_lane = MutableLane(view.em_lanes.get(), ego);
  ASSERT_NE(ego_lane, nullptr);
  const bool has_neighbor = view.em_lanes->lane_info_size() > 1;

  pnc::PlatoonState ready;
  ready.set_state(pnc::PlatoonState::READY);
  pnc::LeadVehicles leads;
  PatternFsm::Instance()->Update(ready, leads);
  ASSERT_NE(PatternFsm::Instance()->pattern_type(), PatternType::PLATOON);

  const bool saved_limit = FLAGS_enable_map_speed_limit;
  FLAGS_enable_map_speed_limit = false;
  for (auto& lane : *view.em_lanes->mutable_lane_info()) {
    lane.set_is_lane_ending(false);
    lane.set_lane_end_length(0.0);
    if (lane.lane_type() == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
      lane.set_lane_type(pnc::LaneType::LAT_NORMA);
    }
    for (auto& unit : *lane.mutable_hdmap_lane_data()) {
      if (unit.lane_type() == pnc::LaneType::LAT_RIGHT_TURN_LANE) {
        unit.set_lane_type(pnc::LaneType::LAT_NORMA);
      }
    }
  }
  ego_lane = MutableLane(view.em_lanes.get(), ego);
  ASSERT_NE(ego_lane, nullptr);
  ASSERT_TRUE(snapshot.Build(view));
  const double untouched = snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed();

  ego_lane->set_is_lane_ending(true);
  ego_lane->set_lane_end_length(-1.0);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_DOUBLE_EQ(snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed(),
                   untouched);

  // No non-death lane: the function returns before writing cruise.
  for (auto& lane : *view.em_lanes->mutable_lane_info()) {
    lane.set_is_lane_ending(true);
    lane.set_lane_end_length(120.0);
  }
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_DOUBLE_EQ(snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed(),
                   untouched);
  ego_lane = MutableLane(view.em_lanes.get(), ego);
  ASSERT_NE(ego_lane, nullptr);

  if (has_neighbor) {
    for (auto& lane : *view.em_lanes->mutable_lane_info()) {
      if (std::to_string(lane.lane_id()) != ego) {
        lane.set_is_lane_ending(false);
      }
    }
    ego_lane->set_lane_end_length(120.0);
    ASSERT_TRUE(snapshot.Build(view));
    const double cruise =
        snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed();
    EXPECT_GE(cruise, 3.0);
    EXPECT_LE(cruise, FLAGS_default_cruise_speed);
  }
  FLAGS_enable_map_speed_limit = saved_limit;
}

// (0, 0) change point is "no point". A real point is a finite distance. LEFT keeps its lanes.
TEST_F(FrameBranchTest, RoadChange_ZeroPointIsMax_LeftIsKeptWhenStacked) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  Frame{}.ClearLanesToChangePoint();
  view.routing->set_direction(pnc::Routing::FORWARD);
  view.routing->mutable_change_point()->set_x(0.0);
  view.routing->mutable_change_point()->set_y(0.0);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->DistToChangePoint(),
            std::numeric_limits<double>::max());

  ASSERT_TRUE(snapshot.Build(view));
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(PointAhead(*snapshot.frame(), kNearAheadM, 0.0, &x, &y));
  SetChangePointVehicle(&view, x, y);
  view.routing->set_direction(pnc::Routing::LEFT);
  Frame{}.ClearLanesToChangePoint();
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->DirectionToChangePoint(), pnc::Routing::LEFT);
  ASSERT_FALSE(snapshot.frame()->LanesToChangePoint().empty());
  EXPECT_EQ(snapshot.frame()->LanesToChangePoint().front(),
            snapshot.frame()->ego_lane_id());
  EXPECT_NE(snapshot.frame()->DistToChangePoint(),
            std::numeric_limits<double>::max());

  if (snapshot.frame()->LanesToChangePoint().size() > 1) {
    view.routing->set_direction(pnc::Routing::FORWARD);
    ASSERT_TRUE(snapshot.Build(view));
    // FORWARD/NA with more than one stored lane returns before updating direction.
    EXPECT_EQ(snapshot.frame()->DirectionToChangePoint(), pnc::Routing::LEFT);
  }

  EXPECT_EQ(snapshot.frame()->FindReferenceLineInfoById(snapshot.frame()->ego_lane_id())
                ->reference_line()
                .id(),
            snapshot.frame()->ego_lane_id());
  EXPECT_EQ(snapshot.frame()->FindReferenceLineInfoById("missing-lane"), nullptr);
  const auto* cur = snapshot.frame()->GetCurrentReferenceLineInfo().get();
  ASSERT_NE(cur, nullptr);
  EXPECT_NE(snapshot.frame()->FindReferenceLineInfoByOrder(
                static_cast<int>(cur->reference_line().lane_order())),
            nullptr);
  EXPECT_EQ(snapshot.frame()->FindReferenceLineInfoByOrder(99), nullptr);
  const auto truck = snapshot.frame()->truck_state().tractor_state();
  EXPECT_NE(snapshot.frame()->FindNearestReferenceLineInfo(truck.x(), truck.y()),
            nullptr);
  EXPECT_EQ(snapshot.frame()->FindNearestReferenceLineInfo(truck.x(), truck.y() + 1000.0),
            nullptr);
  snapshot.frame()->AssignObstaclesToLane();
  (void)snapshot.frame()->FindDriveReferenceLineInfo();
}

// Panel command, emergency lane, and prediction-time alignment are input pairs.
TEST_F(FrameBranchTest, PanelEmergencyAndPredictionAlign_OnAndOff) {
  LocalView view = CopyOf(estop_view_);
  FrameSnapshot snapshot;

  auto* paddle = view.lane_change_by_paddle.get();
  paddle->lane_change_command_from_panel = -1;
  paddle->lane_change_trigger = true;
  view.chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(true);
  view.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  view.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.4);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->LaneChangeByPanel(), pnc::TurnSignal::TURN_LEFT);
  EXPECT_TRUE(snapshot.frame()->LaneChangeByPanelTriggerStatus());
  EXPECT_FALSE(snapshot.frame()->PulloverSignalByPanel());
  EXPECT_TRUE(snapshot.frame()->TrafficLightLaneChangeByRemote());
  EXPECT_TRUE(snapshot.frame()->EmergencyStopByRemote());
  EXPECT_TRUE(snapshot.frame()->GetManualEmergencyBrakeStatus());
  EXPECT_DOUBLE_EQ(snapshot.frame()->GetSteerInfo().steer_angle_actual(), 0.4);

  paddle->lane_change_command_from_panel = 1;
  paddle->lane_change_trigger = false;
  view.chassis_info->mutable_vehicle_body_info()->set_sim_traffic_light(false);
  view.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
  // Update() rejects a chassis with no steer_angle_actual, so keep the angle.
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->LaneChangeByPanel(), pnc::TurnSignal::TURN_RIGHT);
  EXPECT_FALSE(snapshot.frame()->LaneChangeByPanelTriggerStatus());
  EXPECT_FALSE(snapshot.frame()->TrafficLightLaneChangeByRemote());
  EXPECT_FALSE(snapshot.frame()->GetManualEmergencyBrakeStatus());
  EXPECT_DOUBLE_EQ(snapshot.frame()->GetSteerInfo().steer_angle_actual(), 0.4);

  paddle->lane_change_command_from_panel = 0;
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_EQ(snapshot.frame()->LaneChangeByPanel(), pnc::TurnSignal::TURN_NONE);

  paddle->lane_change_command_from_panel = 2;
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(snapshot.frame()->PulloverSignalByPanel());
  EXPECT_EQ(snapshot.frame()->LaneChangeByPanel(), pnc::TurnSignal::TURN_NONE);

  paddle->lane_change_command_from_panel = 3;
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->PulloverSignalByPanel());
  EXPECT_EQ(snapshot.frame()->LaneChangeByPanel(), pnc::TurnSignal::TURN_NONE);

  const std::string ego = snapshot.frame()->ego_lane_id();
  auto* lane = MutableLane(view.em_lanes.get(), ego);
  ASSERT_NE(lane, nullptr);
  const auto saved_order = lane->lane_order();
  const auto saved_type = lane->lane_type();
  lane->set_lane_order(pnc::LaneOrder::FIRST_LANE);
  lane->set_lane_type(pnc::LaneType::LAT_EMERGENCY);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(snapshot.frame()->has_emergency_lane());
  lane->set_lane_order(saved_order);
  lane->set_lane_type(saved_type == pnc::LaneType::LAT_EMERGENCY
                          ? pnc::LaneType::LAT_NORMA
                          : saved_type);
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->has_emergency_lane());

  const bool saved_mark_flag = FLAGS_set_current_lane_mark_invalid;
  FLAGS_set_current_lane_mark_invalid = true;
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_FALSE(snapshot.frame()->IsCurrentLaneMarkingValid());
  FLAGS_set_current_lane_mark_invalid = false;
  for (auto& mark : *view.em_lanes->mutable_lane_mark()) {
    mark.set_quality(pnc::LaneMarkingQuality::MARKING_VALID);
  }
  ASSERT_TRUE(snapshot.Build(view));
  EXPECT_TRUE(snapshot.frame()->IsCurrentLaneMarkingValid());
  FLAGS_set_current_lane_mark_invalid = saved_mark_flag;

  view.prediction_obstacles->clear_header();
  ASSERT_TRUE(snapshot.Build(view));
  auto* header = view.prediction_obstacles->mutable_header();
  header->set_timestamp_sec(1000.0);
  header->set_lidar_timestamp(static_cast<uint64_t>(999.8 * 1e9));
  ASSERT_TRUE(snapshot.Build(view));

  EXPECT_GT(snapshot.frame()->planning_start_time(), 0.0);
  (void)snapshot.frame()->is_replan();
  (void)snapshot.frame()->recommended_lane_ids();
  (void)snapshot.frame()->GetHNPStatus();
  (void)snapshot.frame()->GetLastHNPStatus();
  (void)snapshot.frame()->GetPredictionMeasurementTime();
  (void)snapshot.frame()->GetTrafficLightsInfo();
  (void)snapshot.frame()->GetChassisInfo();
  (void)snapshot.frame()->ReferenceLineInfoSize();
  snapshot.frame()->mutable_eudm_data();
  snapshot.frame()->clear_eudm_data();
  (void)snapshot.frame()->eudm_data();
}

// Cruise drops when the light target is below it. A stop the truck cannot
// reach, or one behind the buffered rear, does not build a wall.
TEST_F(FrameBranchTest, TrafficLight_SlowCruiseAndUnreachableStop) {
  LocalView view;
  FrameSnapshot snapshot;
  ASSERT_TRUE(OpenWithEgo(&view, &snapshot));
  SetScenario(&snapshot, pnc::ScenarioType::LANE_FOLLOW);
  Frame* probed = nullptr;
  ASSERT_TRUE(PrepareEgo(&view, &snapshot, &probed));
  std::string light_lane;
  ASSERT_TRUE(EnsureLightLane(&view, &snapshot, &light_lane));
  SetSpeed(&view, 0.0);
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  const double before =
      snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed();

  const bool saved_limit = FLAGS_enable_map_speed_limit;
  const double saved_light_speed = FLAGS_traffic_light_cruise_speed;
  FLAGS_enable_map_speed_limit = false;
  FLAGS_traffic_light_cruise_speed = 1.0;
  ASSERT_GT(before, FLAGS_traffic_light_cruise_speed);
  ASSERT_TRUE(PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId,
                        kTrafficStopType));
  SetLight(&view, light_lane, pnc::TrafficLight::GREEN, kStopAheadM);
  ASSERT_TRUE(snapshot.Build(view));
  const double gap = snapshot.frame()->nearest_stop_line_distance();
  ASSERT_GT(gap, 15.0);
  ASSERT_LT(gap, 130.0);
  const double cruise = std::min(before, 80.0 / 3.6);
  const double expected =
      cruise + (gap - 130.0) / 130.0 * (cruise - FLAGS_traffic_light_cruise_speed);
  EXPECT_NEAR(snapshot.frame()->GetCurrentReferenceLineInfo()->cruise_speed(),
              expected, 1e-6);

  // Stop behind the buffered rear (trailer rear when it is valid) is rejected.
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(snapshot.Build(view));
  {
    const auto& info = *snapshot.frame()->GetCurrentReferenceLineInfo();
    const double rear = (info.trailer_sl_boundary_vailed()
                             ? info.trailer_sl_boundary().start_s()
                             : info.tractor_sl_boundary().start_s()) -
                        5.0;
    const double behind = (rear - 5.0) - info.tractor_sl_boundary().end_s();
    if (PlaceStop(&view, *snapshot.frame(), behind, kStopId, kTrafficStopType)) {
      SetLight(&view, light_lane, pnc::TrafficLight::RED, 0.0);
      for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(snapshot.Build(view));
      }
      EXPECT_FALSE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
    }
  }

  // High speed, stop 2 m ahead. No wall only when even the buffered rear cannot.
  SetSpeed(&view, 30.0);
  ClearRoadMarks(view.em_lanes.get());
  ClearLights(&view);
  ASSERT_TRUE(SettleSpeed(&snapshot, view));
  {
    const auto& start = snapshot.frame()->planning_start_point();
    const double needed = RedStopDistance(start.v(), start.a());
    const double extra =
        RearGapExtra(*snapshot.frame()->GetCurrentReferenceLineInfo());
    const double ahead = 2.0;
    const bool expect_wall = !(start.v() >= 0.2 && ahead + extra < needed);
    if (PlaceStop(&view, *snapshot.frame(), ahead, kStopId, kTrafficStopType)) {
      SetLight(&view, light_lane, pnc::TrafficLight::RED, ahead);
      for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(snapshot.Build(view));
      }
      EXPECT_EQ(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())),
                expect_wall);
    }
    const double lo = std::max(1.0, needed - extra + 0.5);
    const double hi = needed - 0.5;
    if (start.v() > 1.0 && hi > lo) {
      ClearRoadMarks(view.em_lanes.get());
      ClearLights(&view);
      ASSERT_TRUE(snapshot.Build(view));
      if (PlaceStop(&view, *snapshot.frame(), 0.5 * (lo + hi), kStopId,
                    kTrafficStopType)) {
        SetLight(&view, light_lane, pnc::TrafficLight::RED, kStopAheadM);
        for (int i = 0; i < 3; ++i) {
          ASSERT_TRUE(snapshot.Build(view));
        }
        EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
      }
    }
  }

  std::shared_ptr<ReferenceLineInfo> empty;
  EXPECT_EQ(snapshot.frame()->CreateStopObstacle(empty, "none", 0.0), nullptr);
  EXPECT_EQ(snapshot.frame()->CreateStopObstacle(empty, "none", 0.0, 1.0, 1.0),
            nullptr);
  auto current = snapshot.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double at_s = current->tractor_sl_boundary().end_s();
  const auto* created =
      snapshot.frame()->CreateStopObstacle(current, "dup-wall", at_s);
  ASSERT_NE(created, nullptr);
  EXPECT_EQ(snapshot.frame()->CreateStopObstacle(current, "dup-wall", at_s),
            created);

  // A neighbor one order higher is the left line the wall is copied onto.
  if (view.em_lanes->lane_info_size() > 1) {
    const int ego_order = static_cast<int>(
        snapshot.frame()->GetCurrentReferenceLineInfo()->reference_line().lane_order());
    for (auto& lane : *view.em_lanes->mutable_lane_info()) {
      if (std::to_string(lane.lane_id()) == snapshot.frame()->ego_lane_id()) {
        continue;
      }
      lane.set_lane_order(static_cast<pnc::LaneOrder>(ego_order + 1));
      break;
    }
    SetSpeed(&view, 0.0);
    ClearRoadMarks(view.em_lanes.get());
    ClearLights(&view);
    if (SettleSpeed(&snapshot, view) &&
        PlaceStop(&view, *snapshot.frame(), kStopAheadM, kStopId, kTrafficStopType)) {
      SetLight(&view, light_lane, pnc::TrafficLight::RED, kStopAheadM);
      bool built = true;
      for (int i = 0; i < 3; ++i) {
        built = built && snapshot.Build(view);
      }
      if (built && snapshot.frame()->GetLeftReferenceLineInfo() != nullptr) {
        EXPECT_TRUE(HasWall(*snapshot.frame(), TrafficWall(*snapshot.frame())));
      }
    }
  }

  FLAGS_enable_map_speed_limit = saved_limit;
  FLAGS_traffic_light_cruise_speed = saved_light_speed;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
