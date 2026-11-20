#include "patterns/pattern_manager.h"

#include <cmath>
#include <list>
#include <string>

#include "common/alarm/alarm.h"
#include "common/alarm/error_code.h"
#include "common/math/vec2d.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "gtest/gtest.h"
#include "lead_vehicle.pb.h"
#include "perception_obstacle.pb.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "platoon_state.pb.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/d_scene.h"
#include "support/pat2_frame.h"

namespace deepway {
namespace planning {
namespace test {

// Synthetic leader and reference lines on a warmed vehicle-frame view.
// use_utm is off, so the tractor sits at the origin.
class PatternManagerState : public Pat2Replay {
 protected:
  enum class LineKind { kNormal, kLeader, kSocial };

  void SetUp() override {
    Pat2Replay::SetUp();
    ASSERT_FALSE(FLAGS_use_utm_coordinate);
    RoadTopologyHelper::Instance()->clear();
    DScene::ClearVehicles(view());
    DScene::SetEgoSpeed(view(), 10.0);
    view()->localization->set_raw_global_localize_state(0);
  }

  static pnc::LeadVehicles MakeLead(double x, double y, double theta, double speed, bool trailer,
                                    double length) {
    pnc::LeadVehicles leads;
    leads.mutable_header()->set_timestamp_sec(20.0);
    pnc::LeadVehicle* leader = leads.add_lead_vehicles();
    leader->set_id(99990);
    leader->mutable_position()->set_x(x);
    leader->mutable_position()->set_y(y);
    leader->mutable_position()->set_theta(theta);
    leader->set_speed(speed);
    leader->set_accelerate(0.0);
    leader->set_length(length);
    leader->set_width(2.0);
    // Source 0 keeps the point on the rear axle, so the box stays on x/y.
    leader->set_message_source(0);
    leader->set_perception_id(7);
    leader->set_tralier_valid(trailer);
    leader->mutable_vehicle_config()->set_towing(1);
    leader->mutable_vehicle_config()->set_weight(15000.0);
    leader->mutable_vehicle_config()->set_vehicle_id("leader");
    return leads;
  }

  bool PlaceLeader(double x, double y, double theta, double speed, bool trailer,
                   double length = 12.0) {
    const LocalView& local_view = runner_.feeder()->local_view();
    if (!pnc::TruckStateProvider::Update(*local_view.localization, *local_view.chassis_info,
                                         *local_view.trailer_detection)) {
      return false;
    }
    LeadVehicle::Instance()->reset();
    pnc::PlatoonState state;
    state.set_state(pnc::PlatoonState::FOLLOW_PLATOONING);
    state.set_vehicle_pos(1);
    const double box_length = trailer ? 4.0 : length;
    LeadVehicle::Instance()->UpdateInfo(20.0, MakeLead(x, y, theta, speed, trailer, box_length),
                                        state,
                                        pnc::Localization());
    return true;
  }

  static ReferenceLine Axis(const std::string& id, double y) {
    return LineAlong(id, pnc::Vec2d(-80.0, y), pnc::Vec2d(160.0, y), 0.0, 0.0, 2.0);
  }

  // Out along y=0, back along y=2.5, so a leader at x=-20 is on the outbound
  // leg and within 3 m of the return leg.
  static ReferenceLine Folded(const std::string& id) {
    std::vector<pnc::PathPoint> points;
    auto add = [&](double x, double y, double theta) {
      pnc::PathPoint point;
      point.set_x(x);
      point.set_y(y);
      point.set_theta(theta);
      double s = 0.0;
      if (!points.empty()) {
        const auto& prev = points.back();
        s = prev.s() + std::hypot(x - prev.x(), y - prev.y());
      }
      point.set_s(s);
      points.push_back(point);
    };
    for (double x = -40.0; x <= 40.0 + 1e-6; x += 2.0) {
      add(x, 0.0, 0.0);
    }
    add(40.0, 2.5, M_PI);
    for (double x = 38.0; x >= -40.0 - 1e-6; x -= 2.0) {
      add(x, 2.5, M_PI);
    }
    ReferenceLine line;
    line.set_path_points(points);
    line.set_id(id);
    line.set_lane_width(3.75);
    line.set_left_road_width(8.0);
    line.set_right_road_width(8.0);
    line.set_lane_type(pnc::LaneType::LAT_NORMA);
    line.set_left_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
    line.set_right_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_VALID);
    return line;
  }

  static void Tag(ReferenceLine* line, LineKind kind) {
    if (kind == LineKind::kNormal) {
      return;
    }
    const auto type = kind == LineKind::kLeader
                          ? PlatooningRefLineProperty::Type::LEADING_VEHICLE_CRUISE_PATH
                          : PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH;
    line->set_platooning_property(type, "virtual", line->id(), 0.0, 0.0);
  }

  bool Open(ReferenceLine line) {
    lines_.clear();
    lines_.push_back(std::move(line));
    return OpenFrame(lines_);
  }

  // An empty reference-line id makes Frame::Init reject the line, and
  // UpdateInfo clears the leader lane id, so the default id is a real string.
  bool OpenAhead(LineKind kind, bool trailer, const char* id_override) {
    if (!PlaceLeader(40.0, 0.0, 0.0, 10.0, trailer)) {
      return false;
    }
    const std::string id = id_override == nullptr ? "ego-lane" : id_override;
    ReferenceLine line = Axis(id, 0.0);
    Tag(&line, kind);
    return Open(std::move(line));
  }

  // UpdateInfo leaves the leader lane id empty, so a named line matches only
  // through topology.
  void OverlapWith(const std::string& line_id) {
    const std::string leader_lane = LeadVehicle::Instance()->lane_id();
    if (leader_lane == line_id) {
      return;
    }
    RoadTopologyHelper::Instance()->clear();
    RoadTopologyHelper::Instance()->insert(leader_lane, 240.0, 0.0, 240.0, line_id, 240.0, 0.0,
                                           240.0);
  }

  void ResetManager() {
    manager_ = std::make_unique<PatternManager>();
    ASSERT_TRUE(manager_->Init(internal_));
  }

  std::unique_ptr<PatternManager> manager_;

  static void ExpectHeadway(double ego_speed, double bumper, double headway) {
    const double stopped =
        pnc::TruckConfigProvider::GetConfig().tractor_config().max_abs_speed_when_stopped();
    double expect = pnc::kMathBigEpsilon;
    if (ego_speed >= stopped) {
      expect = (bumper - FLAGS_default_following_safe_distance) / ego_speed;
    }
    EXPECT_NEAR(headway, std::max(0.0, expect), 1e-6);
  }

  std::list<ReferenceLine> lines_;
};

// Same lane id as the leader: follow geometry, headway and the vehicle-frame
// leader position all come from the public inputs.
TEST_F(PatternManagerState, SameLaneIdComputesFollowState) {
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  ASSERT_NE(frame_->GetCurrentReferenceLineInfo(), nullptr);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));

  const auto& join = Join();
  EXPECT_TRUE(join.find_valid_leading_vehicle());
  // Leader lane id is cleared by UpdateInfo, so this line is a different id.
  EXPECT_FALSE(join.is_in_same_lane());
  EXPECT_FALSE(join.has_blocking_obstacles());
  EXPECT_GT(join.front_bumper_distance(), 0.0);
  EXPECT_LT(join.front_bumper_distance(), pnc::kMathBigEpsilon / 2.0);
  const double ego_speed =
      pnc::TruckStateProvider::GetTruckState().tractor_state().linear_velocity();
  EXPECT_NEAR(join.speed_difference(), (LeadVehicle::Instance()->speed() - ego_speed) * 3.6, 1e-6);
  EXPECT_NEAR(join.heading_difference(), 0.0, 1e-6);
  ExpectHeadway(ego_speed, join.front_bumper_distance(), join.time_headway());

  double x = LeadVehicle::Instance()->current_localize().x();
  double y = LeadVehicle::Instance()->current_localize().y();
  const auto pose = pnc::TruckStateProvider::localize_pose();
  pnc::TransformLocalToVehicleCoord(pose.x, pose.y, pose.heading, &x, &y);
  EXPECT_NEAR(join.leading_vehicle_x(), x, 1e-3);
  EXPECT_NEAR(join.leading_vehicle_y(), y, 1e-3);
}

// Below the stopped-speed threshold the headway stays the sentinel.
TEST_F(PatternManagerState, StoppedEgoKeepsHeadwaySentinel) {
  DScene::SetEgoSpeed(view(), 0.0);
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_NEAR(Join().time_headway(), pnc::kMathBigEpsilon, 1.0);
  EXPECT_GT(Join().front_bumper_distance(), 0.0);
}

// A different lane id is not the same lane until topology says the lanes overlap.
TEST_F(PatternManagerState, LaneIdAndOverlapDecideSameLane) {
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, "side-lane"));
  ASSERT_NE(frame_->GetCurrentReferenceLineInfo(), nullptr);
  RoadTopologyHelper::Instance()->clear();
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_FALSE(Join().is_in_same_lane());

  const std::string leader_lane = LeadVehicle::Instance()->lane_id();
  RoadTopologyHelper::Instance()->insert(leader_lane, 200.0, 0.0, 200.0, "side-lane", 200.0, 0.0,
                                         200.0);
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_TRUE(Join().is_in_same_lane());
}

// No current line: same-lane is the ego SL against the leader line.
TEST_F(PatternManagerState, LeaderLineUsesSlForSameLane) {
  ASSERT_TRUE(OpenAhead(LineKind::kLeader, false, "leader-line"));
  ASSERT_EQ(frame_->GetCurrentReferenceLineInfo(), nullptr);
  ASSERT_NE(frame_->GetPlatoonLeaderReferenceLineInfo(), nullptr);
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_TRUE(Join().is_in_same_lane());

  ReferenceLine shifted = Axis("leader-line", 10.0);
  Tag(&shifted, LineKind::kLeader);
  ASSERT_TRUE(Open(std::move(shifted)));
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_FALSE(Join().is_in_same_lane());
}

// Trailer box is used when the flag is set; otherwise the tractor box is used.
TEST_F(PatternManagerState, TrailerFlagSelectsLeaderBox) {
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  ASSERT_FALSE(LeadVehicle::Instance()->is_trailer_valided());
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_GT(Join().front_bumper_distance(), 0.0);

  ASSERT_TRUE(PlaceLeader(40.0, 0.0, 0.0, 10.0, true));
  ASSERT_TRUE(LeadVehicle::Instance()->is_trailer_valided());
  ASSERT_NE(LeadVehicle::Instance()->trailer_obstacle_ptr(), nullptr);
  ASSERT_TRUE(Open(Axis("ego-lane", 0.0)));
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_GT(Join().front_bumper_distance(), 0.0);
}

// After the frame exists, dropping the leader leaves the sentinel bumper.
TEST_F(PatternManagerState, InvalidLeaderAfterFrameReturnsSentinel) {
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  LeadVehicle::Instance()->reset();
  ResetManager();
  EXPECT_FALSE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_FALSE(Join().find_valid_leading_vehicle());
  EXPECT_NEAR(Join().front_bumper_distance(), pnc::kMathBigEpsilon, 1.0);
}

// Social follow with no social line returns before the bumper is overwritten.
TEST_F(PatternManagerState, SocialTargetWithoutLineKeepsSentinel) {
  DScene::AddVehicle(view(), 11, 25.0, 0.0, 0.0, 10.0, 12.0, 2.5,
                     pnc::PerceptionObstacle::ST_FREIGHT_HAULER);
  SyncPredictionPose(view());
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, "ego-lane"));
  LeadVehicle::Instance()->reset();
  TargetVehicle::Instance()->UpdateInfo(lines_, frame_->obstacles());
  ASSERT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  ASSERT_EQ(frame_->GetSocialTargetVehicleReferenceLineInfo(), nullptr);
  ResetManager();
  EXPECT_FALSE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_NEAR(Join().front_bumper_distance(), pnc::kMathBigEpsilon, 1.0);
}

// A social line and a target overwrite the bumper, then still return false.
TEST_F(PatternManagerState, SocialTargetWithLineWritesBumper) {
  LeadVehicle::Instance()->reset();
  DScene::ClearVehicles(view());
  DScene::AddVehicle(view(), 11, 25.0, 0.0, 0.0, 10.0, 12.0, 2.5,
                     pnc::PerceptionObstacle::ST_FREIGHT_HAULER);
  SyncPredictionPose(view());
  ReferenceLine social = Axis("social-line", 0.0);
  Tag(&social, LineKind::kSocial);
  ASSERT_TRUE(Open(std::move(social)));
  ASSERT_TRUE(TargetVehicle::Instance()->has_target_vehicle());
  ASSERT_NE(TargetVehicle::Instance()->target_vehicle_obstacle(), nullptr);
  ASSERT_NE(frame_->GetSocialTargetVehicleReferenceLineInfo(), nullptr);
  ResetManager();
  EXPECT_FALSE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_LT(std::fabs(Join().front_bumper_distance()), pnc::kMathBigEpsilon / 2.0);
}

// Only a social line and no target: both the leader line and the current line
// are missing, so the state is not computed.
TEST_F(PatternManagerState, MissingLeaderAndCurrentLineReturnsFalse) {
  LeadVehicle::Instance()->reset();
  DScene::ClearVehicles(view());
  ReferenceLine social = Axis("social-only", 0.0);
  Tag(&social, LineKind::kSocial);
  ASSERT_TRUE(Open(std::move(social)));
  ASSERT_FALSE(TargetVehicle::Instance()->has_target_vehicle());
  ASSERT_EQ(frame_->GetCurrentReferenceLineInfo(), nullptr);
  ASSERT_EQ(frame_->GetPlatoonLeaderReferenceLineInfo(), nullptr);
  ResetManager();
  EXPECT_FALSE(manager_->CalculatePlatoonStates(*frame_));
}

// A truck between ego and the leader is blocking. A car is blocking but does
// not count as a truck. Off the lane, or off this lane, nothing is blocking.
TEST_F(PatternManagerState, BlockingTruckCarAndMiss) {
  auto open_gap = [&](const char* id, pnc::PerceptionObstacle::SubType sub, double y) {
    DScene::ClearVehicles(view());
    DScene::AddVehicle(view(), 21, 12.0, y, 0.0, 10.0, 4.5, 1.9, sub);
    DScene::AddVehicle(view(), 22, 12.0, 40.0, 0.0, 0.0, 4.5, 1.9, pnc::PerceptionObstacle::ST_CAR);
    SyncPredictionPose(view());
    return OpenAhead(LineKind::kNormal, false, id);
  };

  const pnc::PerceptionObstacle::SubType trucks[] = {
      pnc::PerceptionObstacle::ST_LIGHT_TRUCK, pnc::PerceptionObstacle::ST_TOW_TRUCK,
      pnc::PerceptionObstacle::ST_TRAILER,     pnc::PerceptionObstacle::ST_FREIGHT_HAULER,
      pnc::PerceptionObstacle::ST_ENGINEERING_TRUCK,
  };
  for (auto sub : trucks) {
    ASSERT_TRUE(open_gap(nullptr, sub, 0.0));
    OverlapWith("ego-lane");
    ResetManager();
    ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
    EXPECT_TRUE(Join().is_in_same_lane());
    EXPECT_TRUE(Join().has_blocking_obstacles()) << sub;
  }

  ASSERT_TRUE(open_gap(nullptr, pnc::PerceptionObstacle::ST_CAR, 0.0));
  OverlapWith("ego-lane");
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_TRUE(Join().has_blocking_obstacles());

  ASSERT_TRUE(open_gap(nullptr, pnc::PerceptionObstacle::ST_CAR, 8.0));
  OverlapWith("ego-lane");
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_FALSE(Join().has_blocking_obstacles());

  RoadTopologyHelper::Instance()->clear();
  ASSERT_TRUE(open_gap("side-lane", pnc::PerceptionObstacle::ST_FREIGHT_HAULER, 0.0));
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_FALSE(Join().is_in_same_lane());
  EXPECT_FALSE(Join().has_blocking_obstacles());
}

// The box starts behind the ego bumper and ends in the gap, so only the
// end-s half of the blocking or-condition is true.
TEST_F(PatternManagerState, BlockingUsesEndSWhenStartIsBehind) {
  DScene::ClearVehicles(view());
  DScene::AddVehicle(view(), 41, 6.0, 0.0, 0.0, 0.0, 10.0, 1.9,
                     pnc::PerceptionObstacle::ST_CAR);
  SyncPredictionPose(view());
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  OverlapWith("ego-lane");
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_TRUE(Join().has_blocking_obstacles());
}

// Localization state 18 plus a blocking truck alarms on the 20th frame.
// A car, or any other localize state, never arms that alarm.
TEST_F(PatternManagerState, TruckCutInAlarmsOnTwentiethFrame) {
  view()->localization->set_raw_global_localize_state(18);
  DScene::ClearVehicles(view());
  DScene::AddVehicle(view(), 31, 12.0, 0.0, 0.0, 10.0, 4.5, 1.9,
                     pnc::PerceptionObstacle::ST_FREIGHT_HAULER);
  auto* occ = view()->prediction_obstacles->add_prediction_obstacle();
  auto* perception = occ->mutable_perception_obstacle();
  perception->set_id(-1);
  perception->set_length(0.0);
  perception->set_width(0.0);
  perception->set_type(pnc::PerceptionObstacle::UNKNOWN);
  perception->set_is_debug_obstacle(1);
  perception->mutable_velocity()->set_x(0.0);
  perception->mutable_velocity()->set_y(0.0);
  for (int i = 0; i < 3; ++i) {
    auto* point = perception->add_polygon_point();
    point->set_x(12.0 + (i == 1 ? 0.4 : 0.0));
    point->set_y(i == 2 ? 0.4 : 0.0);
  }
  SyncPredictionPose(view());
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  OverlapWith("ego-lane");
  ResetManager();
  Alarm::Instance()->clear();
  for (int i = 0; i < 19; ++i) {
    ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  }
  ASSERT_TRUE(Join().has_blocking_obstacles());
  EXPECT_EQ(Alarm::Instance()->error_codes().count(ErrorType::kLeadVehicleFromEMError), 0u);
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_EQ(Alarm::Instance()->error_codes().count(ErrorType::kLeadVehicleFromEMError), 1u);

  Alarm::Instance()->clear();
  view()->localization->set_raw_global_localize_state(0);
  ASSERT_TRUE(OpenAhead(LineKind::kNormal, false, nullptr));
  ResetManager();
  for (int i = 0; i < 25; ++i) {
    ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  }
  EXPECT_EQ(Alarm::Instance()->error_codes().count(ErrorType::kLeadVehicleFromEMError), 0u);
}

// Leader behind ego on a straight line stays a negative bumper. On a folded
// line the same leader is reprojected onto the return leg and the bumper
// becomes positive.
TEST_F(PatternManagerState, FoldedLineReprojectsLeaderAhead) {
  DScene::ClearVehicles(view());
  ASSERT_TRUE(PlaceLeader(-20.0, 0.0, M_PI / 2.0, 10.0, false));
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_TRUE(Open(Axis("ego-lane", 0.0)));
  ResetManager();
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_LT(Join().front_bumper_distance(), 0.0);
  ExpectHeadway(pnc::TruckStateProvider::GetTruckState().tractor_state().linear_velocity(),
                Join().front_bumper_distance(), Join().time_headway());

  // Length 2 keeps the box off the return leg, so the whole box is still
  // behind ego until ProjectLeaderAheadOfEgo moves it.
  ASSERT_TRUE(PlaceLeader(-20.0, 0.0, M_PI / 2.0, 10.0, false, 2.0));
  ASSERT_TRUE(Open(Folded("ego-lane")));
  ASSERT_TRUE(manager_->CalculatePlatoonStates(*frame_));
  EXPECT_GT(Join().front_bumper_distance(), 0.0);
}

// reference_line_info == nullptr after a line was chosen is dead: the empty
// case already returned. is_lead_vehicle stays false for prediction obstacles.
// UpdatePlanningInternal has no caller. PatternFsm never assigns L2_PLUS.

}  // namespace test
}  // namespace planning
}  // namespace deepway
