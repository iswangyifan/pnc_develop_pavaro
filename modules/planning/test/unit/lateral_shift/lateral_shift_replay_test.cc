#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "common/truck_config/truck_config_provider.h"
#include "gtest/gtest.h"
#include "platoon/lead_vehicle.h"
#include "support/d_scene.h"
#include "support/ls2_scene.h"
#include "support/planning_test_env.h"
#include "support/scn_stage.h"
#include "tasks/deciders/lateral_shift_decider/lateral_shift_decider.h"

namespace deepway {
namespace planning {
namespace test {

// Replay-backed lateral shift. Expectations come from the decider's gates,
// not from a previous run's numeric output.
class LateralShiftReplay : public ::testing::Test {
 public:
  void SetUp() override {
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(
        pnc::LATERAL_SHIFT_DECIDER, &config_));
  }

  static bool WarmTo(Ls2Scene* scene, const char* record, int nominal,
                     pnc::StageType stage, bool sync = true) {
    return scene->Open(record) && scene->Warm(nominal, stage, sync);
  }

  static void SetSpeed(Ls2Scene* scene, double speed) {
    DScene::SetEgoSpeed(scene->view(), speed);
  }

  // Scalar lane width is only a shift clamp. Widen it when the truck would
  // otherwise have no room, without moving the section used for gating.
  static void AllowRoom(Ls2Scene* scene) {
    auto* line = const_cast<ReferenceLine*>(&scene->current()->reference_line());
    const double half =
        pnc::TruckConfigProvider::GetConfig().tractor_config().width() * 0.5;
    if (std::min(line->lane_width() * 0.5, 2.5) - half < 0.35) {
      line->set_lane_width(5.0);
    }
  }

  static bool Run(LateralShiftDecider* decider, Ls2Scene* scene, int n) {
    for (int i = 0; i < n; ++i) {
      if (!decider->Process(scene->current(), scene->frame())) {
        return false;
      }
    }
    return true;
  }

  static const LateralShiftStatus& Status(Ls2Scene* scene) {
    return scene->internal()->planning_status().lateral_shift_status();
  }

  static const Obstacle* Find(Ls2Scene* scene, int id) {
    return scene->current()->path_decision()->Find(std::to_string(id));
  }

  static std::unique_ptr<LateralShiftDecider> Make(
      const pnc::TaskConfig& config, Ls2Scene* scene) {
    return std::make_unique<LateralShiftDecider>(config, scene->internal());
  }

  // One empty build at the requested speed, so the next injection uses the
  // same lane section the following Build() will score.
  static bool Arm(Ls2Scene* scene, double speed) {
    scene->ClearObstacles();
    SetSpeed(scene, speed);
    return scene->Build() && scene->current() && !scene->current()->is_change_lane();
  }

  static bool Rebuild(Ls2Scene* scene) {
    if (!scene->Build() || scene->current() == nullptr ||
        scene->current()->is_change_lane()) {
      return false;
    }
    AllowRoom(scene);
    return true;
  }

  static void UseLaneFollow(Ls2Scene* scene) {
    scene->internal()
        ->mutable_planning_status()
        ->mutable_lane_change_status()
        ->set_status(LaneChangeStatus::LANE_FOLLOW);
    scene->SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                       pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  }

  static void UsePlatoonFollow(Ls2Scene* scene) {
    scene->internal()
        ->mutable_planning_status()
        ->mutable_lane_change_status()
        ->set_status(LaneChangeStatus::LANE_FOLLOW);
    scene->SetScenario(pnc::ScenarioType::PLATOON,
                       pnc::StageType::PLATOON_FOLLOW_STAGE);
  }

  int WarnCount() const {
    return config_.lateral_shift_decider_config().warnning_count();
  }

  int HoldCount() const {
    return config_.lateral_shift_decider_config().hold_on_direction_count();
  }

  int DistanceHold() const {
    return config_.lateral_shift_decider_config().hold_on_distance_count();
  }

  double ShiftMax() const {
    return config_.lateral_shift_decider_config().lateral_shift_distance_max();
  }

  // The tractor is off this reference line, so a close vehicle cannot shift.
  bool ExpectChangeLaneNone(Ls2Scene* scene) {
    scene->ClearObstacles();
    SetSpeed(scene, 8.0);
    if (!scene->Build() || scene->current() == nullptr ||
        !scene->current()->is_change_lane()) {
      return false;
    }
    if (!scene->AddBeside(8241, scene->EgoS() + 8.0, true, 0.3, 0.0, 0.0, true) ||
        !scene->Build() || !scene->current()->is_change_lane()) {
      return false;
    }
    auto decider = Make(config_, scene);
    return Run(decider.get(), scene, 1) &&
           Status(scene).type() == LateralShiftStatus::NONE;
  }

  // Mirrors IsEmergencyShift's parallel / front-close predicate.
  static bool EmergencyGeometry(const ReferenceLineInfo& info,
                                const Obstacle& obstacle) {
    pnc::SLPoint ego;
    const auto& path = info.planning_start_point().path_point();
    info.reference_line().XYToSL(pnc::Vec2d(path.x(), path.y()), &ego);
    const auto& truck = pnc::TruckConfigProvider::GetConfig();
    double adc_start = ego.s() - truck.tractor_config().back_overhang_length();
    const double adc_end = ego.s() + truck.tractor_config().rear_axle_to_center() +
                           truck.tractor_config().front_edge_to_center();
    if (info.truck_state().trailer_state_valid()) {
      adc_start = ego.s() - truck.trailer_config().length() -
                  truck.tractor_config().back_overhang_length();
    }
    const double adc_v = info.planning_start_point().v();
    const double ahead = 10.0 + std::max(0.0, (adc_v - obstacle.speed()) * 1.0) +
                         std::max(0.0, obstacle.speed() * 0.5);
    const double back = info.truck_state().trailer_state_valid() ? 10.0 : 5.0;
    const auto& sl = obstacle.sl_boundary();
    const bool parallel_back = sl.end_s() > adc_start - 0.5 &&
                               sl.end_s() < adc_start + back + 0.5;
    const bool parallel = sl.end_s() > adc_start + back - 0.5 &&
                          sl.end_s() < adc_end + 0.5;
    const bool front = sl.start_s() > adc_end - 0.5 && sl.start_s() < adc_end + ahead;
    return !parallel_back && (parallel || front);
  }

  pnc::TaskConfig config_;
};

TEST_F(LateralShiftReplay, RecordedObstacleUsesVehicleFrame) {
  // PredictionConversion keeps positions in the prediction pose. CreateObstacles
  // propagates them onto the truck pose, where the ego sits at the origin.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 0, 5);
  ASSERT_TRUE(scene.Build(false));
  const auto& path = scene.current()->planning_start_point().path_point();
  EXPECT_LT(std::hypot(path.x(), path.y()), 3.0);
  int seen = 0;
  for (const auto* obstacle : scene.current()->path_decision()->obstacles().Items()) {
    const auto& position = obstacle->perception_obstacle().position();
    EXPECT_LT(std::fabs(position.x()), 400.0) << obstacle->id();
    EXPECT_LT(std::fabs(position.y()), 80.0) << obstacle->id();
    ++seen;
  }
  EXPECT_GT(seen, 0);
}

TEST_F(LateralShiftReplay, FollowFrame_ShiftDirectionAndRange) {
  // A vehicle on the left shifts right, and one on the right shifts left.
  // Outside the lateral buffer, inside the lane, or past the leader does not.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 0, 5);
  ASSERT_TRUE(Arm(&scene, 12.0));
  UsePlatoonFollow(&scene);

  scene.internal()
      ->mutable_planning_status()
      ->mutable_lane_change_status()
      ->set_status(LaneChangeStatus::LANE_CHANGE);
  auto blocked = Make(config_, &scene);
  ASSERT_TRUE(Run(blocked.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  UsePlatoonFollow(&scene);
  ASSERT_TRUE(scene.AddBeside(8101, scene.EgoS() + 8.0, true, 0.35, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
  EXPECT_LE(Status(&scene).distance_m(), ShiftMax());

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8102, scene.EgoS() + 8.0, false, 0.35, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
  EXPECT_LE(Status(&scene).distance_m(), ShiftMax());

  // Gap 3 m is beyond lane + lat_safe_buff + 0.2, so it is not a candidate.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8103, scene.EgoS() + 8.0, true, 3.0, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Sitting on the reference line, or fully inside the lane, is ignored.
  scene.ClearObstacles();
  Ls2Scene::Box inside;
  inside.id = 8104;
  inside.s = scene.EgoS() + 8.0;
  inside.l = 1.1;
  inside.is_static = true;
  inside.length = 4.0;
  inside.width = 1.6;
  ASSERT_TRUE(scene.AddBox(inside));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  inside.id = 8105;
  inside.l = 0.0;
  inside.width = 2.0;
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBox(inside));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftReplay, LaneKeep_LongitudinalWindow) {
  // Static attention is forward_detection_zone_min + 5 s of speed, and the
  // hard forward gate is 150 m. Behind the backward zone is ignored.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 8.0));
  UseLaneFollow(&scene);

  ASSERT_TRUE(scene.AddBeside(8106, scene.EgoS() + 8.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  // 10 + 5 * 8 = 50 m, so 70 m is outside attention but inside the 150 m gate.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8107, scene.EgoS() + 70.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8108, scene.EgoS() + 180.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8109, scene.EgoS() - 40.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftReplay, BothSidesUseEncounterTime) {
  // A time gap under 2 s cancels both sides. The sooner side wins when the
  // other vehicle is more than 5 m further ahead.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 10.0));
  UseLaneFollow(&scene);

  ASSERT_TRUE(scene.AddBeside(8111, scene.EgoS() + 18.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(scene.AddBeside(8112, scene.EgoS() + 22.0, false, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8113, scene.EgoS() + 12.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(scene.AddBeside(8114, scene.EgoS() + 45.0, false, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8115, scene.EgoS() + 45.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(scene.AddBeside(8116, scene.EgoS() + 12.0, false, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
}

TEST_F(LateralShiftReplay, LaneKeep_HysteresisHoldsThenSteps) {
  // Lane-keep is not an emergency stage, so the warning count stays at 5 and
  // a growing distance waits for half of hold_on_distance_count.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UseLaneFollow(&scene);
  // Right-side target shifts left. This lane is not the left-most, so the
  // left clamp does not flatten the two gaps onto the same distance.
  ASSERT_TRUE(scene.AddBeside(8121, scene.EgoS() + 24.0, false, 0.55, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount() - 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  const double engaged = Status(&scene).distance_m();
  EXPECT_GT(engaged, 0.05);

  scene.ClearObstacles();
  ASSERT_TRUE(Rebuild(&scene));
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_NEAR(Status(&scene).distance_m(), engaged, 1e-6);

  // Gradual cancel starts once the empty count passes max(5, threshold * 2/3).
  const int gradual_cancel = std::max(5, HoldCount() * 2 / 3);
  ASSERT_TRUE(Run(decider.get(), &scene, gradual_cancel));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_NEAR(Status(&scene).distance_m(), engaged - 0.05, 1e-4);
  ASSERT_TRUE(Run(decider.get(), &scene, HoldCount() - gradual_cancel - 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8122, scene.EgoS() + 24.0, false, 0.55, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  ASSERT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  const double first = Status(&scene).distance_m();
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8122, scene.EgoS() + 24.0, false, 0.15, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_NEAR(Status(&scene).distance_m(), first, 1e-6);
  const int gradual = std::max(5, DistanceHold() / 2);
  ASSERT_TRUE(Run(decider.get(), &scene, gradual));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_NEAR(Status(&scene).distance_m(), first + 0.05, 1e-4);

  // Direction flip is hardcoded to more than 5 frames, not the config count.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8123, scene.EgoS() + 24.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  ASSERT_TRUE(Run(decider.get(), &scene, 5));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
}

TEST_F(LateralShiftReplay, DISABLED_PresetStatusIsNotTheHysteresisMemory) {
  // Input: proto lateral_shift_status preset to LEFT at 0.4 m, empty road.
  // Expected: that preset is the previous decision, so one empty frame holds LEFT.
  // Actual: last_lane_shift_direction_ starts at NONE and is never loaded from
  // the proto, so the first frame clears the preset to NONE.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  scene.ClearObstacles();
  ASSERT_TRUE(scene.Build());
  auto* preset = scene.internal()
                     ->mutable_planning_status()
                     ->mutable_lateral_shift_status();
  preset->set_type(LateralShiftStatus::LEFT);
  preset->set_distance_m(0.4);
  preset->set_obstacle_id("8129");
  scene.SetScenario(pnc::ScenarioType::PLATOON, pnc::StageType::PLATOON_FOLLOW_STAGE);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_NEAR(Status(&scene).distance_m(), 0.4, 1e-6);
}

TEST_F(LateralShiftReplay, FollowFrame_EmergencyWarnsSooner) {
  // IsEmergencyShift is only true on a follow stage, and it cuts the warning
  // count to 3 and the growing-distance hold to 1.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 8.0));
  UsePlatoonFollow(&scene);
  bool placed = false;
  double used_offset = 8.0;
  for (double offset : {8.0, 10.0, 12.0, 14.0}) {
    scene.ClearObstacles();
    ASSERT_TRUE(scene.AddBeside(8131, scene.EgoS() + offset, true, 0.55, 0.0, 0.0, true));
    ASSERT_TRUE(Rebuild(&scene));
    const auto* obstacle = Find(&scene, 8131);
    ASSERT_NE(obstacle, nullptr);
    if (EmergencyGeometry(*scene.current(), *obstacle)) {
      placed = true;
      used_offset = offset;
      break;
    }
  }
  ASSERT_TRUE(placed);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, 2));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  const double engaged = Status(&scene).distance_m();

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8131, scene.EgoS() + used_offset, true, 0.15, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_NEAR(Status(&scene).distance_m(), engaged, 1e-6);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_GT(Status(&scene).distance_m(), engaged + 1e-3);

  // A new decider does not load the proto, so clear the RIGHT the follow
  // decider left behind before counting lane-keep warnings from zero.
  UseLaneFollow(&scene);
  scene.internal()->mutable_planning_status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::NONE);
  scene.internal()->mutable_planning_status()->mutable_lateral_shift_status()->set_distance_m(
      0.0);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount() - 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
}

TEST_F(LateralShiftReplay, SpeedRatioGrowsTheBuffer) {
  // lat_safe_buff scales by 0.8 at <= 5 m/s, 1.0 at >= 10 m/s, and linearly
  // in between. A fixed outside gap therefore shifts further as speed rises.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  auto shift_at = [&](double speed) {
    EXPECT_TRUE(Arm(&scene, speed));
    UseLaneFollow(&scene);
    EXPECT_TRUE(scene.AddBeside(8141, scene.EgoS() + 8.0, false, 0.3, 0.0, 0.0, true));
    EXPECT_TRUE(Rebuild(&scene));
    auto decider = Make(config_, &scene);
    EXPECT_TRUE(Run(decider.get(), &scene, WarnCount()));
    return Status(&scene).distance_m();
  };
  const double low = shift_at(3.0);
  const double mid = shift_at(7.5);
  const double high = shift_at(12.0);
  EXPECT_GT(low, 0.0);
  EXPECT_GT(mid, low);
  EXPECT_GE(high, mid);
  EXPECT_GT(high, low);
}

TEST_F(LateralShiftReplay, InvalidMarkAndRightTurnCapTheShift) {
  // Invalid markings and a right-turn lane both force a 0.4 m buffer and
  // then cap the shift at 0.3 m.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UseLaneFollow(&scene);
  ASSERT_TRUE(scene.AddBeside(8151, scene.EgoS() + 8.0, true, 0.1, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  auto* line = const_cast<ReferenceLine*>(&scene.current()->reference_line());
  line->set_left_lane_marking_quality(pnc::LaneMarkingQuality::MARKING_INVALID);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
  EXPECT_LE(Status(&scene).distance_m(), 0.3 + 1e-6);

  ASSERT_TRUE(scene.Build());
  ASSERT_FALSE(scene.current()->is_change_lane());
  AllowRoom(&scene);
  line = const_cast<ReferenceLine*>(&scene.current()->reference_line());
  line->set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  line->AddLaneType(scene.EgoS() - 5.0, scene.EgoS() + 30.0,
                    pnc::LaneType::LAT_RIGHT_TURN_LANE);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
  EXPECT_LE(Status(&scene).distance_m(), 0.3 + 1e-6);
}

TEST_F(LateralShiftReplay, LaneKeep_MovingOppositeAndPedestrian) {
  // Same-direction attention is (ego - obj) * 5 s. Opposite attention is
  // (ego + obj) * 8 s. A jaywalker is never a target.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UseLaneFollow(&scene);

  ASSERT_TRUE(scene.AddBeside(8161, scene.EgoS() + 20.0, true, 0.3, 2.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  // Attention is 10 + (12 - 6) * 5 = 40 m, and 80 m is still inside 150 m.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8162, scene.EgoS() + 80.0, true, 0.3, 6.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Faster by more than 2 m/s and just outside the buffer is ignored.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8163, scene.EgoS() + 40.0, true, 0.9, 16.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  ASSERT_TRUE(Arm(&scene, 5.0));
  UseLaneFollow(&scene);
  ASSERT_TRUE(scene.AddBeside(8164, scene.EgoS() + 18.0, true, 0.3, 3.0, M_PI, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  // Opposite window is 10 + (5 + 3) * 8 = 74 m. 100 m is still under 150 m.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8165, scene.EgoS() + 100.0, true, 0.3, 3.0, M_PI, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  double left_width = 1.8;
  double right_width = 1.8;
  scene.current()->reference_line().GetLaneWidth(scene.EgoS() + 8.0, &left_width,
                                                 &right_width);
  Ls2Scene::Box ped;
  ped.id = 8166;
  ped.s = scene.EgoS() + 8.0;
  ped.l = left_width + 0.3 + 0.3;
  ped.cross_speed = 0.6;
  ped.along_speed = 0.0;
  ped.is_static = false;
  ped.length = 0.8;
  ped.width = 0.6;
  ped.type = pnc::PerceptionObstacle::PEDESTRIAN;
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBox(ped));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  ped.id = 8167;
  ped.cross_speed = 0.0;
  ped.along_speed = 1.0;
  ped.s = scene.EgoS() + 12.0;
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBox(ped));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
}

TEST_F(LateralShiftReplay, FollowFrame_OccLeaderAndBlocker) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UsePlatoonFollow(&scene);
  const double ego_s = scene.EgoS();

  // Polygon-only obstacles are skipped before the lateral gate.
  double left_width = 1.8;
  double right_width = 1.8;
  scene.current()->reference_line().GetLaneWidth(ego_s + 8.0, &left_width, &right_width);
  ASSERT_TRUE(scene.AddOcc(ego_s + 8.0, left_width + 1.2, 4.0, 1.0));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8171, scene.EgoS() + 8.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  // IsSkipInFollowModel drops a same-direction box whose front is past the leader.
  auto leader = LeadVehicle::Instance()->obstacle_ptr();
  ASSERT_TRUE(leader != nullptr);
  ASSERT_GT(leader->perception_obstacle().position().x(), 5.0);
  const double leader_rear = leader->perception_obstacle().position().x() -
                             leader->perception_obstacle().length() * 0.5 - 0.5;
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8172, scene.EgoS() + 40.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  const auto* beyond = Find(&scene, 8172);
  ASSERT_NE(beyond, nullptr);
  EXPECT_GT(beyond->perception_obstacle().position().x() +
                beyond->perception_obstacle().length() * 0.5,
            leader_rear);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8173, scene.EgoS() + 8.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  const auto* between = Find(&scene, 8173);
  ASSERT_NE(between, nullptr);
  EXPECT_LT(between->perception_obstacle().position().x() +
                between->perception_obstacle().length() * 0.5,
            leader_rear);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);

  // A static box between the bumper and the shift target makes that side unsafe.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8174, scene.EgoS() + 28.0, true, 0.3, 0.0, 0.0, true));
  Ls2Scene::Box blocker;
  blocker.id = 8175;
  blocker.s = scene.EgoS() + 14.0;
  blocker.l = -0.8;
  blocker.is_static = true;
  blocker.length = 4.0;
  blocker.width = 1.6;
  ASSERT_TRUE(scene.AddBox(blocker));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftReplay, LaneKeep_CandidateCountDelaysDistanceStep) {
  // CalHoldOnDistanceCount doubles above 3 same-side ids and triples above 5.
  // That multiplier is visible only when the stage is not an emergency shift.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UseLaneFollow(&scene);
  auto engage = [&](int count, double gap) {
    scene.ClearObstacles();
    for (int i = 0; i < count; ++i) {
      EXPECT_TRUE(scene.AddBeside(8180 + i, scene.EgoS() + 24.0 + 4.0 * i, false, gap,
                                  0.0, 0.0, true));
    }
    EXPECT_TRUE(Rebuild(&scene));
  };
  engage(1, 0.55);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  ASSERT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  const double single = Status(&scene).distance_m();
  engage(1, 0.15);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_NEAR(Status(&scene).distance_m(), single, 1e-4);
  const int gradual = std::max(5, DistanceHold() / 2);
  ASSERT_TRUE(Run(decider.get(), &scene, gradual));
  EXPECT_NEAR(Status(&scene).distance_m(), single + 0.05, 1e-4);

  engage(4, 0.55);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  ASSERT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  const double four = Status(&scene).distance_m();
  engage(4, 0.15);
  ASSERT_TRUE(Run(decider.get(), &scene, 6));
  EXPECT_NEAR(Status(&scene).distance_m(), four, 1e-4);

  engage(6, 0.55);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  ASSERT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  const double six = Status(&scene).distance_m();
  engage(6, 0.15);
  ASSERT_TRUE(Run(decider.get(), &scene, 6));
  EXPECT_NEAR(Status(&scene).distance_m(), six, 1e-4);
}

TEST_F(LateralShiftReplay, LaneKeep_FiltersAndKeepCount) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  UseLaneFollow(&scene);

  // A tiny vehicle just behind the rear axle is the fake-vehicle gate.
  Ls2Scene::Box tiny;
  tiny.id = 8191;
  tiny.s = scene.EgoS() - 0.4;
  tiny.l = 0.0;
  tiny.length = 0.15;
  tiny.width = 0.15;
  tiny.is_static = true;
  ASSERT_TRUE(scene.AddBox(tiny));
  ASSERT_TRUE(Rebuild(&scene));
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Overlapping the ego and 20 kph faster is ignored until it is the target.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8192, scene.EgoS() + 2.0, true, 0.3, 20.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Far behind and slower is IsBackVehicleInvade.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8193, scene.EgoS() - 35.0, true, 0.3, 2.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Catching up from just behind still exercises the predicted-boundary branch.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8194, scene.EgoS() - 6.0, true, 0.3, 16.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // Oncoming and already behind is not in the opposite attention window.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8195, scene.EgoS() - 4.0, false, 0.3, 4.0, M_PI, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  // keep_shift_count is 300. After that a lingering target behind the bumper
  // is dropped and the hold timer then clears the shift.
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8196, scene.EgoS() + 12.0, true, 0.3, 2.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  ASSERT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  // Keep-count increments only while the target's end is behind the rear
  // bumper and still inside keep_shift_distance. Further back is an invade.
  const auto& truck = pnc::TruckConfigProvider::GetConfig();
  double rear = scene.EgoS() - truck.tractor_config().back_overhang_length();
  if (scene.current()->truck_state().trailer_state_valid()) {
    rear -= truck.trailer_config().length();
  }
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8196, rear - 5.0, true, 0.3, 2.0, 0.0, false));
  ASSERT_TRUE(Rebuild(&scene));
  const int keep = config_.lateral_shift_decider_config().keep_shift_count();
  ASSERT_TRUE(Run(decider.get(), &scene, keep + 2));
  ASSERT_TRUE(Run(decider.get(), &scene, HoldCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftReplay, InitResetAndVehicleFollowStillDecide) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  ASSERT_TRUE(Arm(&scene, 12.0));
  ASSERT_TRUE(scene.AddBeside(8201, scene.EgoS() + 16.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  pnc::TaskConfig disabled = config_;
  disabled.mutable_lateral_shift_decider_config()->set_enabled(false);
  auto decider = Make(config_, &scene);
  decider->Init(disabled);
  scene.SetScenario(pnc::ScenarioType::VEHICLE_FOLLOW,
                    pnc::StageType::VEHICLE_FOLLOW_STAGE);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
  decider->Init(config_);
  decider->Reset();
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
}

TEST_F(LateralShiftReplay, SingleLaneHitsBothEdgeConstraints) {
  // Dropping every neighbor makes the ego both the left-most and right-most
  // lane, so both lane clamps run. The 8 m gap is inside the 2 s tie.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 0,
                     pnc::StageType::PLATOON_FOLLOW_STAGE))
      << scene.trace();
  scene.ClearObstacles();
  SetSpeed(&scene, 12.0);
  ScnStage::KeepNearestLane(scene.view());
  ASSERT_TRUE(scene.Build());
  ASSERT_EQ(scene.frame()->GetLeftReferenceLineInfo(), nullptr);
  ASSERT_EQ(scene.frame()->GetRightReferenceLineInfo(), nullptr);
  ASSERT_TRUE(scene.AddBeside(8211, scene.EgoS() + 16.0, true, 0.2, 0.0, 0.0, true));
  ASSERT_TRUE(scene.AddBeside(8212, scene.EgoS() + 24.0, false, 0.2, 0.0, 0.0, true));
  ASSERT_TRUE(scene.Build());
  AllowRoom(&scene);
  UsePlatoonFollow(&scene);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
}

TEST_F(LateralShiftReplay, EstopApproach_ChangeLaneDoesNotShift) {
  // At the approach frame every real line has the tractor off it.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_38335_mrm_estop.rec.gz", 22,
                     pnc::StageType::EMERGENCY_STOP_APPROACH))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 22, 5);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_STOP,
                    pnc::StageType::EMERGENCY_STOP_APPROACH);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, EstopRecenter_ChangeLaneDoesNotShift) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_38335_mrm_estop.rec.gz", 21,
                     pnc::StageType::EMERGENCY_STOP_RECENTER))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 21, 5);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_STOP,
                    pnc::StageType::EMERGENCY_STOP_RECENTER);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, PulloverLaneChange_StatusAndLineBlockShift) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 20,
                     pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 20, 5);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                    pnc::StageType::EMERGENCY_PULL_OVER_LANE_CHANGE);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, PulloverSlowDown_ChangeLaneDoesNotShift) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 21,
                     pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 21, 5);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                    pnc::StageType::EMERGENCY_PULL_OVER_SLOW_DOWN);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, PulloverApproach_DisabledAndChangeLane) {
  // Production approach config disables the task. A change-lane line also
  // returns NONE while the task is enabled.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 22,
                     pnc::StageType::EMERGENCY_PULL_OVER_APPROACH))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 22, 5);
  scene.ClearObstacles();
  SetSpeed(&scene, 6.0);
  ASSERT_TRUE(scene.Build());
  pnc::TaskConfig disabled = config_;
  disabled.mutable_lateral_shift_decider_config()->set_enabled(false);
  auto off = Make(disabled, &scene);
  ASSERT_TRUE(Run(off.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                    pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, PulloverStandby_ChangeLaneDoesNotShift) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_39150_mrm_pullover.rec.gz", 54,
                     pnc::StageType::EMERGENCY_PULL_OVER_STANDBY))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 54, 5);
  scene.SetScenario(pnc::ScenarioType::EMERGENCY_PULL_OVER,
                    pnc::StageType::EMERGENCY_PULL_OVER_STANDBY);
  ASSERT_TRUE(ExpectChangeLaneNone(&scene));
}

TEST_F(LateralShiftReplay, TollCreep_ScenarioSkipsOtherwiseShifts) {
  // PLATOON_TOLL_GATE returns before any obstacle is scored. Lane-keep on
  // the same creep frame still shifts away from a vehicle beside the lane.
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_43440_toll_gate.rec.gz", 1,
                     pnc::StageType::TOLL_GATE_CREEP_STAGE))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 1, 5);
  ASSERT_TRUE(Arm(&scene, 8.0));
  // The first speed build can widen the section. Place on the line that
  // build produces, then build once more so the box stays outside it.
  // Section half-width here is 2.5 m. A 2 m box at gap 0.3 still has its
  // inner corner inside that boundary, so the gap has to clear the corner.
  ASSERT_TRUE(scene.AddBeside(8231, scene.EgoS() + 8.0, false, 1.2, 0.0, 0.0, true));
  ASSERT_TRUE(scene.Build());
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8231, scene.EgoS() + 8.0, false, 1.2, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  scene.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                    pnc::StageType::TOLL_GATE_CREEP_STAGE);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  UseLaneFollow(&scene);
  scene.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                    pnc::StageType::TOLL_GATE_CREEP_STAGE);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
  EXPECT_LE(Status(&scene).distance_m(), ShiftMax());

  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8232, scene.EgoS() + 8.0, true, 0.3, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  scene.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                    pnc::StageType::TOLL_GATE_CREEP_STAGE);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::RIGHT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
}

TEST_F(LateralShiftReplay, TollStop_ScenarioSkipsOtherwiseShifts) {
  Ls2Scene scene;
  ASSERT_TRUE(WarmTo(&scene, "replay/l4_43440_toll_gate.rec.gz", 2,
                     pnc::StageType::TOLL_GATE_STOP_STAGE))
      << scene.trace();
  EXPECT_NEAR(scene.entry_frame(), 2, 5);
  ASSERT_TRUE(Arm(&scene, 8.0));
  ASSERT_TRUE(scene.AddBeside(8233, scene.EgoS() + 8.0, false, 1.2, 0.0, 0.0, true));
  ASSERT_TRUE(scene.Build());
  scene.ClearObstacles();
  ASSERT_TRUE(scene.AddBeside(8233, scene.EgoS() + 8.0, false, 1.2, 0.0, 0.0, true));
  ASSERT_TRUE(Rebuild(&scene));
  scene.SetScenario(pnc::ScenarioType::PLATOON_TOLL_GATE,
                    pnc::StageType::TOLL_GATE_STOP_STAGE);
  auto decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, 1));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::NONE);

  scene.SetScenario(pnc::ScenarioType::LANE_FOLLOW,
                    pnc::StageType::TOLL_GATE_STOP_STAGE);
  decider = Make(config_, &scene);
  ASSERT_TRUE(Run(decider.get(), &scene, WarnCount()));
  EXPECT_EQ(Status(&scene).type(), LateralShiftStatus::LEFT);
  EXPECT_GT(Status(&scene).distance_m(), 0.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
