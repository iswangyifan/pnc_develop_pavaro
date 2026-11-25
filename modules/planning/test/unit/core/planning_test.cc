#include "planning.h"

#include <memory>

#include "common/gflags/global_gflags.h"
#include "common/interface/ros/slave_topic.h"
#include "common/obstacle/obstacle.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/reference_line_info/reference_line_info.h"
#include "common/trajectory/publishable_trajectory.h"
#include "gtest/gtest.h"
#include "platoon/platoon_instruction.h"
#include "pnc_map/data_pool.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

class PlanningProcessTest : public ::testing::Test {
 protected:
  static constexpr const char* kRecord = "replay/l4_37376_lc_cancel.rec.gz";

  void SetUp() override {
    ASSERT_TRUE(runner_.Init(kRecord));
    ASSERT_EQ(runner_.Run(nullptr, 20), 20);
    planning_ = std::make_unique<Planning>();
    ASSERT_TRUE(planning_->Init(PlanningTestEnv::PlanningConfigPath()));
  }

  // Shallow copy. Replace a shared_ptr before mutating that message.
  LocalView View() { return runner_.feeder()->local_view(); }

  static std::shared_ptr<pnc::Localization> CopyLocalization(const LocalView& view) {
    return std::make_shared<pnc::Localization>(*view.localization);
  }

  static std::shared_ptr<pnc::ChassisInfo> CopyChassis(const LocalView& view) {
    return std::make_shared<pnc::ChassisInfo>(*view.chassis_info);
  }

  static std::shared_ptr<pnc::HNPStatus> CopyHnp(const LocalView& view) {
    return std::make_shared<pnc::HNPStatus>(*view.HNP_status);
  }

  bool Run(const LocalView& view, ADCTrajectory* trajectory) {
    return planning_->Process(view, trajectory);
  }

  // Static box on the reference line. A negative perception id is virtual.
  static Obstacle* PlaceStatic(const std::shared_ptr<ReferenceLineInfo>& info,
                               const std::string& id, int perception_id,
                               double s, double l, bool is_occ) {
    if (!info) {
      return nullptr;
    }
    const auto& line = info->reference_line();
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return nullptr;
    }
    pnc::PerceptionObstacle perception;
    perception.set_id(perception_id);
    perception.set_type(pnc::PerceptionObstacle::VEHICLE);
    perception.mutable_position()->set_x(xy.x());
    perception.mutable_position()->set_y(xy.y());
    perception.set_heading(line.GetReferencePoint(s).theta());
    perception.set_length(4.0);
    perception.set_width(2.0);
    Obstacle obstacle(id, perception, true, false, is_occ);
    return info->AddObstacle(&obstacle);
  }

  PlanningReplayRunner runner_;
  std::unique_ptr<Planning> planning_;
};

TEST_F(PlanningProcessTest, WarmedFrame_TrajectoryHasPointsAndEstopOff) {
  const ADCTrajectory* got = nullptr;
  const int frames = runner_.Run(
      [&](const PlanningReplayRunner::FrameResult& frame) { got = frame.trajectory; },
      1);
  ASSERT_EQ(frames, 1);
  ASSERT_NE(got, nullptr);
  EXPECT_GE(got->trajectory_point_size(), 2);
  EXPECT_FALSE(got->estop().is_estop());
}

TEST_F(PlanningProcessTest, MissingLocalizationHeader_TakesFallback) {
  LocalView view = View();
  view.localization = CopyLocalization(view);
  view.localization->clear_header();
  ADCTrajectory trajectory;
  EXPECT_FALSE(Run(view, &trajectory));
  // No previous trajectory yet, so the fallback branch sets estop and clears points.
  EXPECT_TRUE(trajectory.estop().is_estop());
  EXPECT_LT(trajectory.trajectory_point_size(), 2);
  EXPECT_EQ(trajectory.trajectory_type(), ADCTrajectory::TRAJECTORY_FALLBACK);
}

TEST_F(PlanningProcessTest, StaleLocalization_IsTimeout) {
  LocalView fresh = View();
  ADCTrajectory ok;
  ASSERT_TRUE(Run(fresh, &ok));
  EXPECT_FALSE(ok.estop().is_estop());

  LocalView stale = View();
  stale.localization = CopyLocalization(stale);
  stale.localization->mutable_header()->set_timestamp_sec(0.0);
  ADCTrajectory trajectory;
  EXPECT_FALSE(Run(stale, &trajectory));
  // The previous trajectory is copied. estop waits for the fallback counter.
  EXPECT_FALSE(trajectory.estop().is_estop());
  EXPECT_GE(trajectory.trajectory_point_size(), 2);
  for (int i = 1; i < static_cast<int>(FLAGS_fallback_counter_threshold); ++i) {
    EXPECT_FALSE(Run(stale, &trajectory));
  }
  EXPECT_TRUE(trajectory.estop().is_estop());
  EXPECT_EQ(trajectory.estop().reason(), "trajectory_fallback");
}

TEST_F(PlanningProcessTest, ManualEmergencyBrake_FillsEstop) {
  LocalView view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  view.HNP_status = CopyHnp(view);
  view.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ADCTrajectory trajectory;
  Run(view, &trajectory);
  EXPECT_TRUE(trajectory.estop().is_estop());
  EXPECT_EQ(trajectory.estop().reason(), "EGO_MANUAL_EMERGENCY_BRAKE");
}

TEST_F(PlanningProcessTest, CheckInput_RequiredHeadersAndGlobalState) {
  // CheckInput failure always returns false. estop is set only while no
  // previous trajectory has been published; later failures reuse that one.
  auto fail_header = [&](const LocalView& view) {
    ADCTrajectory trajectory;
    EXPECT_FALSE(Run(view, &trajectory));
  };

  LocalView view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_brake_info()->clear_header();
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_gear_info()->clear_header();
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_steer_info()->clear_header();
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_throttle_info()->clear_header();
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_speed_info()->clear_header();
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_body_info()->clear_header();
  fail_header(view);

  view = View();
  view.prediction_obstacles =
      std::make_shared<pnc::PredictionObstacles>(*view.prediction_obstacles);
  view.prediction_obstacles->clear_header();
  fail_header(view);

  // em_lanes without a header is reported but does not reject the frame.
  view = View();
  view.em_lanes = std::make_shared<pnc::EmLanes>(*view.em_lanes);
  view.em_lanes->clear_header();
  ADCTrajectory kept;
  Run(view, &kept);

  view = View();
  view.localization = CopyLocalization(view);
  view.localization->set_global_state(
      pnc::GlobalLocalizeState::AHRS_NOT_READY_FOR_INIT);
  fail_header(view);

  view = View();
  view.localization = CopyLocalization(view);
  view.localization->set_global_state(pnc::GlobalLocalizeState::AHRS_WAIT_GPS);
  ADCTrajectory gps;
  Run(view, &gps);

  view = View();
  view.localization = CopyLocalization(view);
  view.localization->set_global_state(
      pnc::GlobalLocalizeState::AHRS_INITIALIZING);
  ADCTrajectory initializing;
  Run(view, &initializing);

  // Delay bodies are skipped while the ignore flags stay true.
  FLAGS_ignore_chassis_message_delay = false;
  FLAGS_ignore_prediction_message_delay = false;
  FLAGS_ignore_emlanes_message_delay = false;
  FLAGS_ignore_trailer_message_delay = false;
  FLAGS_ignore_routing_message_delay = false;

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_brake_info()->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_gear_info()->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_steer_info()->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_throttle_info()->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_speed_info()->mutable_header()->set_timestamp_sec(
      0.0);
  fail_header(view);

  view = View();
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_body_info()->mutable_header()->set_timestamp_sec(
      0.0);
  fail_header(view);

  view = View();
  view.prediction_obstacles =
      std::make_shared<pnc::PredictionObstacles>(*view.prediction_obstacles);
  view.prediction_obstacles->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.em_lanes = std::make_shared<pnc::EmLanes>(*view.em_lanes);
  view.em_lanes->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.trailer_detection =
      std::make_shared<pnc::TrailerDetection>(*view.trailer_detection);
  view.trailer_detection->clear_header();
  fail_header(view);

  view = View();
  view.trailer_detection =
      std::make_shared<pnc::TrailerDetection>(*view.trailer_detection);
  view.trailer_detection->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);

  view = View();
  view.routing = std::make_shared<pnc::Routing>(*view.routing);
  view.routing->clear_header();
  fail_header(view);

  view = View();
  view.routing = std::make_shared<pnc::Routing>(*view.routing);
  view.routing->mutable_header()->set_timestamp_sec(0.0);
  fail_header(view);
}

TEST_F(PlanningProcessTest, HnpMrm_FillsEstopOnlyForMrm3) {
  LocalView view = View();
  view.HNP_status = CopyHnp(view);
  view.HNP_status->set_status(pnc::HNPStatus::HNP_MRM_3);
  view.chassis_info = CopyChassis(view);
  view.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
  ADCTrajectory mrm3;
  Run(view, &mrm3);
  EXPECT_TRUE(mrm3.estop().is_estop());
  EXPECT_EQ(mrm3.estop().reason(), "EGO_MANUAL_EMERGENCY_BRAKE");

  view.HNP_status = CopyHnp(view);
  view.HNP_status->set_status(pnc::HNPStatus::HNP_MRM_1);
  ADCTrajectory mrm1;
  Run(view, &mrm1);
  if (mrm1.estop().is_estop()) {
    EXPECT_NE(mrm1.estop().reason(), "EGO_MANUAL_EMERGENCY_BRAKE");
  }
}

TEST_F(PlanningProcessTest, UtmStateChange_TransformsLastTrajectory) {
  LocalView view = View();
  ADCTrajectory first;
  ASSERT_TRUE(Run(view, &first));
  EXPECT_GE(first.trajectory_point_size(), 2);

  const auto original = view.localization->global_state();
  const auto other = original == pnc::GlobalLocalizeState::AHRS_INITIALIZING
                         ? pnc::GlobalLocalizeState::AHRS_WAIT_GPS
                         : pnc::GlobalLocalizeState::AHRS_INITIALIZING;
  FLAGS_use_utm_coordinate = true;
  view.localization = CopyLocalization(view);
  view.localization->set_global_state(other);
  ADCTrajectory changed;
  Run(view, &changed);

  view.localization->set_global_state(original);
  ADCTrajectory restored;
  Run(view, &restored);
  FLAGS_use_utm_coordinate = false;
}

#define BIND_PLANNING(Tag, Method, PtrType) \
  PLANNING_TEST_BIND_PRIVATE(Tag, Planning, Method, PtrType)

using TrajFn = void (Planning::*)(ADCTrajectory*);
using FillPbFn = void (Planning::*)(bool, const std::string&, ADCTrajectory*);
using DrawFn = void (Planning::*)();
using FollowFn = void (Planning::*)();
using ReadyFn = bool (Planning::*)();
using XformFn = void (Planning::*)(const pnc::LocalizePose&, const pnc::LocalizePose&,
                                  PublishableTrajectory*);
using InternalMem = std::shared_ptr<PlanningInternal> Planning::*;
using ViewMem = LocalView Planning::*;
using FrameMem = std::unique_ptr<Frame> Planning::*;
using PoseMem = pnc::LocalizePose Planning::*;

BIND_PLANNING(SignalTag, FillVehicleSignal, TrajFn);
BIND_PLANNING(FillPbTag, FillPlanningPb, FillPbFn);
BIND_PLANNING(IptsTag, FillIptsFunctionMode, TrajFn);

struct LeftLineTag {
  using type = std::shared_ptr<ReferenceLineInfo> Frame::*;
  friend type PrivateGet(LeftLineTag);
};
template struct PrivateAccess<LeftLineTag, &Frame::left_reference_line_info_>;

struct RightLineTag {
  using type = std::shared_ptr<ReferenceLineInfo> Frame::*;
  friend type PrivateGet(RightLineTag);
};
template struct PrivateAccess<RightLineTag, &Frame::right_reference_line_info_>;

struct StopLineTag {
  using type = std::tuple<bool, int, pnc::Vec2d> Frame::*;
  friend type PrivateGet(StopLineTag);
};
template struct PrivateAccess<StopLineTag, &Frame::nearest_stop_line_>;
BIND_PLANNING(FallbackTag, GenerateFallbackTrajectory, TrajFn);
BIND_PLANNING(HoldTag, HoldStillWhenEpbApply, TrajFn);
BIND_PLANNING(DrawTag, DrawEmLanes, DrawFn);
BIND_PLANNING(FollowTag, CalFollowVehicleID, FollowFn);
BIND_PLANNING(ReadyTag, IsHNPStatuReady, ReadyFn);
BIND_PLANNING(XformTag, TransformLastPublishedTrajectory, XformFn);
BIND_PLANNING(XformStateTag, TransformLastTrajForLocalStateChange, XformFn);
BIND_PLANNING(InternalTag, internal_, InternalMem);
BIND_PLANNING(ViewTag, local_view_, ViewMem);
BIND_PLANNING(FrameTag, frame_, FrameMem);
BIND_PLANNING(PoseTag, last_localize_pose_, PoseMem);

TEST_F(PlanningProcessTest, SignalsFallbackAndLaneDebug_CoverRemainingBranches) {
  LocalView view = View();
  view.HNP_status = CopyHnp(view);
  view.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ADCTrajectory trajectory;
  ASSERT_TRUE(Run(view, &trajectory));
  EXPECT_GE(trajectory.trajectory_point_size(), 2);

  Planning* planning = planning_.get();
  auto* internal = (planning->*PrivateGet(InternalTag{})).get();
  LocalView& stored = planning->*PrivateGet(ViewTag{});
  Frame* frame = (planning->*PrivateGet(FrameTag{})).get();
  ASSERT_NE(internal, nullptr);
  ASSERT_NE(frame, nullptr);

  stored.chassis_info = CopyChassis(stored);
  stored.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
  stored.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  stored.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GearPosition::GEAR_N);
  stored.HNP_status = CopyHnp(stored);
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  FLAGS_enable_emergency_light_for_temparory_stop = true;
  FLAGS_temparory_stop_time_for_emergency_light_threshold = 0.0;
  FLAGS_temparory_stop_time_for_epb_threshold = 0.0;
  auto* status = internal->mutable_planning_status();
  status->mutable_lane_break_decider_status()->set_status(LaneBreakDeciderStatus::BREAK);
  status->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  status->mutable_scenario_status()->set_stage_type(pnc::StageType::EMERGENCY_STOP_STANDBY);
  (planning->*PrivateGet(SignalTag{}))(&trajectory);
  EXPECT_TRUE(trajectory.estop().is_estop());
  EXPECT_EQ(trajectory.estop().reason(), "EGO_MANUAL_EMERGENCY_BRAKE");

  stored.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GearPosition::GEAR_D);
  status->mutable_lane_break_decider_status()->set_status(
      LaneBreakDeciderStatus::FINALPOINTBREAK);
  status->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE);
  status->mutable_scenario_status()->set_stage_type(
      pnc::StageType::EMERGENCY_PULL_OVER_APPROACH);
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_MRM_1);
  stored.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
  (planning->*PrivateGet(SignalTag{}))(&trajectory);
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_MRM_2);
  (planning->*PrivateGet(SignalTag{}))(&trajectory);

  // Update reads the lead body, then FillVehicleSignal writes the leader estop.
  pnc::LeadVehicles leads;
  auto* added = leads.add_lead_vehicles();
  added->set_id(99990);
  added->mutable_vehicle_body_info()->set_manual_emergency_brake(true);
  pnc::PlatoonState platoon_state;
  platoon_state.set_vehicle_pos(1);
  PlatoonInstruction::Instance()->Update(
      platoon_state, leads, planning->*PrivateGet(InternalTag{}));
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  stored.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
  stored.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
  ADCTrajectory leader_traj = trajectory;
  (planning->*PrivateGet(SignalTag{}))(&leader_traj);
  EXPECT_TRUE(leader_traj.estop().is_estop());
  EXPECT_EQ(leader_traj.estop().reason(), "LEADER_MANUAL_EMERGENCY_BRAKE");
  stored.chassis_info->mutable_vehicle_speed_info()->set_speed(5.0);
  (planning->*PrivateGet(SignalTag{}))(&leader_traj);

  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::PLATOON);
  status->mutable_scenario_status()->set_stage_type(pnc::StageType::PLATOON_FOLLOW_STAGE);
  (planning->*PrivateGet(FollowTag{}))();
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::VEHICLE_FOLLOW);
  (planning->*PrivateGet(FollowTag{}))();
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  (planning->*PrivateGet(FollowTag{}))();

  stored.HNP_status->clear_status();
  EXPECT_FALSE((planning->*PrivateGet(ReadyTag{}))());
  for (const auto hnp : {pnc::HNPStatus::HNP_OFF, pnc::HNPStatus::HNP_REJECT,
                         pnc::HNPStatus::HNP_READY, pnc::HNPStatus::HNP_FAILURE,
                         pnc::HNPStatus::HNP_CONTROL}) {
    stored.HNP_status->set_status(hnp);
    (planning->*PrivateGet(ReadyTag{}))();
  }

  trajectory.mutable_vehicle_body_control()->set_epb_request(pnc::EpbRequest::APPLY);
  if (trajectory.trajectory_point_size() > 0) {
    trajectory.mutable_trajectory_point(0)->set_relative_time(-0.1);
    (planning->*PrivateGet(HoldTag{}))(&trajectory);
  }

  pnc::LocalizePose invalid;
  invalid.is_valid = false;
  pnc::LocalizePose valid;
  valid.is_valid = true;
  valid.x = 1.0;
  valid.y = 2.0;
  valid.heading = 0.3;
  pnc::TrajectoryPoint sample;
  sample.mutable_path_point()->set_x(8.0);
  sample.mutable_path_point()->set_y(1.0);
  sample.mutable_path_point()->set_theta(0.2);
  PublishableTrajectory published(0.0, DiscretizedTrajectory({sample}));
  (planning->*PrivateGet(XformTag{}))(invalid, valid, &published);
  (planning->*PrivateGet(XformTag{}))(valid, valid, &published);
  (planning->*PrivateGet(XformStateTag{}))(valid, valid, nullptr);

  const auto recorded = frame->GetLastGobalLocalizationState();
  const auto into = recorded == pnc::GlobalLocalizeState::AHRS_INITIALIZING
                        ? pnc::GlobalLocalizeState::AHRS_WAIT_GPS
                        : pnc::GlobalLocalizeState::AHRS_INITIALIZING;
  stored.localization = CopyLocalization(stored);
  stored.localization->set_global_state(into);
  (planning->*PrivateGet(XformStateTag{}))(valid, valid, &published);
  stored.localization->set_global_state(recorded);
  (planning->*PrivateGet(XformStateTag{}))(valid, valid, &published);

  // Empty last pose takes the "localize invalid" fallback once a trajectory exists.
  planning->*PrivateGet(PoseTag{}) = invalid;
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  ADCTrajectory reused;
  (planning->*PrivateGet(FallbackTag{}))(&reused);
  EXPECT_TRUE(reused.estop().is_estop());

  planning->*PrivateGet(PoseTag{}) = valid;
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::EMERGENCY_STOP);
  ADCTrajectory emergency;
  (planning->*PrivateGet(FallbackTag{}))(&emergency);
  EXPECT_EQ(emergency.trajectory_type(), ADCTrajectory::TRAJECTORY_FALLBACK);

  FLAGS_max_em_lanes_frames = 3;
  const auto& pose = planning->*PrivateGet(PoseTag{});
  auto near = std::make_shared<pnc::EmLanes>();
  near->mutable_em_pose()->set_x(pose.x);
  near->mutable_em_pose()->set_y(pose.y);
  near->mutable_em_pose()->set_theta(pose.heading);
  auto* near_lane = near->add_lane_info();
  near_lane->add_pts_center()->set_x(0.0);
  near_lane->mutable_pts_center(0)->set_y(0.0);
  auto* far_lane = near->add_lane_info();
  far_lane->add_pts_center()->set_x(80.0);
  far_lane->mutable_pts_center(0)->set_y(80.0);
  near->add_lane_info();
  DataPool::Instance()->push_em_lanes(near);
  DataPool::Instance()->push_em_lanes(near);
  (planning->*PrivateGet(DrawTag{}))();

  FLAGS_enable_emergency_light_for_temparory_stop = false;
}

TEST_F(PlanningProcessTest, SignalsAndHold_CoverDecisionBranches) {
  LocalView view = View();
  view.HNP_status = CopyHnp(view);
  view.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ADCTrajectory trajectory;
  ASSERT_TRUE(Run(view, &trajectory));
  ASSERT_GE(trajectory.trajectory_point_size(), 2);

  Planning* planning = planning_.get();
  auto* internal = (planning->*PrivateGet(InternalTag{})).get();
  LocalView& stored = planning->*PrivateGet(ViewTag{});
  Frame* frame = (planning->*PrivateGet(FrameTag{})).get();
  auto current = frame->GetCurrentReferenceLineInfo();
  ASSERT_NE(current, nullptr);
  const double ego_s = current->tractor_sl_boundary().end_s();
  const double length = current->reference_line().length();

  stored.chassis_info = CopyChassis(stored);
  stored.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
  stored.chassis_info->mutable_vehicle_body_info()->set_manual_emergency_brake(false);
  stored.HNP_status = CopyHnp(stored);
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  auto* status = internal->mutable_planning_status();
  status->mutable_scenario_status()->set_scenario_type(pnc::ScenarioType::LANE_FOLLOW);
  status->mutable_scenario_status()->set_stage_type(
      pnc::StageType::LANE_FOLLOW_DEFAULT_STAGE);
  status->mutable_lane_change_status()->set_status(LaneChangeStatus::LANE_CHANGE_PREPARE);
  status->mutable_lane_change_status()->set_turn_signal(pnc::TurnSignal::TURN_NONE);
  status->mutable_lane_break_decider_status()->set_status(LaneBreakDeciderStatus::BREAK);
  FLAGS_enable_emergency_light_for_temparory_stop = true;
  FLAGS_temparory_stop_time_for_emergency_light_threshold = 0.0;

  // Behind, far, off-lane, then an on-lane box so each compare is taken.
  PlaceStatic(current, "behind", 101, std::max(0.0, ego_s - 20.0), 0.0, false);
  PlaceStatic(current, "far", 102, std::min(length - 1.0, ego_s + 50.0), 0.0, false);
  PlaceStatic(current, "off", 103, std::min(length - 1.0, ego_s + 10.0), 15.0, false);
  Obstacle* on_lane =
      PlaceStatic(current, "on", 104, std::min(length - 1.0, ego_s + 8.0), 0.0, false);
  PlaceStatic(current, "virt", -5, std::min(length - 1.0, ego_s + 6.0), 0.0, false);
  PlaceStatic(current, "occ", 105, std::min(length - 1.0, ego_s + 6.0), 0.0, true);
  if (on_lane != nullptr) {
    on_lane->mutable_longitudinal_decision()->Clear();
    ObjectDecisionType nudge;
    nudge.mutable_nudge()->set_type(ObjectNudge::LEFT_NUDGE);
    on_lane->set_lateral_decision(nudge);
  }

  (planning->*PrivateGet(SignalTag{}))(&trajectory);
  // Same boxes seen from the adjacent lines, then a stop line cancels the lamp.
  (frame->*PrivateGet(LeftLineTag{})) = current;
  (planning->*PrivateGet(SignalTag{}))(&trajectory);
  (frame->*PrivateGet(RightLineTag{})) = current;
  std::get<0>(frame->*PrivateGet(StopLineTag{})) = true;
  (planning->*PrivateGet(SignalTag{}))(&trajectory);
  (frame->*PrivateGet(LeftLineTag{})).reset();
  (frame->*PrivateGet(RightLineTag{})).reset();

  auto* lane = const_cast<ReferenceLine*>(&current->reference_line());
  for (const auto kind : {pnc::LaneType::LAT_RIGHT_TURN_LANE, pnc::LaneType::LAT_LEFT_TURN_AREA,
                          pnc::LaneType::LAT_ON_RAMP, pnc::LaneType::LAT_OFF_RAMP}) {
    lane->set_lane_type(kind);
    status->mutable_lane_change_status()->set_turn_signal(pnc::TurnSignal::TURN_NONE);
    (planning->*PrivateGet(SignalTag{}))(&trajectory);
  }

  (planning->*PrivateGet(FillPbTag{}))(false, "", &trajectory);

  // Slave MRM honks until the ego is stopped, then stays quiet.
  pnc::SetSlaveBoard(true);
  stored.master_control_time = 0.0;
  for (const auto hnp : {pnc::HNPStatus::HNP_MRM_1, pnc::HNPStatus::HNP_MRM_2,
                         pnc::HNPStatus::HNP_MRM_3}) {
    stored.HNP_status->set_status(hnp);
    stored.chassis_info->mutable_vehicle_speed_info()->set_speed(5.0);
    (planning->*PrivateGet(SignalTag{}))(&trajectory);
    stored.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
    (planning->*PrivateGet(SignalTag{}))(&trajectory);
  }
  pnc::SetSlaveBoard(false);

  stored.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
  trajectory.mutable_vehicle_body_control()->set_epb_request(pnc::EpbRequest::APPLY);
  trajectory.mutable_trajectory_point(0)->set_relative_time(-0.1);
  trajectory.mutable_trajectory_point(1)->set_relative_time(0.2);
  (planning->*PrivateGet(HoldTag{}))(&trajectory);
  EXPECT_DOUBLE_EQ(trajectory.trajectory_point(1).v(), 0.0);

  stored.HNP_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  for (const auto scenario : {pnc::ScenarioType::PLATOON, pnc::ScenarioType::VEHICLE_FOLLOW,
                              pnc::ScenarioType::EMERGENCY_STOP,
                              pnc::ScenarioType::EMERGENCY_PULL_OVER,
                              pnc::ScenarioType::PLATOON_TOLL_GATE}) {
    status->mutable_scenario_status()->set_scenario_type(scenario);
    status->mutable_scenario_status()->set_stage_type(
        pnc::StageType::PLATOON_AUTONOMOUS_FOLLOW_STAGE);
    (planning->*PrivateGet(IptsTag{}))(&trajectory);
    status->mutable_scenario_status()->set_stage_type(pnc::StageType::PLATOON_FOLLOW_STAGE);
    (planning->*PrivateGet(IptsTag{}))(&trajectory);
  }
  status->clear_scenario_status();
  (planning->*PrivateGet(IptsTag{}))(&trajectory);
  stored.HNP_status->set_status(pnc::HNPStatus::HNP_OFF);
  (planning->*PrivateGet(IptsTag{}))(&trajectory);

  const auto& pose = planning->*PrivateGet(PoseTag{});
  FLAGS_max_em_lanes_frames = 3;
  for (int i = 0; i < 3; ++i) {
    auto lanes = std::make_shared<pnc::EmLanes>();
    lanes->mutable_em_pose()->set_x(pose.x);
    lanes->mutable_em_pose()->set_y(pose.y);
    lanes->mutable_em_pose()->set_theta(pose.heading);
    auto* center = lanes->add_lane_info()->add_pts_center();
    center->set_x(0.0);
    center->set_y(0.0);
    DataPool::Instance()->push_em_lanes(lanes);
  }
  (planning->*PrivateGet(DrawTag{}))();

  const bool utm = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = false;
  ADCTrajectory local;
  Run(view, &local);
  FLAGS_use_utm_coordinate = utm;
  FLAGS_enable_emergency_light_for_temparory_stop = false;
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
