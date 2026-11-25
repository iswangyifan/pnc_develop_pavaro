#include "interface/ros/planning_node.h"

#include <cmath>
#include <memory>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/time/time.h"
#include "gtest/gtest.h"
#include "pnc_map/reference_line.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/a_map_geometry.h"
#include "support/planning_test_env.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

#define BIND_PRIVATE(Tag, Method, PtrType) \
  PLANNING_TEST_BIND_PRIVATE(Tag, PlanningNode, Method, PtrType)

using LocalizationMsg = localization_msgs::msg::LocalizeOutput;
using ChassisMsg = chassis_msgs::msg::ChassisInfo;
using BodyMsg = chassis_msgs::msg::VehicleBodyInfo;
using PredictionMsg = perception_em_msgs::msg::PredictionObstacles;
using LeadMsg = perception_em_msgs::msg::PredictionLeadVehicles;
using TrailerMsg = perception_em_msgs::msg::TrailerDetection;
using EmLanesMsg = perception_em_msgs::msg::EmLanes;
using RoutingMsg = routing_msgs::msg::RoutingInfo;
using PoseMsg = geometry_msgs::msg::PoseStamped;
using ObjectsMsg = perception_nn_msgs::msg::Objects;
using TollMsg = perception_nn_msgs::msg::TollAccess;
using PlatoonMsg = platoon_control_msgs::msg::PlatoonState;
using ControlMsg = control_msgs::msg::Control;
using SafetyMsg = safety_msgs::msg::SafetyOutput;
using GuardianMsg = safety_guardian_msgs::msg::SafetyGuardian;

using VoidFn = void (PlanningNode::*)();
using LocalViewMem = LocalView PlanningNode::*;
template <typename Msg>
using MsgFn = void (PlanningNode::*)(const std::shared_ptr<Msg>&);
using OverlapFn = void (PlanningNode::*)(const ReferenceLine&,
                                        planning_msgs::msg::ReferenceLine*);
using TopicFn = std::string (PlanningNode::*)(const std::string&) const;

BIND_PRIVATE(InitLocalViewTag, InitLocalView, VoidFn);
BIND_PRIVATE(LocalViewTag, local_view_, LocalViewMem);
BIND_PRIVATE(PredictionCbTag, prediction_callback, MsgFn<PredictionMsg>);
BIND_PRIVATE(LocalizationCbTag, localization_callback, MsgFn<LocalizationMsg>);
BIND_PRIVATE(V2vLocalizationCbTag, v2v_localization_callback, MsgFn<LocalizationMsg>);
BIND_PRIVATE(ChassisCbTag, chassis_info_callback, MsgFn<ChassisMsg>);
BIND_PRIVATE(BodyCbTag, vehicle_body_callback, MsgFn<BodyMsg>);
BIND_PRIVATE(EmLanesCbTag, emlanes_callback, MsgFn<EmLanesMsg>);
BIND_PRIVATE(TrailerCbTag, trailer_detection_callback, MsgFn<TrailerMsg>);
BIND_PRIVATE(RoutingCbTag, routing_callback, MsgFn<RoutingMsg>);
BIND_PRIVATE(PanelCbTag, panel_cmd_callback, MsgFn<PoseMsg>);
BIND_PRIVATE(TrafficCbTag, traffic_lights_callback, MsgFn<ObjectsMsg>);
BIND_PRIVATE(TollCbTag, toll_access_callback, MsgFn<TollMsg>);
BIND_PRIVATE(LeadCbTag, lead_vehilces_callback, MsgFn<LeadMsg>);
BIND_PRIVATE(LeadSingularCbTag, lead_vehilce_callback, MsgFn<LeadMsg>);
BIND_PRIVATE(PlatoonCbTag, platoon_state_callback, MsgFn<PlatoonMsg>);
BIND_PRIVATE(ControlCbTag, control_callback, MsgFn<ControlMsg>);
BIND_PRIVATE(MasterControlCbTag, master_control_callback, MsgFn<ControlMsg>);
BIND_PRIVATE(SafetyCbTag, safety_control_callback, MsgFn<SafetyMsg>);
BIND_PRIVATE(GuardianCbTag, safety_guardian_callback, MsgFn<GuardianMsg>);
BIND_PRIVATE(DestinationTag, GetDestinationFromConfigs, VoidFn);
BIND_PRIVATE(OverlapTag, CalculateOverlapPoints, OverlapFn);
BIND_PRIVATE(SubTopicTag, SubTopic, TopicFn);
BIND_PRIVATE(PubTopicTag, PubTopic, TopicFn);
BIND_PRIVATE(ResetPathTag, ResetFilePath, VoidFn);
BIND_PRIVATE(DeclareTag, DeclareParameter, VoidFn);

#undef BIND_PRIVATE

class PlanningNodeFillTest : public ::testing::Test {
 protected:
  void SetUp() override {
    PlanningTestEnv::SetSimTime(1000.0);
    node_ = std::make_unique<PlanningNode>();
    (node_.get()->*PrivateGet(InitLocalViewTag{}))();
  }

  LocalView& View() { return node_.get()->*PrivateGet(LocalViewTag{}); }

  template <typename Tag, typename Msg>
  void Call(Tag tag, const std::shared_ptr<Msg>& msg) {
    (node_.get()->*PrivateGet(tag))(msg);
  }

  static void Stamp(double seconds, common_msgs::msg::Header* header) {
    header->set_timestamp_sec(seconds);
    header->set_module_name("test");
  }

  std::unique_ptr<PlanningNode> node_;
};

TEST_F(PlanningNodeFillTest, ChassisLocalizationPrediction_FillLocalView) {
  auto chassis = std::make_shared<ChassisMsg>();
  Stamp(1000.0, chassis->mutable_common_header());
  chassis->set_speed(12.5);
  chassis->set_deceleration_actual(0.2);
  chassis->set_pedal_output(0.3);
  chassis->set_steer_angle_actual(0.1);
  chassis->set_epb_status(1);
  Call(ChassisCbTag{}, chassis);
  EXPECT_NEAR(View().chassis_info->vehicle_speed_info().speed(), 12.5, 1e-6);
  EXPECT_NEAR(View().chassis_info->brake_info().deceleration_actual(), 0.2, 1e-6);
  EXPECT_NEAR(View().chassis_info->throttle_info().pedal_output(), 0.3, 1e-6);
  EXPECT_NEAR(View().chassis_info->steer_info().steer_angle_actual(), 0.1, 1e-6);
  EXPECT_NEAR(View().chassis_info->brake_info().header().timestamp_sec(), 1000.0,
              1e-6);

  auto localization = std::make_shared<LocalizationMsg>();
  Stamp(1000.0, localization->mutable_common_header());
  localization->mutable_local_localize_result()->mutable_position()->set_x(30.0);
  localization->mutable_local_localize_result()->mutable_position()->set_y(4.0);
  localization->set_local_localize_state(
      localization_msgs::msg::LocalizeOutput::TRACKING_L);
  Call(LocalizationCbTag{}, localization);
  EXPECT_NEAR(View().localization->position().x(), 30.0, 1e-6);
  EXPECT_NEAR(View().localization->position().y(), 4.0, 1e-6);
  EXPECT_NEAR(View().localization->header().timestamp_sec(), 1000.0, 1e-6);
  EXPECT_EQ(View().localization->local_state(), pnc::LocalLocalizeState::TRACKING_L);

  auto prediction = std::make_shared<PredictionMsg>();
  Stamp(1000.0, prediction->mutable_common_header());
  prediction->mutable_local_localize_state()->set_x(30.0);
  prediction->mutable_local_localize_state()->set_y(4.0);
  prediction->set_error_code(5001);
  auto* obstacle = prediction->add_prediction_obstacle();
  obstacle->mutable_perception_obstacle()->set_id(42);
  obstacle->set_is_static(true);
  Call(PredictionCbTag{}, prediction);
  ASSERT_EQ(View().prediction_obstacles->prediction_obstacle_size(), 1);
  EXPECT_EQ(View().prediction_obstacles->prediction_obstacle(0)
                .perception_obstacle()
                .id(),
            42);
  EXPECT_EQ(View().prediction_obstacles->error_code(),
            pnc::ErrorCode::PREDICTION_HINT_VEHICLE_FOLLOW);
  EXPECT_NEAR(View().prediction_obstacles->header().timestamp_sec(), 1000.0, 1e-6);
}

TEST_F(PlanningNodeFillTest, HeaderStamp_FreshIsKeptAndStaleIsNotRewritten) {
  // Callbacks copy the header. They do not compare it with a timeout.
  // CheckInput is what treats a stale localization stamp as a timeout.
  const double now = pnc::Time::NowInSeconds();
  const double stale = now - (FLAGS_localize_msg_delay_threshold + 5.0);

  auto fresh = std::make_shared<LocalizationMsg>();
  Stamp(now, fresh->mutable_common_header());
  fresh->mutable_local_localize_result()->mutable_position()->set_x(1.0);
  Call(LocalizationCbTag{}, fresh);
  EXPECT_NEAR(View().localization->header().timestamp_sec(), now, 1e-6);

  auto old = std::make_shared<LocalizationMsg>();
  Stamp(stale, old->mutable_common_header());
  Call(LocalizationCbTag{}, old);
  EXPECT_NEAR(View().localization->header().timestamp_sec(), stale, 1e-6);
  EXPECT_GT(std::fabs(now - View().localization->header().timestamp_sec()),
            FLAGS_localize_msg_delay_threshold);

  auto old_chassis = std::make_shared<ChassisMsg>();
  Stamp(stale, old_chassis->mutable_common_header());
  old_chassis->set_speed(1.0);
  Call(ChassisCbTag{}, old_chassis);
  EXPECT_NEAR(View().chassis_info->vehicle_speed_info().header().timestamp_sec(),
              stale, 1e-6);

  auto fresh_chassis = std::make_shared<ChassisMsg>();
  Stamp(now, fresh_chassis->mutable_common_header());
  fresh_chassis->set_speed(2.0);
  Call(ChassisCbTag{}, fresh_chassis);
  EXPECT_NEAR(View().chassis_info->vehicle_speed_info().header().timestamp_sec(),
              now, 1e-6);

  auto old_prediction = std::make_shared<PredictionMsg>();
  Stamp(stale, old_prediction->mutable_common_header());
  Call(PredictionCbTag{}, old_prediction);
  EXPECT_NEAR(View().prediction_obstacles->header().timestamp_sec(), stale, 1e-6);
}

TEST_F(PlanningNodeFillTest, Routing_ReplacesStampAndFillsIds) {
  auto routing = std::make_shared<RoutingMsg>();
  Stamp(1.0, routing->mutable_common_header());
  routing->set_e_mercator_x(100.0);
  routing->set_e_mercator_y(20.0);
  routing->set_mercator_x(8.0);
  routing->set_mercator_y(9.0);
  routing->set_direction(1);
  routing->add_link_ids(11);
  routing->add_lane_ids(22);
  Call(RoutingCbTag{}, routing);
  EXPECT_TRUE(View().routing->valid());
  EXPECT_NEAR(View().routing->destination().x(), 100.0, 1e-6);
  EXPECT_NEAR(View().routing->change_point().x(), 8.0, 1e-6);
  ASSERT_EQ(View().routing->link_ids_size(), 1);
  EXPECT_EQ(View().routing->link_ids(0), "11");
  EXPECT_EQ(View().routing->lane_ids(0), "22");
  // The callback overwrites the message stamp with the current sim time.
  EXPECT_NEAR(View().routing->header().timestamp_sec(), pnc::Time::NowInSeconds(),
              1e-3);

  auto bare = std::make_shared<RoutingMsg>();
  Stamp(1.0, bare->mutable_common_header());
  Call(RoutingCbTag{}, bare);
  EXPECT_EQ(View().routing->link_ids_size(), 0);
}

TEST_F(PlanningNodeFillTest, PanelSafetyAndOtherCallbacks_FillOrClear) {
  auto destination = std::make_shared<PoseMsg>();
  destination->mutable_header()->set_frame_id("destination");
  destination->mutable_pose()->mutable_position()->set_x(5.0);
  destination->mutable_pose()->mutable_position()->set_y(6.0);
  Call(PanelCbTag{}, destination);
  EXPECT_TRUE(View().routing->valid());
  EXPECT_NEAR(View().routing->destination().x(), 5.0, 1e-6);

  auto lane_change = std::make_shared<PoseMsg>();
  lane_change->mutable_header()->set_frame_id("lane_change");
  lane_change->mutable_pose()->mutable_position()->set_x(1.0);
  Call(PanelCbTag{}, lane_change);
  EXPECT_TRUE(View().lane_change_by_paddle->lane_change_trigger);
  EXPECT_EQ(View().lane_change_by_paddle->lane_change_command_from_panel, 1);

  auto ignored = std::make_shared<PoseMsg>();
  ignored->mutable_header()->set_frame_id("other");
  Call(PanelCbTag{}, ignored);
  EXPECT_EQ(View().lane_change_by_paddle->lane_change_command_from_panel, 1);

  auto guardian = std::make_shared<GuardianMsg>();
  guardian->mutable_control()->set_emergency_brake_required(true);
  guardian->mutable_control()->set_emergency_steering_required(false);
  Call(GuardianCbTag{}, guardian);
  EXPECT_TRUE(View().safety_guardian_request.emergency_brake_required);
  EXPECT_FALSE(View().safety_guardian_request.emergency_steering_required);

  auto steer = std::make_shared<GuardianMsg>();
  steer->mutable_control()->set_emergency_steering_required(true);
  Call(GuardianCbTag{}, steer);
  EXPECT_TRUE(View().safety_guardian_request.emergency_steering_required);
  EXPECT_FALSE(View().safety_guardian_request.emergency_brake_required);

  Call(GuardianCbTag{}, std::shared_ptr<GuardianMsg>());
  EXPECT_FALSE(View().safety_guardian_request.emergency_steering_required);
  EXPECT_FALSE(View().safety_guardian_request.emergency_brake_required);

  auto body = std::make_shared<BodyMsg>();
  Stamp(1000.0, body->mutable_common_header());
  body->set_manual_emergency_brake(true);
  body->set_hnp_work_status(BodyMsg::HNP_CONTROL);
  Call(BodyCbTag{}, body);
  EXPECT_TRUE(View().chassis_info->vehicle_body_info().manual_emergency_brake());
  EXPECT_EQ(View().HNP_status->status(), pnc::HNPStatus::HNP_CONTROL);

  auto lanes = std::make_shared<EmLanesMsg>();
  Stamp(1000.0, lanes->mutable_common_header());
  Call(EmLanesCbTag{}, lanes);
  EXPECT_NEAR(View().em_lanes->header().timestamp_sec(), 1000.0, 1e-6);

  auto trailer = std::make_shared<TrailerMsg>();
  Stamp(1000.0, trailer->mutable_common_header());
  Call(TrailerCbTag{}, trailer);
  EXPECT_TRUE(View().trailer_detection->has_header());

  auto v2v = std::make_shared<LocalizationMsg>();
  Stamp(999.0, v2v->mutable_common_header());
  v2v->mutable_local_localize_result()->mutable_position()->set_x(7.0);
  Call(V2vLocalizationCbTag{}, v2v);
  EXPECT_NEAR(View().v2v_localization->position().x(), 7.0, 1e-6);

  auto lead = std::make_shared<LeadMsg>();
  Call(LeadCbTag{}, lead);
  Call(LeadSingularCbTag{}, lead);
  EXPECT_NE(View().lead_vehicles, nullptr);

  auto platoon = std::make_shared<PlatoonMsg>();
  Call(PlatoonCbTag{}, platoon);
  EXPECT_NE(View().platoon_state, nullptr);

  auto control = std::make_shared<ControlMsg>();
  Stamp(1000.0, control->mutable_common_header());
  control->set_speed(3.0);
  control->set_vehicle_mass(18000.0);
  Call(ControlCbTag{}, control);
  EXPECT_NEAR(View().control_command->speed(), 3.0, 1e-6);
  EXPECT_NEAR(View().control_command->vehicle_mass(), 18000.0, 1e-3);

  Call(MasterControlCbTag{}, control);
  EXPECT_NEAR(View().master_control_time, pnc::Time::NowInSeconds(), 1e-3);

  auto safety = std::make_shared<SafetyMsg>();
  Call(SafetyCbTag{}, safety);
  EXPECT_NE(View().safety_output, nullptr);

  auto lights = std::make_shared<ObjectsMsg>();
  Call(TrafficCbTag{}, lights);
  EXPECT_NE(View().traffic_lights, nullptr);

  auto toll = std::make_shared<TollMsg>();
  Call(TollCbTag{}, toll);
  EXPECT_NE(View().toll_access, nullptr);

  // SubTopic renames only when the node itself is the slave board.
  EXPECT_EQ((node_.get()->*PrivateGet(SubTopicTag{}))("/pnc/planning"),
            "/pnc/planning");
  EXPECT_EQ((node_.get()->*PrivateGet(PubTopicTag{}))("/pnc/planning"),
            "/pnc/planning");
  (node_.get()->*PrivateGet(DeclareTag{}))();

  FLAGS_enable_destination_configs = true;
  FLAGS_destination_x = 12.0;
  FLAGS_destination_y = 3.0;
  (node_.get()->*PrivateGet(DestinationTag{}))();
  EXPECT_TRUE(View().routing->valid());
  EXPECT_NEAR(View().routing->destination().x(), 12.0, 1e-6);
  FLAGS_enable_destination_configs = false;
  View().routing->set_valid(false);
  (node_.get()->*PrivateGet(DestinationTag{}))();
  EXPECT_FALSE(View().routing->valid());

  ReferenceLine line;
  line.set_id("7");
  line.set_path_points(MapGeometry::Straight(11, 2.0));
  planning_msgs::msg::ReferenceLine published;
  (node_.get()->*PrivateGet(OverlapTag{}))(line, &published);
  EXPECT_EQ(published.overlape_points_size(), 0);
  (node_.get()->*PrivateGet(OverlapTag{}))(line, nullptr);

  RoadTopologyHelper::Instance()->clear();
  RoadTopologyHelper::Instance()->insert("7", line.length(), 2.0, 8.0, "8",
                                         line.length(), 2.0, 8.0);
  (node_.get()->*PrivateGet(OverlapTag{}))(line, &published);
  EXPECT_GT(published.overlape_points_size(), 0);

  (node_.get()->*PrivateGet(ResetPathTag{}))();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
