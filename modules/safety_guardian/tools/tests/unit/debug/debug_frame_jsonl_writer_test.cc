/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/debug/debug_frame_jsonl_writer.h"

#include <sstream>
#include <string>

#include "common/debug/collision_event_debug.h"
#include "common/risk/risk_common.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(DebugFrameJsonlWriterTest, EnumToStringCoversAllValues) {
  for (int i = 0; i <= 23; ++i) {
    EXPECT_FALSE(RiskTypeToString(static_cast<RiskType>(i)).empty());
  }
  for (int i = 0; i <= 4; ++i) {
    EXPECT_FALSE(RiskSeverityToString(static_cast<RiskSeverity>(i)).empty());
    EXPECT_FALSE(RiskDirectionToString(static_cast<RiskDirection>(i)).empty());
  }
  for (int i = 0; i <= 3; ++i) {
    EXPECT_FALSE(
        CollisionEventSourceToString(static_cast<CollisionEventSource>(i))
            .empty());
    EXPECT_FALSE(
        LateralNotActionToString(static_cast<LateralNotAction>(i)).empty());
  }
  for (int i = 0; i <= 1; ++i) {
    EXPECT_FALSE(LonNotActionToString(static_cast<LonNotAction>(i)).empty());
  }
  EXPECT_EQ(RiskTypeToString(static_cast<RiskType>(99)), "UNKNOWN");
  EXPECT_EQ(RiskSeverityToString(static_cast<RiskSeverity>(99)), "NONE");
}

TEST(DebugFrameJsonlWriterTest, DefaultFrameSerializes) {
  SafetyGuardianDebugFrame frame;
  const std::string json = DebugFrameToJson(frame);
  EXPECT_NE(json.find("\"frame_index\""), std::string::npos);
  EXPECT_EQ(json.front(), '{');
  EXPECT_EQ(json.back(), '}');
}

TEST(DebugFrameJsonlWriterTest, EscapesStringsAndNonFiniteNumbers) {
  SafetyGuardianDebugFrame frame;
  frame.reason = "quote\" slash\\ tab\t newline\n carriage\r";
  frame.primary_risk_evidence_id = "id\"x";
  frame.ego.global_state_name = "state\bback\fform";
  frame.ego.yaw_rate_sanitize_raw_radps =
      std::numeric_limits<double>::quiet_NaN();
  frame.ego.yaw_rate_sanitize_ema_radps =
      std::numeric_limits<double>::infinity();
  frame.risk_severity = RiskSeverity::CRITICAL;
  frame.risk_source = RiskType::FRONT_VEHICLE;

  const std::string json = DebugFrameToJson(frame);
  EXPECT_NE(json.find("quote\\\" slash\\\\ tab\\t newline\\n carriage\\r"),
            std::string::npos);
  EXPECT_NE(json.find("state\\bback\\fform"), std::string::npos);
  EXPECT_NE(json.find("null"), std::string::npos);
  EXPECT_NE(json.find("\"CRITICAL\""), std::string::npos);
  EXPECT_NE(json.find("\"FRONT_VEHICLE\""), std::string::npos);
}

TEST(DebugFrameJsonlWriterTest, WritesOneJsonLine) {
  SafetyGuardianDebugFrame frame;
  frame.frame_index = 7;
  std::ostringstream output;
  WriteDebugFrameJsonl(frame, &output);
  const std::string text = output.str();
  ASSERT_FALSE(text.empty());
  EXPECT_EQ(text.back(), '\n');
  EXPECT_EQ(text.find('\n'), text.size() - 1);
  EXPECT_NE(text.find("\"frame_index\":7"), std::string::npos);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace {

TEST(DebugFrameJsonlWriterTest, FullyPopulatedFrame) {
  SafetyGuardianDebugFrame frame;
  frame.ego.valid = true;
  frame.scene_context.valid = true;
  frame.planning_trajectory.resize(2);
  frame.control_adjusted_planning_trajectory.resize(2);
  frame.lane_lines.resize(2);
  for (auto& lane : frame.lane_lines) {
    lane.points = {{0.0, 0.0}, {1.0, 1.0}};
    lane.boundary_types = {"SOLID", "DASHED"};
    lane.lane_topology.resize(2);
  }
  frame.prediction_obstacles.resize(2);
  for (auto& obstacle : frame.prediction_obstacles) {
    obstacle.has_raw_kinematics = true;
    obstacle.is_static = true;
    obstacle.is_in_ego_lane = true;
    obstacle.is_oncoming_vehicle = true;
    obstacle.used_by_freespace = true;
    obstacle.used_by_lateral_escape = true;
    obstacle.is_virtual = true;
    obstacle.has_measurement_timestamp = true;
    obstacle.polygon = {{0.0, 0.0}, {1.0, 1.0}};
    obstacle.polygon_points = {{0.0, 0.0}, {1.0, 1.0}};
    obstacle.history_ego_frame = {{0.0, 0.0}, {1.0, 1.0}};
    obstacle.prediction_trajectories.resize(2);
    obstacle.prediction_trajectories[0].points.resize(2);
    obstacle.collision_prediction_trajectories.resize(2);
    obstacle.collision_prediction_trajectories[0].points.resize(2);
  }
  frame.occ_polygons.resize(2);
  frame.processed_occ_polygons.resize(2);
  for (auto& occ : frame.occ_polygons) {
    occ.points = {{0.0, 0.0}, {1.0, 1.0}};
  }
  for (auto& occ : frame.processed_occ_polygons) {
    occ.points = {{0.0, 0.0}, {1.0, 1.0}};
  }
  frame.risk_triggers.resize(2);
  frame.collision_events.resize(2);
  frame.collision_events[0].valid = true;
  frame.collision_events[0].source = CollisionEventSource::PREDICTION;
  frame.collision_events[1].valid = true;
  frame.collision_events[1].source = CollisionEventSource::OCC;
  frame.risk_evidences.resize(2);
  frame.risk_evidences[0].type = RiskType::FRONT_VEHICLE;
  frame.risk_evidences[0].severity = RiskSeverity::WARNING;
  frame.risk_evidences[0].reason = "front";
  frame.risk_evidences[1].type = RiskType::SIDE_SQUEEZE;
  frame.risk_evidences[1].severity = RiskSeverity::CRITICAL;
  frame.risk_evidences[1].upgraded_by_observer_emergency = true;
  frame.topic_states.resize(2);
  frame.action.emergency_brake = true;
  frame.action.emergency_steering = true;
  frame.action.decelerate_isvalid = true;
  frame.action.steering_isvalid = true;
  frame.risk_severity = RiskSeverity::CRITICAL;
  frame.risk_source = RiskType::FRONT_VEHICLE;

  const std::string json = DebugFrameToJson(frame);
  EXPECT_GT(json.size(), 1000U);
  EXPECT_EQ(json.front(), '{');
  EXPECT_EQ(json.back(), '}');
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
