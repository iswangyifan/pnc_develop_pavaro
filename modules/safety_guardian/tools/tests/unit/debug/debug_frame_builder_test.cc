/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/debug/debug_frame_builder.h"

#include "common/config/safety_guardian_config.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "common/risk/risk_evidence.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(DebugFrameBuilderTest, BuildsFromEmptyFrame) {
  Frame frame;
  SafetyGuardianConfig config;
  GuardianOutput output;
  const SafetyGuardianDebugFrame debug =
      BuildSafetyGuardianDebugFrame(42, frame, config, output);
  EXPECT_EQ(debug.frame_index, 42U);
  EXPECT_EQ(debug.risk_severity, RiskSeverity::NONE);
  EXPECT_TRUE(debug.prediction_obstacles.empty());
  EXPECT_TRUE(debug.risk_evidences.empty());
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace {

TEST(DebugFrameBuilderTest, RiskEvidenceEnumSweep) {
  Frame frame;
  frame.Init(7, 10.0, InputSnapshot{});
  auto* ledger = &frame.mutable_safety_codriver_model()->risk_ledger;
  for (int type = 0; type <= 22; ++type) {
    for (int severity = 0; severity <= 3; ++severity) {
      RiskEvidence evidence;
      evidence.evidence_id = "e" + std::to_string(type) + "_" +
                             std::to_string(severity);
      evidence.evidence_key = evidence.evidence_id;
      evidence.type = static_cast<RiskType>(type);
      evidence.severity = static_cast<RiskSeverity>(severity);
      evidence.reason = "unit test reason";
      ledger->AddEvidence(evidence);
    }
  }
  SafetyGuardianConfig config;
  GuardianOutput output;
  const auto debug = BuildSafetyGuardianDebugFrame(7, frame, config, output);
  EXPECT_EQ(debug.risk_evidences.size(), ledger->evidences().size());
  const auto json = DebugFrameToJson(debug);
  EXPECT_NE(json.find("unit test reason"), std::string::npos);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(DebugFrameBuilderTest, PopulatesAllDebugSections) {
  Frame frame;
  InputSnapshot input;
  frame.Init(3, 10.0, input);

  auto* occ = frame.mutable_occ_collision_debug();
  occ->evaluated = true;
  occ->raw_occ_polygon_count = 2;
  occ->valid_occ_polygon_count = 2;
  occ->dynamic_occ_polygon_count = 1;
  occ->trajectory_point_count = 5;
  occ->checked_segment_count = 7;
  occ->checked_pair_count = 3;

  auto* pred = frame.mutable_prediction_obstacle_collision_debug();
  pred->evaluated = true;
  pred->obstacle_count = 2;
  pred->static_obstacle_count = 1;
  pred->dynamic_obstacle_count = 1;
  pred->static_path_query_count = 1;
  pred->dynamic_future_query_count = 1;

  auto* sway = frame.mutable_planner_sway_debug();
  sway->valid = true;
  sway->tracking_valid = true;
  sway->path_valid = true;
  sway->corner_mag_warn = true;
  sway->corner_mag_brake = true;
  sway->yaw_mag_warn = true;
  sway->yaw_mag_brake = true;

  auto* road = frame.mutable_road_departure_debug();
  road->gate_enabled = true;
  road->gate_active = true;
  road->radius_valid = true;
  road->radius_m = 100.0;
  road->has_lane_id = true;
  road->lane_id = 3;
  road->geometry_source = 1;
  road->leader_untrust_enabled = true;
  road->leader_untrust_side = "left";
  road->capped = true;
  road->cap_reason = "body_hit";

  auto* dynamics = frame.mutable_dynamics_monitor_debug();
  dynamics->enabled = true;
  dynamics->chassis.valid = true;
  dynamics->ego.valid = true;
  dynamics->slippery.enabled = true;
  dynamics->slippery.triggered = true;
  dynamics->rollover.enabled = true;
  dynamics->rollover.triggered = true;
  dynamics->drifting.enabled = true;
  dynamics->drifting.triggered = true;
  dynamics->braking.enabled = true;
  dynamics->braking.triggered = true;

  auto* sanity = frame.mutable_trajectory_sanity_debug();
  sanity->enabled = true;
  sanity->warn_active = true;
  sanity->input.channel.enabled = true;
  sanity->input.channel.evaluated = true;
  sanity->input.channel.triggered = true;
  sanity->geometry.channel.enabled = true;
  sanity->geometry.channel.evaluated = true;
  sanity->geometry.channel.triggered = true;
  sanity->geometry.point_count = 5;

  SafetyGuardianConfig config;
  GuardianOutput output;
  const auto debug = BuildSafetyGuardianDebugFrame(3, frame, config, output);
  EXPECT_TRUE(debug.occ_collision.evaluated);
  EXPECT_TRUE(debug.prediction_obstacle_collision.evaluated);
  EXPECT_TRUE(debug.planner_sway.valid);
  EXPECT_TRUE(debug.road_departure.gate_enabled);
  EXPECT_TRUE(debug.dynamics_monitor.enabled);
  EXPECT_TRUE(debug.trajectory_sanity.enabled);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
