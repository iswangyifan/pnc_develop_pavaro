/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/action/trajectory_search_task.h"

#include <cmath>
#include <limits>
#include <memory>

#include "common/action/action_workspace.h"
#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/input/input_snapshot.h"
#include "common/risk/risk_evidence.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
class TrajectorySearchTaskTestPeer {
 public:
  static bool Initial(TrajectorySearchTask* task, const Frame& frame,
                      double target_l, double* initial_l) {
    return task->SelectInitialCurrentTargetL(frame, target_l, initial_l);
  }
  static double Slewed(TrajectorySearchTask* task, const Frame& frame,
                       double target_l, bool prev_valid, double prev_l) {
    return task->ComputeSlewedCurrentTargetL(frame, target_l, prev_valid,
                                            prev_l);
  }
  static bool Prev(TrajectorySearchTask* task,
                   const SelectedTrajectory& selected, double* prev_l) {
    return task->PrevCurrentTargetL(selected, prev_l);
  }
  static void Commit(TrajectorySearchTask* task, Frame* frame,
                     SelectedTrajectory* selected, double prev_l,
                     bool prev_valid, double current_l) {
    task->CommitCurrentTargetL(frame, selected, prev_l, prev_valid, current_l);
  }
  static bool Rebuild(TrajectorySearchTask* task, Frame* frame,
                      SelectedTrajectory* selected, double current_l) {
    return task->RebuildSelectedPathToCurrentL(frame, selected, current_l);
  }
  static bool FillHold(TrajectorySearchTask* task, Frame* frame,
                       SelectedTrajectory* selected, bool available) {
    return task->FillHoldFromFollowedWithSlew(frame, selected, available);
  }
  static void ClearSlew(TrajectorySearchTask* task) {
    task->ClearTargetLSlewState();
  }
  static TrajectorySearchTask::ElkaTrigger ResolveElka(
      TrajectorySearchTask* task, const Frame& frame) {
    return task->ResolveElkaTrigger(frame);
  }
  static void NoteConfirm(TrajectorySearchTask* task, uint64_t sequence) {
    task->NoteElkaConfirmFrame(sequence);
  }
  static void ResetConfirm(TrajectorySearchTask* task) {
    task->ResetElkaConfirmProgress();
  }
  static bool Select(TrajectorySearchTask* task, Frame* frame,
                     GuardianOutput* output) {
    return task->SelectTrajectory(frame, output);
  }
  static void SqueezeBrake(TrajectorySearchTask* task, Frame* frame,
                           bool active) {
    task->UpdateSqueezeSeparationBrake(*frame, active);
  }
};

namespace {

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

Frame MakeFrame() {
  Frame frame;
  frame.Init(1, 10.0, InputSnapshot{});
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_l_m = 0.0;
  frame.mutable_ego_model()->has_state = true;
  frame.mutable_ego_model()->state.valid = true;
  frame.mutable_ego_model()->state.speed_mps = 10.0;
  return frame;
}

TEST(TrajectorySearchHelpersTest, PrevAndInitialTarget) {
  SafetyGuardianConfig config;
  auto injector = MakeInjector(config);
  TrajectorySearchTask task(injector);
  ASSERT_TRUE(task.Init());
  Frame frame = MakeFrame();

  double prev_l = 0.0;
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::Prev(&task, SelectedTrajectory{},
                                                  nullptr));
  EXPECT_FALSE(
      TrajectorySearchTaskTestPeer::Prev(&task, SelectedTrajectory{}, &prev_l));

  SelectedTrajectory selected;
  selected.current_target_valid = true;
  selected.current_target_l_m = 1.2;
  EXPECT_TRUE(
      TrajectorySearchTaskTestPeer::Prev(&task, selected, &prev_l));
  EXPECT_DOUBLE_EQ(prev_l, 1.2);

  selected.current_target_l_m =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(
      TrajectorySearchTaskTestPeer::Prev(&task, selected, &prev_l));

  double initial_l = 0.0;
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::Initial(
      &task, frame, 0.0, nullptr));
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::Initial(
      &task, frame, std::numeric_limits<double>::quiet_NaN(), &initial_l));
  EXPECT_TRUE(TrajectorySearchTaskTestPeer::Initial(&task, frame, 0.0,
                                                    &initial_l));
  EXPECT_DOUBLE_EQ(initial_l, 0.0);
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::Initial(&task, frame, 1.0,
                                                     &initial_l));
  frame.mutable_safety_codriver_model()
      ->action_workspace.mutable_search_space()
      ->lateral_free_l.valid = false;
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::Initial(&task, frame, 0.0,
                                                     &initial_l));
}

TEST(TrajectorySearchHelpersTest, SlewCommitAndRebuild) {
  SafetyGuardianConfig config;
  auto injector = MakeInjector(config);
  TrajectorySearchTask task(injector);
  ASSERT_TRUE(task.Init());
  Frame frame = MakeFrame();

  const double slewed = TrajectorySearchTaskTestPeer::Slewed(
      &task, frame, 1.0, true, 0.0);
  EXPECT_TRUE(std::isfinite(slewed));

  SafetyGuardianConfig critical = config;
  critical.lateral_escape.target_l_slew_escape_mps = 5.0;
  auto critical_injector = MakeInjector(critical);
  TrajectorySearchTask critical_task(critical_injector);
  ASSERT_TRUE(critical_task.Init());
  EXPECT_FALSE(std::isfinite(TrajectorySearchTaskTestPeer::Slewed(
      &critical_task, frame, 2.0, false, 0.0)));

  SelectedTrajectory selected;
  TrajectorySearchTaskTestPeer::Commit(&task, &frame, &selected, 0.5, true, 1.5);
  EXPECT_TRUE(selected.current_target_valid);
  EXPECT_DOUBLE_EQ(selected.current_target_l_m, 1.5);
  EXPECT_NEAR(selected.current_target_dl_m, 1.0, 1e-12);
  EXPECT_NEAR(selected.lateral_shift_m, 1.5, 1e-12);

  EXPECT_FALSE(
      TrajectorySearchTaskTestPeer::Rebuild(&task, &frame, &selected, 1.0));
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::FillHold(&task, nullptr,
                                                      &selected, false));
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::FillHold(&task, &frame, nullptr,
                                                      false));
  EXPECT_FALSE(TrajectorySearchTaskTestPeer::FillHold(&task, &frame,
                                                      &selected, false));
  TrajectorySearchTaskTestPeer::ClearSlew(&task);
}

TEST(TrajectorySearchHelpersTest, ElkaTriggerAndConfirmProgress) {
  SafetyGuardianConfig config;
  auto injector = MakeInjector(config);
  TrajectorySearchTask task(injector);
  ASSERT_TRUE(task.Init());
  Frame frame = MakeFrame();

  auto trigger = TrajectorySearchTaskTestPeer::ResolveElka(&task, frame);
  EXPECT_FALSE(trigger.armed);

  RiskEvidence evidence;
  evidence.evidence_id = "dep";
  evidence.evidence_key = "dep";
  evidence.type = RiskType::EGO_ROAD_DEPARTURE;
  evidence.severity = RiskSeverity::IMMINENT;
  evidence.reason = "departure";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  trigger = TrajectorySearchTaskTestPeer::ResolveElka(&task, frame);
  (void)trigger;

  TrajectorySearchTaskTestPeer::NoteConfirm(&task, 1);
  TrajectorySearchTaskTestPeer::NoteConfirm(&task, 1);
  TrajectorySearchTaskTestPeer::NoteConfirm(&task, 2);
  TrajectorySearchTaskTestPeer::ResetConfirm(&task);
}


TEST(TrajectorySearchHelpersTest, SelectTrajectoryMainFsm) {
  SafetyGuardianConfig config;
  auto injector = MakeInjector(config);
  TrajectorySearchTask task(injector);
  ASSERT_TRUE(task.Init());
  Frame frame = MakeFrame();
  auto* world = frame.mutable_world_model();
  world->valid = true;
  world->has_lead_reference_line = true;
  world->lead_reference_line = WorldModelLaneLine{};
  world->lead_reference_line.id = "lead";
  world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int x = -20; x <= 100; x += 5) {
    world->lead_reference_line.points.push_back(
        {static_cast<double>(x), 0.0});
  }
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 10.0;
  ego->ego_predicted_trajectory.trajectory_valid = true;
  for (int i = 0; i <= 20; ++i) {
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.2 * i;
    sample.x = 2.0 * i;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.path_s = sample.x;
    ego->ego_predicted_trajectory.trajectory_samples.push_back(sample);
  }
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_l_m = 0.0;
  free_l->lat_search_space.push_back({-3.0, 3.0});

  GuardianOutput output;
  for (int step = 0; step < 6; ++step) {
    if (step < 4) {
      RiskEvidence evidence;
      evidence.evidence_id = "front";
      evidence.evidence_key = "front";
      evidence.type = RiskType::FRONT_VEHICLE;
      evidence.severity = RiskSeverity::IMMINENT;
      evidence.reason = "front";
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    } else if (step == 4) {
      frame.mutable_safety_codriver_model()->risk_ledger.Clear();
    }
    EXPECT_TRUE(TrajectorySearchTaskTestPeer::Select(&task, &frame, &output));
    TrajectorySearchTaskTestPeer::SqueezeBrake(&task, &frame, step % 2 == 0);
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
