/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <iostream>
#include "common/ego/planning_path_collision.h"
#include "common/frame/frame.h"
#include "common/foundation/safety_internal.h"

using namespace deepway::safety_guardian;
int main() {
  SafetyInternal internal;
  internal.Init();
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto risk = [&]() {
    RiskEvidence evidence;
    evidence.severity = RiskSeverity::IMMINENT;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  };
  int failures = 0;
  auto check = [&](bool ok, const char* message) {
    if (!ok) { ++failures; std::cerr << message << '\n'; }
  };
  risk();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "first hit stays idle");
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "same frame cannot count twice");
  frame.set_sequence_num(2);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "miss resets confirmation");
  frame.set_sequence_num(3);
  risk();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "first hit after miss stays idle");
  frame.set_sequence_num(4);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "second consecutive hit activates");
  internal.reset_search_fsm();
  frame.set_sequence_num(5);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "reset clears entry confirmation");
  return failures ? 1 : 0;
}
