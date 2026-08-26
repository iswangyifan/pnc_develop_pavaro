/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <string>

#include "common/permission/control_permission.h"

namespace deepway {
namespace safety_guardian {
namespace {

int failures = 0;

void Expect(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void TestTransitions() {
  ControlPermissionStateMachine state_machine;
  state_machine.Init(ControlPermissionLevel::LONGITUDINAL_LATERAL, 1.0);
  ControlPermissionDecision decision;

  state_machine.Update(10.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  Expect(decision.effective_level == ControlPermissionLevel::ALERT_ONLY,
         "startup is alert-only");
  state_machine.Update(11.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  Expect(decision.effective_level ==
             ControlPermissionLevel::LONGITUDINAL_BRAKE,
         "first stable interval enables braking");
  state_machine.Update(12.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  Expect(decision.effective_level ==
             ControlPermissionLevel::LONGITUDINAL_BRAKE,
         "lateral recovery starts a new stable interval");
  state_machine.Update(13.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  Expect(decision.effective_level ==
             ControlPermissionLevel::LONGITUDINAL_LATERAL,
         "second stable interval enables lateral authority");
  Expect(decision.released_level ==
             ControlPermissionLevel::LONGITUDINAL_LATERAL,
         "released level follows effective lateral authority");

  state_machine.Update(13.1, ControlPermissionLevel::LONGITUDINAL_BRAKE,
                       &decision);
  Expect(decision.effective_level ==
             ControlPermissionLevel::LONGITUDINAL_BRAKE,
         "lateral failure immediately degrades one level");
  state_machine.Update(13.2, ControlPermissionLevel::ALERT_ONLY, &decision);
  Expect(decision.effective_level == ControlPermissionLevel::ALERT_ONLY,
         "longitudinal failure immediately disables control");

  state_machine.Update(1.0, ControlPermissionLevel::LONGITUDINAL_LATERAL,
                       &decision);
  Expect(decision.effective_level == ControlPermissionLevel::ALERT_ONLY &&
             decision.transition_reason == "simulation_time_reset",
         "simulation time rollback resets the state machine");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestTransitions();
  if (deepway::safety_guardian::failures != 0) {
    return 1;
  }
  std::cout << "control permission state machine tests passed." << std::endl;
  return 0;
}
