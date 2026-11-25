/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <string>

#include "common/guardian/guardian_state.h"
#include "common/risk/risk_common.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace debug_frame_builder_test_hooks {
std::string ScenarioTypeForTest(uint32_t);
std::string StageTypeForTest(uint32_t);
std::string TrajectoryTypeForTest(uint32_t);
std::string IptsFunctionModeForTest(uint32_t);
std::string GlobalLocalizeStateForTest(int);
std::string HnpWorkStatusForTest(int);
std::string ChassisIptsFuncModeReqForTest(int);
std::string PlatooningModeForTest(uint32_t);
std::string RiskTypeForTest(RiskType);
std::string RiskSeverityForTest(RiskSeverity);
std::string RoadBoundaryPointTypeForTest(int);
std::string GuardianStateForTest(GuardianState);
}  // namespace debug_frame_builder_test_hooks

namespace {

TEST(DebugFrameBuilderEnumsTest, AllSwitchValuesAreReachable) {
  using namespace debug_frame_builder_test_hooks;
  for (uint32_t value = 0; value <= 40; ++value) {
    (void)ScenarioTypeForTest(value);
    (void)StageTypeForTest(value);
    (void)IptsFunctionModeForTest(value);
    (void)PlatooningModeForTest(value);
  }
  for (uint32_t value = 0; value <= 12; ++value) {
    (void)TrajectoryTypeForTest(value);
    (void)RoadBoundaryPointTypeForTest(static_cast<int>(value));
  }
  for (int value = -1; value <= 20; ++value) {
    (void)GlobalLocalizeStateForTest(value);
    (void)HnpWorkStatusForTest(value);
    (void)ChassisIptsFuncModeReqForTest(value);
  }
  for (int value = 0; value <= 30; ++value) {
    (void)RiskTypeForTest(static_cast<RiskType>(value));
  }
  for (int value = 0; value <= 6; ++value) {
    (void)RiskSeverityForTest(static_cast<RiskSeverity>(value));
  }
  for (int value = 0; value <= 5; ++value) {
    (void)GuardianStateForTest(static_cast<GuardianState>(value));
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway