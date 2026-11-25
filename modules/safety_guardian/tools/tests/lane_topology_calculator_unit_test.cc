/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <initializer_list>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "common/world/lane_topology_calculator.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void AddLane(pnc::EmLanes* em_lanes, int32_t lane_id,
             std::initializer_list<std::pair<double, double>> points) {
  auto* lane = em_lanes->add_lane_info();
  lane->set_lane_id(lane_id);
  for (const auto& point : points) {
    auto* center = lane->add_pts_center();
    center->set_x(point.first);
    center->set_y(point.second);
  }
}

void TestDuplicateBentCenterLinesAreOverlap() {
  pnc::EmLanes em_lanes;
  const std::initializer_list<std::pair<double, double>> points = {
      {0.0, 0.0}, {2.0, 0.0}, {4.0, 1.0}, {6.0, 1.5}};
  AddLane(&em_lanes, 3, points);
  AddLane(&em_lanes, 6, points);

  LaneTopologyCalculator calculator;
  std::vector<WorldModelLaneTopology> infos;
  ExpectTrue(calculator.Calculate(em_lanes, &infos),
             "duplicate center lines should calculate successfully");
  ExpectTrue(infos.size() == 2U,
             "duplicate center lines should produce symmetric records");
  for (const auto& topology : infos) {
    ExpectTrue(topology.lane_overlap,
               "duplicate center lines should be marked as overlap");
    ExpectTrue(!topology.lane_cross,
               "duplicate center lines must not be marked as cross");
    ExpectTrue(topology.end_s > topology.start_s,
               "duplicate center line overlap should cover a range");
  }
}

void TestCrossingCenterLinesNeedSeparationOnBothSides() {
  pnc::EmLanes em_lanes;
  AddLane(&em_lanes, 3, {{-4.0, -2.0}, {0.0, 0.0}, {4.0, 2.0}});
  AddLane(&em_lanes, 6, {{-4.0, 2.0}, {0.0, 0.0}, {4.0, -2.0}});

  LaneTopologyCalculator calculator;
  std::vector<WorldModelLaneTopology> infos;
  ExpectTrue(calculator.Calculate(em_lanes, &infos),
             "crossing center lines should calculate successfully");
  ExpectTrue(infos.size() == 2U,
             "crossing center lines should produce symmetric records");
  for (const auto& topology : infos) {
    ExpectTrue(topology.lane_cross,
               "true crossing should be marked as cross");
    ExpectTrue(!topology.lane_overlap,
               "true crossing should not be marked as overlap");
  }
}

void TestDisconnectedBranchDoesNotInflateArcLength() {
  pnc::EmLanes em_lanes;
  AddLane(&em_lanes, 3,
          {{-4.0, -2.0}, {0.0, 0.0}, {4.0, 2.0},
           {-100.0, 100.0}, {-99.0, 101.0}, {-98.0, 102.0}});
  AddLane(&em_lanes, 6,
          {{-4.0, 2.0}, {0.0, 0.0}, {4.0, -2.0},
           {-100.0, -100.0}, {-99.0, -99.0}, {-98.0, -98.0}});

  LaneTopologyCalculator calculator;
  std::vector<WorldModelLaneTopology> infos;
  ExpectTrue(calculator.Calculate(em_lanes, &infos),
             "disconnected branches should calculate successfully");
  for (const auto& topology : infos) {
    ExpectTrue(topology.lane_length < 20.0,
               "disconnected branches must not inflate lane length");
    ExpectTrue(topology.start_s < 20.0 && topology.end_s < 20.0,
               "topology s must stay on the valid continuous component");
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(lane_topology_calculator_unit_test, TestDuplicateBentCenterLinesAreOverlap) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDuplicateBentCenterLinesAreOverlap();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(lane_topology_calculator_unit_test, TestCrossingCenterLinesNeedSeparationOnBothSides) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCrossingCenterLinesNeedSeparationOnBothSides();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(lane_topology_calculator_unit_test, TestDisconnectedBranchDoesNotInflateArcLength) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDisconnectedBranchDoesNotInflateArcLength();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

