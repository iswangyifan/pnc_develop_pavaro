/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/world/leader_boundary_untrust.h"

#include "common/config/safety_guardian_config.h"
#include "common/frame/frame.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(LeaderBoundaryUntrustTest, SideAndPointGates) {
  constexpr int kLeft = 1;
  constexpr int kRight = -1;
  BoundaryUntrustWindow window;
  EXPECT_FALSE(IsBoundarySideUntrusted(window, kLeft));
  EXPECT_FALSE(IsBoundaryPointUntrusted(window, kLeft, 0.0));

  window.enabled = true;
  window.leader_valid = true;
  window.valid[kBoundarySideLeft] = true;
  window.s_begin_m[kBoundarySideLeft] = -5.0;
  window.s_end_m[kBoundarySideLeft] = 10.0;
  EXPECT_TRUE(IsBoundarySideUntrusted(window, kLeft));
  EXPECT_TRUE(IsBoundaryPointUntrusted(window, kLeft, 0.0));
  EXPECT_TRUE(IsBoundaryPointUntrusted(window, kLeft, -5.0));
  EXPECT_TRUE(IsBoundaryPointUntrusted(window, kLeft, 10.0));
  EXPECT_FALSE(IsBoundaryPointUntrusted(window, kLeft, 11.0));
  EXPECT_FALSE(IsBoundarySideUntrusted(window, kRight));

  window.valid[kBoundarySideRight] = true;
  window.s_begin_m[kBoundarySideRight] = 0.0;
  window.s_end_m[kBoundarySideRight] = -1.0;
  EXPECT_TRUE(IsBoundarySideUntrusted(window, kRight));
  EXPECT_FALSE(IsBoundaryPointUntrusted(window, kRight, 0.0));
  EXPECT_FALSE(IsBoundaryPointUntrusted(window, 0, 0.0));
}

TEST(LeaderBoundaryUntrustTest, DisabledConfigReturnsDisabledWindow) {
  Frame frame;
  PlanningMonitorConfig config;
  const BoundaryUntrustWindow window =
      ComputeLeaderBoundaryUntrust(frame, config);
  EXPECT_FALSE(window.enabled);
  EXPECT_FALSE(window.leader_valid);
  EXPECT_FALSE(IsBoundarySideUntrusted(window, kBoundarySideLeft));
  EXPECT_FALSE(IsBoundarySideUntrusted(window, kBoundarySideRight));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway