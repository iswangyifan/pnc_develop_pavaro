/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/leadlag_controller.h"

#include <cmath>

#include "common/logger.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

TEST(LeadlagControllerTest, Compute) {
  double dt = 0.01;
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.2);
  config.set_beta(1.0);
  config.set_tau(0.1);

  LeadlagController controller;
  controller.Init(config, dt);
  controller.Reset();
  EXPECT_NEAR(controller.Control(0.0, dt), 0.0, 1e-6);

  controller.Reset();
  EXPECT_NEAR(controller.Control(0.1, dt), 0.42, 1e-6);

  controller.Reset();
  double value = controller.Control(-0.1, dt);
  EXPECT_NEAR(value, -0.42, 1e-6);
  dt = 0.0;
  EXPECT_EQ(controller.Control(100, dt), value);

  config.set_intermediate_state_saturation_level(30);
  config.set_alpha(0.35);
  config.set_beta(1.0);
  config.set_tau(0.1);
  dt = 0.01;
  controller.Init(config, dt);

  controller.Reset();
  EXPECT_NEAR(controller.Control(500, dt), 6.3, 1e-6);
  EXPECT_EQ(controller.InnerStateSaturationStatus(), 1);

  controller.Reset();
  EXPECT_NEAR(controller.Control(-500, dt), -6.3, 1e-6);
  EXPECT_EQ(controller.InnerStateSaturationStatus(), -1);
}

TEST(LeadlagControllerTest, TransformC2dProducesFiniteCoefficients) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(300);
  config.set_alpha(0.5);
  config.set_beta(2.0);
  config.set_tau(0.05);

  LeadlagController controller;
  controller.Init(config, 0.02);
  controller.TransformC2d(0.02);
  // After TransformC2d, Control should produce finite output
  controller.Reset();
  double output = controller.Control(1.0, 0.02);
  EXPECT_TRUE(std::isfinite(output));
}

TEST(LeadlagControllerTest, ZeroTauStillProducesOutput) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(1.0);
  config.set_beta(1.0);
  config.set_tau(0.0);  // tau = 0: pure proportional-like

  LeadlagController controller;
  controller.Init(config, 0.01);
  controller.Reset();
  double output = controller.Control(1.0, 0.01);
  EXPECT_TRUE(std::isfinite(output));
}

TEST(LeadlagControllerTest, ResetClearsInternalState) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.5);
  config.set_beta(1.0);
  config.set_tau(0.1);

  LeadlagController controller;
  controller.Init(config, 0.01);

  // Run a few control steps to build up internal state
  controller.Control(1.0, 0.01);
  controller.Control(2.0, 0.01);
  controller.Control(3.0, 0.01);

  controller.Reset();
  EXPECT_EQ(controller.InnerStateSaturationStatus(), 0);
  EXPECT_NEAR(controller.Control(0.0, 0.01), 0.0, 1e-6);
}

TEST(LeadlagControllerTest, SaturationStatusIsZeroWithinBounds) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(1000);
  config.set_alpha(0.1);
  config.set_beta(1.0);
  config.set_tau(0.5);

  LeadlagController controller;
  controller.Init(config, 0.01);
  controller.Reset();
  controller.Control(0.5, 0.01);
  // Small error should not saturate
  EXPECT_EQ(controller.InnerStateSaturationStatus(), 0);
}

TEST(LeadlagControllerTest, ReInitWithDifferentDt) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.3);
  config.set_beta(1.0);
  config.set_tau(0.2);

  LeadlagController controller;
  controller.Init(config, 0.01);
  controller.Reset();
  double out1 = controller.Control(1.0, 0.01);

  // Re-init with different dt
  controller.Init(config, 0.02);
  controller.Reset();
  double out2 = controller.Control(1.0, 0.02);

  // Both outputs should be finite and different (different dt → different coefficients)
  EXPECT_TRUE(std::isfinite(out1));
  EXPECT_TRUE(std::isfinite(out2));
  EXPECT_NE(out1, out2);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
