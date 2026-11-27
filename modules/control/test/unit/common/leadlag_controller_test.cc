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

TEST(LeadlagControllerTest, ControlWithoutInitReturnsError) {
  // Calling Control without Init: transform_c2d_finished_ == false
  // should hit the branch that calls TransformC2d(dt) then returns error if still false
  LeadlagController controller;
  // Without Init, alpha_=beta_=tau_=0 → a1=0, kd1=0+dt=0.01>0 → transform succeeds
  // but with zero coefficients, output behavior is undefined but should not crash
  double output = controller.Control(1.0, 0.01);
  EXPECT_TRUE(std::isfinite(output));
}

TEST(LeadlagControllerTest, ControlWithoutInitAndNegativeDt) {
  // transform_c2d_finished_ == false, dt < 0
  LeadlagController controller;
  double output = controller.Control(2.0, -0.1);
  // TransformC2d will fail with dt < 0, so work as unity compensator
  EXPECT_NEAR(output, 2.0, 1e-6);
}

TEST(LeadlagControllerTest, TransformC2dWithNegativeDt) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.5);
  config.set_beta(1.0);
  config.set_tau(0.1);

  LeadlagController controller;
  controller.Init(config, 0.01);
  // Call TransformC2d with negative dt
  controller.TransformC2d(-1.0);
  // After failed transform, Control should return error as unity compensator
  controller.Reset();
  double output = controller.Control(3.0, -1.0);
  EXPECT_NEAR(output, 3.0, 1e-6);
}

TEST(LeadlagControllerTest, TransformC2dWithKd1NonPositive) {
  // Choose parameters that make kd1 <= 0:
  // kd1 = 2*alpha*tau + dt
  // If alpha < 0 and |alpha*tau| > dt/2, then kd1 < 0
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(-10.0);  // negative alpha
  config.set_beta(1.0);
  config.set_tau(1.0);

  LeadlagController controller;
  controller.Init(config, 0.01);
  // kd1 = 2*(-10)*1 + 0.01 = -19.99 < 0, transform fails
  controller.Reset();
  double output = controller.Control(1.0, 0.01);
  // Since transform failed, should return error as unity compensator
  EXPECT_NEAR(output, 1.0, 1e-6);
}

TEST(LeadlagControllerTest, NegativeDtInControlAfterInit) {
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.5);
  config.set_beta(1.0);
  config.set_tau(0.1);

  LeadlagController controller;
  controller.Init(config, 0.01);
  // First call with valid dt to build up state
  controller.Reset();
  controller.Control(1.0, 0.01);
  // Second call with dt <= 0: should return previous_output_
  double output = controller.Control(2.0, 0.0);
  // previous_output_ was set from first Control call
  EXPECT_TRUE(std::isfinite(output));
}

TEST(LeadlagControllerTest, ZeroAlphaZeroTauProducesKd1EqualDt) {
  // alpha=0, tau=0 → kd1 = 2*0*0 + dt = dt > 0 (transform succeeds)
  LeadlagConfig config;
  config.set_intermediate_state_saturation_level(100);
  config.set_alpha(0.0);
  config.set_beta(1.0);
  config.set_tau(0.0);

  LeadlagController controller;
  controller.Init(config, 0.01);
  controller.Reset();
  double output = controller.Control(1.0, 0.01);
  EXPECT_TRUE(std::isfinite(output));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
