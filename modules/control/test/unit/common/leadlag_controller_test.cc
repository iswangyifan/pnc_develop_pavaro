/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/leadlag_controller.h"

#include "common/logger.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

TEST(LeadlagControllerTest, compute) {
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

}  // namespace test
}  // namespace control
}  // namespace deepway
