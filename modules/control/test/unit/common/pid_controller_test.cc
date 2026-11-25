/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/pid_controller.h"

namespace deepway {
namespace control {
namespace test {

TEST(PIDControllerTest, FirstControlAndDisabledIntegrator) {
  PidConf conf;
  conf.set_integrator_enable(false);
  conf.set_integrator_saturation_level(10.0);
  conf.set_integral_decay(1.0);
  conf.set_kp(2.0);
  conf.set_ki(3.0);
  conf.set_kd(4.0);

  PIDController controller;
  controller.Init(conf);

  EXPECT_DOUBLE_EQ(controller.Control(1.0, 0.1), 2.0);
  EXPECT_DOUBLE_EQ(controller.Control(2.0, 0.1), 4.0 + 40.0);
  EXPECT_EQ(controller.IntegratorSaturationStatus(), 0);
  EXPECT_FALSE(controller.IntegratorHold());

  controller.SetIntegratorHold(true);
  EXPECT_TRUE(controller.IntegratorHold());
  controller.SetIntegratorHold(false);
  controller.Reset();
  EXPECT_DOUBLE_EQ(controller.Control(0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(controller.Control(0.0, -0.1), 0.0);
}

TEST(PIDControllerTest, IntegratorPositiveAndNegativeSaturation) {
  PidConf conf;
  conf.set_integrator_enable(true);
  conf.set_integrator_saturation_level(0.5);
  conf.set_integral_decay(1.0);
  conf.set_kp(0.0);
  conf.set_ki(1.0);
  conf.set_kd(0.0);

  PIDController controller;
  controller.Init(conf);

  EXPECT_DOUBLE_EQ(controller.Control(10.0, 0.1), 0.5);
  EXPECT_EQ(controller.IntegratorSaturationStatus(), 1);

  controller.Reset();
  EXPECT_DOUBLE_EQ(controller.Control(-10.0, 0.1), -0.5);
  EXPECT_EQ(controller.IntegratorSaturationStatus(), -1);
}

TEST(PIDControllerTest, IntegratorHoldDecayAndSetPID) {
  PidConf conf;
  conf.set_integrator_enable(true);
  conf.set_integrator_saturation_level(10.0);
  conf.set_integral_decay(0.5);
  conf.set_kp(1.0);
  conf.set_ki(1.0);
  conf.set_kd(0.0);

  PIDController controller;
  controller.Init(conf);
  controller.SetIntegratorHold(true);
  EXPECT_DOUBLE_EQ(controller.Control(2.0, 0.1), 2.0);
  controller.SetIntegratorHold(false);
  EXPECT_DOUBLE_EQ(controller.Control(2.0, 0.1), 2.2);

  conf.set_kp(9.0);
  conf.set_ki(2.0);
  conf.set_kd(3.0);
  controller.SetPID(conf);
  controller.SetPID(conf, 4.0);
  controller.Reset();
  EXPECT_DOUBLE_EQ(controller.Control(1.0, 0.1), 4.2);
}

TEST(PIDControllerTest, InvalidDtKeepsPreviousOutput) {
  PidConf conf;
  conf.set_integrator_enable(false);
  conf.set_integrator_saturation_level(1.0);
  conf.set_integral_decay(1.0);
  conf.set_kp(3.0);
  PIDController controller;
  controller.Init(conf);

  EXPECT_DOUBLE_EQ(controller.Control(2.0, 0.1), 6.0);
  EXPECT_DOUBLE_EQ(controller.Control(10.0, 0.0), 6.0);
  EXPECT_DOUBLE_EQ(controller.Control(10.0, -1.0), 6.0);
}

TEST(PIDControllerTest, SetPChangesProportionalGain) {
  PidConf conf;
  conf.set_integrator_enable(false);
  conf.set_integrator_saturation_level(10.0);
  conf.set_integral_decay(1.0);
  conf.set_kp(1.0);
  conf.set_ki(0.0);
  conf.set_kd(0.0);

  PIDController controller;
  controller.Init(conf);

  EXPECT_DOUBLE_EQ(controller.Control(5.0, 0.1), 5.0);

  controller.SetP(2.0);
  controller.Reset();
  EXPECT_DOUBLE_EQ(controller.Control(5.0, 0.1), 10.0);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
