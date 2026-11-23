/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/dependency_injector.h"

namespace deepway {
namespace control {
namespace test {

TEST(DependencyInjectorTest, StoresAndReturnsControlState) {
  DependencyInjector injector;

  injector.set_estop(true);
  injector.set_estop_reason("test estop");
  injector.set_planning_estop_type(PlanningEstopType::kNormal);
  injector.set_s_matched(12.5);
  injector.set_s_dot_matched(8.0);
  injector.set_station_error(-1.25);
  injector.set_vehicle_mass(22360.0);
  injector.set_acceleration(1.75);
  injector.set_steering(-0.2);
  injector.set_jerk(0.5);
  injector.set_matched_point_index(42);

  EXPECT_TRUE(injector.estop());
  EXPECT_EQ(injector.estop_reason(), "test estop");
  EXPECT_EQ(injector.planning_estop_type(), PlanningEstopType::kNormal);
  EXPECT_DOUBLE_EQ(injector.s_matched(), 12.5);
  EXPECT_DOUBLE_EQ(injector.s_dot_matched(), 8.0);
  EXPECT_DOUBLE_EQ(injector.station_error(), -1.25);
  EXPECT_DOUBLE_EQ(injector.vehicle_mass(), 22360.0);
  EXPECT_DOUBLE_EQ(injector.acceleration(), 1.75);
  EXPECT_DOUBLE_EQ(injector.steering(), -0.2);
  EXPECT_DOUBLE_EQ(injector.jerk(), 0.5);
  EXPECT_EQ(injector.matched_point_index(), 42U);

  injector.set_estop(false);
  EXPECT_FALSE(injector.estop());
}

}  // namespace test
}  // namespace control
}  // namespace deepway
