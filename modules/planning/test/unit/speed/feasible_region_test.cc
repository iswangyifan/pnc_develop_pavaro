#include "tasks/deciders/speed_decider/feasible_region.h"

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class FeasibleRegionTest : public ::testing::Test {
 protected:
  static double MaxAcc() { return FLAGS_longitudinal_acceleration_upper_bound; }
  static double MaxDec() { return pnc::TruckStateProvider::GetMaxDeceleration(); }
};

TEST_F(FeasibleRegionTest, UpperBoundIsConstantAccelerationBeforeSpeedCap) {
  FeasibleRegion region({10.0, 5.0, 0.0});
  const double t = 2.0;
  EXPECT_NEAR(region.SUpper(t), 10.0 + 5.0 * t + 0.5 * MaxAcc() * t * t, 1e-9);
  EXPECT_NEAR(region.VUpper(t), 5.0 + MaxAcc() * t, 1e-9);
}

TEST_F(FeasibleRegionTest, UpperBoundContinuesAtMaxSpeedAfterCap) {
  FeasibleRegion region({0.0, 5.0, 0.0});
  // 40 m/s cap reached after (40-5)/a seconds.
  const double t_cap = 35.0 / MaxAcc();
  EXPECT_NEAR(region.VUpper(t_cap + 1.0), 40.0, 1e-9);
  const double s_cap = region.SUpper(t_cap + 1.0);
  EXPECT_NEAR(region.SUpper(t_cap + 2.0) - s_cap, 40.0, 1e-3);
}

TEST_F(FeasibleRegionTest, InitialSpeedAboveCapRaisesCap) {
  FeasibleRegion region({0.0, 45.0, 0.0});
  EXPECT_NEAR(region.VUpper(100.0), 45.0, 1e-9);
}

TEST_F(FeasibleRegionTest, LowerBoundBrakesAtMaxDecelerationThenStops) {
  const double v0 = 8.0;
  FeasibleRegion region({0.0, v0, 0.0});
  const double t_stop = v0 / -MaxDec();
  const double t = 0.5 * t_stop;
  EXPECT_NEAR(region.SLower(t), v0 * t + 0.5 * MaxDec() * t * t, 1e-6);
  EXPECT_NEAR(region.VLower(t), v0 + MaxDec() * t, 1e-6);
  // After the stop time the lower bound is the stopping distance, speed 0.
  const double s_stop = -v0 * v0 / (2.0 * MaxDec());
  EXPECT_NEAR(region.SLower(t_stop + 3.0), s_stop, 1e-3);
  EXPECT_DOUBLE_EQ(region.VLower(t_stop + 3.0), 0.0);
}

TEST_F(FeasibleRegionTest, TinyInitialSpeedIsTreatedAsStopped) {
  FeasibleRegion region({3.0, 5e-4, 0.0});
  EXPECT_NEAR(region.SLower(5.0), 3.0, 1e-3);
  EXPECT_DOUBLE_EQ(region.VLower(1.0), 0.0);
}

TEST_F(FeasibleRegionTest, TimeLowerMatchesUpperBoundInverse) {
  FeasibleRegion region({0.0, 4.0, 0.0});
  const double t = 3.0;
  const double s = region.SUpper(t);
  EXPECT_NEAR(region.TLower(s), t, 1e-6);
  EXPECT_NEAR(region.TLower(0.0), 0.0, 1e-9);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
