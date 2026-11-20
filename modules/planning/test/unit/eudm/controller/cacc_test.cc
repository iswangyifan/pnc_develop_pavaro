#include "tasks/deciders/eudm/controller/cacc.h"

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class CaccTest : public ::testing::Test {
 protected:
  void SetUp() override { cacc_.Init(params_); }

  // a for a lead at s_gap ahead of an ego at s = 0.
  double Acc(double v_ego, double v_obs, double s_gap, double s_desired, double a_obs, double v_ref) {
    return cacc_.ComputeAcceleration(v_ego, v_obs, 0.0, s_gap, s_desired, a_obs, v_ref);
  }

  CACCParameters params_;
  CACCController cacc_;
};

TEST_F(CaccTest, Equilibrium_ZeroAcceleration) {
  EXPECT_NEAR(Acc(15.0, 15.0, 30.0, 30.0, 0.0, 15.0), 0.0, 1e-9);
}

TEST_F(CaccTest, GapShorterThanDesired_Brakes) {
  const double a = Acc(15.0, 15.0, 20.0, 30.0, 0.0, 15.0);
  EXPECT_NEAR(a, -params_.kP * 10.0, 1e-9);
}

TEST_F(CaccTest, GapLongerThanDesired_Accelerates) {
  const double a = Acc(15.0, 15.0, 40.0, 30.0, 0.0, 15.0);
  EXPECT_NEAR(a, params_.kP * 10.0, 1e-9);
}

// Position error is clamped to [s_error_lower_bound, 60].
TEST_F(CaccTest, PositionErrorClamped_BothSides) {
  // Very far lead, beyond blend end: v_target = v_ref = v_ego.
  EXPECT_NEAR(Acc(15.0, 15.0, 200.0, 30.0, 0.0, 15.0), -params_.kP * params_.s_error_lower_bound, 1e-9);
  // Overlapping lead: error 30 - (-100) = 130 clamped to 60.
  EXPECT_NEAR(Acc(15.0, 15.0, -100.0, 30.0, 0.0, 15.0), -params_.kP * 60.0, 1e-9);
}

TEST_F(CaccTest, CloseGap_TracksLeadSpeedNotReference) {
  // gap <= 1.5 * desired: v_target = min(v_obs, v_ref) = 10.
  const double a = Acc(15.0, 10.0, 30.0, 30.0, 0.0, 20.0);
  EXPECT_NEAR(a, -params_.kV * 5.0, 1e-9);
}

TEST_F(CaccTest, FarGap_TracksReferenceSpeed) {
  // gap >= 2.5 * desired: v_target = v_ref; no feed-forward (gap > desired + 20).
  params_.s_error_lower_bound = 0.0;
  cacc_.Init(params_);
  const double a = Acc(20.0, 5.0, 80.0, 30.0, -3.0, 20.0);
  EXPECT_NEAR(a, 0.0, 1e-9);
}

TEST_F(CaccTest, BlendedGap_TargetBetweenLeadAndReference) {
  // gap = 2.0 * desired: gap_ratio ~ 0.5.
  params_.s_error_lower_bound = 0.0;
  cacc_.Init(params_);
  const double a = Acc(15.0, 10.0, 60.0, 30.0, 0.0, 20.0);
  EXPECT_NEAR(a, -params_.kV * (15.0 - 15.0), 1e-3);
}

TEST_F(CaccTest, FeedForward_FullWhenCloseFadesWithDistance) {
  const double near = Acc(15.0, 15.0, 30.0, 30.0, -2.0, 15.0);
  EXPECT_NEAR(near, params_.kA * -2.0, 1e-9);
  // 10 m beyond desired: half of the feed-forward remains (s_delta = 20).
  const double mid = Acc(15.0, 15.0, 40.0, 30.0, -2.0, 15.0);
  EXPECT_NEAR(mid, params_.kP * 10.0 + 0.5 * params_.kA * -2.0, 1e-9);
  // 25 m beyond: faded out.
  const double far = Acc(15.0, 15.0, 55.0, 30.0, -2.0, 15.0);
  EXPECT_NEAR(far, params_.kP * 15.0 - params_.kV * 0.0, 1e-9);
}

// Standing ego behind an accelerating lead: desired gap is pulled to gap + 0.5,
// so the start is not blocked by a large position error.
TEST_F(CaccTest, StartUpBehindAcceleratingLead_NoLargeBrake) {
  const double start = Acc(0.0, 1.0, 10.0, 20.0, 0.5, 15.0);
  EXPECT_NEAR(start, -params_.kP * 0.5 - params_.kV * (0.0 - 1.0) + params_.kA * 0.5, 1e-9);
  // Same geometry, lead not accelerating: full position error applies.
  const double hold = Acc(0.0, 1.0, 10.0, 20.0, 0.0, 15.0);
  EXPECT_LT(hold, start - 0.5);
  // Ego already rolling: no start-up relaxation.
  const double rolling = Acc(1.0, 1.0, 10.0, 20.0, 0.5, 15.0);
  EXPECT_LT(rolling, start - 0.5);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
