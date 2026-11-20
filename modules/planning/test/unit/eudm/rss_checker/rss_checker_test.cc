#include "tasks/deciders/eudm/rss_checker/rss_checker.h"

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

// Reference values follow the RSS paper (Shalev-Shwartz et al. 2017).
class RssCheckerTest : public ::testing::Test {
 protected:
  using Rss = RssChecker;

  // Distance covered during response time then braking at brake.
  static double ResponseThenBrake(double v, const Rss::RssConfig& c, double acc, double brake) {
    const double v_r = v + acc * c.response_time;
    return v * c.response_time + 0.5 * acc * c.response_time * c.response_time + v_r * v_r / (2.0 * brake);
  }
  static double Lon(double ego_v, double other_v, Rss::LongitudinalDirection dir) {
    double d = -1.0;
    EXPECT_TRUE(Rss::CalculateSafeLongitudinalDistance(ego_v, other_v, dir, cfg_, &d));
    return d;
  }
  static double Lat(double ego_v, double other_v, Rss::LateralDirection dir) {
    double d = -1.0;
    EXPECT_TRUE(Rss::CalculateSafeLateralDistance(ego_v, other_v, dir, cfg_, &d));
    return d;
  }
  static Rss::RssFrenetState Fs(double s, double v_s, double d, double v_d) {
    Rss::RssFrenetState f;
    f.s = s;
    f.v_s = v_s;
    f.d = d;
    f.v_d = v_d;
    return f;
  }
  static Rss::RssVehicleParams Car(double length, double width, double d_cr) {
    Rss::RssVehicleParams p;
    p.length = length;
    p.width = width;
    p.d_cr = d_cr;
    return p;
  }

  static Rss::RssConfig cfg_;
};

RssChecker::RssConfig RssCheckerTest::cfg_;

TEST_F(RssCheckerTest, ConfigConstructor_StoresFields) {
  Rss::RssConfig c(0.5, 3.0, 4.5, 6.0, 0.2, 0.8, 1.2, 0.3);
  EXPECT_DOUBLE_EQ(c.response_time, 0.5);
  EXPECT_DOUBLE_EQ(c.longitudinal_acc_max, 3.0);
  EXPECT_DOUBLE_EQ(c.longitudinal_brake_min, 4.5);
  EXPECT_DOUBLE_EQ(c.longitudinal_brake_max, 6.0);
  EXPECT_DOUBLE_EQ(c.lateral_acc_max, 0.2);
  EXPECT_DOUBLE_EQ(c.lateral_brake_min, 0.8);
  EXPECT_DOUBLE_EQ(c.lateral_brake_max, 1.2);
  EXPECT_DOUBLE_EQ(c.lateral_miu, 0.3);
}

TEST_F(RssCheckerTest, LonFront_SameDirection_MatchesPaper) {
  const double expect = ResponseThenBrake(20.0, cfg_, cfg_.longitudinal_acc_max, cfg_.longitudinal_brake_min) -
                        15.0 * 15.0 / (2.0 * cfg_.longitudinal_brake_max);
  EXPECT_NEAR(Lon(20.0, 15.0, Rss::Front), expect, 1e-9);
}

TEST_F(RssCheckerTest, LonFront_FasterLeadNeedsNoGap) {
  EXPECT_DOUBLE_EQ(Lon(5.0, 30.0, Rss::Front), 0.0);
}

TEST_F(RssCheckerTest, LonFront_OncomingAddsBothStoppingDistances) {
  const double expect = ResponseThenBrake(10.0, cfg_, cfg_.longitudinal_acc_max, cfg_.longitudinal_brake_min) +
                        ResponseThenBrake(8.0, cfg_, cfg_.longitudinal_acc_max, cfg_.longitudinal_brake_min);
  EXPECT_NEAR(Lon(10.0, -8.0, Rss::Front), expect, 1e-9);
  EXPECT_GT(Lon(10.0, -8.0, Rss::Front), Lon(10.0, 8.0, Rss::Front));
}

TEST_F(RssCheckerTest, LonFront_ReversingEgo_Zero) {
  EXPECT_DOUBLE_EQ(Lon(-2.0, 5.0, Rss::Front), 0.0);
}

TEST_F(RssCheckerTest, LonRear_FastFollowerNeedsGap) {
  const double expect = ResponseThenBrake(25.0, cfg_, cfg_.longitudinal_acc_max, cfg_.longitudinal_brake_min) -
                        10.0 * 10.0 / (2.0 * cfg_.longitudinal_brake_max);
  EXPECT_NEAR(Lon(10.0, 25.0, Rss::Rear), expect, 1e-9);
  // Follower much slower than ego: no gap needed.
  EXPECT_DOUBLE_EQ(Lon(30.0, 2.0, Rss::Rear), 0.0);
}

TEST_F(RssCheckerTest, LonRear_FollowerMovingAway_Zero) {
  EXPECT_DOUBLE_EQ(Lon(10.0, -5.0, Rss::Rear), 0.0);
  EXPECT_DOUBLE_EQ(Lon(-10.0, -5.0, Rss::Rear), 0.0);
}

// Every lateral distance carries the miu margin; moving apart needs only miu.
TEST_F(RssCheckerTest, Lat_MovingApart_OnlyMargin) {
  EXPECT_DOUBLE_EQ(Lat(0.5, -0.5, Rss::Right), cfg_.lateral_miu);
  EXPECT_DOUBLE_EQ(Lat(-0.5, 0.5, Rss::Left), cfg_.lateral_miu);
}

TEST_F(RssCheckerTest, Lat_ClosingFasterThanAway_NeedsMore) {
  // Right: other below ego; both moving left (+), other closes.
  const double right_same = Lat(0.2, 1.0, Rss::Right);
  EXPECT_GT(right_same, cfg_.lateral_miu);
  // Both moving right (-): ego closes onto other.
  const double right_both_neg = Lat(-1.0, -0.2, Rss::Right);
  EXPECT_GT(right_both_neg, cfg_.lateral_miu);
  // Head-on lateral approach: sum of both passive distances, largest.
  const double right_closing = Lat(-1.0, 1.0, Rss::Right);
  EXPECT_GT(right_closing, right_same);
  EXPECT_GT(right_closing, right_both_neg);

  const double left_same = Lat(1.0, 0.2, Rss::Left);
  const double left_both_neg = Lat(-0.2, -1.0, Rss::Left);
  const double left_closing = Lat(1.0, -1.0, Rss::Left);
  EXPECT_GT(left_same, cfg_.lateral_miu);
  EXPECT_GT(left_both_neg, cfg_.lateral_miu);
  EXPECT_GT(left_closing, left_same);
  // Mirror symmetry of left/right.
  EXPECT_NEAR(left_closing, right_closing, 1e-9);
  EXPECT_NEAR(left_same, right_same, 1e-9);
}

TEST_F(RssCheckerTest, SafeDistances_LonAndLat) {
  std::vector<double> out{1.0, 2.0, 3.0};
  ASSERT_TRUE(Rss::CalculateRssSafeDistances({20.0, 0.0}, {15.0, 0.0}, Rss::Front, Rss::Left, cfg_, &out));
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[0], Lon(20.0, 15.0, Rss::Front), 1e-12);
  EXPECT_NEAR(out[1], Lat(0.0, 0.0, Rss::Left), 1e-12);
}

// Upper safe speed solves safe_lon_distance(v) == distance.
TEST_F(RssCheckerTest, SafeVelocityFront_InverseOfSafeDistance) {
  for (double other_v : {0.0, 8.0, 20.0}) {
    double low = -1.0, upp = -1.0;
    ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(other_v, Rss::Front, 40.0, cfg_, &low, &upp));
    EXPECT_DOUBLE_EQ(low, 0.0);
    EXPECT_NEAR(Lon(upp, other_v, Rss::Front), 40.0, 1e-6) << other_v;
  }
}

TEST_F(RssCheckerTest, SafeVelocityFront_Oncoming) {
  double low = -1.0, upp = -1.0;
  // Oncoming car needs more than the gap: must stand still.
  ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(-20.0, Rss::Front, 10.0, cfg_, &low, &upp));
  EXPECT_DOUBLE_EQ(upp, 0.0);
  EXPECT_DOUBLE_EQ(low, 0.0);
  ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(-5.0, Rss::Front, 80.0, cfg_, &low, &upp));
  EXPECT_GT(upp, 0.0);
  EXPECT_NEAR(Lon(upp, -5.0, Rss::Front), 80.0, 1e-6);
}

TEST_F(RssCheckerTest, SafeVelocityRear_LowerBoundFromFollower) {
  double low = -1.0, upp = -1.0;
  ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(10.0, Rss::Rear, 100.0, cfg_, &low, &upp));
  EXPECT_TRUE(std::isinf(upp));
  EXPECT_DOUBLE_EQ(low, 0.0);
  ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(25.0, Rss::Rear, 20.0, cfg_, &low, &upp));
  EXPECT_TRUE(std::isinf(upp));
  EXPECT_GT(low, 0.0);
  EXPECT_NEAR(Lon(low, 25.0, Rss::Rear), 20.0, 1e-6);
  ASSERT_TRUE(Rss::CalculateSafeLongitudinalVelocity(-3.0, Rss::Rear, 5.0, cfg_, &low, &upp));
  EXPECT_TRUE(std::isinf(upp));
  EXPECT_DOUBLE_EQ(low, 0.0);
}

TEST_F(RssCheckerTest, SimpleCheck_CloseUnsafeFarSafe) {
  bool safe = true;
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 20.0, 0.0, 0.0), Fs(10.0, 10.0, 0.5, 0.0), cfg_, &safe));
  EXPECT_FALSE(safe);
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 20.0, 0.0, 0.0), Fs(200.0, 10.0, 0.5, 0.0), cfg_, &safe));
  EXPECT_TRUE(safe);
  // Rear car far to the side (d below ego): safe.
  ASSERT_TRUE(Rss::RssCheck(Fs(10.0, 20.0, 5.0, 0.0), Fs(0.0, 20.0, 0.0, 0.0), cfg_, &safe));
  EXPECT_TRUE(safe);
}

TEST_F(RssCheckerTest, FullCheck_ReversingEgoIsLegal) {
  bool safe = false;
  Rss::LongitudinalViolateType type = Rss::LongitudinalViolateType::TooFast;
  double low = 1.0, up = 1.0;
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, -1.0, 0.0, 0.0), Fs(5.0, 0.0, 0.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_TRUE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::Legal);
}

TEST_F(RssCheckerTest, FullCheck_LaterallySeparatedIsLegal) {
  bool safe = false;
  Rss::LongitudinalViolateType type = Rss::LongitudinalViolateType::TooFast;
  double low = 1.0, up = 1.0;
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 20.0, 0.0, 0.0), Fs(5.0, 0.0, 4.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_TRUE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::Legal);
}

TEST_F(RssCheckerTest, FullCheck_FrontOverlapIsTooFast) {
  bool safe = true;
  Rss::LongitudinalViolateType type = Rss::LongitudinalViolateType::Legal;
  double low = 1.0, up = 1.0;
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 5.0, 0.0, 0.0), Fs(3.0, 5.0, 0.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_FALSE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::TooFast);
  EXPECT_DOUBLE_EQ(up, 0.0);
}

TEST_F(RssCheckerTest, FullCheck_FrontTooFastAndLegal) {
  bool safe = true;
  Rss::LongitudinalViolateType type = Rss::LongitudinalViolateType::Legal;
  double low = 0.0, up = 0.0;
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 25.0, 0.0, 0.0), Fs(30.0, 0.0, 0.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_FALSE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::TooFast);
  EXPECT_GT(up, 0.0);
  EXPECT_LT(up, 25.0);
  ASSERT_TRUE(Rss::RssCheck(Fs(0.0, 5.0, 0.0, 0.0), Fs(60.0, 5.0, 0.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_TRUE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::Legal);
}

TEST_F(RssCheckerTest, FullCheck_RearTooSlow) {
  bool safe = true;
  Rss::LongitudinalViolateType type = Rss::LongitudinalViolateType::Legal;
  double low = 0.0, up = 0.0;
  ASSERT_TRUE(Rss::RssCheck(Fs(20.0, 2.0, 0.0, 0.0), Fs(0.0, 25.0, 0.0, 0.0), Car(5, 2, 1), Car(5, 2, 1), cfg_,
                            &safe, &type, &low, &up));
  EXPECT_FALSE(safe);
  EXPECT_EQ(type, Rss::LongitudinalViolateType::TooSlow);
  EXPECT_GT(low, 2.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
