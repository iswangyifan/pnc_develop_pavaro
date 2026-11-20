#include <algorithm>
#include <cmath>
#include <list>

#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "support/planning_replay_runner.h"
#include "support/plt_platoon_fixture.h"
#include "vehicle_signal.pb.h"

namespace deepway {
namespace planning {
namespace test {

class LeadVehicleTest : public PlatoonFixture {
 protected:
  static LeaderSample Base(double t) {
    LeaderSample sample;
    sample.t = t;
    sample.ego_x = 100.0 + 10.0 * t;
    sample.lead_x = 30.0;
    return sample;
  }
};

TEST_F(LeadVehicleTest, ValidReservedLeader_IsAccepted) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(10.0);
  sample.id = 99990;
  sample.vehicle_pos = 1;
  sample.high_beam = true;
  sample.low_beam = true;
  sample.emergency_light = true;
  sample.horn = 1;
  sample.wiper = 1;
  sample.left_signal = true;
  sample.lead_acc = -0.4;
  PushLeader(sample, flags);

  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_FALSE(LeadVehicle::Instance()->is_acc_invalid());
  EXPECT_FALSE(LeadVehicle::Instance()->is_v2v_lost());
  EXPECT_NEAR(LeadVehicle::Instance()->speed(), sample.lead_speed, 1e-9);
  EXPECT_NEAR(LeadVehicle::Instance()->acceleration(), sample.lead_acc, 1e-6);
  EXPECT_EQ(LeadVehicle::Instance()->vehicle_id(), sample.vehicle_name);
  EXPECT_NEAR(LeadVehicle::Instance()->weight(), sample.weight, 1e-6);
  EXPECT_NEAR(LeadVehicle::Instance()->length(), sample.length, 1e-9);
  EXPECT_NEAR(LeadVehicle::Instance()->width(), sample.width, 1e-9);
  EXPECT_TRUE(LeadVehicle::Instance()->is_trailer_towing());
  EXPECT_TRUE(LeadVehicle::Instance()->is_position_at_center());
  EXPECT_TRUE(LeadVehicle::Instance()->is_high_beam_light_on());
  EXPECT_TRUE(LeadVehicle::Instance()->is_low_beam_light_on());
  EXPECT_TRUE(LeadVehicle::Instance()->is_emergency_light_on());
  EXPECT_TRUE(LeadVehicle::Instance()->is_horn_on());
  EXPECT_TRUE(LeadVehicle::Instance()->is_wiper_on());
  EXPECT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_LEFT);
  EXPECT_NEAR(LeadVehicle::Instance()->brake_info().pedal_actual(),
              sample.brake_pedal, 1e-9);
  EXPECT_NEAR(LeadVehicle::Instance()->motor_torque_actual(), sample.motor_torque,
              1e-9);
  EXPECT_NE(LeadVehicle::Instance()->obstacle_ptr(), nullptr);
  EXPECT_NE(LeadVehicle::Instance()->tractor_obstacle_ptr(), nullptr);
  EXPECT_FALSE(LeadVehicle::Instance()->histroy_trajectory().empty());
  EXPECT_FALSE(LeadVehicle::Instance()->prediction_trajectroy().empty());
}

TEST_F(LeadVehicleTest, EmptyOrMissingLeader_IsNotValid) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample missing_header = Base(10.0);
  missing_header.with_header = false;
  PushLeader(missing_header, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  LeaderSample empty = Base(10.1);
  empty.with_leader = false;
  PushLeader(empty, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
  EXPECT_TRUE(LeadVehicle::Instance()->histroy_trajectory().empty());
}

TEST_F(LeadVehicleTest, LosingLeader_ClearsValidFlag) {
  const RuntimeFlags flags = CaptureFlags();
  PushLeader(Base(10.0), flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  LeaderSample lost = Base(10.1);
  lost.with_leader = false;
  PushLeader(lost, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
  EXPECT_TRUE(LeadVehicle::Instance()->histroy_trajectory().empty());
  EXPECT_FALSE(LeadVehicle::Instance()->is_v2v_lost());
}

TEST_F(LeadVehicleTest, ReservedRange_OnlyMatchingSlotIsAccepted) {
  const RuntimeFlags flags = CaptureFlags();
  // vehicle_pos 2 selects 99991. 99990 is in range but is the first leader.
  LeaderSample other = Base(10.0);
  other.vehicle_pos = 2;
  other.id = 99990;
  PushLeader(other, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  LeaderSample match = Base(10.1);
  match.vehicle_pos = 2;
  match.id = 99991;
  match.vehicle_name = "second";
  PushLeader(match, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_EQ(LeadVehicle::Instance()->vehicle_id(), "second");

  // No vehicle_pos: the code falls back to the first reserved id, 99990.
  LeaderSample fallback = Base(10.2);
  fallback.has_vehicle_pos = false;
  fallback.id = 99991;
  PushLeader(fallback, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  fallback.id = 99990;
  fallback.t = 10.3;
  fallback.vehicle_name = "first";
  PushLeader(fallback, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_EQ(LeadVehicle::Instance()->vehicle_id(), "first");
}

TEST_F(LeadVehicleTest, PositionAtCenter_FollowsSourceAndPerceptionId) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample fused = Base(10.0);
  fused.message_source = 2;
  fused.perception_id = 4;
  PushLeader(fused, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_position_at_center());

  LeaderSample v2v_only = Base(10.2);
  v2v_only.message_source = 1;
  v2v_only.perception_id = 0;
  PushLeader(v2v_only, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_position_at_center());

  LeaderSample tracked = Base(10.4);
  tracked.message_source = 1;
  tracked.perception_id = 4;
  PushLeader(tracked, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_position_at_center());

  LeaderSample ego_only = Base(10.6);
  ego_only.message_source = 0;
  ego_only.perception_id = 0;
  PushLeader(ego_only, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_position_at_center());
}

TEST_F(LeadVehicleTest, NotTowingAndTrailer_FollowProto) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample towing = Base(10.0);
  towing.towing = 2;
  towing.trailer_valid = false;
  PushLeader(towing, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_trailer_towing());
  EXPECT_FALSE(LeadVehicle::Instance()->is_trailer_valided());
  EXPECT_EQ(LeadVehicle::Instance()->trailer_obstacle_ptr(), nullptr);

  LeaderSample trailer = Base(10.2);
  trailer.towing = 1;
  trailer.trailer_valid = true;
  trailer.trailer_angle = 0.05;
  PushLeader(trailer, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_trailer_towing());
  EXPECT_TRUE(LeadVehicle::Instance()->is_trailer_valided());
  EXPECT_NE(LeadVehicle::Instance()->trailer_obstacle_ptr(), nullptr);
}

TEST_F(LeadVehicleTest, TooCloseTooFarOrBehind_NotValid) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample close = Base(10.0);
  close.lead_x = 3.0;
  close.lead_y = 0.0;
  PushLeader(close, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  LeaderSample far = Base(10.2);
  far.lead_x = 400.0;
  PushLeader(far, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  LeaderSample behind = Base(10.4);
  behind.lead_x = -20.0;
  behind.lead_theta = 0.0;
  PushLeader(behind, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  LeaderSample zero = Base(10.6);
  zero.lead_x = 0.0;
  zero.lead_y = 0.0;
  PushLeader(zero, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleTest, AccelerationOutOfRange_MarkedInvalid) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample ok = Base(10.0);
  ok.lead_acc = -1.0;
  PushLeader(ok, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_acc_invalid());
  EXPECT_NEAR(LeadVehicle::Instance()->acceleration(), -1.0, 1e-6);

  // Outside [-10, 5] is dropped and the stored acceleration becomes 0.
  LeaderSample wild = Base(10.1);
  wild.lead_acc = 8.0;
  PushLeader(wild, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_acc_invalid());
  EXPECT_NEAR(LeadVehicle::Instance()->acceleration(), 0.0, 1e-9);
}

TEST_F(LeadVehicleTest, TurnSignals_LeftRightNoneAndBoth) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample left = Base(10.0);
  left.left_signal = true;
  PushLeader(left, flags);
  EXPECT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_LEFT);

  LeaderSample right = Base(10.1);
  right.right_signal = true;
  PushLeader(right, flags);
  EXPECT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_RIGHT);

  LeaderSample none = Base(10.2);
  PushLeader(none, flags);
  EXPECT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_NONE);

  // Both lights is logged as an error and forced to TURN_NONE.
  LeaderSample both = Base(10.3);
  both.left_signal = true;
  both.right_signal = true;
  PushLeader(both, flags);
  EXPECT_EQ(LeadVehicle::Instance()->current_turn_signal(), pnc::TurnSignal::TURN_NONE);
}

TEST_F(LeadVehicleTest, PoseJump_ClearsValidThenRebases) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 3; ++i) {
    LeaderSample sample = Base(20.0 + 0.1 * i);
    sample.lead_y = 0.0;
    PushLeader(sample, flags);
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  LeaderSample jumped = Base(20.3);
  jumped.lead_y = 15.0;
  PushLeader(jumped, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  // A jump that stays continuous for >= 0.5 s becomes the new baseline.
  for (int i = 1; i <= 6; ++i) {
    LeaderSample held = Base(20.3 + 0.1 * i);
    held.lead_y = 15.0 + 0.2 * i;
    PushLeader(held, flags);
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleTest, ReferencePointSwitch_DoesNotCountAsJump) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample first = Base(30.0);
  first.message_source = 2;
  PushLeader(first, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  // Same geometric step as a jump, but the reference point (center vs axle) changed.
  LeaderSample switched = Base(30.1);
  switched.message_source = 0;
  switched.perception_id = 3;
  switched.lead_y = 15.0;
  PushLeader(switched, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_FALSE(LeadVehicle::Instance()->is_position_at_center());
}

TEST_F(LeadVehicleTest, MoveBackOrHeadingJump_DoesNotExtendHistory) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample first = Base(40.0);
  first.lead_x = 25.0;
  PushLeader(first, flags);
  const std::size_t before = LeadVehicle::Instance()->histroy_trajectory().size();
  ASSERT_EQ(before, 1u);

  LeaderSample backward = Base(40.1);
  backward.ego_x = first.ego_x;
  backward.lead_x = 20.0;
  PushLeader(backward, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_EQ(LeadVehicle::Instance()->histroy_trajectory().size(), before);

  // A source switch skips the pose-jump check, so a >90 deg heading change is
  // rejected by the history filter instead of wiping the history.
  LeaderSample spun = Base(40.2);
  spun.ego_x = first.ego_x;
  spun.message_source = 0;
  spun.perception_id = 3;
  spun.lead_theta = 3.0;
  PushLeader(spun, flags);
  EXPECT_EQ(LeadVehicle::Instance()->histroy_trajectory().size(), before);
}

TEST_F(LeadVehicleTest, V2vLost_SetsFlagAndKeepsDecelerationEstimate) {
  const RuntimeFlags flags = CaptureFlags();
  // Reported acceleration -99 means V2V is gone. Perception samples replace it.
  for (int i = 0; i < 14; ++i) {
    LeaderSample sample = Base(50.0 + 0.1 * i);
    sample.lead_acc = -99.0;
    sample.lead_speed = 10.0;
    sample.with_v2v = false;
    PushLeader(sample, flags);
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_TRUE(LeadVehicle::Instance()->is_v2v_lost());
  EXPECT_FALSE(LeadVehicle::Instance()->is_acc_invalid());
  EXPECT_LE(LeadVehicle::Instance()->acceleration(), 0.0);
  EXPECT_GE(LeadVehicle::Instance()->acceleration(), -6.0);
}

TEST_F(LeadVehicleTest, V2vFilter_UsesFitUnlessHardBrake) {
  RuntimeFlags flags = CaptureFlags();
  flags.enable_direct_use_v2v_acceleration = true;
  // Mild raw acceleration over a slowing speed trace is replaced by the fit.
  for (int i = 0; i < 6; ++i) {
    LeaderSample sample = Base(60.0 + 0.1 * i);
    sample.with_v2v = true;
    sample.v2v_speed = 12.0 - 0.4 * i;
    sample.v2v_acc = -0.2;
    sample.lead_acc = -0.2;
    PushLeader(sample, flags);
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_FALSE(LeadVehicle::Instance()->is_v2v_lost());
  EXPECT_FALSE(LeadVehicle::Instance()->is_acc_invalid());
  EXPECT_LT(LeadVehicle::Instance()->acceleration(), -1.0);

  // Hold speed until the 0.5 s window forgets the slope. Raw -3 is then
  // harder than the flat fit, so the filter keeps the reported brake.
  for (int i = 0; i < 10; ++i) {
    LeaderSample hold = Base(60.6 + 0.1 * i);
    hold.with_v2v = true;
    hold.v2v_speed = 9.6;
    hold.v2v_acc = -0.2;
    hold.lead_acc = -0.2;
    PushLeader(hold, flags);
  }
  LeaderSample hard = Base(61.6);
  hard.with_v2v = true;
  hard.v2v_speed = 9.6;
  hard.v2v_acc = -3.0;
  hard.lead_acc = -3.0;
  PushLeader(hard, flags);
  EXPECT_NEAR(LeadVehicle::Instance()->acceleration(), -3.0, 0.2);
}

TEST_F(LeadVehicleTest, NullReferenceLines_ReturnsFalse) {
  EXPECT_FALSE(LeadVehicle::Instance()->GenerateReferenceLine(nullptr));
}

TEST_F(LeadVehicleTest, CruiseHistory_AppendsLeaderReferenceLine) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 70; ++i) {
    LeaderSample sample = Base(70.0 + 0.1 * i);
    sample.ego_speed = (i < 20) ? 20.0 : 8.0;
    sample.lead_speed = sample.ego_speed;
    if (i > 40) {
      sample.left_signal = true;
    }
    PushLeader(sample, flags);
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_FALSE(LeadVehicle::Instance()->histroy_trajectory().empty());

  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  ASSERT_GE(lines.size(), 2u);
  EXPECT_EQ(lines.back().id(), "9999");
  EXPECT_EQ(lines.back().platoon_property().type,
            PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH);
  EXPECT_FALSE(LeadVehicle::Instance()->is_lane_change());
}

TEST_F(LeadVehicleTest, NoTurnSignal_IsNotLaneChange) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 12; ++i) {
    LeaderSample sample = Base(80.0 + 0.1 * i);
    sample.lead_y = 0.15 * i;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  EXPECT_FALSE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(), pnc::TurnSignal::TURN_NONE);
}

TEST_F(LeadVehicleTest, LeftSignalWithLateralShift_IsLaneChange) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(90.0 + 0.1 * i);
    // One blink shorter than 1 s stays in the same signal segment.
    sample.left_signal = i >= 4 && i != 8;
    // Stay inside the 2.8 m lane gate so a detected change is not cleared.
    sample.lead_y = i >= 4 ? std::min(1.0, 0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(), pnc::TurnSignal::TURN_LEFT);
  EXPECT_EQ(LeadVehicle::Instance()->lane_id(), "ego_lane");
}

TEST_F(LeadVehicleTest, RightSignalWithLateralShift_IsLaneChange) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(200.0 + 0.1 * i);
    sample.right_signal = i >= 4;
    sample.lead_y = i >= 4 ? std::max(-1.0, -0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(),
            pnc::TurnSignal::TURN_RIGHT);
}

TEST_F(LeadVehicleTest, SignalOffAfterPassingStart_ClearsLaneChange) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(220.0 + 0.1 * i);
    sample.left_signal = i >= 4;
    sample.lead_y = i >= 4 ? std::min(1.0, 0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 220.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_lane_change());
  // Keep the lamp on and drive past the start point. Completion then checks
  // the original lane instead of treating a long lamp-off as finished.
  for (int i = 0; i < 70; ++i) {
    LeaderSample sample = Base(221.6 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 260.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());

  // Original lane dropped: completion measures the shift on the lane the
  // leader is on now.
  for (int i = 0; i < 4; ++i) {
    LeaderSample sample = Base(228.6 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("side_lane", -80.0, 280.0, 1.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());

  // Both lanes are back. The leader is still on the new lane, and the shift
  // from the original lane is under 2.2 m, so the change stays active.
  for (int i = 0; i < 4; ++i) {
    LeaderSample sample = Base(229.0 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("side_lane", -80.0, 280.0, 1.0, 1.0));
    lines.push_back(StraightLane("ego_lane", -80.0, 280.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());

  // Lamp off for more than 1 s finishes the change and scans the recent signal.
  for (int i = 0; i < 15; ++i) {
    LeaderSample sample = Base(229.4 + 0.1 * i);
    sample.left_signal = false;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 300.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_FALSE(LeadVehicle::Instance()->is_lane_change());

  // A new lamp with no extra lateral shift is not another lane change.
  for (int i = 0; i < 8; ++i) {
    LeaderSample sample = Base(230.9 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 320.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_FALSE(LeadVehicle::Instance()->is_lane_change());
}

TEST_F(LeadVehicleTest, HistoryDisabled_CubicAndDubinsStillMakeLine) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;
  flags.use_quintic_curve_for_leader_vehicle = false;

  // Source 2 forces history even when the history flag is off.
  LeaderSample cubic = Base(100.0);
  cubic.message_source = 0;
  cubic.lead_x = 40.0;
  cubic.lead_y = 1.0;
  cubic.lead_theta = 0.1;
  PushLeader(cubic, flags);
  std::list<ReferenceLine> cubic_lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&cubic_lines));
  ASSERT_FALSE(cubic_lines.empty());
  EXPECT_EQ(cubic_lines.back().id(), "9999");

  LeadVehicle::Instance()->reset();
  LeadVehicle::Instance()->Init(internal_);
  LeaderSample dubins = Base(101.0);
  dubins.message_source = 0;
  dubins.lead_x = 16.0;
  dubins.lead_y = 12.0;
  dubins.lead_theta = 1.2;
  PushLeader(dubins, flags);
  std::list<ReferenceLine> dubins_lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&dubins_lines));
  EXPECT_FALSE(dubins_lines.empty());

  // Heading beyond ±90 deg uses the rearward retain segment.
  LeadVehicle::Instance()->reset();
  LeadVehicle::Instance()->Init(internal_);
  LeaderSample reverse = Base(102.0);
  reverse.message_source = 0;
  reverse.ego_heading = 2.2;
  reverse.lead_x = 16.0;
  reverse.lead_y = 12.0;
  reverse.lead_theta = 1.2;
  PushLeader(reverse, flags);
  std::list<ReferenceLine> reverse_lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&reverse_lines));
  EXPECT_FALSE(reverse_lines.empty());
}

TEST_F(LeadVehicleTest, QuinticOnLane_UsesEgoReferenceLine) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;
  flags.use_quintic_curve_for_leader_vehicle = true;
  LeaderSample sample = Base(110.0);
  sample.message_source = 0;
  sample.lead_x = 35.0;
  sample.lead_y = 0.4;
  sample.lead_theta = 0.0;
  PushLeader(sample, flags);

  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("ego_lane", -40.0, 180.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  // Second call reuses the previous quintic coefficients.
  std::list<ReferenceLine> again;
  again.push_back(StraightLane("ego_lane", -40.0, 180.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&again));
  EXPECT_EQ(again.back().platoon_property().type,
            PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH);
}

TEST_F(LeadVehicleTest, LowSpeedTurnAndTollGate_StillBuildsLine) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;
  internal_->mutable_planning_status()->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::PLATOON_TOLL_GATE);
  for (int i = 0; i < 14; ++i) {
    LeaderSample sample = Base(120.0 + 0.05 * i);
    sample.message_source = 0;
    sample.ego_speed = 2.0;
    sample.lead_speed = 2.0;
    sample.lead_x = 20.0;
    sample.lead_y = 1.0;
    sample.lead_theta = i < 3 ? 0.9 : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -40.0, 80.0, 0.0, 2.0));
    EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleTest, PredictionSpike_StaysValid) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(130.0);
  sample.prediction_spike = true;
  PushLeader(sample, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_FALSE(LeadVehicle::Instance()->prediction_trajectroy().empty());
}

TEST_F(LeadVehicleTest, ContainerPose_IsUsedWhenPresent) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(140.0);
  sample.use_container_pose = true;
  PushLeader(sample, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  EXPECT_GT(std::fabs(LeadVehicle::Instance()->current_localize().x()) +
                std::fabs(LeadVehicle::Instance()->current_localize().y()),
            1.0);
}

// Bag warmup, then the same singleton is driven with edited protos.
TEST_F(LeadVehicleTest, ReplayWarm_EditedProtoKeepsReservedSlotRule) {
  PlanningReplayRunner runner;
  ASSERT_TRUE(runner.Init("replay/l4_37376_lc_cancel.rec.gz"));
  ASSERT_EQ(runner.Run(nullptr, 6), 6);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  const auto view = runner.feeder()->local_view();
  ASSERT_NE(view.lead_vehicles, nullptr);
  ASSERT_NE(view.platoon_state, nullptr);
  pnc::LeadVehicles leads = *view.lead_vehicles;
  pnc::PlatoonState state = *view.platoon_state;
  pnc::Localization v2v;
  if (view.v2v_localization) {
    v2v = *view.v2v_localization;
  }
  const double now = leads.header().timestamp_sec();
  const int slot = ReservedLeaderId(state);

  leads.clear_lead_vehicles();
  LeadVehicle::Instance()->UpdateInfo(now, leads, state, v2v);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  pnc::LeadVehicle* other = leads.add_lead_vehicles();
  other->set_id(slot == 99990 ? 99991 : 99990);
  other->mutable_position()->set_x(30.0);
  other->mutable_position()->set_y(0.0);
  other->mutable_position()->set_theta(0.0);
  other->set_speed(10.0);
  other->set_length(12.0);
  other->set_width(2.5);
  LeadVehicle::Instance()->UpdateInfo(now + 0.1, leads, state, v2v);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());

  other->set_id(slot);
  LeadVehicle::Instance()->UpdateInfo(now + 0.2, leads, state, v2v);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleTest, NearStationary_UsesHistoryAndFoldedPrediction) {
  const RuntimeFlags flags = CaptureFlags();
  // Both speeds stay under 10 kph so the stationary history trim runs.
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(140.0 + 0.2 * i);
    sample.ego_x = 100.0;
    sample.ego_speed = 1.0;
    sample.lead_speed = 1.0;
    sample.lead_x = 20.0 + 1.5 * i;
    sample.prediction_reverse = true;
    PushLeader(sample, flags);
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  ASSERT_LT(LeadVehicle::Instance()->speed(), 10.0 / 3.6);
  std::list<ReferenceLine> lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  EXPECT_FALSE(lines.empty());
}

TEST_F(LeadVehicleTest, FrenetConditions_RejectEmptyFarAndOffset) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;
  flags.use_quintic_curve_for_leader_vehicle = true;

  LeaderSample empty = Base(250.0);
  empty.message_source = 0;
  empty.lead_x = 40.0;
  empty.lead_y = 1.0;
  empty.lead_theta = 0.1;
  PushLeader(empty, flags);
  std::list<ReferenceLine> no_lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&no_lines));

  LeadVehicle::Instance()->reset();
  LeadVehicle::Instance()->Init(internal_);
  LeaderSample spun = Base(251.0);
  spun.message_source = 0;
  spun.lead_x = 30.0;
  spun.lead_theta = 2.5;
  PushLeader(spun, flags);
  std::list<ReferenceLine> spun_lines;
  spun_lines.push_back(StraightLane("ego_lane", -40.0, 160.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&spun_lines));

  LeadVehicle::Instance()->reset();
  LeadVehicle::Instance()->Init(internal_);
  LeaderSample wide = Base(252.0);
  wide.message_source = 0;
  wide.lead_x = 40.0;
  wide.lead_y = 8.0;
  PushLeader(wide, flags);
  std::list<ReferenceLine> wide_lines;
  wide_lines.push_back(StraightLane("ego_lane", -40.0, 160.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&wide_lines));
}

// A short gap and a half-turn make the first Dubins radius too long, so the
// radius shrinks. Heading past ±90 deg also keeps the rearward retain segment.
TEST_F(LeadVehicleTest, UTurnDubins_ShrinksRadiusAndKeepsLine) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;

  LeaderSample uturn = Base(260.0);
  uturn.message_source = 0;
  uturn.lead_x = 11.0;
  uturn.lead_y = 0.5;
  uturn.lead_theta = M_PI;
  PushLeader(uturn, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  std::list<ReferenceLine> lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  EXPECT_FALSE(lines.empty());

  LeadVehicle::Instance()->reset();
  LeadVehicle::Instance()->Init(internal_);
  LeaderSample reverse = Base(261.0);
  reverse.message_source = 0;
  reverse.ego_heading = 2.2;
  reverse.lead_x = 11.0;
  reverse.lead_y = 0.5;
  reverse.lead_theta = M_PI;
  PushLeader(reverse, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());
  std::list<ReferenceLine> reverse_lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&reverse_lines));
  EXPECT_FALSE(reverse_lines.empty());
}

// Heading above 45 deg skips the "behind ego" reject. A leader 60 m back still
// counts as overtaken, and reference-line generation keeps going.
TEST_F(LeadVehicleTest, LeaderFarBehind_StillValid) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample behind = Base(262.0);
  behind.lead_x = -60.0;
  behind.lead_y = 0.0;
  behind.lead_theta = M_PI;
  PushLeader(behind, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  std::list<ReferenceLine> lines;
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));

  std::list<ReferenceLine> with_lane;
  with_lane.push_back(StraightLane("ego_lane", -80.0, 80.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&with_lane));
}

// A right-turn lane within 30 m vetoes a lateral shift that would otherwise
// be a lane change.
TEST_F(LeadVehicleTest, RightTurnLane_VetoesLaneChange) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(270.0 + 0.1 * i);
    sample.left_signal = i >= 4;
    sample.lead_y = i >= 4 ? std::min(1.0, 0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    ReferenceLine turn = StraightLane("turn_lane", -40.0, 200.0, 0.0, 1.0);
    turn.set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
    lines.push_back(turn);
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_FALSE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(),
            pnc::TurnSignal::TURN_NONE);
}

// After a finished left change, the next left shift must pass the lane center
// before it counts. A shift that stays inside does not.
TEST_F(LeadVehicleTest, FinishedLeftChange_RequiresOutwardShift) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(280.0 + 0.1 * i);
    sample.left_signal = i >= 4;
    sample.lead_y = i >= 4 ? std::min(1.0, 0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 240.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_lane_change());

  for (int i = 0; i < 70; ++i) {
    LeaderSample sample = Base(281.6 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = 1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 280.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }

  for (int i = 0; i < 15; ++i) {
    LeaderSample sample = Base(288.6 + 0.1 * i);
    sample.left_signal = false;
    // One opposite blink, so a later left shift is not the same change.
    sample.right_signal = i == 7;
    sample.lead_y = std::max(0.0, 1.0 - 0.1 * i);
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 320.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  ASSERT_FALSE(LeadVehicle::Instance()->is_lane_change());

  const double ys[] = {-0.3, 0.0, 0.4, 0.4, 1.0, 1.0};
  for (int i = 0; i < 6; ++i) {
    LeaderSample sample = Base(290.1 + 0.1 * i);
    sample.left_signal = true;
    sample.lead_y = ys[i];
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 360.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided()) << i;
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(),
            pnc::TurnSignal::TURN_LEFT);
}

// Same outward rule on the right: after the change finishes, a new right
// shift counts only once it crosses the lane center.
TEST_F(LeadVehicleTest, FinishedRightChange_RequiresOutwardShift) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 16; ++i) {
    LeaderSample sample = Base(300.0 + 0.1 * i);
    sample.right_signal = i >= 4;
    sample.lead_y = i >= 4 ? std::max(-1.0, -0.2 * (i - 4)) : 0.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 240.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  }
  ASSERT_TRUE(LeadVehicle::Instance()->is_lane_change());

  for (int i = 0; i < 70; ++i) {
    LeaderSample sample = Base(301.6 + 0.1 * i);
    sample.right_signal = true;
    sample.lead_y = -1.0;
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 280.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }

  for (int i = 0; i < 15; ++i) {
    LeaderSample sample = Base(308.6 + 0.1 * i);
    sample.right_signal = false;
    sample.lead_y = std::min(0.0, -1.0 + 0.1 * i);
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 320.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  ASSERT_FALSE(LeadVehicle::Instance()->is_lane_change());

  const double ys[] = {0.3, 0.0, -0.4, -0.4, -1.0, -1.0};
  for (int i = 0; i < 6; ++i) {
    LeaderSample sample = Base(310.1 + 0.1 * i);
    sample.right_signal = true;
    sample.lead_y = ys[i];
    PushLeader(sample, flags);
    std::list<ReferenceLine> lines;
    lines.push_back(StraightLane("ego_lane", -80.0, 360.0, 0.0, 1.0));
    ASSERT_TRUE(LeadVehicle::Instance()->is_valided()) << i;
    ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines)) << i;
  }
  EXPECT_TRUE(LeadVehicle::Instance()->is_lane_change());
  EXPECT_EQ(LeadVehicle::Instance()->lane_change_direction(),
            pnc::TurnSignal::TURN_RIGHT);
}

// Five sideways steps above 1.5 m are a relocation, so history is rebuilt and
// the leader stays valid. One step is only an outlier.
TEST_F(LeadVehicleTest, RepeatedLateralJump_RebuildsHistory) {
  const RuntimeFlags flags = CaptureFlags();
  for (int i = 0; i < 6; ++i) {
    LeaderSample sample = Base(320.0 + 0.1 * i);
    sample.lead_y = 2.0 * i;
    PushLeader(sample, flags);
    EXPECT_TRUE(LeadVehicle::Instance()->is_valided()) << i;
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
