/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <list>
#include <string>

#include "common/interface/ros/slave_topic.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon/lead_vehicle.h"
#include "support/plt_platoon_fixture.h"

namespace deepway {
namespace planning {
namespace test {

class LeadVehicleRobustnessTest : public PlatoonFixture {
 protected:
  static LeaderSample Base(double t) {
    LeaderSample sample;
    sample.t = t;
    sample.ego_x = 100.0;
    sample.ego_y = 0.0;
    sample.lead_x = 30.0;
    sample.lead_y = 0.0;
    return sample;
  }

  class SlaveBoardGuard {
   public:
    explicit SlaveBoardGuard(bool slave) {
      saved_ = pnc::IsSlaveBoard();
      pnc::SetSlaveBoard(slave);
    }
    ~SlaveBoardGuard() { pnc::SetSlaveBoard(saved_); }

   private:
    bool saved_ = false;
  };
};

TEST_F(LeadVehicleRobustnessTest, SlaveBoardStaleLocalizationFallsBackToEgo) {
  SlaveBoardGuard guard(true);
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(10.0);
  sample.has_localization_pose = true;
  sample.localization_pose_x = 150.0;
  sample.localization_pose_y = 0.0;
  PushLeader(sample, flags);

  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
  // The stale pose is discarded, so the leader is reconstructed from ego
  // (100 + 30 - 0.52), not from the provided 150 pose.
  EXPECT_NEAR(LeadVehicle::Instance()->current_localize().x(), 129.5, 1.0);
  EXPECT_NEAR(LeadVehicle::Instance()->current_localize().y(), 0.0, 1.0);
}

TEST_F(LeadVehicleRobustnessTest, LocalizationPoseZeroUsesEgo) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(11.0);
  sample.has_localization_pose = true;
  sample.localization_pose_x = 0.0;
  sample.localization_pose_y = 0.0;
  PushLeader(sample, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleRobustnessTest, MissingHeaderTimestampResets) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(12.0);
  sample.with_header_timestamp = false;
  PushLeader(sample, flags);
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleRobustnessTest, LeaderBehindAtLegalDistanceBoundary) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(13.0);
  sample.message_source = 1;
  sample.perception_id = 4;
  sample.ego_x = 100.0;
  sample.ego_y = 0.0;
  sample.lead_x = 7.1;
  sample.lead_y = 0.0;
  sample.lead_theta = 0.0;
  PushLeader(sample, flags);
  // Distance 7.1 m passes the 7.0 m gate but the rear axle is still behind the
  // wheelbase + front overhang threshold (7.196 m).
  EXPECT_FALSE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleRobustnessTest, V2vSentinelAccelerationIsMarkedLost) {
  const RuntimeFlags flags = CaptureFlags();
  LeaderSample sample = Base(14.0);
  sample.lead_acc = -99.0;
  sample.with_v2v = true;
  sample.v2v_acc = -2.0;
  sample.v2v_speed = 10.0;
  PushLeader(sample, flags);
  EXPECT_TRUE(LeadVehicle::Instance()->is_v2v_lost());
  EXPECT_TRUE(LeadVehicle::Instance()->is_valided());
}

TEST_F(LeadVehicleRobustnessTest, EmptyAndFarReferenceLinesAreSkipped) {
  RuntimeFlags flags = CaptureFlags();
  // The quintic path enters FindEgoReferenceLine, which has its own
  // empty/out-of-range guards for the same degenerate line list.
  flags.use_quintic_curve_for_leader_vehicle = true;
  LeaderSample sample = Base(15.0);
  PushLeader(sample, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  std::list<ReferenceLine> lines;
  ReferenceLine empty_line;
  empty_line.set_id("empty");
  lines.push_back(empty_line);
  lines.push_back(StraightLane("far", 200.0, 300.0, 0.0, 1.0));
  lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
  ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  EXPECT_EQ(LeadVehicle::Instance()->lane_id(), "ego_lane");
}

TEST_F(LeadVehicleRobustnessTest, LaneHysteresisKeepsPreviousLane) {
  const RuntimeFlags flags = CaptureFlags();
  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("lane0", -30.0, 160.0, 0.0, 1.0));
  lines.push_back(StraightLane("lane1", -30.0, 160.0, 0.4, 1.0));

  LeaderSample first = Base(16.0);
  PushLeader(first, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  ASSERT_EQ(LeadVehicle::Instance()->lane_id(), "lane0");

  LeaderSample second = Base(16.1);
  second.lead_y = 0.28;
  PushLeader(second, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
  // lane1 is closer (0.12 m), but lane0 is only 0.28 m away, inside the 0.2 m
  // switch hysteresis, so the previous lane is kept.
  EXPECT_EQ(LeadVehicle::Instance()->lane_id(), "lane0");
}

TEST_F(LeadVehicleRobustnessTest, Source2UsesHistoryWhenFlagOff) {
  RuntimeFlags flags = CaptureFlags();
  flags.use_leader_history_data = false;
  LeaderSample sample = Base(17.0);
  sample.message_source = 2;
  PushLeader(sample, flags);
  ASSERT_TRUE(LeadVehicle::Instance()->is_valided());

  std::list<ReferenceLine> lines;
  lines.push_back(StraightLane("ego_lane", -30.0, 160.0, 0.0, 1.0));
  EXPECT_TRUE(LeadVehicle::Instance()->GenerateReferenceLine(&lines));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway