#include <string>

#include "common/file/file.h"
#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "scenarios/common/lane_decider.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// Ramp LaneDecider::Process(target_lane_id) : reachable neighbor versus not.
class LaneDeciderRampPairTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(scn_.Warm(6));
    ASSERT_TRUE(pnc::File::GetProtoConfig<LaneDeciderConfig>(
        FLAGS_lane_decider_default_config_file, &config_));
    config_.set_ignore_lane_change_space_check(true);
    config_.set_curv_radius_thr(1.0);
    config_.set_enable_lane_change_speed_decider(false);
    ASSERT_TRUE(scn_.Build());
    current_ = scn_.frame()->GetCurrentReferenceLineInfo();
    left_ = scn_.frame()->GetLeftReferenceLineInfo();
    right_ = scn_.frame()->GetRightReferenceLineInfo();
    ASSERT_NE(current_, nullptr);
    ASSERT_NE(right_, nullptr);
  }

  void AllowMarks() {
    ScnStage::MutableLine(current_)->set_travel_direction(
        pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  }

  void ArmFollow() {
    auto* status = scn_.internal()
                       ->mutable_planning_status()
                       ->mutable_lane_change_status();
    status->set_status(LaneChangeStatus::LANE_FOLLOW);
    status->set_timestamp(0.0);
  }

  LaneChangeStatus::Status Status() {
    return scn_.internal()->planning_status().lane_change_status().status();
  }

  bool Run(const std::string& target, bool ignore_prepare) {
    auto internal = scn_.internal();
    LaneDecider decider(config_, internal);
    return decider.Process(target, scn_.frame(), &ignore_prepare);
  }

  ScnStage scn_;
  LaneDeciderConfig config_;
  std::shared_ptr<ReferenceLineInfo> current_;
  std::shared_ptr<ReferenceLineInfo> left_;
  std::shared_ptr<ReferenceLineInfo> right_;
};

TEST_F(LaneDeciderRampPairTest, TargetUnreachable_StaysFollow) {
  // A target that is neither neighbor is not a ramp change.
  ArmFollow();
  EXPECT_TRUE(Run("not-a-lane", false));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderRampPairTest, TargetRightOpen_GoesToChange) {
  // The right id is reachable and the lane type allows the change.
  AllowMarks();
  ScnStage::MutableLine(right_)->set_is_emergency_lane(false);
  ArmFollow();
  EXPECT_TRUE(Run(right_->reference_line().id(), false));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(LaneDeciderRampPairTest, TargetRightEmergency_StaysFollow) {
  // An emergency right lane fails the lane-type check.
  AllowMarks();
  ScnStage::MutableLine(right_)->set_is_emergency_lane(true);
  ArmFollow();
  EXPECT_TRUE(Run(right_->reference_line().id(), false));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

TEST_F(LaneDeciderRampPairTest, TargetLeftOpen_GoesToChange) {
  // Promote a neighbor so the left id exists, then accept that change.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  ASSERT_TRUE(scn_.Build());
  current_ = scn_.frame()->GetCurrentReferenceLineInfo();
  left_ = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left_, nullptr);
  ASSERT_EQ(scn_.frame()->GetRightReferenceLineInfo(), nullptr);
  AllowMarks();
  ScnStage::MutableLine(left_)->set_is_emergency_lane(false);
  ScnStage::MutableLine(left_)->set_is_death_lane(false, 0.0);
  ArmFollow();
  EXPECT_TRUE(Run(left_->reference_line().id(), false));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_CHANGE);
}

TEST_F(LaneDeciderRampPairTest, TargetLeftEmergency_StaysFollow) {
  // The same left neighbor marked emergency is refused.
  ASSERT_TRUE(ScnStage::PromoteNearestRightToLeft(scn_.view()));
  ASSERT_TRUE(scn_.Build());
  current_ = scn_.frame()->GetCurrentReferenceLineInfo();
  left_ = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(left_, nullptr);
  AllowMarks();
  ScnStage::MutableLine(left_)->set_is_emergency_lane(true);
  ArmFollow();
  EXPECT_TRUE(Run(left_->reference_line().id(), false));
  EXPECT_EQ(Status(), LaneChangeStatus::LANE_FOLLOW);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
