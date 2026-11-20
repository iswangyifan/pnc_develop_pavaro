#include "tasks/deciders/path_decider/path_decider.h"

#include "platoon/lead_vehicle.h"
#include "support/pipe_replay.h"

namespace deepway {
namespace planning {
namespace test {

// PathDecider on a warmed frame. Short paths grow an end wall; the follow
// stage skips a static box past the leader, toll and emergency-stop do not.
class PipePathDecide : public PipeTask {
 protected:
  bool Run() {
    if (!Load(pnc::PATH_DECIDER)) {
      return false;
    }
    PathDecider decider(config_, snapshot_.internal());
    return decider.Process(Current(), snapshot_.frame());
  }

  // Fallback label takes the stop branch for a box that straddles the path.
  bool PlaceBeyondLeader(int id, double* lateral) {
    if (!LeadVehicle::Instance()->is_valided() ||
        LeadVehicle::Instance()->obstacle_ptr() == nullptr) {
      return false;
    }
    auto info = Current();
    SLBoundary leader_sl;
    if (!info->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &leader_sl)) {
      return false;
    }
    *lateral = 0.5 * (leader_sl.start_l() + leader_sl.end_l());
    const double at_s = leader_sl.end_s() + 20.0;
    if (!(at_s < info->reference_line().length() - 5.0)) {
      return false;
    }
    return PutBox(at_s, *lateral, id, 4.5, 2.0);
  }
};

class TollStopDecide : public PipePathDecide {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeTollStop)); }
};

class EstopApproachDecide : public PipePathDecide {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeEstopApproach)); }
};

class FollowDecide : public PipePathDecide {
 protected:
  void SetUp() override { ASSERT_TRUE(OpenClip(kPipeFollow)); }
};

TEST_F(TollStopDecide, ShortPath_AddsStopWall) {
  ASSERT_TRUE(Load(pnc::PATH_DECIDER));
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  const double ego_s = EgoS(*Current());
  ASSERT_GT(Current()->reference_line().length(), ego_s + threshold);
  SetFrenetSpan(Current().get(), ego_s, ego_s + threshold * 0.5);
  ASSERT_TRUE(Run());
  EXPECT_TRUE(HasStopWall(*Current(), "8000000"));
}

TEST_F(TollStopDecide, LongPath_HasNoStopWall) {
  ASSERT_TRUE(Load(pnc::PATH_DECIDER));
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  const double ego_s = EgoS(*Current());
  SetFrenetSpan(Current().get(), ego_s, ego_s + threshold + 30.0);
  ASSERT_TRUE(Run());
  EXPECT_FALSE(HasStopWall(*Current(), "8000000"));
}

// Toll-gate OCC block still asks for a path-end wall. A plain vehicle block
// on the emergency-stop frame does not.
TEST_F(TollStopDecide, OccBlock_StillAddsPathEndStop) {
  ASSERT_TRUE(Load(pnc::PATH_DECIDER));
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  const double ego_s = EgoS(*Current());
  ASSERT_TRUE(PutOcc(ego_s + 15.0, 1.5, 4.0, 1.2));
  SetFrenetSpan(Current().get(), EgoS(*Current()), EgoS(*Current()) + threshold * 0.5);
  Current()->SetBlockingObstacle("occ_0");
  const Obstacle* blocking = Current()->GetBlockingObstacle();
  ASSERT_NE(blocking, nullptr);
  ASSERT_TRUE(blocking->is_occ());
  ASSERT_TRUE(Run());
  EXPECT_TRUE(HasStopWall(*Current(), "8000000"));
}

TEST_F(EstopApproachDecide, ShortPath_AddsStopWall) {
  ASSERT_TRUE(Load(pnc::PATH_DECIDER));
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  const double ego_s = EgoS(*Current());
  SetFrenetSpan(Current().get(), ego_s, ego_s + threshold * 0.5);
  ASSERT_TRUE(Run());
  EXPECT_TRUE(HasStopWall(*Current(), "8000000"));
}

TEST_F(EstopApproachDecide, VehicleBlock_SkipsPathEndStop) {
  ASSERT_TRUE(Load(pnc::PATH_DECIDER));
  const double threshold = config_.path_decider_config().short_path_length_threshold();
  const double ego_s = EgoS(*Current());
  ASSERT_TRUE(PutBox(ego_s + 20.0, 0.0, 761, 4.5, 2.0));
  SetFrenetSpan(Current().get(), EgoS(*Current()), EgoS(*Current()) + threshold * 0.5);
  Current()->SetBlockingObstacle("761");
  const Obstacle* blocking = Current()->GetBlockingObstacle();
  ASSERT_NE(blocking, nullptr);
  ASSERT_FALSE(blocking->is_occ());
  ASSERT_TRUE(Run());
  EXPECT_FALSE(HasStopWall(*Current(), "8000000"));
}

TEST_F(FollowDecide, BoxBeyondLeader_IsIgnored) {
  double lateral = 0.0;
  ASSERT_TRUE(PlaceBeyondLeader(762, &lateral));
  ASSERT_TRUE(InstallCenterline(Current().get(), 120.0, lateral));
  Current()->mutable_path_data()->set_label("fallback");
  ASSERT_TRUE(Run());
  const Obstacle* obstacle = Find("762");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_FALSE(obstacle->longitudinal_decision().has_stop());
}

TEST_F(EstopApproachDecide, BoxBeyondLeader_GetsStop) {
  double lateral = 0.0;
  ASSERT_TRUE(PlaceBeyondLeader(763, &lateral));
  ASSERT_TRUE(InstallCenterline(Current().get(), 120.0, lateral));
  Current()->mutable_path_data()->set_label("fallback");
  ASSERT_TRUE(Run());
  const Obstacle* obstacle = Find("763");
  ASSERT_NE(obstacle, nullptr);
  EXPECT_TRUE(obstacle->longitudinal_decision().has_stop());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
