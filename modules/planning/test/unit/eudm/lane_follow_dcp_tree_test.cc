#include "tasks/deciders/eudm/dcp_tree/lane_follow_dcp_tree.h"

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/e2_scene.h"

namespace deepway {
namespace planning {
namespace test {

class LaneFollowDcpTreeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_TRUE(E2Scene::Warm(&scene_));
    E2Scene::UseLaneFollow(&scene_);
    config_ = E2Scene::EudmConfig(true).eudm_config().dcp_tree_config();
  }

  BScene scene_;
  DCPTreeConfig config_;
};

TEST_F(LaneFollowDcpTreeTest, EmptyTree_PruneFails) {
  LaneFollowDcpTree tree(config_, scene_.internal_ptr());
  EXPECT_FALSE(tree.Prune(scene_.frame()));
  EXPECT_TRUE(tree.action_sequences().empty());
}

TEST_F(LaneFollowDcpTreeTest, LaneKeepHistory_EmitsKeepSequence) {
  E2Scene::SeedOngoing(scene_.internal(), EudmLatAction::LANE_KEEPING, EudmLonAction::MODERATE);
  LaneFollowDcpTree tree(config_, scene_.internal_ptr());
  ASSERT_TRUE(tree.Generate(scene_.frame()));
  EXPECT_FALSE(tree.action_sequences().empty());
  bool keep = false;
  for (const auto& sequence : scene_.frame()->eudm_data()->action_sequences()) {
    if (sequence.main_lat_action() == EudmLatAction::LANE_KEEPING) {
      keep = true;
    }
  }
  EXPECT_TRUE(keep);
  EXPECT_TRUE(E2Scene::HasLat(*scene_.frame()->eudm_data(), EudmLatAction::LANE_KEEPING));
}

TEST_F(LaneFollowDcpTreeTest, RightChangeRequest_EmitsChangeAction) {
  // Ego lane "45" has a right neighbour. An ongoing right change that is not
  // yet complete must stay in the tree.
  E2Scene::SeedOngoing(scene_.internal(), EudmLatAction::LANE_CHANGE_RIGHT,
                       EudmLonAction::MODERATE);
  E2Scene::SeedLaneChangeStatus(scene_.internal(), EudmLaneChangeStatus::LANE_CHANGE_RIGHT,
                                "45", 0, "44", 1);
  LaneFollowDcpTree tree(config_, scene_.internal_ptr());
  ASSERT_TRUE(tree.Generate(scene_.frame()));
  EXPECT_TRUE(E2Scene::HasLat(*scene_.frame()->eudm_data(), EudmLatAction::LANE_CHANGE_RIGHT));
  EXPECT_EQ(scene_.status()->eudm_status().eudm_lane_change_statue().status(),
            EudmLaneChangeStatus::LANE_CHANGE_RIGHT);
}

TEST_F(LaneFollowDcpTreeTest, LeftChangeWithoutLeftLane_EmitsNoChange) {
  // The warmed ego lane is the leftmost, so a left change aborts to keep.
  E2Scene::SeedOngoing(scene_.internal(), EudmLatAction::LANE_CHANGE_LEFT,
                       EudmLonAction::MODERATE);
  LaneFollowDcpTree tree(config_, scene_.internal_ptr());
  ASSERT_TRUE(tree.Generate(scene_.frame()));
  EXPECT_FALSE(E2Scene::HasLat(*scene_.frame()->eudm_data(), EudmLatAction::LANE_CHANGE_LEFT));
  EXPECT_TRUE(E2Scene::HasLat(*scene_.frame()->eudm_data(), EudmLatAction::LANE_KEEPING));
}

TEST_F(LaneFollowDcpTreeTest, ChangeWithMissingLanes_AbortsToLaneKeep) {
  // Unknown pre/target lanes make the completion check succeed and clear the change.
  E2Scene::SeedOngoing(scene_.internal(), EudmLatAction::LANE_CHANGE_RIGHT,
                       EudmLonAction::MODERATE);
  E2Scene::SeedLaneChangeStatus(scene_.internal(), EudmLaneChangeStatus::LANE_CHANGE_RIGHT,
                                "missing-pre", 99, "missing-target", 98);
  LaneFollowDcpTree tree(config_, scene_.internal_ptr());
  ASSERT_TRUE(tree.Generate(scene_.frame()));
  EXPECT_EQ(scene_.status()->eudm_status().eudm_lane_change_statue().status(),
            EudmLaneChangeStatus::LANE_KEEP);
  EXPECT_FALSE(E2Scene::HasLat(*scene_.frame()->eudm_data(), EudmLatAction::LANE_CHANGE_RIGHT));
}

// Prune is public. The sequence store is protected, so a test subclass feeds
// a left change followed immediately by a right change.
class PruneFeed : public LaneFollowDcpTree {
 public:
  using LaneFollowDcpTree::LaneFollowDcpTree;
  void Feed(const std::vector<ActionSequence>& sequences) { action_sequences_ = sequences; }
};

TEST_F(LaneFollowDcpTreeTest, OppositeChange_IsPruned) {
  PruneFeed tree(config_, scene_.internal_ptr());
  const DcpAction left =
      tree.ConstructDcpAction(EudmLonAction::MODERATE, EudmLatAction::LANE_CHANGE_LEFT, 2.0);
  const DcpAction right =
      tree.ConstructDcpAction(EudmLonAction::MODERATE, EudmLatAction::LANE_CHANGE_RIGHT, 2.0);
  const DcpAction keep =
      tree.ConstructDcpAction(EudmLonAction::MODERATE, EudmLatAction::LANE_KEEPING, 2.0);
  tree.Feed({tree.ConstructActionSequence("45", EudmLonAction::MODERATE,
                                          EudmLatAction::LANE_CHANGE_LEFT,
                                          {left, right, right, right}),
             tree.ConstructActionSequence("45", EudmLonAction::MODERATE,
                                          EudmLatAction::LANE_KEEPING,
                                          {keep, keep, keep, keep})});
  ASSERT_TRUE(tree.Prune(scene_.frame()));
  ASSERT_EQ(tree.action_sequences().size(), 1u);
  EXPECT_EQ(tree.action_sequences().front().dcp_actions(1).lat_action(),
            EudmLatAction::LANE_KEEPING);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
