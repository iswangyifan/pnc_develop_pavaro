#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "support/b_scene.h"
#include "support/planning_test_env.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace planning {
namespace test {

// Planning::Init (via BScene) already calls TaskFactory::Init. CreateTask
// returns the registered singleton, whose internal is not the snapshot one.
class TaskFactoryTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scene_.Init()); }

  static const std::vector<pnc::TaskType>& Registered() {
    static const std::vector<pnc::TaskType> kTypes = {
        pnc::LATERAL_SHIFT_DECIDER, pnc::LANE_BORROW_DECIDER,
        pnc::PATH_BOUND_DECIDER,    pnc::PATH_OPTIMIZER,
        pnc::PATH_DECIDER,          pnc::ST_GRAPH_DECIDER,
        pnc::SPEED_DECIDER,         pnc::SPEED_OPTIMIZER,
        pnc::EUDM,                  pnc::TRAJECTORY_OPTIMIZER,
        pnc::MULTI_CANDI_TRAJ_OPTIMIZER,
    };
    return kTypes;
  }

  BScene scene_;
};

TEST_F(TaskFactoryTest, RegisteredTypes_NameMatchesTaskType) {
  for (const pnc::TaskType type : Registered()) {
    pnc::TaskConfig config;
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(type, &config))
        << pnc::TaskType_Name(type);
    auto from_config = TaskFactory::CreateTask(config);
    ASSERT_NE(from_config, nullptr) << pnc::TaskType_Name(type);
    EXPECT_EQ(from_config->name(), pnc::TaskType_Name(type));

    auto from_type = TaskFactory::CreateTask(type);
    ASSERT_NE(from_type, nullptr) << pnc::TaskType_Name(type);
    EXPECT_EQ(from_type.get(), from_config.get());
    EXPECT_EQ(from_type->name(), pnc::TaskType_Name(type));
  }
}

TEST_F(TaskFactoryTest, UnknownType_ReturnsNull) {
  // Proto2's unset enum is the first value, LATERAL_SHIFT_DECIDER, which is registered.
  pnc::TaskConfig unset;
  auto from_unset = TaskFactory::CreateTask(unset);
  ASSERT_NE(from_unset, nullptr);
  EXPECT_EQ(from_unset->name(),
            pnc::TaskType_Name(pnc::LATERAL_SHIFT_DECIDER));

  EXPECT_EQ(TaskFactory::CreateTask(pnc::MPC_OPTIMIZER), nullptr);
  pnc::TaskConfig control;
  control.set_task_type(pnc::MPC_OPTIMIZER);
  EXPECT_EQ(TaskFactory::CreateTask(control), nullptr);
}

TEST_F(TaskFactoryTest, Reset_ProcessAgainOnEmptyRoad) {
  scene_.ClearObstacles();
  ASSERT_TRUE(scene_.Build());
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);

  auto bound = TaskFactory::CreateTask(pnc::PATH_BOUND_DECIDER);
  ASSERT_NE(bound, nullptr);
  bound->Reset();
  const bool bound_first = bound->Process(info, scene_.frame());
  bound->Reset();
  const bool bound_again = bound->Process(info, scene_.frame());
  EXPECT_TRUE(bound_first);
  EXPECT_EQ(bound_first, bound_again);

  auto optimizer = TaskFactory::CreateTask(pnc::PATH_OPTIMIZER);
  ASSERT_NE(optimizer, nullptr);
  EXPECT_EQ(optimizer->name(), pnc::TaskType_Name(pnc::PATH_OPTIMIZER));
  optimizer->Reset();
  const bool opt_first = optimizer->Process(info, scene_.frame());
  optimizer->Reset();
  const bool opt_again = optimizer->Process(info, scene_.frame());
  EXPECT_EQ(opt_first, opt_again);

  auto trajectory = TaskFactory::CreateTask(pnc::TRAJECTORY_OPTIMIZER);
  ASSERT_NE(trajectory, nullptr);
  EXPECT_EQ(trajectory->name(),
            pnc::TaskType_Name(pnc::TRAJECTORY_OPTIMIZER));
  trajectory->Reset();
  EXPECT_TRUE(trajectory->Process(scene_.frame()));
  trajectory->Reset();
  EXPECT_TRUE(trajectory->Process(scene_.frame()));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
