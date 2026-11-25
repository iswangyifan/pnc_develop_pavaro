#include "pnc_map/data_pool.h"

#include <memory>

#include "common/planning_gflags/planning_gflags.h"
#include "em_lane.pb.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class DataPoolTest : public ::testing::Test {
 protected:
  static std::shared_ptr<pnc::EmLanes> Lanes(int center_points) {
    auto lanes = std::make_shared<pnc::EmLanes>();
    lanes->mutable_em_pose()->set_x(1.0);
    lanes->mutable_em_pose()->set_y(2.0);
    lanes->mutable_em_pose()->set_theta(0.0);
    auto* lane = lanes->add_lane_info();
    lane->set_lane_id(1);
    for (int i = 0; i < center_points; ++i) {
      auto* pt = lane->add_pts_center();
      pt->set_x(static_cast<double>(i));
      pt->set_y(0.0);
    }
    return lanes;
  }
};

TEST_F(DataPoolTest, ReferenceLinesAndLaneQueue_StoreAndDropOldest) {
  auto* pool = DataPool::Instance();
  pool->clear();
  ReferenceLine line;
  pool->add_reference_line(line);
  EXPECT_EQ(pool->reference_lines().size(), 1u);
  pool->set_reference_lines({});
  EXPECT_TRUE(pool->reference_lines().empty());

  FLAGS_max_em_lanes_frames = 1;
  pool->push_em_lanes(Lanes(0));
  pool->push_em_lanes(Lanes(2));
  auto frames = pool->multi_frame_lanes();
  ASSERT_EQ(frames.size(), 1u);
  ASSERT_EQ(frames.front().size(), 1u);
  EXPECT_EQ(frames.front().front().size(), 2u);

  auto empty = std::make_shared<pnc::EmLanes>();
  pool->push_em_lanes(empty);
  EXPECT_EQ(pool->multi_frame_lanes().size(), 1u);
  pool->clear();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
