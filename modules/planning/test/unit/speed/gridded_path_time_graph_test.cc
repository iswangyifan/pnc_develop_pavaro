#include "tasks/deciders/speed_decider/gridded_path_time_graph.h"

#include <cmath>

#include "common/planning_gflags/planning_gflags.h"
#include "gtest/gtest.h"
#include "support/c_speed_helper.h"

namespace deepway {
namespace planning {
namespace test {

class GriddedPathTimeGraphTest : public ::testing::Test {
 protected:
  void SetUp() override {
    info_ = std::make_shared<ReferenceLineInfo>();
    info_->set_cruise_speed(10.0);
    init_point_.set_v(5.0);
    init_point_.set_a(0.0);
  }

  Obstacle* AddBlock(const std::string& id, int perception_id,
                     const STBoundary& boundary, double speed = 0.0) {
    Obstacle obstacle =
        CSpeedHelper::MakeObstacle(id, perception_id, 50.0, 0.0, speed);
    obstacle.set_st_boundary(boundary);
    return obstacles_.Add(id, obstacle);
  }

  bool Search(double path_length, double speed_limit, SpeedData* result) {
    SpeedLimit limit;
    limit.AppendSpeedLimit(0.0, speed_limit);
    limit.AppendSpeedLimit(path_length, speed_limit);
    std::vector<const STBoundary*> boundaries;
    std::vector<std::string> ids;
    for (const auto* obstacle : obstacles_.Items()) {
      boundaries.push_back(&obstacle->st_boundary());
      ids.push_back(obstacle->id());
    }
    st_graph_data_.LoadData(boundaries, init_point_, limit, ids,
                            info_->cruise_speed(), path_length);
    GriddedPathTimeGraph graph(st_graph_data_, obstacles_, init_point_, info_);
    return graph.Search(result);
  }

  static double MaxS(const SpeedData& data) {
    double max_s = 0.0;
    for (const auto& p : data) {
      max_s = std::max(max_s, p.s());
    }
    return max_s;
  }

  std::shared_ptr<ReferenceLineInfo> info_;
  pnc::TrajectoryPoint init_point_;
  IndexedObstacles obstacles_;
  StGraphData st_graph_data_;
};

TEST_F(GriddedPathTimeGraphTest, FreeRoadProfileIsMonotoneAndRespectsLimit) {
  SpeedData data;
  ASSERT_TRUE(Search(150.0, 10.0, &data));
  ASSERT_GE(data.size(), 2u);
  EXPECT_NEAR(data.front().s(), 0.0, 1e-9);
  EXPECT_NEAR(data.front().t(), 0.0, 1e-9);
  EXPECT_NEAR(data.front().v(), init_point_.v(), 1e-9);
  for (size_t i = 1; i < data.size(); ++i) {
    EXPECT_GE(data[i].s(), data[i - 1].s() - 1e-9);
    EXPECT_GT(data[i].t(), data[i - 1].t());
    // Average speed of each step stays under the limit (+1 km/h tolerance).
    EXPECT_LE((data[i].s() - data[i - 1].s()) / (data[i].t() - data[i - 1].t()),
              10.0 + 1.0 / 3.6 + 1e-6);
  }
  // Profile covers the full planning horizon.
  EXPECT_GE(data.back().t(), FLAGS_trajectory_time_length - 1e-6);
  // Free road: it should move forward.
  EXPECT_GT(data.back().s(), 20.0);
}

TEST_F(GriddedPathTimeGraphTest, ShortPathUsesDenseGridAndReachesPathEnd) {
  SpeedData data;
  ASSERT_TRUE(Search(8.0, 10.0, &data));
  EXPECT_NEAR(data.front().s(), 0.0, 1e-9);
  // 8 m at ~5-10 m/s is covered well within the horizon.
  EXPECT_GE(MaxS(data), 8.0 - 0.5);
  for (size_t i = 1; i < data.size(); ++i) {
    EXPECT_GE(data[i].s(), data[i - 1].s() - 1e-9);
  }
}

TEST_F(GriddedPathTimeGraphTest, WallAtOriginReturnsStandStillProfile) {
  AddBlock("wall", 1, CSpeedHelper::MakeBlock(0.0, 8.0, 0.0, 3.0, "wall",
                                              STBoundary::BoundaryType::STOP));
  SpeedData data;
  ASSERT_TRUE(Search(100.0, 10.0, &data));
  ASSERT_FALSE(data.empty());
  for (const auto& p : data) {
    EXPECT_DOUBLE_EQ(p.s(), 0.0);
  }
}

TEST_F(GriddedPathTimeGraphTest, KeepClearBoundaryDoesNotBlockSearch) {
  AddBlock("kc", 1, CSpeedHelper::MakeBlock(0.0, 8.0, 0.0, 3.0, "kc",
                                            STBoundary::BoundaryType::KEEP_CLEAR));
  SpeedData data;
  ASSERT_TRUE(Search(150.0, 10.0, &data));
  EXPECT_GT(MaxS(data), 5.0);
}

TEST_F(GriddedPathTimeGraphTest, StopWallAheadKeepsProfileBehindWall) {
  AddBlock("wall", 1, CSpeedHelper::MakeBlock(0.0, 8.0, 30.0, 34.0, "wall",
                                              STBoundary::BoundaryType::STOP));
  SpeedData data;
  ASSERT_TRUE(Search(150.0, 10.0, &data));
  // The profile must never enter the blocked region [30, 34].
  for (const auto& p : data) {
    EXPECT_LT(p.s(), 30.0 + 1e-6);
  }
}

TEST_F(GriddedPathTimeGraphTest, SlowerFollowTargetLimitsAdvance) {
  // Obstacle drives 3 m/s ahead: boundary from s=20 growing at 3 m/s.
  AddBlock("lead", 1,
           CSpeedHelper::MakeBoundary({{0.0, 20.0, 24.0},
                                       {4.0, 32.0, 36.0},
                                       {8.0, 44.0, 48.0}},
                                      "lead"),
           3.0);
  SpeedData data;
  ASSERT_TRUE(Search(150.0, 10.0, &data));
  for (const auto& p : data) {
    if (p.t() <= 8.0) {
      EXPECT_LT(p.s(), 20.0 + 3.0 * p.t() + 1e-6);
    }
  }
}

TEST_F(GriddedPathTimeGraphTest, FullyBlockedGraphFailsToFindProfile) {
  // A wall right ahead covering everything reachable in the first second.
  AddBlock("wall", 1, CSpeedHelper::MakeBlock(0.0, 8.0, 2.0, 140.0, "wall",
                                              STBoundary::BoundaryType::STOP));
  SpeedData data;
  EXPECT_FALSE(Search(150.0, 10.0, &data));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
