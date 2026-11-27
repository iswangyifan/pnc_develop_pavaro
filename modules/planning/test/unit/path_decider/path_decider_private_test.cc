/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/path_decider/path_decider.h"

#include <cmath>
#include <memory>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/projection_tool/projection_tool.h"
#include "common/util/coordinate.h"
#include "patterns/pattern_fsm.h"
#include "support/private_access.h"
#include "unit/path_bound/path_bound_fixture.h"

namespace deepway {
namespace planning {
namespace test {

PLANNING_TEST_BIND_PRIVATE(
    PathDeciderBuildStopTag, PathDecider, BuildStopDecision,
    int (PathDecider::*)(const std::string&, const double, const double,
                         const ObstacleStopType&, Frame*,
                         std::shared_ptr<ReferenceLineInfo>));
PLANNING_TEST_BIND_PRIVATE(
    PathDeciderStaticDecisionTag, PathDecider, MakeStaticObstacleDecision,
    bool (PathDecider::*)(const PathData&, const std::string&,
                          PathDecision*));
PLANNING_TEST_BIND_PRIVATE(
    PathDeciderLeaderStopTag, PathDecider, MakeLeaderStopDecision,
    bool (PathDecider::*)(const PathData&, const double&));
PLANNING_TEST_BIND_PRIVATE(
    PathDeciderPathEndStopTag, PathDecider, AddPathEndStop,
    int (PathDecider::*)(Frame*, std::shared_ptr<ReferenceLineInfo>));
PLANNING_TEST_BIND_PRIVATE(
    PathDeciderDestinationStopTag, PathDecider, AddDestinationStop,
    int (PathDecider::*)(Frame*, std::shared_ptr<ReferenceLineInfo>));
PLANNING_TEST_BIND_PRIVATE(
    PathDeciderRefEndStopTag, PathDecider, AddReferencelineEndStop,
    int (PathDecider::*)(Frame*, std::shared_ptr<ReferenceLineInfo>));
PLANNING_TEST_BIND_PRIVATE(PathDeciderPatternTypeTag, PatternFsm,
                           pattern_type_, PatternType PatternFsm::*);

class PathDeciderPrivateTest : public PathBoundFixture {
 protected:
  void SetUp() override {
    PathBoundFixture::SetUp();
    ASSERT_TRUE(PlanningTestEnv::DefaultTaskConfig(pnc::PATH_DECIDER,
                                                   &decider_config_));
  }

  // Inverse of Frame::DestinationConvert: vehicle frame -> routing frame.
  static void VehicleToRouting(const LocalView& view, double* x, double* y) {
    if (FLAGS_use_utm_coordinate) {
      return;
    }
    double utm_x = 0.0;
    double utm_y = 0.0;
    ProjectionTool::convert_lonlat2utm(view.localization->longitude(),
                                       view.localization->latitude(), utm_x,
                                       utm_y);
    const double heading = view.localization->gloal_localize().theta();
    pnc::TransformVehicleToLocalCoord(utm_x, utm_y, heading, x, y);
  }

  static void SetDestinationVehicle(LocalView* view, double veh_x,
                                    double veh_y) {
    view->routing->set_valid(true);
    VehicleToRouting(*view, &veh_x, &veh_y);
    view->routing->mutable_destination()->set_x(veh_x);
    view->routing->mutable_destination()->set_y(veh_y);
  }

  pnc::TaskConfig decider_config_;
};

TEST_F(PathDeciderPrivateTest, BuildStopDecisionRejectsOffLineS) {
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  PathDecider decider(decider_config_, scene_.internal_ptr());
  auto build = PrivateGet(PathDeciderBuildStopTag{});
  EXPECT_EQ((decider.*build)("private_stop", -1.0, 0.0,
                             ObstacleStopType::OTHER, scene_.frame(), info),
            0);
  EXPECT_EQ((decider.*build)("private_stop",
                             info->reference_line().length() + 1.0, 0.0,
                             ObstacleStopType::OTHER, scene_.frame(), info),
            0);
}

TEST_F(PathDeciderPrivateTest, NullPathDecisionRejected) {
  Build();
  PathDecider decider(decider_config_, scene_.internal_ptr());
  PathData path;
  EXPECT_FALSE((decider.*PrivateGet(PathDeciderStaticDecisionTag{}))(
      path, "", nullptr));
}

TEST_F(PathDeciderPrivateTest, EmptyFrenetPathLeaderStopRejected) {
  Build();
  PathDecider decider(decider_config_, scene_.internal_ptr());
  PathData path;
  EXPECT_FALSE((decider.*PrivateGet(PathDeciderLeaderStopTag{}))(path, 0.0));
}

TEST_F(PathDeciderPrivateTest, EmptyFrenetPathEndStopNoWall) {
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  info->mutable_path_data()->set_frenet_points({});
  ASSERT_FALSE(scene_.frame()->is_near_destination());
  PathDecider decider(decider_config_, scene_.internal_ptr());
  EXPECT_EQ((decider.*PrivateGet(PathDeciderPathEndStopTag{}))(scene_.frame(),
                                                               info),
            0);
}

TEST_F(PathDeciderPrivateTest, EmptyReferenceLineEndStopNoWall) {
  Build();
  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_FALSE(scene_.frame()->is_near_destination());
  BScene::MutableLine(info)->set_path_points({});
  PathDecider decider(decider_config_, scene_.internal_ptr());
  EXPECT_EQ((decider.*PrivateGet(PathDeciderRefEndStopTag{}))(scene_.frame(),
                                                               info),
            0);
}

TEST_F(PathDeciderPrivateTest, NearDestinationAddsDestinationStop) {
  Build();
  auto first = scene_.Line("45");
  ASSERT_NE(first, nullptr);
  const double ego_s = EgoS();
  const auto near_point = first->reference_line().GetReferencePoint(ego_s + 30.0);
  double left = 5.0;
  double right = 5.0;
  first->reference_line().GetRoadWidth(ego_s + 30.0, &left, &right);
  const double outside_offset = std::max(left, 5.0) + 10.0;
  const double out_x =
      near_point.x() - std::sin(near_point.theta()) * outside_offset;
  const double out_y =
      near_point.y() + std::cos(near_point.theta()) * outside_offset;

  auto* view = scene_.local_view();
  // Clear the latch with an off-road destination, then approach it.
  SetDestinationVehicle(view, out_x, out_y);
  ASSERT_TRUE(scene_.Build());
  view->routing->set_valid(false);
  ASSERT_TRUE(scene_.Build());
  SetDestinationVehicle(view, near_point.x(), near_point.y());
  ASSERT_TRUE(scene_.Build());
  SetDestinationVehicle(view, out_x, out_y);
  ASSERT_TRUE(scene_.Build());
  SetDestinationVehicle(view, near_point.x(), near_point.y());
  ASSERT_TRUE(scene_.Build());

  auto info = scene_.Line("45");
  ASSERT_NE(info, nullptr);
  ASSERT_TRUE(scene_.frame()->is_near_destination());
  // The replay warm-up may have latched PLATOON; force AUTONOMY.
  (PatternFsm::Instance()->*PrivateGet(PathDeciderPatternTypeTag{})) =
      PatternType::AUTONOMY;
  PathDecider decider(decider_config_, scene_.internal_ptr());
  EXPECT_EQ((decider.*PrivateGet(PathDeciderDestinationStopTag{}))(
                scene_.frame(), info),
            0);
  const std::string wall_id = "8100000" + info->reference_line().id();
  const Obstacle* wall = info->path_decision()->Find(wall_id);
  ASSERT_NE(wall, nullptr);
  ASSERT_TRUE(wall->longitudinal_decision().has_stop());
  EXPECT_EQ(wall->longitudinal_decision().stop().obstacle_stop_type(),
            ObstacleStopType::DESTINATION);
  EXPECT_DOUBLE_EQ(wall->longitudinal_decision().stop().distance_m(), 70.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway