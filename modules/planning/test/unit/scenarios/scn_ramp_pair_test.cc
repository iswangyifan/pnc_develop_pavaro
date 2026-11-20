#include <cmath>
#include <limits>
#include <string>

#include "common/planning_gflags/planning_gflags.h"
#include "common/projection_tool/projection_tool.h"
#include "common/util/coordinate.h"
#include "gtest/gtest.h"
#include "support/scn2_view.h"
#include "support/scn_stage.h"

namespace deepway {
namespace planning {
namespace test {

// RampStage on a real left-lane frame. One side has no change point, the
// other has a close LEFT point so the near-stop branch runs.
class ScnRampPairTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(scn_.Warm(1)); }

  void Load() {
    LocalView captured;
    ASSERT_TRUE(
        Scn2View::Capture("replay/l4_45312_left_lane.rec.gz", 8, &captured));
    *scn_.view() = captured;
  }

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

  static void SetChangePoint(LocalView* view, double veh_x, double veh_y,
                             pnc::Routing::DirectionType direction) {
    VehicleToRouting(*view, &veh_x, &veh_y);
    view->routing->set_direction(direction);
    view->routing->mutable_change_point()->set_x(veh_x);
    view->routing->mutable_change_point()->set_y(veh_y);
  }

  // A point on the ego line, `ahead` metres past the tractor nose.
  static bool PointAhead(Frame* frame, double ahead, double* x, double* y) {
    auto cur = frame->GetCurrentReferenceLineInfo();
    if (!cur) {
      return false;
    }
    const auto& line = cur->reference_line();
    const double s = cur->tractor_sl_boundary().end_s() + ahead;
    if (!(s > 0.0 && s < line.length())) {
      return false;
    }
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(0.0);
    pnc::Vec2d xy;
    if (!line.SLToXY(sl, &xy)) {
      return false;
    }
    *x = xy.x();
    *y = xy.y();
    return true;
  }

  Stage::Status RunRamp() {
    auto stage = scn_.Open(pnc::StageType::RAMP_DEFAULT_STAGE);
    EXPECT_NE(stage, nullptr);
    return stage->Process(scn_.frame(), &trajectory_);
  }

  ScnStage scn_;
  DiscretizedTrajectory trajectory_;
};

TEST_F(ScnRampPairTest, NoChangePoint_ClearsAndPlans) {
  // Stored (0, 0) is the "no change point" sentinel. Do not convert it.
  Load();
  scn_.view()->routing->set_direction(pnc::Routing::FORWARD);
  scn_.view()->routing->mutable_change_point()->set_x(0.0);
  scn_.view()->routing->mutable_change_point()->set_y(0.0);
  ASSERT_TRUE(scn_.Build());
  EXPECT_EQ(scn_.frame()->DistToChangePoint(),
            std::numeric_limits<double>::max());
  EXPECT_EQ(RunRamp(), Stage::Status::PROCESSING);
}

TEST_F(ScnRampPairTest, CloseLeftPoint_PlansNearStop) {
  // A change point tens of metres ahead is inside the 500 m near window.
  Load();
  ASSERT_TRUE(scn_.Build());
  ASSERT_NE(scn_.frame()->GetLeftReferenceLineInfo(), nullptr);
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(PointAhead(scn_.frame(), 40.0, &x, &y));
  SetChangePoint(scn_.view(), x, y, pnc::Routing::LEFT);
  ASSERT_TRUE(scn_.Build());
  EXPECT_GE(scn_.frame()->LanesToChangePoint().size(), 2u);
  EXPECT_LT(scn_.frame()->DistToChangePoint(),
            FLAGS_ramp_near_distance_threshold);
  EXPECT_EQ(RunRamp(), Stage::Status::PROCESSING);
}

TEST_F(ScnRampPairTest, CloseRightPoint_PlansNearStopAndMultipleLanes) {
  // Right direction with a close change point exercises the RIGHT stop branch
  // and prioritizes multiple lanes when lane change succeeds.
  Load();
  ASSERT_TRUE(scn_.Build());
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(PointAhead(scn_.frame(), 40.0, &x, &y));
  SetChangePoint(scn_.view(), x, y, pnc::Routing::RIGHT);
  ASSERT_TRUE(scn_.Build());
  auto cur = scn_.frame()->GetCurrentReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  ScnStage::MutableLine(cur)->set_travel_direction(
      pnc::TravelDirection::IN_NEGATIVE_DIRECTION);
  if (auto right = scn_.frame()->GetRightReferenceLineInfo()) {
    ScnStage::MutableLine(right)->set_is_emergency_lane(false);
    ScnStage::MutableLine(right)->set_is_death_lane(false, 0.0);
  }
  ScnStage::PushObstaclesOffLanes(scn_.frame());
  EXPECT_EQ(RunRamp(), Stage::Status::PROCESSING);
}

TEST_F(ScnRampPairTest, FarLeftPoint_PlansFarWindowAndIgnorePrepare) {
  // A change point between 500 m and 2000 m hits the far window.
  Load();
  ASSERT_TRUE(scn_.Build());
  auto cur = scn_.frame()->GetCurrentReferenceLineInfo();
  auto left = scn_.frame()->GetLeftReferenceLineInfo();
  ASSERT_NE(cur, nullptr);
  ASSERT_NE(left, nullptr);
  // Extend the ego reference line so a point 800 m ahead is on the line.
  auto* line = ScnStage::MutableLine(cur);
  auto pts = line->reference_points();
  ASSERT_GE(pts.size(), 2u);
  const auto last = pts.back();
  const double theta = last.theta();
  for (int i = 1; i <= 80; ++i) {
    pnc::PathPoint pt = last;
    const double ds = 15.0 * i;
    pt.set_x(last.x() + ds * std::cos(theta));
    pt.set_y(last.y() + ds * std::sin(theta));
    pt.set_s(last.s() + ds);
    pts.push_back(pt);
  }
  line->set_path_points(pts);
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(PointAhead(scn_.frame(), 700.0, &x, &y));
  SetChangePoint(scn_.view(), x, y, pnc::Routing::LEFT);
  ASSERT_TRUE(scn_.Build());
  EXPECT_GT(scn_.frame()->DistToChangePoint(),
            FLAGS_ramp_near_distance_threshold);
  EXPECT_LT(scn_.frame()->DistToChangePoint(),
            FLAGS_ramp_in_distance_threshold);
  EXPECT_EQ(RunRamp(), Stage::Status::PROCESSING);
}

TEST_F(ScnRampPairTest, PastChangePoint_ClearsLanes) {
  // A change point behind the tractor gives a negative s_diff, which clears
  // LanesToChangePoint() when ego is already on the target lane.
  Load();
  ASSERT_TRUE(scn_.Build());
  double x = 0.0;
  double y = 0.0;
  ASSERT_TRUE(PointAhead(scn_.frame(), -15.0, &x, &y));
  SetChangePoint(scn_.view(), x, y, pnc::Routing::FORWARD);
  ASSERT_TRUE(scn_.Build());
  EXPECT_LT(scn_.frame()->DistToChangePoint(), 0.0);
  EXPECT_EQ(RunRamp(), Stage::Status::PROCESSING);
  EXPECT_TRUE(scn_.frame()->LanesToChangePoint().empty());
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
