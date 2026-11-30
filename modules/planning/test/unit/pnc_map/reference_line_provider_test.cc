#include "pnc_map/reference_line_provider.h"

#include <cmath>
#include <list>
#include <memory>
#include <string>

#include "common/time/time.h"
#include "em_lane.pb.h"
#include "gtest/gtest.h"
#include "routing.pb.h"
#include "support/planning_replay_runner.h"
#include "support/planning_test_env.h"
#include "support/private_access.h"

namespace deepway {
namespace planning {
namespace test {

class ReferenceLineProviderTest : public ::testing::Test {
 protected:
  static constexpr const char* kRecord = "replay/l4_37376_lc_cancel.rec.gz";

  void SetUp() override {
    ASSERT_TRUE(runner_.Init(kRecord));
    ASSERT_EQ(runner_.Run(nullptr, 20), 20);
    em_lanes_ = std::make_shared<pnc::EmLanes>(
        *runner_.feeder()->local_view().em_lanes);
    routing_ = std::make_shared<pnc::Routing>(
        *runner_.feeder()->local_view().routing);
    ASSERT_GT(em_lanes_->lane_info_size(), 0);
    ASSERT_TRUE(provider_.Start());
  }

  static bool HasLaneCenter(const std::list<ReferenceLine>& lines) {
    for (const auto& line : lines) {
      if (line.platoon_property().type ==
              PlatooningRefLineProperty::LANE_CENTER_LINE &&
          line.reference_points().size() >= 2 && line.length() > 1.0) {
        return true;
      }
    }
    return false;
  }

  static void AddMarkPoint(pnc::HdmapLineMark* mark, double x, double y) {
    auto* pt = mark->add_pts_vehicle_coord();
    pt->set_x(x);
    pt->set_y(y);
    pt->set_z(0.0);
  }

  PlanningReplayRunner runner_;
  ReferenceLineProvider provider_;
  std::shared_ptr<pnc::EmLanes> em_lanes_;
  std::shared_ptr<pnc::Routing> routing_;
};

TEST_F(ReferenceLineProviderTest, ReplayFrame_YieldsCurrentLane) {
  std::list<ReferenceLine> lines;
  EXPECT_FALSE(provider_.CreateReferenceLines(routing_, em_lanes_, nullptr));
  EXPECT_FALSE(provider_.CreateReferenceLines(routing_, nullptr, &lines));
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, em_lanes_, &lines));
  EXPECT_TRUE(HasLaneCenter(lines));
  EXPECT_GE(provider_.time_delay_ms(), 0.0);

  // A header older than the em-lanes delay threshold skips lane building.
  auto stale = std::make_shared<pnc::EmLanes>(*em_lanes_);
  stale->mutable_header()->set_timestamp_sec(0.0);
  std::list<ReferenceLine> stale_lines;
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, stale, &stale_lines));
  EXPECT_FALSE(HasLaneCenter(stale_lines));
}

// Input: Routing message with no link ids and no lane ids, replay em_lanes.
// Expected: CreateReferenceLines returns false.
// Actual: returns true and still emits lane center lines. Routing is only
// used to mark matched / recommended lanes.
TEST_F(ReferenceLineProviderTest, DISABLED_EmptyRouting_ReturnsFalse) {
  auto empty = std::make_shared<pnc::Routing>();
  empty->mutable_header()->set_timestamp_sec(
      em_lanes_->header().timestamp_sec());
  std::list<ReferenceLine> lines;
  EXPECT_FALSE(provider_.CreateReferenceLines(empty, em_lanes_, &lines));
}

// Input: routing == nullptr and a replay frame that has lanes.
// Expected: CreateReferenceLines returns false.
// Actual: SetLaneProperties calls routing->link_ids_size() with no null
// check, so the call crashes instead of returning false.
TEST_F(ReferenceLineProviderTest, DISABLED_NullRouting_ReturnsFalse) {
  std::list<ReferenceLine> lines;
  EXPECT_FALSE(provider_.CreateReferenceLines(nullptr, em_lanes_, &lines));
}

TEST_F(ReferenceLineProviderTest, LaneMarksRoutingAndBoundary_BranchesRun) {
  auto broken = std::make_shared<pnc::EmLanes>(*em_lanes_);
  broken->mutable_lane_info(0)->set_leftline_id(-9999);
  std::list<ReferenceLine> lines;
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, broken, &lines));

  auto short_lane = std::make_shared<pnc::EmLanes>(*em_lanes_);
  auto* extra = short_lane->add_lane_info();
  extra->set_lane_id(4242);
  extra->set_leftline_id(em_lanes_->lane_info(0).leftline_id());
  extra->set_rightline_id(em_lanes_->lane_info(0).rightline_id());
  extra->set_lane_order(pnc::FIRST_LANE);
  extra->set_width(3.5);
  extra->add_pts_center()->set_x(0.0);
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, short_lane, &lines));

  auto turned = std::make_shared<pnc::EmLanes>(*em_lanes_);
  turned->mutable_lane_info(0)->set_lane_type(pnc::LAT_RIGHT_TURN_LANE);
  auto* unit = turned->mutable_lane_info(0)->add_hdmap_lane_data();
  unit->set_lane_id(101);
  unit->set_link_id(202);
  unit->set_lane_type(pnc::LAT_U_TURN_LANE);
  unit->set_max_speed_limit(60.0);
  unit->set_restricted_lane_type(pnc::RESTRICTED_LANE_TYPE_HOV);
  unit->set_travel_direction(pnc::IN_NEGATIVE_DIRECTION);
  unit->mutable_left_linemarking()->set_line_type(
      pnc::LBR_MARKING_SINGLE_SOLID_LINE);
  unit->mutable_right_linemarking()->set_line_type(
      pnc::LBR_MARKING_SINGLE_DASHED_LINE);
  const auto& center = em_lanes_->lane_info(0).pts_center(0);
  AddMarkPoint(unit->mutable_left_linemarking(), center.x(), center.y());
  AddMarkPoint(unit->mutable_left_linemarking(), center.x() + 5.0, center.y());
  AddMarkPoint(unit->mutable_right_linemarking(), center.x(), center.y() - 3.0);
  AddMarkPoint(unit->mutable_right_linemarking(), center.x() + 5.0,
               center.y() - 3.0);
  auto matched = std::make_shared<pnc::Routing>(*routing_);
  matched->add_lane_ids("101");
  matched->add_link_ids("202");
  ASSERT_TRUE(provider_.CreateReferenceLines(matched, turned, &lines));

  auto unmatched = std::make_shared<pnc::Routing>(*routing_);
  unmatched->add_lane_ids("not-this-lane");
  unmatched->add_link_ids("not-this-link");
  ASSERT_TRUE(provider_.CreateReferenceLines(unmatched, turned, &lines));

  auto invalid_mark = std::make_shared<pnc::EmLanes>(*em_lanes_);
  if (invalid_mark->lane_mark_size() > 0) {
    invalid_mark->mutable_lane_mark(0)->set_quality(pnc::MARKING_INVALID);
  }
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, invalid_mark, &lines));

  auto bounded = std::make_shared<pnc::EmLanes>(*em_lanes_);
  bounded->clear_left_road_boudary();
  bounded->clear_right_road_boudary();
  bounded->clear_left_road_boundary_types();
  bounded->clear_right_road_boundary_types();
  for (int i = 0; i < 4; ++i) {
    auto* left = bounded->add_left_road_boudary();
    left->set_x(2.0 * i);
    left->set_y(2.0);
    bounded->add_left_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_CURB);
    auto* right = bounded->add_right_road_boudary();
    right->set_x(2.0 * i);
    right->set_y(-2.0);
    bounded->add_right_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_BARRIER);
  }
  // A point that walks back along the previous segment is dropped.
  auto* fold = bounded->add_left_road_boudary();
  fold->set_x(2.0);
  fold->set_y(2.0);
  bounded->add_left_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_CURB);
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, bounded, &lines));

  // Type count that does not match the points, and a non-curb sample.
  auto mismatch = std::make_shared<pnc::EmLanes>(*bounded);
  mismatch->clear_left_road_boundary_types();
  mismatch->add_left_road_boundary_types(pnc::ROAD_BOUNDARY_TYPE_DITCH);
  ASSERT_TRUE(provider_.CreateReferenceLines(routing_, mismatch, &lines));
}

#define BIND_PROVIDER(Tag, Method, PtrType) \
  PLANNING_TEST_BIND_PRIVATE(Tag, ReferenceLineProvider, Method, PtrType)

using Point3Ds = google::protobuf::RepeatedPtrField<pnc::Point3D>;
using LaneMarks = google::protobuf::RepeatedPtrField<pnc::LaneMark>;
using LaneInfos = google::protobuf::RepeatedPtrField<pnc::LaneInfo>;
using PathPoints = std::vector<pnc::PathPoint>;
using Point2Ds = std::vector<pnc::Point2D>;
using RepeatedPoint2D = google::protobuf::RepeatedPtrField<pnc::Point2D>;
using Segments = std::vector<pnc::LineSegment2d>;

using ConstructFn = bool (ReferenceLineProvider::*)(const Point3Ds&, PathPoints*);
using PathXformFn = void (ReferenceLineProvider::*)(PathPoints*);
using PointXformFn = void (ReferenceLineProvider::*)(Point2Ds*);
using RepeatedXformFn = void (ReferenceLineProvider::*)(RepeatedPoint2D*);
using ProjectFn = double (ReferenceLineProvider::*)(double, double, const pnc::Point2D&,
                                                   const pnc::Point2D&);
using DistanceFn = void (ReferenceLineProvider::*)(double, double, const Segments&, double*);
using SmoothFn = bool (ReferenceLineProvider::*)(bool, bool, PathPoints*);
using TurnFn = bool (ReferenceLineProvider::*)(const pnc::LaneInfo&);
using MarkFn = bool (ReferenceLineProvider::*)(int, const LaneMarks&, pnc::LaneMark*);
using AdjacentFn = void (ReferenceLineProvider::*)(const pnc::LaneOrder&, const LaneInfos&,
                                                  std::string*, std::string*);
using RoadWidthFn = void (ReferenceLineProvider::*)(const pnc::LaneOrder&, const LaneInfos&,
                                                   double*, double*);

BIND_PROVIDER(ConstructTag, ConstructPathPoints, ConstructFn);
BIND_PROVIDER(PathXformTag, TransformCoordinate, PathXformFn);
BIND_PROVIDER(PointXformTag, TransformCoordinate, PointXformFn);
BIND_PROVIDER(RepeatedXformTag, TransformCoordinate, RepeatedXformFn);
BIND_PROVIDER(ProjectTag, ProjectionDistance, ProjectFn);
BIND_PROVIDER(DistanceTag, Distance, DistanceFn);
BIND_PROVIDER(SmoothTag, SmoothRefrenceLine, SmoothFn);
BIND_PROVIDER(RightTurnTag, IsRightTurnLane, TurnFn);
BIND_PROVIDER(UTurnTag, IsUTurnLane, TurnFn);
BIND_PROVIDER(LaneMarkTag, GetLaneMarkbyId, MarkFn);
BIND_PROVIDER(AdjacentTag, GetAdjacentLaneIdByOrder, AdjacentFn);
BIND_PROVIDER(RoadWidthTag, GetRoadWidth, RoadWidthFn);

TEST(ReferenceLineProviderHelperTest, PublicHelpers_CoverEarlyReturns) {
  ReferenceLineProvider provider;
  ASSERT_TRUE(provider.Start());
  provider.Stop();
  // time_delay_ms_ is only written at the end of CreateReferenceLines; a
  // Start alone leaves it uninitialized. Run one minimal pass so the metric
  // is defined before asserting on it. The lead singleton may still hold a
  // "valid" state from an earlier test in this process; reset it so the
  // leader-path branch does not run on stale data.
  LeadVehicle::Instance()->reset();
  {
    auto em_lanes = std::make_shared<pnc::EmLanes>();
    em_lanes->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    auto* lane = em_lanes->add_lane_info();
    lane->set_lane_id(1);
    lane->set_leftline_id(-1);
    lane->set_rightline_id(2);
    lane->set_lane_order(pnc::THIRD_LANE);
    lane->set_width(3.5);
    for (int i = 0; i <= 10; ++i) {
      auto* pt = lane->add_pts_center();
      pt->set_x(2.0 * i);
      pt->set_y(0.0);
      pt->set_z(0.0);
    }
    auto routing = std::make_shared<pnc::Routing>();
    routing->mutable_header()->set_timestamp_sec(pnc::Time::NowInSeconds());
    std::list<ReferenceLine> lines;
    EXPECT_TRUE(provider.CreateReferenceLines(routing, em_lanes, &lines));
  }
  EXPECT_GE(provider.time_delay_ms(), 0.0);

  auto construct = PrivateGet(ConstructTag{});
  auto path_xform = PrivateGet(PathXformTag{});
  auto point_xform = PrivateGet(PointXformTag{});
  auto repeated_xform = PrivateGet(RepeatedXformTag{});
  auto project = PrivateGet(ProjectTag{});
  auto distance_to = PrivateGet(DistanceTag{});
  auto smooth = PrivateGet(SmoothTag{});
  auto is_right = PrivateGet(RightTurnTag{});
  auto is_uturn = PrivateGet(UTurnTag{});
  auto lane_mark = PrivateGet(LaneMarkTag{});
  auto adjacent = PrivateGet(AdjacentTag{});
  auto road_width = PrivateGet(RoadWidthTag{});

  google::protobuf::RepeatedPtrField<pnc::Point3D> sparse;
  std::vector<pnc::PathPoint> path;
  EXPECT_FALSE((provider.*construct)(sparse, nullptr));
  EXPECT_FALSE((provider.*construct)(sparse, &path));
  auto* origin = sparse.Add();
  origin->set_x(0.0);
  origin->set_y(0.0);
  auto* duplicate = sparse.Add();
  duplicate->set_x(1e-6);
  duplicate->set_y(0.0);
  EXPECT_FALSE((provider.*construct)(sparse, &path));
  for (int i = 1; i <= 8; ++i) {
    auto* pt = sparse.Add();
    pt->set_x(static_cast<double>(i) * 2.0);
    pt->set_y(0.0);
  }
  ASSERT_TRUE((provider.*construct)(sparse, &path));
  EXPECT_GE(path.size(), 2u);
  (provider.*path_xform)(&path);
  std::vector<pnc::Point2D> points(2);
  points[0].set_x(1.0);
  points[0].set_y(2.0);
  points[1].set_x(3.0);
  points[1].set_y(4.0);
  (provider.*point_xform)(&points);
  google::protobuf::RepeatedPtrField<pnc::Point2D> repeated;
  repeated.Add()->set_x(1.0);
  repeated.Add()->set_y(1.0);
  (provider.*repeated_xform)(&repeated);

  pnc::Point2D p0;
  p0.set_x(0.0);
  p0.set_y(0.0);
  pnc::Point2D p1;
  p1.set_x(4.0);
  p1.set_y(0.0);
  EXPECT_NEAR((provider.*project)(2.0, 3.0, p0, p1), 3.0, 1e-6);
  double distance = 0.0;
  (provider.*distance_to)(2.0, 3.0, {}, &distance);
  EXPECT_TRUE(std::isinf(distance));
  pnc::LineSegment2d segment(pnc::Vec2d(0.0, 0.0), pnc::Vec2d(4.0, 0.0));
  (provider.*distance_to)(2.0, 3.0, {segment}, &distance);
  EXPECT_NEAR(distance, 3.0, 1e-6);

  std::vector<pnc::PathPoint> too_short(1);
  EXPECT_FALSE((provider.*smooth)(false, false, nullptr));
  EXPECT_FALSE((provider.*smooth)(true, false, &too_short));
  EXPECT_TRUE((provider.*smooth)(false, false, &path));
  EXPECT_TRUE((provider.*smooth)(true, true, &path));

  pnc::LaneInfo lane;
  EXPECT_FALSE((provider.*is_right)(lane));
  EXPECT_FALSE((provider.*is_uturn)(lane));
  lane.set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  EXPECT_TRUE((provider.*is_right)(lane));

  pnc::LaneInfo hdmap;
  auto* short_section = hdmap.add_hdmap_lane_data();
  short_section->set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  short_section->mutable_left_linemarking()->add_pts_vehicle_coord()->set_x(0.0);
  EXPECT_FALSE((provider.*is_right)(hdmap));
  EXPECT_FALSE((provider.*is_uturn)(hdmap));

  auto* far_section = hdmap.add_hdmap_lane_data();
  far_section->set_lane_type(pnc::LaneType::LAT_U_TURN_LANE);
  auto* far_left = far_section->mutable_left_linemarking();
  far_left->add_pts_vehicle_coord()->set_x(40.0);
  far_left->mutable_pts_vehicle_coord(0)->set_y(1.0);
  far_left->add_pts_vehicle_coord()->set_x(50.0);
  far_left->mutable_pts_vehicle_coord(1)->set_y(1.0);
  auto* far_right = far_section->mutable_right_linemarking();
  far_right->add_pts_vehicle_coord()->set_x(40.0);
  far_right->mutable_pts_vehicle_coord(0)->set_y(-1.0);
  far_right->add_pts_vehicle_coord()->set_x(50.0);
  far_right->mutable_pts_vehicle_coord(1)->set_y(-1.0);
  EXPECT_FALSE((provider.*is_uturn)(hdmap));

  auto* near_section = hdmap.add_hdmap_lane_data();
  near_section->set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  auto* near_left = near_section->mutable_left_linemarking();
  near_left->add_pts_vehicle_coord()->set_x(0.0);
  near_left->mutable_pts_vehicle_coord(0)->set_y(1.0);
  near_left->add_pts_vehicle_coord()->set_x(4.0);
  near_left->mutable_pts_vehicle_coord(1)->set_y(1.0);
  auto* near_right = near_section->mutable_right_linemarking();
  near_right->add_pts_vehicle_coord()->set_x(0.0);
  near_right->mutable_pts_vehicle_coord(0)->set_y(-1.0);
  near_right->add_pts_vehicle_coord()->set_x(4.0);
  near_right->mutable_pts_vehicle_coord(1)->set_y(-1.0);
  EXPECT_TRUE((provider.*is_right)(hdmap));

  google::protobuf::RepeatedPtrField<pnc::LaneMark> marks;
  pnc::LaneMark found;
  EXPECT_FALSE((provider.*lane_mark)(1, marks, &found));
  marks.Add()->set_id(7);
  EXPECT_TRUE((provider.*lane_mark)(7, marks, &found));
  EXPECT_EQ(found.id(), 7);

  google::protobuf::RepeatedPtrField<pnc::LaneInfo> infos;
  auto* left_lane = infos.Add();
  left_lane->set_lane_id(2);
  left_lane->set_lane_order(pnc::THIRD_LANE);
  left_lane->set_width(3.5);
  auto* ego_lane = infos.Add();
  ego_lane->set_lane_id(1);
  ego_lane->set_lane_order(pnc::SECOND_LANE);
  ego_lane->set_width(3.6);
  auto* right_lane = infos.Add();
  right_lane->set_lane_id(3);
  right_lane->set_lane_order(pnc::FIRST_LANE);
  right_lane->set_width(3.4);
  std::string left_id;
  std::string right_id;
  (provider.*adjacent)(pnc::SECOND_LANE, infos, &left_id, &right_id);
  EXPECT_EQ(left_id, "2");
  EXPECT_EQ(right_id, "3");
  (provider.*adjacent)(pnc::EIGHTH_LANE, infos, &left_id, &right_id);
  EXPECT_TRUE(left_id.empty());
  EXPECT_TRUE(right_id.empty());
  double left_width = 0.0;
  double right_width = 0.0;
  (provider.*road_width)(pnc::SECOND_LANE, infos, &left_width, &right_width);
  EXPECT_GT(left_width, 0.0);
  EXPECT_GT(right_width, 0.0);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
