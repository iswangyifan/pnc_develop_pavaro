#include "pnc_map/reference_line.h"

#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "support/a_map_geometry.h"

namespace deepway {
namespace planning {
namespace test {

class ReferenceLineTest : public ::testing::Test {
 protected:
  static ReferenceLine MakeStraight(int count = 21, double step = 1.0) {
    ReferenceLine line;
    line.set_path_points(MapGeometry::Straight(count, step));
    line.set_id("1");
    line.set_lane_width(3.8);
    line.set_left_road_width(7.0);
    line.set_right_road_width(7.0);
    line.set_max_speed_limit(20.0);
    line.set_min_speed_limit(0.0);
    return line;
  }

  static pnc::SLPoint SL(double s, double l) {
    pnc::SLPoint sl;
    sl.set_s(s);
    sl.set_l(l);
    return sl;
  }

  static planning::SLBoundary BoxSL(double start_s, double end_s,
                                    double start_l, double end_l) {
    planning::SLBoundary box;
    box.set_start_s(start_s);
    box.set_end_s(end_s);
    box.set_start_l(start_l);
    box.set_end_l(end_l);
    return box;
  }
};

TEST_F(ReferenceLineTest, StraightLine_SlXyRoundTripWithinTolerance) {
  const ReferenceLine line = MakeStraight();
  const pnc::Vec2d xy(10.0, 0.4);
  pnc::SLPoint sl;
  ASSERT_TRUE(line.XYToSL(xy, &sl));
  EXPECT_NEAR(sl.s(), 10.0, 1e-2);
  EXPECT_NEAR(sl.l(), 0.4, 1e-2);

  pnc::Vec2d back;
  ASSERT_TRUE(line.SLToXY(sl, &back));
  EXPECT_NEAR(back.x(), xy.x(), 1e-2);
  EXPECT_NEAR(back.y(), xy.y(), 1e-2);

  // Template overload takes any type with x() and y().
  ASSERT_TRUE(line.XYToSL(back, &sl));
  EXPECT_NEAR(sl.s(), 10.0, 1e-2);
}

TEST_F(ReferenceLineTest, QueryOutsideEnds_ClampsToEndpoint) {
  const ReferenceLine line = MakeStraight();
  const double length = line.length();
  ASSERT_GT(length, 1.0);

  const pnc::PathPoint before = line.GetReferencePoint(-5.0);
  const pnc::PathPoint after = line.GetReferencePoint(length + 10.0);
  EXPECT_NEAR(before.x(), line.reference_points().front().x(), 1e-6);
  EXPECT_NEAR(before.y(), line.reference_points().front().y(), 1e-6);
  EXPECT_NEAR(after.x(), line.reference_points().back().x(), 1e-6);
  EXPECT_NEAR(after.y(), line.reference_points().back().y(), 1e-6);

  pnc::Vec2d xy_before;
  pnc::Vec2d xy_after;
  ASSERT_TRUE(line.SLToXY(SL(-5.0, 0.0), &xy_before));
  ASSERT_TRUE(line.SLToXY(SL(length + 10.0, 0.0), &xy_after));
  EXPECT_NEAR(xy_before.x(), line.reference_points().front().x(), 1e-6);
  EXPECT_NEAR(xy_after.x(), line.reference_points().back().x(), 1e-6);

  const pnc::PathPoint by_xy = line.GetReferencePoint(-4.0, 0.0);
  EXPECT_NEAR(by_xy.x(), line.reference_points().front().x(), 1e-2);
}

TEST_F(ReferenceLineTest, FewerThanTwoPoints_ProjectionFails) {
  ReferenceLine one;
  pnc::PathPoint only;
  only.set_x(1.0);
  only.set_y(2.0);
  one.set_path_points({only});
  EXPECT_EQ(one.reference_points().size(), 1u);
  pnc::SLPoint sl;
  EXPECT_FALSE(one.XYToSL(pnc::Vec2d(1.0, 2.0), &sl));
  pnc::Vec2d xy;
  EXPECT_FALSE(one.SLToXY(SL(0.0, 0.0), &xy));
  // A single stored point is returned; there is no segment to interpolate.
  EXPECT_NEAR(one.GetReferencePoint(0.0).x(), 1.0, 1e-9);

  ReferenceLine none;
  none.set_path_points({});
  EXPECT_TRUE(none.reference_points().empty());
  EXPECT_FALSE(none.XYToSL(pnc::Vec2d(0.0, 0.0), &sl));
  EXPECT_DOUBLE_EQ(none.GetReferencePoint(0.0).x(), 0.0);
}

// Input: one path point, then length().
// Expected: length 0, or set_path_points rejects the line.
// Actual: the point is kept and the function returns before writing length_,
// so length() is not defined. SLToXY is the failure the code does return.
TEST_F(ReferenceLineTest, DISABLED_FewerThanTwoPoints_LengthIsZero) {
  ReferenceLine line;
  pnc::PathPoint only;
  only.set_x(0.0);
  only.set_y(0.0);
  line.set_path_points({only});
  EXPECT_DOUBLE_EQ(line.length(), 0.0);
}

TEST_F(ReferenceLineTest, KinkedLine_SecondLegProjectsOffTheCorner) {
  std::vector<pnc::PathPoint> points;
  for (const auto& xy : MapGeometry::Kink(10.0, 5, 1.0)) {
    pnc::PathPoint pt;
    pt.set_x(xy.first);
    pt.set_y(xy.second);
    points.push_back(pt);
  }
  ReferenceLine line;
  line.set_path_points(points);
  line.set_lane_width(4.0);
  pnc::SLPoint sl;
  ASSERT_TRUE(line.XYToSL(pnc::Vec2d(10.0, 4.0), &sl));
  EXPECT_NEAR(sl.s(), 14.0, 1e-2);
  EXPECT_NEAR(sl.l(), 0.0, 1e-2);
  EXPECT_TRUE(line.IsOnLane(pnc::Vec2d(10.0, 4.0)));
  // (10, 8) is a vertex of the second leg. 6 m to the side is outside a 4 m lane.
  EXPECT_TRUE(line.IsOnLane(pnc::Vec2d(10.0, 8.0)));
  EXPECT_FALSE(line.IsOnLane(pnc::Vec2d(16.0, 8.0)));
}

TEST_F(ReferenceLineTest, LaneAndRoadQueries_OnAndOff) {
  ReferenceLine line = MakeStraight();
  double left = 0.0;
  double right = 0.0;
  ASSERT_TRUE(line.GetLaneWidth(5.0, &left, &right));
  EXPECT_NEAR(left, 1.9, 1e-9);
  EXPECT_NEAR(right, 1.9, 1e-9);
  ASSERT_TRUE(line.GetRoadWidth(5.0, &left, &right));
  EXPECT_NEAR(left, 7.0, 1e-9);

  line.AddLaneWidth(0.0, 2.0, 2.0);
  line.AddLaneWidth(20.0, 4.0, 1.0);
  ASSERT_TRUE(line.GetLaneWidth(0.0, &left, &right));
  EXPECT_NEAR(left, 2.0, 1e-6);
  ASSERT_TRUE(line.GetLaneWidth(10.0, &left, &right));
  EXPECT_NEAR(left, 3.0, 1e-6);
  ASSERT_TRUE(line.GetLaneWidth(30.0, &left, &right));
  EXPECT_NEAR(left, 4.0, 1e-6);

  EXPECT_TRUE(line.IsOnLane(SL(10.0, 0.5)));
  EXPECT_FALSE(line.IsOnLane(SL(-1.0, 0.0)));
  EXPECT_FALSE(line.IsOnLane(SL(10.0, 10.0)));
  EXPECT_TRUE(line.IsOnLane(pnc::Vec2d(10.0, 0.2)));
  EXPECT_FALSE(line.IsOnRoad(SL(10.0, 20.0)));
  EXPECT_TRUE(line.IsOnRoad(pnc::Vec2d(10.0, 1.0)));

  const auto inside = BoxSL(8.0, 12.0, -0.2, 0.2);
  const auto outside = BoxSL(8.0, 12.0, 5.0, 6.0);
  const auto behind = BoxSL(-5.0, -1.0, -0.2, 0.2);
  EXPECT_TRUE(line.IsOnLane(inside));
  EXPECT_TRUE(line.IsOnLane(inside, 0.1));
  EXPECT_TRUE(line.IsCompletelyInsideLane(inside));
  EXPECT_TRUE(line.IsCompletelyInsideLane(inside, 0.1));
  EXPECT_FALSE(line.IsCompletelyInsideLane(outside));
  EXPECT_FALSE(line.IsOnLane(behind));
  EXPECT_FALSE(line.IsOnRoad(behind));
  EXPECT_TRUE(line.IsOnRoad(inside));
}

TEST_F(ReferenceLineTest, SpeedLimit_OverlapAndOutsideRange) {
  ReferenceLine line = MakeStraight();
  double speed = 0.0;
  ASSERT_TRUE(line.GetSpeedLimitFromS(5.0, &speed));
  EXPECT_NEAR(speed, 20.0, 1e-9);

  line.AddSpeedLimit(0.0, 10.0, 10.0);
  line.AddSpeedLimit(4.0, 8.0, 6.0);
  line.AddSpeedLimit(12.0, 16.0, 8.0);
  ASSERT_TRUE(line.GetSpeedLimitFromS(5.0, &speed));
  EXPECT_NEAR(speed, 6.0, 1e-6);
  ASSERT_TRUE(line.GetSpeedLimitFromS(-1.0, &speed));
  EXPECT_NEAR(speed, 6.0, 1e-6);
  ASSERT_TRUE(line.GetSpeedLimitFromS(30.0, &speed));
  EXPECT_NEAR(speed, 8.0, 1e-6);
  // Gap between the two kept intervals uses the hard-coded default.
  ASSERT_TRUE(line.GetSpeedLimitFromS(11.0, &speed));
  EXPECT_NEAR(speed, 90.0 / 3.6, 1e-6);
}

TEST_F(ReferenceLineTest, LaneTypeAndTurnDistance) {
  ReferenceLine line = MakeStraight();
  line.set_lane_type(pnc::LaneType::LAT_NORMA);
  double distance = 0.0;
  RightTurnPosition position = INRIGHTTURN;
  line.DistanceToTurn(5.0, &distance, &position);
  // No right-turn section stores the numeric maximum, not infinity.
  EXPECT_EQ(distance, std::numeric_limits<double>::max());
  EXPECT_EQ(position, UNKNOWNPOSITION);
  std::vector<double> distances;
  line.DistanceToTurn(5.0, &distances);
  ASSERT_EQ(distances.size(), 1u);
  EXPECT_EQ(distances[0], std::numeric_limits<double>::max());
  line.DistanceToTurn(5.0, static_cast<std::vector<double>*>(nullptr));

  line.set_lane_type(pnc::LaneType::LAT_RIGHT_TURN_LANE);
  EXPECT_TRUE(line.is_right_turn_lane());
  line.DistanceToTurn(5.0, &distance, &position);
  EXPECT_NEAR(distance, 0.0, 1e-9);
  EXPECT_EQ(position, INRIGHTTURN);

  ReferenceLine sectioned = MakeStraight();
  sectioned.AddLaneType(0.0, 5.0, pnc::LaneType::LAT_NORMA);
  sectioned.AddLaneType(8.0, 12.0, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  sectioned.AddLaneType(12.0, 15.0, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  sectioned.DistanceToTurn(2.0, &distance, &position);
  EXPECT_NEAR(distance, 6.0, 1e-6);
  EXPECT_EQ(position, RIGHTTURNFRONT);
  sectioned.DistanceToTurn(10.0, &distance, &position);
  EXPECT_NEAR(distance, 0.0, 1e-6);
  EXPECT_EQ(position, INRIGHTTURN);
  sectioned.DistanceToTurn(14.0, &distance, &position);
  EXPECT_NEAR(distance, 0.0, 1e-6);
  sectioned.DistanceToTurn(18.0, &distance, &position);
  EXPECT_NEAR(distance, 3.0, 1e-6);
  EXPECT_EQ(position, RIGHTTURNBACK);
  sectioned.DistanceToTurn(2.0, &distances);
  EXPECT_FALSE(distances.empty());

  pnc::LaneType type = pnc::LaneType::LAT_UNKNOWN;
  ASSERT_TRUE(sectioned.GetLaneType(1.0, &type));
  EXPECT_EQ(type, pnc::LaneType::LAT_NORMA);
  ASSERT_TRUE(sectioned.GetLaneType(10.0, &type));
  EXPECT_EQ(type, pnc::LaneType::LAT_RIGHT_TURN_LANE);
  ASSERT_TRUE(sectioned.GetLaneType(30.0, &type));
  EXPECT_EQ(type, pnc::LaneType::LAT_RIGHT_TURN_LANE);

  ReferenceLine uturn = MakeStraight();
  uturn.set_lane_type(pnc::LaneType::LAT_U_TURN_LANE);
  uturn.DistanceToUTurn(3.0, &distance);
  EXPECT_NEAR(distance, 0.0, 1e-9);
  uturn.DistanceToUTurn(3.0, &distances);
  uturn.DistanceToUTurn(3.0, static_cast<std::vector<double>*>(nullptr));
  uturn.AddLaneType(6.0, 9.0, pnc::LaneType::LAT_U_TURN_LANE);
  uturn.DistanceToUTurn(1.0, &distance);
  EXPECT_NEAR(distance, 5.0, 1e-6);
  uturn.DistanceToUTurn(20.0, &distance);
  EXPECT_GT(distance, 0.0);
  uturn.DistanceToUTurn(1.0, &distances);
  EXPECT_FALSE(distances.empty());
}

TEST_F(ReferenceLineTest, MarkingRoadBoundaryAndTollGate) {
  ReferenceLine line = MakeStraight();
  line.set_left_lane_marking_type(pnc::LBR_MARKING_SINGLE_SOLID_LINE);
  line.set_right_lane_marking_type(pnc::LBR_MARKING_SINGLE_DASHED_LINE);
  pnc::LaneMarkingType left = pnc::LBR_MARKING_NONE;
  pnc::LaneMarkingType right = pnc::LBR_MARKING_NONE;
  ASSERT_TRUE(line.GetLaneMarkingType(1.0, &left, &right));
  EXPECT_EQ(left, pnc::LBR_MARKING_SINGLE_SOLID_LINE);

  line.AddLaneMarkingType(0.0, pnc::LBR_MARKING_CURB, pnc::LBR_MARKING_VIRTUAL);
  line.AddLaneMarkingType(10.0, pnc::LBR_MARKING_GUARDRAIL,
                          pnc::LBR_MARKING_SINGLE_SOLID_LINE);
  ASSERT_TRUE(line.GetLaneMarkingType(0.0, &left, &right));
  EXPECT_EQ(left, pnc::LBR_MARKING_CURB);
  ASSERT_TRUE(line.GetLaneMarkingType(12.0, &left, &right));
  EXPECT_EQ(left, pnc::LBR_MARKING_GUARDRAIL);
  ASSERT_TRUE(line.GetLaneMarkingType(5.0, &left, &right));
  EXPECT_EQ(left, pnc::LBR_MARKING_CURB);

  line.set_restricted_lane_type(pnc::RESTRICTED_LANE_TYPE_NONE);
  pnc::RestrictedLaneType restricted = pnc::RESTRICTED_LANE_TYPE_OTHER;
  ASSERT_TRUE(line.GetRestrictedLaneType(1.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_NONE);
  line.AddRestrictedLaneType(0.0, pnc::RESTRICTED_LANE_TYPE_TIDAL);
  line.AddRestrictedLaneType(8.0, pnc::RESTRICTED_LANE_TYPE_HOV);
  ASSERT_TRUE(line.GetRestrictedLaneType(0.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_TIDAL);
  ASSERT_TRUE(line.GetRestrictedLaneType(9.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_HOV);
  ASSERT_TRUE(line.GetRestrictedLaneType(4.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_TIDAL);

  EXPECT_FALSE(line.HasRoadBoundary());
  double lw = 0.0;
  double rw = 0.0;
  pnc::RoadBoundaryPointType lt = pnc::ROAD_BOUNDARY_TYPE_NONE;
  pnc::RoadBoundaryPointType rt = pnc::ROAD_BOUNDARY_TYPE_NONE;
  EXPECT_FALSE(line.GetRoadBoundary(1.0, &lw, &rw, &lt, &rt));
  EXPECT_FALSE(line.GetRoadBoundary(1.0, nullptr, &rw, &lt, &rt));
  RoadBoundarySection section;
  section.s = 0.0;
  section.left_width = 3.0;
  section.right_width = 3.5;
  section.left_type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  section.right_type = pnc::ROAD_BOUNDARY_TYPE_BARRIER;
  line.AddRoadBoundary(section);
  section.s = 10.0;
  section.left_width = 4.0;
  line.AddRoadBoundary(section);
  EXPECT_TRUE(line.HasRoadBoundary());
  ASSERT_TRUE(line.GetRoadBoundary(1.0, &lw, &rw, &lt, &rt));
  EXPECT_NEAR(lw, 3.0, 1e-9);
  EXPECT_EQ(lt, pnc::ROAD_BOUNDARY_TYPE_CURB);
  EXPECT_FALSE(line.GetRoadBoundary(100.0, &lw, &rw, &lt, &rt));
  EXPECT_FALSE(line.GetRoadBoundary(std::numeric_limits<double>::quiet_NaN(),
                                    &lw, &rw, &lt, &rt));

  TollGateAvmRoadBoundaryObservation observation;
  EXPECT_FALSE(line.GetTollGateAvmRoadBoundaryByRelativeS(1.0, &observation));
  EXPECT_FALSE(line.GetTollGateAvmRoadBoundaryByRelativeS(1.0, nullptr));
  auto toll = std::make_shared<TollGateAvmRoadBoundaryData>();
  TollGateAvmRoadBoundaryPoint a;
  a.relative_s = 0.0;
  a.xy = pnc::Vec2d(0.0, 2.0);
  a.type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  TollGateAvmRoadBoundaryPoint b = a;
  b.relative_s = 10.0;
  b.xy = pnc::Vec2d(10.0, 4.0);
  toll->left_boundary = {a, b};
  toll->right_boundary = {a, b};
  line.SetTollGateAvmRoadBoundary(toll);
  ASSERT_TRUE(line.GetTollGateAvmRoadBoundaryByRelativeS(5.0, &observation));
  EXPECT_TRUE(observation.left_valid);
  EXPECT_NEAR(observation.left_xy.x(), 5.0, 1e-6);
  EXPECT_NEAR(observation.left_xy.y(), 3.0, 1e-6);
  ASSERT_TRUE(line.GetTollGateAvmRoadBoundaryByRelativeS(0.0, &observation));
  EXPECT_TRUE(observation.left_valid);
  EXPECT_FALSE(line.GetTollGateAvmRoadBoundaryByRelativeS(-1.0, &observation));
  line.SetTollGateAvmRoadBoundary(nullptr);
  EXPECT_FALSE(line.GetTollGateAvmRoadBoundaryByRelativeS(5.0, &observation));

  EXPECT_FALSE(line.HasRoadWidthProfile());
  for (int i = 0; i < 50; ++i) {
    line.AddRoadWidth(static_cast<double>(i), 2.0 + (i == 10 ? 5.0 : 0.0), 2.0);
  }
  EXPECT_TRUE(line.HasRoadWidthProfile());
  line.FilterRoadWidth();
  double road_left = 0.0;
  double road_right = 0.0;
  ASSERT_TRUE(line.GetRoadWidth(20.0, &road_left, &road_right));
  EXPECT_GE(road_left, 2.0);
  EXPECT_GE(road_right, 2.0);

  auto geometry = std::make_shared<RoadBoundaryGeometry>();
  geometry->left.push_back(pnc::Vec2d(0.0, 2.0));
  line.SetRoadBoundaryGeometry(geometry);
  EXPECT_EQ(line.road_boundary_geometry()->left.size(), 1u);
}

TEST_F(ReferenceLineTest, SlBoundaryFrenetAndProperties) {
  ReferenceLine line = MakeStraight();
  planning::SLBoundary boundary;
  EXPECT_FALSE(line.GetSLBoundary(std::vector<pnc::Vec2d>{}, &boundary));
  const std::vector<pnc::Vec2d> corners = {
      pnc::Vec2d(8.0, -0.5), pnc::Vec2d(12.0, -0.5), pnc::Vec2d(12.0, 0.5),
      pnc::Vec2d(8.0, 0.5)};
  ASSERT_TRUE(line.GetSLBoundary(corners, &boundary));
  EXPECT_NEAR(boundary.start_s(), 8.0, 1e-2);
  EXPECT_NEAR(boundary.end_s(), 12.0, 1e-2);
  EXPECT_NEAR(boundary.start_l(), -0.5, 1e-2);
  EXPECT_NEAR(boundary.end_l(), 0.5, 1e-2);

  pnc::Box2d box(10.0, 0.2, 0.0, 4.0, 1.0);
  ASSERT_TRUE(line.GetSLBoundary(box, &boundary));
  EXPECT_LT(boundary.start_s(), 10.0);
  EXPECT_GT(boundary.end_s(), 10.0);
  ASSERT_TRUE(line.GetSLBoundaryFast(box, &boundary));
  EXPECT_LT(boundary.start_l(), boundary.end_l());
  ASSERT_TRUE(line.GetSLBoundaryFast(box, &boundary, 10.0));
  EXPECT_GT(boundary.end_s(), boundary.start_s());
  // Large heading falls back to the full corner projection.
  pnc::Box2d yawed(10.0, 0.0, 1.2, 4.0, 2.0);
  ASSERT_TRUE(line.GetSLBoundaryFast(yawed, &boundary));
  EXPECT_GT(boundary.end_s(), boundary.start_s());
  ASSERT_TRUE(line.GetSLBoundaryFast(box, &boundary, -1.0));

  pnc::SLPoint hinted;
  ASSERT_TRUE(line.XYToSLWithHint(pnc::Vec2d(12.0, -0.3), 10.0, &hinted));
  EXPECT_NEAR(hinted.s(), 12.0, 1e-2);
  EXPECT_NEAR(hinted.l(), -0.3, 1e-2);

  pnc::PathPoint path_point;
  path_point.set_x(10.0);
  path_point.set_y(0.2);
  path_point.set_theta(0.05);
  path_point.set_kappa(0.0);
  const pnc::FrenetFramePoint frenet = line.GetFrenetPoint(path_point);
  EXPECT_NEAR(frenet.s(), 10.0, 1e-2);
  EXPECT_NEAR(frenet.l(), 0.2, 1e-2);

  ReferenceLine curve;
  std::vector<pnc::PathPoint> curve_pts;
  for (const auto& xy : MapGeometry::QuarterCircle(20.0, 25, true)) {
    pnc::PathPoint pt;
    pt.set_x(xy.first);
    pt.set_y(xy.second);
    curve_pts.push_back(pt);
  }
  curve.set_path_points(curve_pts);
  // Mid-arc curvature is about 1/20, above the fast-path kappa gate.
  pnc::Box2d on_curve(14.14, 14.14, 0.0, 4.0, 2.0);
  ASSERT_TRUE(curve.GetSLBoundaryFast(on_curve, &boundary));
  ASSERT_TRUE(curve.GetSLBoundaryFast(on_curve, &boundary, 5.0));

  pnc::TrajectoryPoint traj;
  traj.mutable_path_point()->CopyFrom(path_point);
  traj.set_v(5.0);
  traj.set_a(0.1);
  const auto frame = line.ToFrenetFrame(traj);
  EXPECT_NEAR(frame.first[0], 10.0, 1e-2);
  EXPECT_GT(frame.first[1], 0.0);

  line.set_left_lane_id("2");
  line.set_right_lane_id("0");
  line.set_left_lane_marking_quality(pnc::MARKING_VALID);
  line.set_right_lane_marking_quality(pnc::MARKING_INVALID);
  line.set_lane_order(pnc::SECOND_LANE);
  line.set_travel_direction(pnc::IN_NEGATIVE_DIRECTION);
  line.set_is_emergency_lane(true);
  line.set_is_death_lane(true, 12.0);
  line.set_is_recommended_lane(true);
  line.set_is_matched_routing_links(false);
  line.set_is_from_platooning_member(true);
  line.set_platooning_property(
      PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH, "v", "1", 0.0,
      3.0);
  line.AddHdMapLaneIds("11");
  line.AddHdMapLinkIds("22");
  EXPECT_EQ(line.id(), "1");
  EXPECT_EQ(line.left_lane_id(), "2");
  EXPECT_EQ(line.right_lane_id(), "0");
  EXPECT_TRUE(line.is_emergency_lane());
  EXPECT_TRUE(line.is_death_lane().first);
  EXPECT_NEAR(line.is_death_lane().second, 12.0, 1e-9);
  EXPECT_TRUE(line.is_recommended_lane());
  EXPECT_FALSE(line.is_matched_routing_links());
  EXPECT_TRUE(line.is_from_platooning_member());
  EXPECT_EQ(line.platoon_property().type,
            PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH);
  EXPECT_EQ(line.lane_order(), pnc::SECOND_LANE);
  EXPECT_EQ(line.travel_direction(), pnc::IN_NEGATIVE_DIRECTION);
  EXPECT_EQ(line.left_lane_marking_quality(), pnc::MARKING_VALID);
  EXPECT_EQ(line.right_lane_marking_quality(), pnc::MARKING_INVALID);
  EXPECT_NEAR(line.lane_width(), 3.8, 1e-9);
  EXPECT_NEAR(line.max_speed_limit(), 20.0, 1e-9);
  EXPECT_NEAR(line.min_speed_limit(), 0.0, 1e-9);
  EXPECT_EQ(line.GetHdMapLaneIds().front(), "11");
  EXPECT_EQ(line.GetHdMapLinkIds().front(), "22");
  EXPECT_FALSE(line.reference_points().empty());
}

TEST_F(ReferenceLineTest, EdgeQueries_EmptyLineAndOutOfRange) {
  ReferenceLine empty;
  EXPECT_DOUBLE_EQ(empty.GetReferencePoint(1.0, 2.0).x(), 0.0);
  pnc::PathPoint query;
  query.set_x(1.0);
  query.set_y(2.0);
  EXPECT_DOUBLE_EQ(empty.GetFrenetPoint(query).s(), 0.0);
  empty.set_lane_type(pnc::LaneType::LAT_NORMA);
  pnc::LaneType lane_type = pnc::LaneType::LAT_UNKNOWN;
  ASSERT_TRUE(empty.GetLaneType(0.0, &lane_type));
  EXPECT_EQ(lane_type, pnc::LaneType::LAT_NORMA);
  empty.FilterRoadWidth();
  EXPECT_FALSE(empty.IsOnLane(pnc::Vec2d(0.0, 0.0)));
  EXPECT_FALSE(empty.IsOnRoad(pnc::Vec2d(0.0, 0.0)));
  planning::SLBoundary boundary;
  const std::vector<pnc::Vec2d> corners = {
      pnc::Vec2d(0.0, 0.0), pnc::Vec2d(1.0, 0.0), pnc::Vec2d(0.0, 1.0)};
  EXPECT_FALSE(empty.GetSLBoundary(corners, &boundary));
  pnc::Box2d box(0.0, 0.0, 0.0, 2.0, 1.0);
  EXPECT_FALSE(empty.GetSLBoundaryFast(box, &boundary));
  EXPECT_FALSE(empty.GetSLBoundaryFast(box, &boundary, 1.0));
  EXPECT_FALSE(empty.GetTollGateAvmRoadBoundaryByRelativeS(
      1.0, static_cast<TollGateAvmRoadBoundaryObservation*>(nullptr)));
  TollGateAvmRoadBoundaryObservation observation;
  EXPECT_FALSE(empty.GetTollGateAvmRoadBoundaryByRelativeS(
      std::numeric_limits<double>::quiet_NaN(), &observation));
  EXPECT_FALSE(empty.GetRoadBoundary(0.0, nullptr, nullptr, nullptr, nullptr));

  ReferenceLine one;
  pnc::PathPoint only;
  only.set_x(3.0);
  only.set_y(4.0);
  one.set_path_points({only});
  EXPECT_NEAR(one.GetReferencePoint(3.0, 4.0).x(), 3.0, 1e-9);

  ReferenceLine line = MakeStraight();
  const double past = line.length() + 5.0;
  EXPECT_FALSE(line.IsOnLane(SL(past, 0.0)));
  EXPECT_FALSE(line.IsOnLane(BoxSL(past, past + 2.0, -0.2, 0.2)));
  EXPECT_FALSE(line.IsOnLane(BoxSL(8.0, 12.0, 3.0, 4.0), 0.1));
  EXPECT_FALSE(line.IsCompletelyInsideLane(BoxSL(past, past + 1.0, -0.1, 0.1)));
  EXPECT_FALSE(line.IsCompletelyInsideLane(BoxSL(8.0, 12.0, -0.2, 3.0), 0.1));
  EXPECT_FALSE(line.IsOnRoad(SL(past, 0.0)));
  EXPECT_FALSE(line.IsOnRoad(BoxSL(past, past + 1.0, -0.1, 0.1)));

  double distance = 0.0;
  line.DistanceToTurn(5.0, &distance, nullptr);
  EXPECT_EQ(distance, std::numeric_limits<double>::max());
  line.DistanceToUTurn(5.0, &distance);
  EXPECT_EQ(distance, std::numeric_limits<double>::max());
  line.AddLaneType(4.0, 8.0, pnc::LaneType::LAT_U_TURN_LANE);
  line.DistanceToUTurn(6.0, &distance);
  EXPECT_NEAR(distance, 0.0, 1e-6);
  std::vector<double> distances;
  line.DistanceToUTurn(6.0, &distances);
  ASSERT_FALSE(distances.empty());
  EXPECT_NEAR(distances.front(), 0.0, 1e-6);
  ASSERT_TRUE(line.GetLaneType(-1.0, &lane_type));

  line.AddSpeedLimit(0.0, 10.0, 10.0);
  line.AddSpeedLimit(-5.0, 20.0, 4.0);
  line.AddSpeedLimit(0.0, 2.0, 3.0);
  line.AddSpeedLimit(0.0, 4.0, 3.5);
  double speed = 0.0;
  ASSERT_TRUE(line.GetSpeedLimitFromS(1.0, &speed));
  EXPECT_LE(speed, 4.0);

  ReferenceLine short_width = MakeStraight();
  for (int i = 0; i < 5; ++i) {
    short_width.AddRoadWidth(static_cast<double>(i), 2.0 + i, 2.0);
  }
  short_width.FilterRoadWidth();

  auto toll = std::make_shared<TollGateAvmRoadBoundaryData>();
  TollGateAvmRoadBoundaryPoint curb;
  curb.relative_s = 0.0;
  curb.xy = pnc::Vec2d(0.0, 2.0);
  curb.type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  TollGateAvmRoadBoundaryPoint barrier = curb;
  barrier.relative_s = 10.0;
  barrier.type = pnc::ROAD_BOUNDARY_TYPE_BARRIER;
  toll->left_boundary = {curb, barrier};
  line.SetTollGateAvmRoadBoundary(toll);
  EXPECT_FALSE(line.GetTollGateAvmRoadBoundaryByRelativeS(5.0, &observation));

  RoadBoundarySection near;
  near.s = 0.0;
  near.left_width = 3.0;
  near.right_width = 3.0;
  near.left_type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  near.right_type = pnc::ROAD_BOUNDARY_TYPE_CURB;
  RoadBoundarySection far_section = near;
  far_section.s = 10.0;
  line.AddRoadBoundary(near);
  line.AddRoadBoundary(far_section);
  double left = 0.0;
  double right = 0.0;
  pnc::RoadBoundaryPointType left_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  pnc::RoadBoundaryPointType right_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  ASSERT_TRUE(line.GetRoadBoundary(1.0, &left, &right, &left_type, &right_type));
  EXPECT_NEAR(left, 3.0, 1e-9);
  EXPECT_FALSE(line.GetRoadBoundary(100.0, &left, &right, &left_type, &right_type));

  pnc::RestrictedLaneType restricted = pnc::RESTRICTED_LANE_TYPE_NONE;
  ASSERT_TRUE(line.GetRestrictedLaneType(1.0, &restricted));
  line.AddRestrictedLaneType(0.0, pnc::RESTRICTED_LANE_TYPE_TIDAL);
  line.AddRestrictedLaneType(10.0, pnc::RESTRICTED_LANE_TYPE_BRT);
  ASSERT_TRUE(line.GetRestrictedLaneType(-1.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_TIDAL);
  ASSERT_TRUE(line.GetRestrictedLaneType(5.0, &restricted));
  ASSERT_TRUE(line.GetRestrictedLaneType(20.0, &restricted));
  EXPECT_EQ(restricted, pnc::RESTRICTED_LANE_TYPE_BRT);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
