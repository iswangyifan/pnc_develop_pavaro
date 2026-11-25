#include "pnc_map/topology_cognition/topology_cognition.h"

#include <algorithm>
#include <cmath>

#include "gtest/gtest.h"
#include "pnc_map/topology_cognition/road_topology_helper.h"
#include "support/a_map_geometry.h"

namespace deepway {
namespace planning {
namespace test {

class TopologyCognitionTest : public ::testing::Test {
 protected:
  static TopologyCognitionConfig Config() {
    TopologyCognitionConfig config;
    config.set_x_step(10.0);
    config.set_min_overlap_distance(1.0);
    config.set_max_overlap_distance(2.0);
    config.set_overlap_heading(30.0);
    return config;
  }

  static ReferenceLine Line(const std::string& id, double y) {
    auto points = MapGeometry::Straight(41, 2.0);
    for (auto& pt : points) {
      pt.set_y(y);
    }
    ReferenceLine line;
    line.set_id(id);
    line.set_path_points(points);
    return line;
  }

  // Same x span, opposite travel direction, so heading differs by about pi.
  static ReferenceLine Reversed(const std::string& id, double y) {
    auto points = MapGeometry::Straight(21, 2.0);
    std::reverse(points.begin(), points.end());
    // set_path_points keeps the heading already stored on each point.
    for (auto& pt : points) {
      pt.set_y(y);
      pt.set_theta(M_PI);
    }
    ReferenceLine line;
    line.set_id(id);
    line.set_path_points(points);
    return line;
  }

  // Close at the start, then farther than max_overlap_distance.
  static ReferenceLine Diverging(const std::string& id) {
    std::vector<pnc::PathPoint> points;
    for (int i = 0; i <= 20; ++i) {
      pnc::PathPoint pt;
      pt.set_x(i * 2.0);
      pt.set_y(i < 8 ? 0.3 : 0.3 + static_cast<double>(i - 8));
      points.push_back(pt);
    }
    ReferenceLine line;
    line.set_id(id);
    line.set_path_points(points);
    return line;
  }
};

TEST_F(TopologyCognitionTest, ParallelLinesInsideThreshold_RecordOverlap) {
  TopologyCognition cognition;
  ASSERT_TRUE(cognition.Init(Config()));
  std::list<ReferenceLine> lines;
  lines.push_back(Line("1", 0.0));
  lines.push_back(Line("2", 0.4));
  ASSERT_TRUE(cognition.Process(lines));
  auto* helper = RoadTopologyHelper::Instance();
  EXPECT_TRUE(helper->IsOverlap("1", "2"));
  EXPECT_FALSE(helper->OverlapInfoRange("1").empty());
}

TEST_F(TopologyCognitionTest, FarApartOrEmpty_HasNoOverlap) {
  TopologyCognition cognition;
  ASSERT_TRUE(cognition.Init(Config()));
  std::list<ReferenceLine> lines;
  lines.push_back(Line("1", 0.0));
  lines.push_back(Line("3", 10.0));
  ASSERT_TRUE(cognition.Process(lines));
  EXPECT_FALSE(RoadTopologyHelper::Instance()->IsOverlap("1", "3"));

  ASSERT_TRUE(cognition.Process({}));
  EXPECT_FALSE(RoadTopologyHelper::Instance()->HasOverlap("1"));

  // Opposite headings are inside the distance gate and outside the heading gate.
  lines.clear();
  lines.push_back(Line("1", 0.0));
  lines.push_back(Reversed("4", 0.3));
  ASSERT_TRUE(cognition.Process(lines));
  EXPECT_FALSE(RoadTopologyHelper::Instance()->IsOverlap("1", "4"));

  // The overlap walk stops once the lines separate past the max distance.
  lines.clear();
  lines.push_back(Line("1", 0.0));
  lines.push_back(Diverging("5"));
  ASSERT_TRUE(cognition.Process(lines));
  EXPECT_TRUE(RoadTopologyHelper::Instance()->IsOverlap("1", "5"));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
