/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <initializer_list>
#include <iostream>
#include <string>

#include "common/world/world_model.h"
#include "tasks/builders/world_model_task.h"

namespace deepway {
namespace safety_guardian {
namespace {

int g_failures = 0;

void ExpectTrue(bool condition, const std::string& message) {
  if (!condition) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << std::endl;
  }
}

void ExpectEqualSize(std::size_t actual, std::size_t expected,
                     const std::string& message) {
  if (actual != expected) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

WorldModelOccPolygon MakeOccPolygon(uint32_t id) {
  WorldModelOccPolygon polygon;
  polygon.id = id;
  polygon.has_id = true;
  polygon.points.push_back(WorldModelOccPoint{0.0, 0.0});
  polygon.points.push_back(WorldModelOccPoint{1.0, 0.0});
  polygon.points.push_back(WorldModelOccPoint{1.0, 1.0});
  return polygon;
}

void TestOccQueryReturnsRawPolygons() {
  WorldModel world_model;
  world_model.has_occ_polygons = true;
  world_model.occ_polygons.push_back(MakeOccPolygon(1));

  ExpectTrue(world_model.HasOccPolygons(), "raw occ should be valid");
  ExpectEqualSize(world_model.QueryOccPolygons().size(), 1,
                  "query should return raw occ");
  ExpectTrue(world_model.QueryOccPolygons().front().id == 1,
             "raw occ should be returned unchanged");
}

void TestHardRoadBoundaryTypeFilter() {
  WorldModelLanePoint missing;
  ExpectTrue(IsHardRoadBoundaryPoint(missing),
             "missing type should stay hard");

  WorldModelLanePoint none;
  none.has_boundary_type = true;
  none.boundary_type = 0;
  ExpectTrue(!IsHardRoadBoundaryPoint(none), "NONE should be crossable");

  WorldModelLanePoint virtual_point;
  virtual_point.has_boundary_type = true;
  virtual_point.boundary_type = 4;
  ExpectTrue(!IsHardRoadBoundaryPoint(virtual_point),
             "VIRTUAL should be crossable");

  for (int type : {1, 2, 3, 5}) {
    WorldModelLanePoint hard;
    hard.has_boundary_type = true;
    hard.boundary_type = type;
    ExpectTrue(IsHardRoadBoundaryPoint(hard),
               "physical type should be non-crossable");
  }

  WorldModelLanePoint curb_point;
  curb_point.has_boundary_type = true;
  curb_point.boundary_type = 1;
  ExpectTrue(!IsHardRoadBoundarySegment(none, curb_point),
             "mixed NONE-CURB segment should not be hard");
  ExpectTrue(IsHardRoadBoundarySegment(curb_point, curb_point),
             "CURB-CURB segment should be hard");
}

void TestPredictionAndLaneQueriesExposeFactsWithoutSeverity() {
  WorldModel world_model;
  ExpectTrue(!world_model.HasPredictionObstacles(),
             "empty prediction obstacles should be invalid");
  ExpectTrue(!world_model.HasLaneLines(), "empty lane lines should be invalid");

  world_model.has_prediction_obstacles = true;
  WorldModelObstacle obstacle;
  obstacle.id = 42;
  world_model.prediction_obstacles.push_back(obstacle);

  world_model.has_lane_lines = true;
  WorldModelLaneLine lane_line;
  lane_line.id = "road_boundary";
  lane_line.points.push_back(WorldModelLanePoint{0.0, 1.0});
  lane_line.points.push_back(WorldModelLanePoint{1.0, 1.0});
  world_model.lane_lines.push_back(lane_line);

  ExpectTrue(world_model.HasPredictionObstacles(),
             "prediction obstacles should be valid");
  ExpectEqualSize(world_model.QueryPredictionObstacles().size(), 1,
                  "prediction query should return obstacle facts");
  ExpectTrue(world_model.QueryPredictionObstacles().front().id == 42,
             "prediction query should preserve obstacle id");

  obstacle.is_static = true;
  world_model.has_processed_prediction_obstacles = true;
  world_model.processed_prediction_obstacles.push_back(obstacle);
  WorldModelObstacle dynamic_obstacle;
  dynamic_obstacle.id = 43;
  dynamic_obstacle.is_static = false;
  world_model.processed_prediction_obstacles.push_back(dynamic_obstacle);
  ExpectTrue(world_model.HasProcessedPredictionObstacles(),
             "processed prediction obstacles should be valid");
  ExpectEqualSize(world_model.QueryProcessedPredictionObstacles().size(), 2,
                  "processed prediction query should return both obstacles");
  ExpectTrue(world_model.QueryProcessedPredictionObstacles()[0].id == 42 &&
                 world_model.QueryProcessedPredictionObstacles()[0].is_static,
             "processed static prediction should preserve id and is_static");
  ExpectTrue(world_model.QueryProcessedPredictionObstacles()[1].id == 43 &&
                 !world_model.QueryProcessedPredictionObstacles()[1].is_static,
             "processed dynamic prediction should preserve id and is_static");

  ExpectTrue(world_model.HasLaneLines(), "lane lines should be valid");
  ExpectEqualSize(world_model.QueryLaneLines().size(), 1,
                  "lane query should return lane facts");
  ExpectTrue(world_model.QueryLaneLines().front().id == "road_boundary",
             "lane query should preserve line id");

  WorldModelHistoryPoint history_point;
  history_point.x = 1.0;
  history_point.y = 2.0;
  history_point.s = 3.0;
  world_model.ego_history_path.points.push_back(history_point);
  world_model.ego_history_path.valid = true;
  world_model.has_ego_history_path = true;
  world_model.lead_history_path.points.push_back(history_point);
  world_model.lead_history_path.valid = true;
  world_model.lead_history_path.id = 7;
  world_model.has_lead_history_path = true;
  ExpectTrue(world_model.HasEgoHistoryPath(),
             "ego history path should be valid");
  ExpectTrue(world_model.HasLeadHistoryPath(),
             "lead history path should be valid");
  ExpectEqualSize(world_model.QueryEgoHistoryPath().points.size(), 1,
                  "ego history query size");
  ExpectTrue(world_model.QueryLeadHistoryPath().id == 7,
             "lead history query should preserve id");
}

void TestDebugRoadBoundaryOffsetMovesTowardEgo() {
  WorldModel world_model;
  WorldModelLaneLine left;
  left.type = "LEFT_ROAD_BOUNDARY";
  left.source = "perception_em_lanes.road_boundary";
  left.points = {{-10.0, 3.0}, {0.0, 3.0}, {10.0, 3.0}};
  left.points[1].has_boundary_type = true;
  left.points[1].boundary_type = 1;
  WorldModelLaneLine right_reversed;
  right_reversed.type = "RIGHT_ROAD_BOUNDARY";
  right_reversed.points = {{10.0, -3.0}, {0.0, -3.0}, {-10.0, -3.0}};
  WorldModelLaneLine curb;
  curb.type = "LANE_MARK_CURB";
  curb.points = {{-5.0, -4.0}, {0.0, -4.0}, {5.0, -4.0}};
  WorldModelLaneLine dashed;
  dashed.type = "LANE_MARK_DASHED";
  dashed.points = {{-5.0, 1.8}, {5.0, 1.8}};
  world_model.lane_lines = {left, right_reversed, curb, dashed};

  OffsetRoadBoundaryLines(1.0, 0.5, &world_model);
  const auto& lines = world_model.lane_lines;
  bool ok = true;
  for (const auto& p : lines[0].points) ok = ok && std::fabs(p.y - 2.0) < 1e-9;
  ExpectTrue(ok, "left boundary moves 1.0 m toward ego");
  ExpectTrue(lines[0].points[1].has_boundary_type &&
                 lines[0].points[1].boundary_type == 1 &&
                 lines[0].source == "perception_em_lanes.road_boundary+debug_offset",
             "offset keeps point types and marks the source");
  ok = true;
  for (const auto& p : lines[1].points) ok = ok && std::fabs(p.y + 2.5) < 1e-9;
  ExpectTrue(ok, "reversed right boundary moves 0.5 m toward ego");
  ok = true;
  for (const auto& p : lines[2].points) ok = ok && std::fabs(p.y + 3.5) < 1e-9;
  ExpectTrue(ok, "curb side follows its y sign");
  ExpectTrue(std::fabs(lines[3].points[0].y - 1.8) < 1e-9,
             "non-boundary lane marks stay unchanged");

  OffsetRoadBoundaryLines(-1.0, 0.0, &world_model);
  ExpectTrue(std::fabs(world_model.lane_lines[0].points[0].y - 3.0) < 1e-9 &&
                 std::fabs(world_model.lane_lines[1].points[0].y + 2.5) < 1e-9,
             "negative offset widens; zero offset leaves the side unchanged");

  WorldModelLaneLine diagonal;
  diagonal.type = "LEFT_ROAD_BOUNDARY";
  diagonal.points = {{0.0, 3.0}, {10.0, 13.0}};
  world_model.lane_lines = {diagonal};
  OffsetRoadBoundaryLines(std::sqrt(2.0), 0.0, &world_model);
  const auto& d = world_model.lane_lines[0].points[0];
  ExpectTrue(std::fabs(d.x - 1.0) < 1e-9 && std::fabs(d.y - 2.0) < 1e-9,
             "curved/diagonal boundary shifts along its normal");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestOccQueryReturnsRawPolygons();
  deepway::safety_guardian::TestHardRoadBoundaryTypeFilter();
  deepway::safety_guardian::
      TestPredictionAndLaneQueriesExposeFactsWithoutSeverity();
  deepway::safety_guardian::TestDebugRoadBoundaryOffsetMovesTowardEgo();

  if (deepway::safety_guardian::g_failures != 0) {
    return 1;
  }
  std::cout << "world model tests passed." << std::endl;
  return 0;
}
