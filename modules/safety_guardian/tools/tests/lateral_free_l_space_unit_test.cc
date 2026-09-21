/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "tasks/action/lateral_free_l_space.h"
#include "tasks/action/search_space_task.h"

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

void ExpectNear(double actual, double expected, double tolerance,
                const std::string& message) {
  if (std::fabs(actual - expected) > tolerance) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

bool HasInterval(const std::vector<LateralLInterval>& intervals, double l_min,
                 double l_max, double tolerance) {
  for (const auto& interval : intervals) {
    if (std::fabs(interval.l_min - l_min) <= tolerance &&
        std::fabs(interval.l_max - l_max) <= tolerance) {
      return true;
    }
  }
  return false;
}

void AddStraightLeadReferenceLine(WorldModel* world_model) {
  world_model->has_lead_reference_line = true;
  world_model->lead_reference_line.id = "reference_line_9999";
  world_model->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  world_model->lead_reference_line.source = "pnc_ref_lines.reference_points";
  for (double x = -30.0; x <= 60.0; x += 10.0) {
    world_model->lead_reference_line.points.push_back(
        WorldModelLanePoint{x, 0.0});
  }
}

void AddRoadBoundary(WorldModel* world_model, const std::string& id,
                     double y_m) {
  WorldModelLaneLine line;
  line.id = id;
  line.type = "ROAD_BOUNDARY";
  line.source = "perception_em_lanes.road_boundary";
  line.points.push_back(WorldModelLanePoint{-20.0, y_m});
  line.points.push_back(WorldModelLanePoint{40.0, y_m});
  world_model->has_lane_lines = true;
  world_model->lane_lines.push_back(line);
}

WorldModelObstacle MakeMovingBox(uint32_t id, double x, double y, double vx) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.is_static = false;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 2.0;
  obstacle.width = 2.0;
  obstacle.vx = vx;
  obstacle.vy = 0.0;
  return obstacle;
}

EgoModel MakeEgo(double speed_mps) {
  EgoModel ego;
  ego.has_state = true;
  ego.state.valid = true;
  ego.state.speed_mps = speed_mps;
  ego.state.world_x = 0.0;
  ego.state.world_y = 0.0;
  ego.state.world_heading = 0.0;
  return ego;
}

void TestFreeLSplitsAroundTwoObstaclesInsideBoundaries() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 6.0);
  AddRoadBoundary(&world_model, "right_boundary", -6.0);
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.push_back(MakeMovingBox(1, 0.0, 3.0, 1.0));
  world_model.prediction_obstacles.push_back(MakeMovingBox(2, 0.0, -3.0, 1.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "two-obstacle scene should be valid");
  ExpectNear(space.window_front_m, 5.0, 1.0e-6,
             "10 m/s should use the 5 m front margin");
  ExpectNear(space.ego_s_m, 30.0, 1.0e-3, "ego should project onto x=0");
  ExpectTrue(space.sample_count == 11, "2s / 0.2s should sample 11 times");
  ExpectTrue(HasInterval(space.passable, -6.0, -4.0, 0.05),
             "right gap should sit between boundary and obstacle");
  ExpectTrue(HasInterval(space.passable, -2.0, 2.0, 0.05),
             "center gap should sit between the two obstacles");
  ExpectTrue(HasInterval(space.passable, 4.0, 6.0, 0.05),
             "left gap should sit between obstacle and boundary");
  ExpectTrue(space.passable.size() == 3, "two obstacles should leave 3 gaps");
  // half_w=1.3, buffer=0.2 → inset 1.5; only the center [-2,2] survives.
  ExpectTrue(HasInterval(space.lat_search_space, -0.5, 0.5, 0.05),
             "lat_search should shrink the center passable by half_w+buffer");
  ExpectTrue(space.lat_search_space.size() == 1,
             "narrow side gaps should disappear after lat_search inset");
}

void TestLatSearchUsesConfiguredHalfWidthAndBuffer() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 6.0);
  AddRoadBoundary(&world_model, "right_boundary", -6.0);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, /*half_w=*/1.0,
      /*buffer=*/0.2, /*min_width=*/0.2);
  ExpectTrue(space.valid, "empty corridor should be valid");
  ExpectTrue(HasInterval(space.passable, -6.0, 6.0, 0.05),
             "boundaries alone should leave [-6,6] passable");
  ExpectTrue(HasInterval(space.lat_search_space, -4.8, 4.8, 0.05),
             "lat_search = [l_min+1.2, l_max-1.2]");
  ExpectNear(space.ego_half_width_m, 1.0, 1.0e-9, "store half width");
  ExpectNear(space.lat_search_buffer_m, 0.2, 1.0e-9, "store buffer");
}

void TestFilterKeepsOnlyNearestPassablePerSide() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  // Occupied bands create two right gaps and one left gap; the far right gap
  // is interrupted and must be dropped before lat_search.
  world_model.has_prediction_obstacles = true;
  WorldModelObstacle far_right = MakeMovingBox(10, 0.0, -5.0, 0.0);
  far_right.width = 1.0;
  far_right.length = 2.0;
  WorldModelObstacle near_right = MakeMovingBox(11, 0.0, -2.0, 0.0);
  near_right.width = 1.0;
  WorldModelObstacle near_left = MakeMovingBox(12, 0.0, 2.0, 0.0);
  near_left.width = 1.0;
  world_model.prediction_obstacles.push_back(far_right);
  world_model.prediction_obstacles.push_back(near_right);
  world_model.prediction_obstacles.push_back(near_left);
  AddRoadBoundary(&world_model, "left_boundary", 8.0);
  AddRoadBoundary(&world_model, "right_boundary", -8.0);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.0, 0.2, 0.2);
  ExpectTrue(space.valid, "multi-gap scene should be valid");
  ExpectTrue(space.passable.size() > 3,
             "raw passable keeps interrupted gaps for debug");
  for (const auto& interval : space.lat_search_space) {
    ExpectTrue(!(interval.l_max < -3.5),
               "far interrupted gap must not become lat_search");
  }
}

void TestLatSearchDropsNarrowIntervals() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 3.0);
  AddRoadBoundary(&world_model, "right_boundary", -3.0);
  // half_w+buffer = 1.2 → passable width 6 shrinks to 3.6; raise min_width to
  // drop everything.
  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.0, 0.2, /*min_width=*/4.0);
  ExpectTrue(space.valid, "narrow-drop scene should still be valid");
  ExpectTrue(!space.passable.empty(),
             "raw passable stays for debug when lat_search is too narrow");
  ExpectTrue(space.lat_search_space.empty(),
             "lat_search narrower than min_width must be dropped");
}

void TestFreeLExpandsWhenObstacleEntersLater() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.push_back(MakeMovingBox(3, 8.0, 0.0, -10.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "future-entry scene should be valid");
  ExpectTrue(space.passable.size() == 2,
             "an obstacle that enters later should split passable l");
  ExpectTrue(HasInterval(space.passable, -12.0, -1.0, 0.05),
             "left of the entering obstacle should stay open");
  ExpectTrue(HasInterval(space.passable, 1.0, 12.0, 0.05),
             "right of the entering obstacle should stay open");
}

void TestFreeLIgnoresStaticObstacles() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  WorldModelObstacle obstacle = MakeMovingBox(4, 0.0, 3.0, 0.0);
  obstacle.is_static = true;
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.push_back(obstacle);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "static-only scene should still be valid");
  ExpectTrue(space.moving_obstacle_count == 0, "static obstacle is not moving");
  ExpectTrue(space.occupied.empty(), "static obstacle should not occupy l");
  ExpectTrue(space.passable.size() == 1, "no occupancy should leave one gap");
  ExpectTrue(HasInterval(space.passable, -12.0, 12.0, 0.05),
             "empty occupancy should span the lateral domain");
}

void TestFreeLRequiresLeadReferenceLine() {
  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(WorldModel{}, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(!space.valid, "missing lead reference line should be invalid");
  ExpectTrue(space.invalid_reason == "no lead reference line",
             "missing lead reference line should explain why");
}

void TestFreeLOccupiesApproachingObstacleInFuture() {
  // Absolute vehicle-frame prediction: obstacle starts ahead of the bumper
  // window and closes in; after subtracting ego travel it enters the window
  // within 2s and expands occupied l.
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.push_back(
      MakeMovingBox(6, 20.0, 3.0, 5.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "approaching-obstacle scene should be valid");
  ExpectTrue(space.passable.size() == 2,
             "future relative pose should enter the bumper window");
  ExpectTrue(HasInterval(space.passable, -12.0, 2.0, 0.05),
             "right of the approaching obstacle should stay open");
  ExpectTrue(HasInterval(space.passable, 4.0, 12.0, 0.05),
             "left of the approaching obstacle should stay open");
}

void TestSearchSpaceTaskStoresFreeL() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(10.0);
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  AddStraightLeadReferenceLine(world_model);
  world_model->has_prediction_obstacles = true;
  world_model->prediction_obstacles.push_back(MakeMovingBox(5, 0.0, 2.5, 1.0));

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  SearchSpaceTask task(injector);
  ExpectTrue(task.Init(), "search space task should init");
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search space task should execute without a primary risk");
  const auto& space =
      frame.safety_codriver_model().action_workspace.search_space();
  ExpectTrue(!space.valid, "no primary risk should keep search space closed");
  ExpectTrue(space.lateral_free_l.valid,
             "free-l should still be filled without a primary risk");
  ExpectTrue(space.lateral_free_l.passable.size() == 2,
             "one in-window obstacle should leave two passable intervals");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestFreeLSplitsAroundTwoObstaclesInsideBoundaries();
  deepway::safety_guardian::TestLatSearchUsesConfiguredHalfWidthAndBuffer();
  deepway::safety_guardian::TestFilterKeepsOnlyNearestPassablePerSide();
  deepway::safety_guardian::TestLatSearchDropsNarrowIntervals();
  deepway::safety_guardian::TestFreeLExpandsWhenObstacleEntersLater();
  deepway::safety_guardian::TestFreeLIgnoresStaticObstacles();
  deepway::safety_guardian::TestFreeLRequiresLeadReferenceLine();
  deepway::safety_guardian::TestFreeLOccupiesApproachingObstacleInFuture();
  deepway::safety_guardian::TestSearchSpaceTaskStoresFreeL();
  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures << " failure(s)\n";
    return 1;
  }
  std::cout << "lateral_free_l_space_unit_test passed\n";
  return 0;
}
