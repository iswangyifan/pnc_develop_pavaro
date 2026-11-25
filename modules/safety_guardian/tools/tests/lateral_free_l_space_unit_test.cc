/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "common/config/safety_guardian_config_loader.h"
#include "common/debug/debug_frame_jsonl_writer.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/escape_predicted_trajectory.h"
#include "common/ego/planning_path_collision.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/gflags/global_gflags.h"
#include "common/guardian/guardian_output.h"
#include "common/risk/risk_evidence.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/lateral_free_l_space.h"
#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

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

void AddAngledLeadReferenceLine(WorldModel* world_model, double heading) {
  world_model->has_lead_reference_line = true;
  world_model->lead_reference_line.id = "reference_line_9999";
  world_model->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  world_model->lead_reference_line.source = "pnc_ref_lines.reference_points";
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  for (double arc = -30.0; arc <= 60.0; arc += 10.0) {
    world_model->lead_reference_line.points.push_back(
        WorldModelLanePoint{arc * cos_h, arc * sin_h});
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
  obstacle.native_vx = vx;
  obstacle.native_vy = 0.0;
  obstacle.is_debug_obstacle = 1;
  return obstacle;
}

void AddProcessedObstacle(WorldModel* world_model,
                          WorldModelObstacle obstacle) {
  if (!obstacle.is_static) {
    obstacle.collision_prediction_cached = true;
    if (!obstacle.prediction_trajectories.empty()) {
      obstacle.collision_prediction_trajectories = obstacle.prediction_trajectories;
    } else {
      obstacle.collision_prediction_trajectories = {BuildKinematicTrajectory(obstacle, 5.0, 0)};
    }
  }
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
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

bool ContainsL(const std::vector<LateralLInterval>& intervals, double l) {
  for (const auto& interval : intervals) {
    if (interval.l_min <= l && l <= interval.l_max) {
      return true;
    }
  }
  return false;
}

void TestRearVehiclePreservesCurrentEgoLOnFutureEntry() {
  for (double reference_y : {-0.8, 0.218735}) {
    for (int frame : {61, 62}) {
      WorldModel world;
      AddStraightLeadReferenceLine(&world);
      // Isolate rear-vehicle protection from the missing-road-boundary cap.
      AddRoadBoundary(&world, "left_boundary", 6.0);
      AddRoadBoundary(&world, "right_boundary", -6.0);
      for (auto& point : world.lead_reference_line.points) {
        point.y = reference_y;
      }
      const bool entered = frame == 62;
      auto rear = MakeMovingBox(9735, entered ? -16.643365 : -16.978883,
                                entered ? -0.803922 : -0.874634,
                                entered ? 7.918171 : 7.945683);
      rear.type = WorldModelObstacle::ObstacleType::VEHICLE;
      rear.length = entered ? 4.353777 : 4.318821;
      rear.width = entered ? 1.802881 : 1.796448;
      AddProcessedObstacle(&world, rear);
      const auto space = BuildLateralFreeLSpace(
          world, MakeEgo(entered ? 3.939211 : 4.211298), 6.521, -1.454,
          1.275, 0.2, 0.2, 0.6, 6.0);
      ExpectTrue(space.valid, "rear future-entry scene should be valid");
      ExpectNear(space.ego_l_m, -reference_y, 1.0e-6,
                 "protect actual ego l rather than reference l=0");
      ExpectTrue(ContainsL(space.lat_search_space, space.ego_l_m),
                 "rear prediction entering the window must keep ego l searchable");
    }
  }
}

void TestRearVehicleKeepsOccupancyOutsideEgoCorridor() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  auto rear = MakeMovingBox(9735, -7.0, 0.0, 8.0);
  rear.type = WorldModelObstacle::ObstacleType::VEHICLE;
  rear.width = 10.0;
  AddProcessedObstacle(&world, rear);
  const auto space = BuildLateralFreeLSpace(
      world, MakeEgo(4.0), 6.521, -1.454, 1.275, 0.2, 0.2, 0.6, 6.0);
  ExpectTrue(space.valid && ContainsL(space.lat_search_space, space.ego_l_m),
             "rear-only occupancy leaves a usable center interval after inset");
  ExpectTrue(ContainsL(space.occupied, -3.0) &&
                 ContainsL(space.occupied, 3.0),
             "rear vehicles still occupy l outside the current ego corridor");
  for (const auto& interval : space.lat_search_space) {
    ExpectTrue(interval.l_max - interval.l_min >= 0.1,
               "ego protection must survive minimum-width filtering and splitting");
  }
}

void TestOtherOccupancyCanStillExcludeCurrentEgoL() {
  for (const std::string kind : {"front_vehicle", "overlapping_vehicle",
                                 "rear_pedestrian", "rear_barrier",
                                 "road_boundary"}) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    auto rear = MakeMovingBox(9735, -7.0, 0.0, 8.0);
    rear.type = WorldModelObstacle::ObstacleType::VEHICLE;
    AddProcessedObstacle(&world, rear);
    if (kind == "road_boundary") {
      AddRoadBoundary(&world, "left_boundary", 0.5);
    } else {
      const bool behind = kind == "rear_pedestrian" || kind == "rear_barrier";
      const double other_x = behind ? -5.0 :
                             kind == "front_vehicle" ? 5.0 : -2.0;
      auto other = MakeMovingBox(2, other_x, 0.0, 4.0);
      other.type = kind == "rear_pedestrian"
                       ? WorldModelObstacle::ObstacleType::PEDESTRIAN
                       : kind == "rear_barrier"
                             ? WorldModelObstacle::ObstacleType::BARRIER
                             : WorldModelObstacle::ObstacleType::VEHICLE;
      AddProcessedObstacle(&world, other);
    }
    const auto space = BuildLateralFreeLSpace(
        world, MakeEgo(4.0), 6.521, -1.454, 1.275, 0.2, 0.2, 0.6, 6.0);
    ExpectTrue(space.valid &&
                   !ContainsL(space.lat_search_space, space.ego_l_m),
               kind + " must still exclude ego l alongside a protected rear vehicle");
  }
}

void TestRearVehicleProtectionUsesCurrentBodyAndActiveRear() {
  struct Case {
    double rear_x;
    double length;
    double width;
    double heading;
    bool is_static;
    bool protected_l;
  };
  for (const auto& sample : std::vector<Case>{
           {-1.454, 2.0, 2.0, 0.0, false, true},
           {-1.454, 2.0, 2.0, 0.0, true, true},
           {-12.0, 2.0, 2.0, 0.0, false, false},
           {-1.454, 10.0, 2.0, 0.0, false, false},
           {-1.454, 2.0, 10.0, std::acos(-1.0) * 0.5, false, false}}) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    auto vehicle = MakeMovingBox(9735, -5.0, 0.0, 0.0);
    vehicle.type = WorldModelObstacle::ObstacleType::VEHICLE;
    vehicle.length = sample.length;
    vehicle.width = sample.width;
    vehicle.heading = sample.heading;
    vehicle.is_static = sample.is_static;
    AddProcessedObstacle(&world, vehicle);
    const auto space = BuildLateralFreeLSpace(
        world, MakeEgo(0.0), 6.521, sample.rear_x,
        1.275, 0.2, 0.2, 0.6, 6.0);
    ExpectTrue(space.valid &&
                   ContainsL(space.lat_search_space, space.ego_l_m) ==
                       sample.protected_l,
               "rear protection uses the whole current vehicle body and active rear");
  }
}

void TestFreeLSplitsAroundTwoObstaclesInsideBoundaries() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 6.0);
  AddRoadBoundary(&world_model, "right_boundary", -6.0);
  AddProcessedObstacle(&world_model, MakeMovingBox(1, 0.0, 3.0, 1.0));
  AddProcessedObstacle(&world_model, MakeMovingBox(2, 0.0, -3.0, 1.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "two-obstacle scene should be valid");
  ExpectNear(space.window_front_m, 5.0, 1.0e-6,
             "10 m/s should use the 5 m front margin");
  ExpectNear(space.ego_s_m, 30.0, 1.0e-3, "ego should project onto x=0");
  ExpectTrue(space.sample_count == 14,
             "2.5s / 0.2s samples 0..2.4 plus the exact 2.5s end");
  ExpectTrue(HasInterval(space.passable, -6.0, -4.0, 0.05),
             "right gap should sit between boundary and obstacle");
  ExpectTrue(HasInterval(space.passable, -2.0, 2.0, 0.05),
             "center gap should sit between the two obstacles");
  ExpectTrue(HasInterval(space.passable, 4.0, 6.0, 0.05),
             "left gap should sit between obstacle and boundary");
  ExpectTrue(space.passable.size() == 3, "two obstacles should leave 3 gaps");
  // half_w=1.3, buffer=0.2 → inset 1.5 on the crossing gap [-2,2], then split
  // at l = 0. Side leftovers stay in passable only.
  ExpectTrue(HasInterval(space.lat_search_space, -0.5, 0.0, 0.05),
             "right lat_search is the shrunk crossing gap below 0");
  ExpectTrue(HasInterval(space.lat_search_space, 0.0, 0.5, 0.05),
             "left lat_search is the shrunk crossing gap above 0");
  ExpectTrue(space.lat_search_space.size() == 2,
             "crossing passable yields at most one lat_search per side");
}

void TestFrontWindowMinIsConfigurable() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  const LateralFreeLSpace fallback =
      BuildLateralFreeLSpace(world_model, MakeEgo(2.0), 6.521, -1.454);
  ExpectNear(fallback.window_front_m, 5.0, 1.0e-6,
             "low speed should default to the 5 m front margin");
  const LateralFreeLSpace configured = BuildLateralFreeLSpace(
      world_model, MakeEgo(2.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0, 12.0, 0.0,
      0.0, 3.0);
  ExpectNear(configured.window_front_m, 3.0, 1.0e-6,
             "front margin should follow front_window_min_m");
  const LateralFreeLSpace invalid = BuildLateralFreeLSpace(
      world_model, MakeEgo(2.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0, 12.0, 0.0,
      0.0, -1.0);
  ExpectNear(invalid.window_front_m, 5.0, 1.0e-6,
             "negative front margin should fall back to 5 m");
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
  ExpectTrue(HasInterval(space.lat_search_space, -4.8, 0.0, 0.05),
             "right lat_search = [l_min+1.2, 0]");
  ExpectTrue(HasInterval(space.lat_search_space, 0.0, 4.8, 0.05),
             "left lat_search = [0, l_max-1.2]");
  ExpectTrue(space.lat_search_space.size() == 2,
             "crossing empty corridor splits into one lat_search per side");
  ExpectNear(space.ego_half_width_m, 1.0, 1.0e-9, "store half width");
  ExpectNear(space.lat_search_buffer_m, 0.2, 1.0e-9, "store buffer");
  ExpectNear(space.lateral_domain_m, 12.0, 1.0e-9, "default lateral domain");
}

void TestLatSearchKeepsNearestGapEachSide() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  // Occupied bands create two right gaps and one wide left gap. No passable
  // crosses l = 0, so lat_search keeps the nearest left gap and nearest right
  // gap, then drops farther same-side leftovers.
  WorldModelObstacle far_right = MakeMovingBox(10, 0.0, -5.0, 0.0);
  far_right.width = 1.0;
  far_right.length = 2.0;
  WorldModelObstacle near_right = MakeMovingBox(11, 0.0, -2.0, 0.0);
  near_right.width = 1.0;
  WorldModelObstacle near_left = MakeMovingBox(12, 0.0, 2.0, 0.0);
  near_left.width = 1.0;
  AddProcessedObstacle(&world_model, far_right);
  AddProcessedObstacle(&world_model, near_right);
  AddProcessedObstacle(&world_model, near_left);
  AddRoadBoundary(&world_model, "left_boundary", 8.0);
  AddRoadBoundary(&world_model, "right_boundary", -8.0);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.0, 0.2, 0.2);
  ExpectTrue(space.valid, "multi-gap scene should be valid");
  ExpectTrue(space.passable.size() > 3,
             "raw passable keeps interrupted gaps for debug");
  ExpectTrue(HasInterval(space.lat_search_space, -0.3, 0.0, 0.05),
             "crossing [-1.5,1.5] shrinks then splits at 0 on the right");
  ExpectTrue(HasInterval(space.lat_search_space, 0.0, 0.3, 0.05),
             "crossing [-1.5,1.5] shrinks then splits at 0 on the left");
  ExpectTrue(space.lat_search_space.size() == 2,
             "farther same-side gaps must not become extra lat_search");
  for (const auto& interval : space.lat_search_space) {
    ExpectTrue(!(interval.l_min > 1.0 || interval.l_max < -1.0),
               "side gaps beyond occupied must not become lat_search");
  }
}

void TestLatSearchPicksNearestWhenEgoInsideOccupied() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(&world_model, MakeMovingBox(20, 0.0, 0.0, 0.0));
  WorldModelObstacle far_left = MakeMovingBox(21, 0.0, 6.0, 0.0);
  far_left.width = 1.0;
  AddProcessedObstacle(&world_model, far_left);
  WorldModelObstacle far_right = MakeMovingBox(22, 0.0, -6.0, 0.0);
  far_right.width = 1.0;
  AddProcessedObstacle(&world_model, far_right);
  AddRoadBoundary(&world_model, "left_boundary", 8.0);
  AddRoadBoundary(&world_model, "right_boundary", -8.0);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.0, 0.2, 0.2);
  ExpectTrue(space.valid, "ego-in-occupied scene should be valid");
  ExpectTrue(HasInterval(space.occupied, -1.0, 1.0, 0.05),
             "center box occupies across l = 0");
  ExpectTrue(space.lat_search_space.size() == 2,
             "no crossing gap still yields one nearest gap per side");
  for (const auto& interval : space.lat_search_space) {
    ExpectTrue(interval.l_max <= 1.0e-6 || interval.l_min >= -1.0e-6,
               "lat_search must not recross occupied at l = 0");
    ExpectTrue(!(interval.l_min > 5.0 || interval.l_max < -5.0),
               "farther same-side leftovers must stay out of lat_search");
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

void TestFreeLRespectsConfiguredLateralDomain() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 12.0);
  AddRoadBoundary(&world_model, "right_boundary", -12.0);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0,
      /*lateral_domain_m=*/8.0);
  ExpectTrue(space.valid, "custom domain scene should be valid");
  ExpectNear(space.lateral_domain_m, 8.0, 1.0e-9, "store configured domain");
  ExpectTrue(HasInterval(space.passable, -8.0, 8.0, 0.05),
             "empty occupancy should span the configured domain");

  const LateralFreeLSpace fallback = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0,
      /*lateral_domain_m=*/0.0);
  ExpectNear(fallback.lateral_domain_m, 12.0, 1.0e-9,
             "non-positive domain falls back to 12");
  ExpectTrue(HasInterval(fallback.passable, -12.0, 12.0, 0.05),
             "fallback domain should span ±12");
}

void TestFreeLExpandsWhenObstacleEntersLater() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(&world_model, MakeMovingBox(3, 8.0, 0.0, -10.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "future-entry scene should be valid");
  ExpectTrue(space.passable.size() == 2,
             "an obstacle that enters later should split passable l");
  ExpectTrue(HasInterval(space.passable, -4.0, -1.0, 0.05),
             "entering obstacle leaves a right gap within the no-boundary cap");
  ExpectTrue(HasInterval(space.passable, 1.0, 4.0, 0.05),
             "entering obstacle leaves a left gap within the no-boundary cap");
}

void TestFreeLStopsHalfSecondAfterObstacleCollision() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  auto obstacle = MakeMovingBox(31, 0.0, 3.0, 0.0);
  obstacle.vy = -4.0;
  obstacle.native_vy = obstacle.vy;
  obstacle.collision_info.evaluated = true;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.ttc_sec = 0.3;
  AddProcessedObstacle(&world_model, obstacle);
  const auto ego = MakeEgo(0.0);

  auto check_min = [&](double expected, const std::string& message) {
    const auto space = BuildLateralFreeLSpace(world_model, ego);
    ExpectTrue(space.valid && space.occupied.size() == 1, message);
    if (space.occupied.size() == 1) {
      ExpectNear(space.occupied.front().l_min, expected, 1.0e-9, message);
      ExpectNear(space.occupied.front().l_max, 4.0, 1.0e-9,
                 "current occupancy remains included");
    }
  };
  check_min(-1.2, "occupancy extends 0.5 s beyond collision TTC");
  auto& collision =
      world_model.processed_prediction_obstacles.front().collision_info;
  collision.ttc_sec = 0.35;
  check_min(-1.4, "include the exact off-grid TTC plus 0.5 s cutoff");
  collision.ttc_sec = 0.4;
  check_min(-1.6, "include the exact 0.9 s cutoff between grid samples");
  collision.ttc_sec = 0.0;
  check_min(0.0, "current collision projects occupancy through 0.5 s");
  collision.ttc_sec = 1.4;
  check_min(-5.6, "TTC plus 0.5 s below 2.5 s retains the exact cutoff");
  collision.ttc_sec = 1.8;
  check_min(-7.2, "TTC plus 0.5 s = 2.3 s retains the exact cutoff");
  collision.ttc_sec = 2.0;
  check_min(-8.0, "TTC plus 0.5 s reaches the 2.5 s horizon");
  collision.ttc_sec = 2.3;
  check_min(-8.0, "TTC plus 0.5 s is capped at 2.5 s");
  collision.ttc_sec = 3.0;
  check_min(-8.0, "collision after horizon keeps original 2.5s occupancy");
  collision.ttc_sec = 0.3;
  collision.has_collision = false;
  check_min(-8.0, "no collision ignores a stale TTC");
  collision.has_collision = true;
  for (double invalid_ttc : {-0.1, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
    collision.ttc_sec = invalid_ttc;
    check_min(-8.0, "invalid TTC keeps original 2.5s occupancy");
  }

  collision.ttc_sec = 0.3;
  auto other = MakeMovingBox(32, 0.0, -3.0, 0.0);
  other.vy = -2.0;
  other.native_vy = other.vy;
  AddProcessedObstacle(&world_model, other);
  const auto independent = BuildLateralFreeLSpace(world_model, ego);
  ExpectTrue(HasInterval(independent.occupied, -9.0, -2.0, 1.0e-9),
             "another obstacle without collision still occupies its full horizon");
  ExpectTrue(HasInterval(independent.occupied, -1.2, 4.0, 1.0e-9),
             "collision cutoff remains local to the colliding obstacle");
}

void TestFreeLUsesPerTypeDynamicHorizon() {
  const auto l_min_for = [](WorldModelObstacle::ObstacleType type,
                            double vehicle_horizon_sec,
                            double vru_horizon_sec) {
    WorldModel world_model;
    AddStraightLeadReferenceLine(&world_model);
    auto obstacle = MakeMovingBox(33, 0.0, 3.0, 0.0);
    obstacle.type = type;
    obstacle.vy = -4.0;
    obstacle.native_vy = obstacle.vy;
    AddProcessedObstacle(&world_model, obstacle);
    const auto space = BuildLateralFreeLSpace(
        world_model, MakeEgo(0.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0, 12.0,
        0.0, 0.0, 5.0, -1.0, vehicle_horizon_sec, vru_horizon_sec);
    return space.occupied.size() == 1U ? space.occupied.front().l_min : 0.0;
  };
  using Type = WorldModelObstacle::ObstacleType;
  ExpectNear(l_min_for(Type::VEHICLE, 2.5, 2.5), -8.0, 1.0e-9,
             "vehicle occupancy projects the default 2.5 s");
  ExpectNear(l_min_for(Type::PEDESTRIAN, 2.5, 2.5), -8.0, 1.0e-9,
             "pedestrian occupancy projects the default 2.5 s");
  ExpectNear(l_min_for(Type::VEHICLE, 2.0, 3.0), -6.0, 1.0e-9,
             "configured vehicle horizon 2 s");
  ExpectNear(l_min_for(Type::BICYCLE, 2.0, 3.0), -10.0, 1.0e-9,
             "configured VRU horizon 3 s applies to bicycles");
  ExpectNear(l_min_for(Type::PEDESTRIAN, 2.0, -1.0), -6.0, 1.0e-9,
             "non-positive VRU horizon falls back to the vehicle horizon");
  ExpectNear(l_min_for(Type::VEHICLE, 0.0, 0.0), -8.0, 1.0e-9,
             "non-positive vehicle horizon falls back to 2.5 s");
}

WorldModelObstacle::PredictionTrajectory MakeLinearTrajectory(
    double x0, double y0, double vx, double vy, double theta) {
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 50; ++i) {
    const double t = 0.1 * i;
    WorldModelObstacle::TrajectoryPoint point;
    point.x = x0 + vx * t;
    point.y = y0 + vy * t;
    point.theta = theta;
    point.v = std::hypot(vx, vy);
    point.relative_time = t;
    trajectory.points.push_back(point);
  }
  return trajectory;
}

WorldModelObstacle MakeLinearMover(
    uint32_t id, WorldModelObstacle::ObstacleType type, double x0, double y0,
    double vx, double vy, double theta = 0.0) {
  WorldModelObstacle obstacle = MakeMovingBox(id, x0, y0, vx);
  obstacle.type = type;
  obstacle.heading = theta;
  obstacle.vy = vy;
  obstacle.native_vy = vy;
  obstacle.prediction_trajectories = {
      MakeLinearTrajectory(x0, y0, vx, vy, theta)};
  return obstacle;
}

LateralFreeLSpace BuildWithLateralHorizon(const WorldModel& world_model,
                                          double ego_speed_mps,
                                          double lateral_horizon_sec,
                                          double vru_lateral_horizon_sec,
                                          double crossing_heading_deg = 45.0) {
  return BuildLateralFreeLSpace(
      world_model, MakeEgo(ego_speed_mps), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0,
      12.0, 0.0, 0.0, 5.0, -1.0, 2.5, 2.5, lateral_horizon_sec,
      vru_lateral_horizon_sec, crossing_heading_deg);
}

void TestFreeLLateralHorizonFreezesDriftOnly() {
  // Co-moving vehicle drifting toward ego at 1 m/s: s stays in the window,
  // l_max = -4 + vy * t_lat + 1.
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(
      &world_model,
      MakeLinearMover(41, WorldModelObstacle::ObstacleType::VEHICLE, 3.0,
                      -4.0, 10.0, 1.0));
  const auto legacy = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0, 12.0,
      0.0, 0.0, 5.0, -1.0, 2.5, 2.5);
  ExpectTrue(HasInterval(legacy.occupied, -5.0, -0.5, 1.0e-6),
             "default call keeps the full 2.5 s lateral drift");
  for (double disabled : {2.5, 3.0, 0.0, -1.0}) {
    const auto space = BuildWithLateralHorizon(world_model, 10.0, disabled,
                                               disabled);
    ExpectTrue(HasInterval(space.occupied, -5.0, -0.5, 1.0e-6) &&
                   space.lateral_frozen_trajectory_count == 0,
               "lateral horizon <= 0 or >= dynamic horizon is a no-op: " +
                   std::to_string(disabled));
  }
  const auto frozen = BuildWithLateralHorizon(world_model, 10.0, 1.0, -1.0);
  ExpectTrue(HasInterval(frozen.occupied, -5.0, -2.0, 1.0e-6),
             "l freezes at the 1.0 s lateral horizon");
  ExpectTrue(frozen.lateral_frozen_trajectory_count == 1 &&
                 frozen.crossing_trajectory_count == 0,
             "drifting vehicle counted as frozen, not crossing");
  ExpectNear(frozen.lateral_horizon_sec, 1.0, 1.0e-9,
             "debug lateral horizon");
  ExpectNear(frozen.vru_lateral_horizon_sec, 1.0, 1.0e-9,
             "non-positive VRU lateral horizon falls back to vehicle");
}

void TestFreeLLateralHorizonKeepsLongitudinalTiming() {
  // Slower vehicle ahead (ego 10 m/s, it 5 m/s) only enters the moving
  // window around t = 1.5 s, after the 1.0 s lateral horizon.
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(
      &world_model,
      MakeLinearMover(42, WorldModelObstacle::ObstacleType::VEHICLE, 20.0,
                      -4.0, 5.0, 0.5));
  const auto baseline = BuildWithLateralHorizon(world_model, 10.0, -1.0, -1.0);
  ExpectTrue(HasInterval(baseline.occupied, -4.2, -1.75, 1.0e-6),
             "baseline occupies the drifted l over t = 1.6..2.5 s");
  const auto frozen = BuildWithLateralHorizon(world_model, 10.0, 1.0, 1.0);
  ExpectTrue(frozen.occupied.size() == 1U &&
                 HasInterval(frozen.occupied, -4.5, -2.5, 1.0e-6),
             "late window entry still occupies, with l frozen at 1.0 s");
}

void TestFreeLLateralHorizonSkipsCrossing() {
  // Pedestrian crossing straight toward the lead (90 deg).
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(
      &world_model,
      MakeLinearMover(43, WorldModelObstacle::ObstacleType::PEDESTRIAN, 3.0,
                      -5.0, 0.0, 1.5));
  const auto baseline = BuildWithLateralHorizon(world_model, 0.0, -1.0, -1.0);
  ExpectTrue(HasInterval(baseline.occupied, -6.0, -0.25, 1.0e-6),
             "crossing pedestrian baseline occupancy");
  const auto crossing = BuildWithLateralHorizon(world_model, 0.0, 1.0, 1.0);
  ExpectTrue(HasInterval(crossing.occupied, -6.0, -0.25, 1.0e-6) &&
                 crossing.crossing_trajectory_count == 1 &&
                 crossing.lateral_frozen_trajectory_count == 0,
             "crossing trajectory keeps its full lateral motion");
  const auto forced = BuildWithLateralHorizon(world_model, 0.0, 1.0, 1.0,
                                              /*crossing_heading_deg=*/95.0);
  ExpectTrue(HasInterval(forced.occupied, -6.0, -2.5, 1.0e-6) &&
                 forced.lateral_frozen_trajectory_count == 1,
             "crossing threshold above 90 deg freezes it");
}

void TestFreeLLateralHorizonPerType() {
  const auto l_max_for = [](WorldModelObstacle::ObstacleType type,
                            double vehicle_lateral, double vru_lateral) {
    WorldModel world_model;
    AddStraightLeadReferenceLine(&world_model);
    AddProcessedObstacle(&world_model,
                         MakeLinearMover(44, type, 3.0, -4.0, 10.0, 1.0));
    const auto space = BuildWithLateralHorizon(world_model, 10.0,
                                               vehicle_lateral, vru_lateral);
    return space.occupied.size() == 1U ? space.occupied.front().l_max : 0.0;
  };
  using Type = WorldModelObstacle::ObstacleType;
  ExpectNear(l_max_for(Type::BICYCLE, 2.5, 1.0), -2.0, 1.0e-6,
             "bicycle uses the VRU lateral horizon");
  ExpectNear(l_max_for(Type::VEHICLE, 2.5, 1.0), -0.5, 1.0e-6,
             "vehicle ignores the VRU lateral horizon");
  ExpectNear(l_max_for(Type::PEDESTRIAN, 1.0, -1.0), -2.0, 1.0e-6,
             "non-positive VRU lateral horizon uses the vehicle value");
}

void TestFreeLLateralHorizonOnAngledReference() {
  // Lead tilted 0.3 rad; the obstacle runs along it at ego speed and drifts
  // 1 m/s toward it. Frozen l must not pick up the along-lead advance.
  const double heading = 0.3;
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  WorldModel world_model;
  AddAngledLeadReferenceLine(&world_model, heading);
  const double x0 = 3.0 * c + 4.0 * s;
  const double y0 = 3.0 * s - 4.0 * c;
  const double vx = 10.0 * c - 1.0 * s;
  const double vy = 10.0 * s + 1.0 * c;
  AddProcessedObstacle(
      &world_model,
      MakeLinearMover(45, WorldModelObstacle::ObstacleType::VEHICLE, x0, y0,
                      vx, vy, heading));
  const auto baseline = BuildWithLateralHorizon(world_model, 10.0, -1.0, -1.0);
  ExpectTrue(HasInterval(baseline.occupied, -5.0, -0.5, 1.0e-6),
             "angled lead baseline occupancy");
  const auto frozen = BuildWithLateralHorizon(world_model, 10.0, 1.0, 1.0);
  ExpectTrue(HasInterval(frozen.occupied, -5.0, -2.0, 1.0e-6),
             "angled lead frozen l stays at the 1.0 s value");
}

void TestLateralHorizonConfigLoads() {
  const char* path = "/tmp/free_l_lateral_horizon_config_test.conf";
  {
    std::ofstream stream(path);
    stream << "lateral_escape.occupied_lateral_horizon_sec = 1.2\n"
           << "lateral_escape.occupied_vru_lateral_horizon_sec = 0.8\n"
           << "lateral_escape.occupied_crossing_heading_deg = 60.0\n";
  }
  SafetyGuardianConfig loaded;
  std::string error;
  const SafetyGuardianConfig defaults;
  ExpectTrue(LoadSafetyGuardianConfig(path, &loaded, &error) &&
                 loaded.lateral_escape.occupied_lateral_horizon_sec == 1.2 &&
                 loaded.lateral_escape.occupied_vru_lateral_horizon_sec ==
                     0.8 &&
                 loaded.lateral_escape.occupied_crossing_heading_deg == 60.0,
             "lateral horizon config loads: " + error);
  ExpectTrue(defaults.lateral_escape.occupied_lateral_horizon_sec < 0.0 &&
                 defaults.lateral_escape.occupied_vru_lateral_horizon_sec <
                     0.0,
             "lateral horizon defaults disable the freeze");
  std::remove(path);
}

void TestFreeLUsesVruObstacleBuffer() {
  const auto occupied_for = [](WorldModelObstacle::ObstacleType type,
                               double vru_buffer_m) {
    WorldModel world_model;
    AddStraightLeadReferenceLine(&world_model);
    WorldModelObstacle obstacle = MakeMovingBox(5, 0.0, 4.0, 0.0);
    obstacle.is_static = true;
    obstacle.type = type;
    AddProcessedObstacle(&world_model, obstacle);
    return BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454,
                                  1.3, 0.2, 0.2, 0.6, 12.0, 0.0, 0.0, 5.0,
                                  vru_buffer_m);
  };
  const auto pedestrian =
      occupied_for(WorldModelObstacle::ObstacleType::PEDESTRIAN, 1.0);
  ExpectTrue(HasInterval(pedestrian.occupied, 2.0, 6.0, 0.05),
             "pedestrian occupies width/2 + 1.0 VRU buffer");
  const auto bicycle =
      occupied_for(WorldModelObstacle::ObstacleType::BICYCLE, 1.0);
  ExpectTrue(HasInterval(bicycle.occupied, 2.0, 6.0, 0.05),
             "bicycle occupies width/2 + 1.0 VRU buffer");
  const auto vehicle =
      occupied_for(WorldModelObstacle::ObstacleType::VEHICLE, 1.0);
  ExpectTrue(HasInterval(vehicle.occupied, 2.4, 5.6, 0.05),
             "vehicle keeps the generic 0.6 buffer");
  const auto disabled =
      occupied_for(WorldModelObstacle::ObstacleType::PEDESTRIAN, -1.0);
  ExpectTrue(HasInterval(disabled.occupied, 2.4, 5.6, 0.05),
             "negative VRU buffer falls back to the generic 0.6");
}

void TestFreeLOccupiesStaticAtT0Only() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  // Static box in-window at y=3. Even with closing-in velocity / would-be
  // future entry, free-l only uses t = 0.
  WorldModelObstacle obstacle = MakeMovingBox(4, 0.0, 3.0, -10.0);
  obstacle.is_static = true;
  AddProcessedObstacle(&world_model, obstacle);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "static-in-window scene should be valid");
  ExpectTrue(space.moving_obstacle_count == 0, "static is not counted as moving");
  ExpectTrue(HasInterval(space.occupied, 2.0, 4.0, 0.05),
             "static at t=0 occupies the current box width about y=3");
  ExpectTrue(space.passable.size() == 1 &&
                 HasInterval(space.passable, -4.0, 2.0, 1e-9),
             "static box at the cap leaves only the no-boundary domain open");
}

void TestFreeLOccupiesStaticInside3sWindow() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  // 25 m ahead at 10 m/s is inside v*3s but outside the 0.5s mover window.
  WorldModelObstacle obstacle = MakeMovingBox(8, 25.0, 3.0, -20.0);
  obstacle.is_static = true;
  AddProcessedObstacle(&world_model, obstacle);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "static-in-3s-window scene should be valid");
  ExpectNear(space.window_front_m, 5.0, 1.0e-6,
             "moving window stays 0.5s");
  ExpectTrue(HasInterval(space.occupied, 2.0, 4.0, 0.05),
             "static 25m ahead at 10 m/s should occupy under the 3s window");
}

void TestBoundariesUseStatic3sWindow() {
  struct WindowCase {
    double speed;
    double start_x;
    double end_x;
    bool occupied;
  };
  for (const auto& sample : std::vector<WindowCase>{
           {10.0, 20.0, 24.0, true},
           {-10.0, 20.0, 24.0, true},
           {10.0, 38.0, 40.0, false},
           {10.0, -9.0, -8.0, false},
           {0.0, 9.0, 10.0, true},
           {1.0, 9.0, 10.0, true},
           {0.0, 13.0, 14.0, false}}) {
    for (const std::string kind : {"ROAD_BOUNDARY", "GUARDRAIL", "OCC"}) {
      for (double side : {-1.0, 1.0}) {
        WorldModel world;
        AddStraightLeadReferenceLine(&world);
        const double y = side * 3.0;
        if (kind == "OCC") {
          WorldModelOccPolygon rail;
          rail.type = kOccGuardrailType;
          rail.sub_type = kOccGuardrailSubType;
          rail.is_static = true;
          rail.points = {{sample.start_x, y}, {sample.end_x, y}};
          world.has_processed_occ_polygons = true;
          world.processed_occ_polygons.push_back(rail);
        } else {
          WorldModelLaneLine line;
          line.type = kind;
          line.points = {{sample.start_x, y}, {sample.end_x, y}};
          world.has_lane_lines = true;
          world.lane_lines.push_back(line);
        }
        const auto space = BuildLateralFreeLSpace(
            world, MakeEgo(sample.speed), 6.521, -1.454, 1.275, 0.2, 0.2,
            0.6, 6.0, 0.8);
        const std::string label = kind + " speed=" +
            std::to_string(sample.speed) + " start=" +
            std::to_string(sample.start_x) + " side=" + std::to_string(side);
        ExpectTrue(space.valid, label + " is valid");
        if (sample.occupied) {
          const double edge = side * (3.0 - 0.8);
          ExpectTrue(HasInterval(space.occupied,
                         side < 0.0 ? -6.0 : edge,
                         side < 0.0 ? edge : 6.0, 1.0e-6),
                     label + " contributes static occupancy with boundary buffer");
          const double center_edge = side * (3.0 - 0.8 - 1.275 - 0.2);
          ExpectTrue(HasInterval(space.lat_search_space,
                         side < 0.0 ? center_edge : 0.0,
                         side < 0.0 ? 0.0 : center_edge, 1.0e-6),
                     label + " preserves body half-width and search buffer");
        } else {
          ExpectTrue(space.occupied.empty(),
                     label + " outside static bumper window stays excluded");
        }
      }
    }
  }
}

void TestFreeLStaticOutsideWindowDoesNotOccupy() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  // ~33.5 m ahead of the bumper: outside v*3s = 30 m at 10 m/s, and static
  // must not use future poses.
  WorldModelObstacle obstacle = MakeMovingBox(9, 40.0, 3.0, -20.0);
  obstacle.is_static = true;
  AddProcessedObstacle(&world_model, obstacle);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "static-out-of-window scene should be valid");
  ExpectTrue(space.occupied.empty(),
             "static outside 3s bumper window at t=0 must not occupy");
  ExpectTrue(HasInterval(space.passable, -4.0, 4.0, 0.05),
             "no static occupancy leaves the no-boundary domain passable");
}

void TestFreeLIgnoresRawPredictionObstacles() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  world_model.has_prediction_obstacles = true;
  world_model.prediction_obstacles.push_back(MakeMovingBox(7, 0.0, 3.0, 1.0));
  // No processed list: free-l must not fall back to raw prediction.

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "raw-only scene should still be valid");
  ExpectTrue(space.moving_obstacle_count == 0,
             "raw prediction must not count as moving for free-l");
  ExpectTrue(space.occupied.empty(),
             "raw prediction must not occupy free-l");
  ExpectTrue(HasInterval(space.passable, -4.0, 4.0, 0.05),
             "without processed obstacles passable spans the no-boundary domain");
}

void TestFreeLIgnoresNonPrimaryDebugObstacles() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  WorldModelObstacle reserved = MakeMovingBox(1, 0.0, 3.0, 0.0);
  reserved.is_debug_obstacle = 0;
  reserved.is_static = true;
  AddProcessedObstacle(&world_model, reserved);
  WorldModelObstacle filtered = MakeMovingBox(2, 0.0, -3.0, 0.0);
  filtered.is_debug_obstacle = 2;
  filtered.is_static = true;
  AddProcessedObstacle(&world_model, filtered);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "non-primary debug scene should be valid");
  ExpectTrue(space.moving_obstacle_count == 0,
             "debug 0/2 must not count as moving occupancy");
  ExpectTrue(space.occupied.empty(),
             "is_debug_obstacle 0/2 must not occupy free-l");
}

void TestFreeLOccupiesOccGuardrailLikeBoundary() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  WorldModelOccPolygon guardrail;
  guardrail.id = 100;
  guardrail.has_id = true;
  guardrail.type = kOccGuardrailType;
  guardrail.sub_type = kOccGuardrailSubType;
  guardrail.is_static = true;
  guardrail.points.push_back(WorldModelOccPoint{-5.0, 3.0});
  guardrail.points.push_back(WorldModelOccPoint{5.0, 3.0});
  world_model.has_processed_occ_polygons = true;
  world_model.processed_occ_polygons.push_back(guardrail);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "occ guardrail scene should be valid");
  ExpectTrue(HasInterval(space.occupied, 3.0, 12.0, 0.05),
             "occ guardrail should occupy from nearest l to +domain");
  ExpectTrue(HasInterval(space.passable, -4.0, 3.0, 0.05),
             "OCC guardrail preserves its side; missing opposite side caps at 4m");
}

void TestFreeLIgnoresNonGuardrailOcc() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  WorldModelOccPolygon blob;
  blob.id = 7;
  blob.has_id = true;
  blob.type = 0;
  blob.sub_type = 0;
  blob.is_static = true;
  blob.points.push_back(WorldModelOccPoint{-1.0, 2.0});
  blob.points.push_back(WorldModelOccPoint{1.0, 2.0});
  blob.points.push_back(WorldModelOccPoint{1.0, 4.0});
  blob.points.push_back(WorldModelOccPoint{-1.0, 4.0});
  world_model.has_processed_occ_polygons = true;
  world_model.processed_occ_polygons.push_back(blob);

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "non-guardrail occ scene should be valid");
  ExpectTrue(space.occupied.empty(),
             "ordinary OCC polygons must not occupy free-l");
}

void TestFreeLRequiresLeadReferenceLine() {
  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(WorldModel{}, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(!space.valid, "missing lead reference line should be invalid");
  ExpectTrue(space.invalid_reason == "no lead reference line",
             "missing lead reference line should explain why");
}

void TestFreeLDoesNotLeakLWhenLeadIsAngled() {
  // After AES the lead is yawed relative to vehicle x. A long co-moving
  // side truck must occupy its Frenet width, not v*t*sin(heading) leaked by
  // subtracting ego travel from vehicle x.
  const double heading = 0.2;
  const double speed = 10.0;
  const double s = 10.0;
  const double l = -3.0;
  const double cos_h = std::cos(heading);
  const double sin_h = std::sin(heading);
  WorldModel world_model;
  AddAngledLeadReferenceLine(&world_model, heading);
  WorldModelObstacle obstacle = MakeMovingBox(
      99, s * cos_h - l * sin_h, s * sin_h + l * cos_h, speed * cos_h);
  obstacle.vy = speed * sin_h;
  obstacle.native_vy = obstacle.vy;
  obstacle.heading = heading;
  obstacle.length = 8.0;
  obstacle.width = 2.5;
  AddProcessedObstacle(&world_model, obstacle);

  const LateralFreeLSpace space = BuildLateralFreeLSpace(
      world_model, MakeEgo(speed), 6.521, -1.454, 1.3, 0.2, 0.2, 0.6);
  ExpectTrue(space.valid, "angled-lead co-moving scene should be valid");
  ExpectTrue(HasInterval(space.occupied, -4.85, -1.15, 0.25),
             "occupied must stay the truck width about l=-3");
  for (const auto& interval : space.occupied) {
    ExpectTrue(interval.l_max < -0.5,
               "x-shift leak would push occupied across l=0");
  }
}

void TestFreeLOccupiesApproachingObstacleInFuture() {
  // Absolute vehicle-frame prediction: obstacle starts ahead of the bumper
  // window and closes in; after subtracting ego travel it enters the window
  // within 2s and expands occupied l.
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddProcessedObstacle(&world_model, MakeMovingBox(6, 20.0, 3.0, 5.0));

  const LateralFreeLSpace space =
      BuildLateralFreeLSpace(world_model, MakeEgo(10.0), 6.521, -1.454);
  ExpectTrue(space.valid, "approaching-obstacle scene should be valid");
  ExpectTrue(space.passable.size() == 1 &&
                 HasInterval(space.passable, -4.0, 2.0, 0.05),
             "approaching obstacle at the cap cannot create a domain-external gap");
  ExpectTrue(HasInterval(space.occupied, 2.0, 4.0, 0.05),
             "future relative pose still enters the bumper window");
}

void TestSearchSpaceTaskStoresFreeL() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(10.0);
  auto* world_model = frame.mutable_world_model();
  world_model->valid = true;
  AddStraightLeadReferenceLine(world_model);
  AddProcessedObstacle(world_model, MakeMovingBox(5, 0.0, 2.5, 1.0));

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  config.lateral_escape.occupied_obstacle_buffer_m = 0.6;
  config.lateral_escape.lateral_domain_m = 10.0;
  injector->internal()->set_config(config);
  SearchSpaceTask task(injector);
  ExpectTrue(task.Init(), "search space task should init");
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search space task should execute without a primary risk");
  const auto& space =
      frame.safety_codriver_model().action_workspace.search_space();
  ExpectTrue(space.lateral_free_l.valid,
             "free-l should still be filled without a primary risk");
  ExpectTrue(space.lateral_free_l.passable.size() == 1 &&
                 HasInterval(space.lateral_free_l.passable, -4.0, 0.9, 0.05),
             "task subtracts the obstacle within the no-boundary domain");
  ExpectNear(space.lateral_free_l.obstacle_buffer_m, 0.6, 1.0e-9,
             "search space should store occupied obstacle buffer");
  ExpectNear(space.lateral_free_l.lateral_domain_m, 10.0, 1.0e-9,
             "search space should pass configured lateral domain");
  ExpectTrue(HasInterval(space.lateral_free_l.occupied, 0.9, 4.1, 0.05),
             "occupied should inflate the 2m-wide box at y=2.5 by 0.6m");
}

void TestOccupiedUsesObstacleBuffer() {
  WorldModel world_model;
  AddStraightLeadReferenceLine(&world_model);
  AddRoadBoundary(&world_model, "left_boundary", 6.0);
  AddRoadBoundary(&world_model, "right_boundary", -6.0);
  AddProcessedObstacle(&world_model, MakeMovingBox(1, 0.0, 3.0, 0.0));

  const LateralFreeLSpace raw = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0);
  const LateralFreeLSpace inflated = BuildLateralFreeLSpace(
      world_model, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.2);
  ExpectTrue(raw.valid && inflated.valid, "buffer scenes should be valid");
  ExpectTrue(HasInterval(raw.occupied, 2.0, 4.0, 0.05),
             "raw 2m-wide box at y=3 occupies [2,4]");
  ExpectTrue(HasInterval(inflated.occupied, 1.8, 4.2, 0.05),
             "obstacle_buffer 0.2 inflates occupied to [1.8,4.2]");
  ExpectTrue(HasInterval(raw.passable, -6.0, 2.0, 0.05),
             "raw left/center gap ends at the unbuffered box");
  ExpectTrue(HasInterval(inflated.passable, -6.0, 1.8, 0.05),
             "inflated occupied shrinks the adjacent passable gap");
}

void TestSearchSpaceUsesBoundaryBuffer() {
  for (bool occ_guardrail : {false, true}) {
    for (double buffer : {1.0, 0.4, 0.0, 7.0}) {
      Frame frame;
      frame.Init(1, 1.0, InputSnapshot{});
      *frame.mutable_ego_model() = MakeEgo(10.0);
      auto* world = frame.mutable_world_model();
      AddStraightLeadReferenceLine(world);
      AddRoadBoundary(world, "left", 6.0);
      if (occ_guardrail) {
        WorldModelOccPolygon guardrail;
        guardrail.type = kOccGuardrailType;
        guardrail.sub_type = kOccGuardrailSubType;
        guardrail.is_static = true;
        guardrail.points = {{-5.0, -6.0}, {5.0, -6.0}};
        world->has_processed_occ_polygons = true;
        world->processed_occ_polygons.push_back(guardrail);
      } else {
        AddRoadBoundary(world, "right", -6.0);
        world->lane_lines.back().type = "GUARDRAIL";
      }
      SafetyGuardianConfig config;
      config.lateral_escape.occupied_boundary_buffer_m = buffer;
      config.lateral_escape.lateral_domain_m = 10.0;
      auto injector = std::make_shared<DependencyInjector>();
      injector->internal()->Init();
      injector->internal()->set_config(config);
      SearchSpaceTask task(injector);
      GuardianOutput output;
      ExpectTrue(task.Execute(&frame, &output), "boundary buffer task executes");
      const auto& space = frame.safety_codriver_model()
                              .action_workspace.search_space().lateral_free_l;
      ExpectTrue(space.valid, "buffered boundary space is valid");
      if (buffer > 6.0) {
        ExpectTrue(HasInterval(space.occupied, -10.0, 10.0, 1e-9) &&
                       space.lat_search_space.empty(),
                   "overlapping buffered boundaries leave no search space");
        continue;
      }
      const double edge = 6.0 - buffer;
      ExpectTrue(HasInterval(space.occupied, edge, 10.0, 1e-9) &&
                     HasInterval(space.occupied, -10.0, -edge, 1e-9),
                 "road boundary and guardrail inflate inward equally");
      ExpectTrue(HasInterval(space.passable, -edge, edge, 1e-9),
                 "passable excludes the configured boundary buffer");
      const double center_limit = edge - 1.3 - 0.2;
      ExpectTrue(HasInterval(space.lat_search_space, -center_limit, 0.0, 1e-9) &&
                     HasInterval(space.lat_search_space, 0.0, center_limit, 1e-9),
                 "lat_search adds half-width and existing 0.2m margin");
    }
  }
}

LateralFreeLSpace MakeClosingBoundarySpace(const EgoModel& ego, double heading,
                                         int boundary_kind, bool reverse,
                                         double closing_time = 0.5) {
  WorldModel world;
  AddAngledLeadReferenceLine(&world, heading);
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  for (double side : {-1.0, 1.0}) {
    WorldModelLaneLine line;
    line.type = boundary_kind == 1 ? "GUARDRAIL" : "ROAD_BOUNDARY";
    for (double arc : {-10.0, 10.0, 30.0}) {
      line.points.push_back(
          WorldModelLanePoint{arc * c - side * 6.0 * s,
                               arc * s + side * 6.0 * c});
    }
    if (reverse) std::reverse(line.points.begin(), line.points.end());
    if (boundary_kind == 2) {
      WorldModelOccPolygon rail;
      rail.type = kOccGuardrailType;
      rail.sub_type = kOccGuardrailSubType;
      rail.is_static = true;
      for (const auto& p : line.points) rail.points.push_back({p.x, p.y});
      world.has_processed_occ_polygons = true;
      world.processed_occ_polygons.push_back(rail);
    } else {
      world.has_lane_lines = true;
      world.lane_lines.push_back(line);
    }
  }
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  *frame.mutable_world_model() = world;
  *frame.mutable_ego_model() = ego;
  SafetyGuardianConfig config;
  config.ego_geometry.ego_front_offset_m = 6.521;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.lateral_escape.occupied_boundary_buffer_m = 0.8;
  config.lateral_escape.occupied_boundary_closing_time_sec = closing_time;
  config.lateral_escape.lateral_domain_m = 10.0;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  SearchSpaceTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "closing boundary space executes");
  return frame.safety_codriver_model().action_workspace.search_space()
      .lateral_free_l;
}

void ExpectClosingBoundaryEdges(const LateralFreeLSpace& space,
                               double extra_left, double extra_right) {
  ExpectTrue(space.valid, "closing boundary space is valid");
  const double left = 5.2 - extra_left;
  const double right = -5.2 + extra_right;
  ExpectTrue(HasInterval(space.occupied, left, 10.0, 1e-6),
             "left boundary uses its own front corner closing speed");
  ExpectTrue(HasInterval(space.occupied, -10.0, right, 1e-6),
             "right boundary uses its own front corner closing speed");
  ExpectTrue(HasInterval(space.lat_search_space, right + 1.475, 0.0, 1e-6) &&
                 HasInterval(space.lat_search_space, 0.0, left - 1.475, 1e-6),
             "search space adds the existing half-width and search buffer");
}

void TestExplicitBoundarySideSurvivesZeroCrossing() {
  for (bool left : {false, true}) {
    for (bool crossing : {false, true}) {
      for (bool reverse : {false, true}) {
        WorldModel world;
        AddStraightLeadReferenceLine(&world);
        WorldModelLaneLine line;
        line.type = left ? "LEFT_ROAD_BOUNDARY" : "RIGHT_ROAD_BOUNDARY";
        line.source = "perception_em_lanes.road_boundary";
        const double offside_l = left ? -0.101 : 0.101;
        const double first_l = crossing ? -offside_l : offside_l;
        line.points = {{0.0, first_l}, {4.0, first_l},
                       {8.0, offside_l}, {12.0, offside_l}};
        if (reverse) std::reverse(line.points.begin(), line.points.end());
        world.has_lane_lines = true;
        world.lane_lines.push_back(line);
        const auto space = BuildLateralFreeLSpace(
            world, MakeEgo(10.0), 6.521, -1.454, 1.275,
            0.2, 0.2, 0.0, 6.0, 0.8, 0.0);
        const double edge = left ? -0.901 : 0.901;
        ExpectTrue(space.valid && space.occupied.size() == 1 &&
                       HasInterval(space.occupied, left ? edge : -6.0,
                                   left ? 6.0 : edge, 1e-6),
                   "explicit boundary occupies only its semantic side");
        ExpectTrue(space.lat_search_space.empty(),
                   "offside boundary plus missing-side cap cannot fit the vehicle");
      }
    }
  }
}

void TestExplicitBoundarySideControlsClosingMargin() {
  for (bool left : {false, true}) {
    for (bool reverse : {false, true}) {
      const double sign = left ? 1.0 : -1.0;
      const double heading = -sign * 0.2;
      const double c = std::cos(heading);
      const double s = std::sin(heading);
      WorldModel world;
      AddAngledLeadReferenceLine(&world, heading);
      WorldModelLaneLine line;
      line.type = left ? "LEFT_ROAD_BOUNDARY" : "RIGHT_ROAD_BOUNDARY";
      const double l = -sign * 0.101;
      for (double arc : {0.0, 10.0, 20.0}) {
        line.points.push_back({arc * c - l * s, arc * s + l * c});
      }
      if (reverse) std::reverse(line.points.begin(), line.points.end());
      world.has_lane_lines = true;
      world.lane_lines.push_back(line);
      auto ego = MakeEgo(10.0);
      ego.state.lateral_speed_mps = sign * 0.6;
      ego.state.yaw_rate = sign * 0.05;
      const double corner_vx = 10.0 - ego.state.yaw_rate * sign * 1.275;
      const double corner_vy =
          ego.state.lateral_speed_mps + ego.state.yaw_rate * 6.521;
      const double extra = 0.5 *
          (corner_vx * -sign * s + corner_vy * sign * c);
      const double edge = l - sign * (0.8 + extra);
      const auto space = BuildLateralFreeLSpace(
          world, ego, 6.521, -1.454, 1.275,
          0.2, 0.2, 0.0, 6.0, 0.8, 0.5);
      ExpectTrue(space.valid && space.occupied.size() == 1 &&
                     HasInterval(space.occupied, left ? edge : -6.0,
                                 left ? 6.0 : edge, 1e-6),
                 "offside boundary uses its own normal and front corner");
    }
  }
}

void AddTypedRoadBoundary(WorldModel* world, bool left, double y, int type) {
  AddRoadBoundary(world, left ? "left" : "right", y);
  auto& line = world->lane_lines.back();
  line.type = left ? "LEFT_ROAD_BOUNDARY" : "RIGHT_ROAD_BOUNDARY";
  for (auto& point : line.points) {
    point.has_boundary_type = true;
    point.boundary_type = type;
  }
}

// Keep an explicit non-default 2m cap in the legacy geometry fixtures.
LateralFreeLSpace BuildVirtualBoundaryTestSpace(
    const WorldModel& world, double extension,
    const EgoModel& ego = MakeEgo(10.0),
    const PlanningSnapshot& planning = PlanningSnapshot{},
    double no_boundary_side_domain_m = 2.0) {
  InputSnapshot input;
  input.planning_snapshot = planning;
  Frame frame;
  frame.Init(1, 1.0, input);
  *frame.mutable_world_model() = world;
  *frame.mutable_ego_model() = ego;
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.lateral_escape.lateral_domain_m = 6.0;
  config.lateral_escape.occupied_boundary_buffer_m = 0.8;
  config.lateral_escape.occupied_boundary_closing_time_sec = 0.5;
  config.lateral_escape.occupied_obstacle_buffer_m = 0.2;
  config.lateral_escape.virtual_boundary_extension_m = extension;
  config.lateral_escape.no_boundary_side_domain_m = no_boundary_side_domain_m;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  SearchSpaceTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "virtual boundary task executes");
  return frame.safety_codriver_model().action_workspace.search_space()
      .lateral_free_l;
}

PlanningSnapshot MakeBoundaryLeader(double x, double y) {
  PlanningSnapshot planning;
  planning.has_message = true;
  planning.timestamp_sec = 1.0;
  planning.find_valid_leading_vehicle = true;
  planning.leading_vehicle_x = x;
  planning.leading_vehicle_y = y;
  planning.source_pose.set_x(0.0);
  planning.source_pose.set_y(0.0);
  planning.source_pose.set_theta(0.0);
  return planning;
}

LateralFreeLSpace BuildWithNoBoundarySideDomain(
    const WorldModel& world, double side_domain_m,
    double lateral_domain_m = 12.0) {
  return BuildLateralFreeLSpace(
      world, MakeEgo(10.0), 6.521, -1.454, 1.3, 0.2, 0.2, 0.0,
      lateral_domain_m, 0.0, 0.0, 5.0, -1.0, 2.5, 2.5, -1.0, -1.0,
      45.0, 1.0, nullptr, side_domain_m);
}

void TestNoBoundarySideDomainDefaultsAndFallback() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  const auto defaults = BuildLateralFreeLSpace(world, MakeEgo(10.0));
  ExpectTrue(HasInterval(defaults.passable, -4.0, 4.0, 1e-9),
             "direct-call default retains the current 4m missing-side domain");
  for (double value : {2.0, 4.0, 8.0, 0.0, -1.0,
                       std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
    const auto space = BuildWithNoBoundarySideDomain(world, value, 6.0);
    const double limit = std::isfinite(value) && value > 0.0
                             ? std::min(6.0, value) : 4.0;
    ExpectTrue(space.valid && HasInterval(space.passable, -limit, limit, 1e-9),
               "direct-call cap follows positive values or falls back to 4m");
  }
}

void TestNoBoundarySideDomainConfigurationReachesTask() {
  for (double value : {2.0, 4.0, 8.0}) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    AddTypedRoadBoundary(&world, false, -8.0, 1);
    const double limit = std::min(6.0, value);
    auto space = BuildVirtualBoundaryTestSpace(
        world, 1.0, MakeEgo(10.0), PlanningSnapshot{}, value);
    ExpectTrue(!space.has_left_boundary && space.has_right_boundary &&
                   HasInterval(space.passable, -6.0, limit, 1e-9),
               "SearchSpaceTask forwards the configured missing-side domain");
    AddTypedRoadBoundary(&world, true, 3.0, 4);
    space = BuildVirtualBoundaryTestSpace(
        world, 1.0, MakeEgo(10.0), MakeBoundaryLeader(20.0, 4.0), value);
    ExpectTrue(!space.has_left_boundary && space.has_right_boundary &&
                   space.ignored_virtual_boundary_ids.size() == 1 &&
                   HasInterval(space.passable, -6.0, limit, 1e-9),
               "configured cap also applies after ignoring the virtual edge");
    space = BuildVirtualBoundaryTestSpace(
        world, 1.0, MakeEgo(10.0), PlanningSnapshot{}, value);
    ExpectTrue(space.has_left_boundary && space.has_right_boundary &&
                   HasInterval(space.passable, -6.0, 4.0, 1e-9),
               "configured cap does not change a side with a usable edge");
  }
}

void TestMissingBoundaryCapsEachSide() {
  for (int kind : {1, 4, 28}) {  // Hard edge, virtual edge, OCC guardrail.
    for (bool has_left : {false, true}) {
      for (bool has_right : {false, true}) {
        WorldModel world;
        AddStraightLeadReferenceLine(&world);
        for (bool left : {false, true}) {
          if (!(left ? has_left : has_right)) continue;
          const double y = left ? 8.0 : -8.0;
          if (kind == 28) {
            WorldModelOccPolygon rail;
            rail.type = kOccGuardrailType;
            rail.sub_type = kOccGuardrailSubType;
            rail.points = {{-20.0, y}, {40.0, y}};
            world.has_processed_occ_polygons = true;
            world.processed_occ_polygons.push_back(rail);
          } else {
            AddTypedRoadBoundary(&world, left, y, kind);
          }
        }
        const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
        const double lower = has_right ? -6.0 : -2.0;
        const double upper = has_left ? 6.0 : 2.0;
        ExpectTrue(space.valid && space.has_left_boundary == has_left &&
                       space.has_right_boundary == has_right,
                   "availability is independent per side for hard/virtual/OCC edges");
        ExpectTrue(space.passable.size() == 1 &&
                       HasInterval(space.passable, lower, upper, 1e-9),
                   "only missing-boundary sides shrink from 6m to 2m");
        ExpectTrue(HasInterval(space.lat_search_space, lower + 1.5, 0.0, 1e-9) &&
                       HasInterval(space.lat_search_space, 0.0, upper - 1.5, 1e-9),
                   "apply vehicle half-width and buffer after the per-side cap");
        ExpectTrue(space.occupied.empty(),
                   "unknown road extent does not invent physical occupancy");
        SafetyGuardianDebugFrame debug;
        debug.search_space.lateral_free_l = space;
        std::ostringstream jsonl;
        WriteDebugFrameJsonl(debug, &jsonl);
        ExpectTrue(jsonl.str().find(std::string("\"has_left_boundary\":") +
                                       (has_left ? "true" : "false")) !=
                           std::string::npos &&
                       jsonl.str().find(std::string("\"has_right_boundary\":") +
                                       (has_right ? "true" : "false")) !=
                           std::string::npos,
                   "JSONL records both per-side availability flags");
      }
    }
  }
}

void TestUnusableBoundaryDoesNotDisableSideCap() {
  for (bool left : {false, true}) {
    const double side = left ? 1.0 : -1.0;
    for (const std::string kind : {"empty", "none", "unknown", "nonfinite",
                                   "outside_x", "outside_s", "lane", "occ"}) {
      WorldModel world;
      AddStraightLeadReferenceLine(&world);
      AddTypedRoadBoundary(&world, !left, -side * 4.0, 4);
      AddTypedRoadBoundary(&world, left, side * 3.0, 4);
      auto& line = world.lane_lines.back();
      if (kind == "empty") {
        line.points.clear();
      } else if (kind == "none" || kind == "unknown") {
        for (auto& point : line.points) {
          point.boundary_type = kind == "none" ? 0 : 99;
        }
      } else if (kind == "nonfinite") {
        for (auto& point : line.points) {
          point.y = std::numeric_limits<double>::quiet_NaN();
        }
      } else if (kind == "outside_x" || kind == "outside_s") {
        const double x = kind == "outside_x" ? 80.0 : 38.0;
        line.points = {{x, side * 3.0, true, 4},
                       {x + 2.0, side * 3.0, true, 4}};
      } else {
        line.type = "LANE_LINE";
        line.source = "perception_em_lanes.lane";
        if (kind == "occ") {
          WorldModelOccPolygon blob;
          blob.points = {{0.0, side * 3.0}, {10.0, side * 3.0}};
          world.has_processed_occ_polygons = true;
          world.processed_occ_polygons.push_back(blob);
        }
      }
      const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
      ExpectTrue(space.valid && space.has_left_boundary == !left &&
                     space.has_right_boundary == left,
                 kind + " cannot qualify as a usable boundary");
      ExpectTrue(HasInterval(space.passable, left ? -5.0 : -2.0,
                             left ? 2.0 : 5.0, 1e-9),
                 kind + " caps only the unavailable side");
    }
  }
}

void TestIgnoredVirtualBoundaryUsesMissingSideCap() {
  for (bool left : {false, true}) {
    const double side = left ? 1.0 : -1.0;
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    AddTypedRoadBoundary(&world, left, side * 3.0, 4);
    world.lane_lines.back().id = "crossed_virtual";
    AddTypedRoadBoundary(&world, !left, -side * 4.0, 4);
    const auto leader = MakeBoundaryLeader(20.0, side * 4.0);
    auto space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
    ExpectTrue(space.ignored_virtual_boundary_ids ==
                       std::vector<std::string>{"crossed_virtual"} &&
                   space.has_left_boundary == !left &&
                   space.has_right_boundary == left &&
                   HasInterval(space.passable, left ? -5.0 : -2.0,
                               left ? 2.0 : 5.0, 1e-9),
               "ignoring the sole virtual edge caps that side, not its opposite");
    AddTypedRoadBoundary(&world, left, side * 8.0, 1);
    space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
    ExpectTrue(space.has_left_boundary && space.has_right_boundary &&
                   HasInterval(space.passable, left ? -5.0 : -6.0,
                               left ? 6.0 : 5.0, 1e-9),
               "another usable physical edge prevents the missing-side cap");
  }
}

void TestMissingBoundaryDomainNeverExpandsConfiguredDomain() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  for (auto& point : world.lead_reference_line.points) point.y = 0.2;
  for (double domain : {1.0, 1.8, 2.0, 6.0, 0.0, -1.0,
                        std::numeric_limits<double>::infinity(),
                        std::numeric_limits<double>::quiet_NaN()}) {
    const auto space = BuildWithNoBoundarySideDomain(world, 2.0, domain);
    const double limit = std::isfinite(domain) && domain > 0.0
                             ? std::min(domain, 2.0) : 2.0;
    ExpectTrue(space.valid && HasInterval(space.passable, -limit, limit, 1e-9),
               "missing-side limit stays within even a smaller configured domain");
    ExpectNear(space.ego_l_m, -0.2, 1e-9,
               "2m is a LEAD-domain edge, not an extra offset from ego l");
  }
}

void TestMissingBoundaryComplementClipsOutsideOccupancy() {
  struct Case {
    std::vector<LateralLInterval> occupied;
    std::vector<LateralLInterval> passable;
  };
  const std::vector<Case> cases = {
      {{{-5.0, -3.0}}, {{-2.0, 2.0}}},
      {{{3.0, 5.0}}, {{-2.0, 2.0}}},
      {{{-3.0, -2.0}, {2.0, 3.0}}, {{-2.0, 2.0}}},
      {{{-3.0, -1.0}}, {{-1.0, 2.0}}},
      {{{1.0, 3.0}}, {{-2.0, 1.0}}},
      {{{-3.0, 3.0}}, {}},
      {{{-0.4, 0.4}}, {{-2.0, -0.4}, {0.4, 2.0}}},
      {{{-5.0, -3.0}, {-0.4, 0.4}, {3.0, 5.0}},
       {{-2.0, -0.4}, {0.4, 2.0}}}};
  for (const auto& sample : cases) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    uint32_t id = 1;
    for (const auto& interval : sample.occupied) {
      auto obstacle = MakeMovingBox(
          id++, 0.0, 0.5 * (interval.l_min + interval.l_max), 0.0);
      obstacle.is_static = true;
      obstacle.width = interval.l_max - interval.l_min;
      AddProcessedObstacle(&world, obstacle);
    }
    const auto space = BuildWithNoBoundarySideDomain(world, 2.0);
    ExpectTrue(space.valid && !space.has_left_boundary &&
                   !space.has_right_boundary,
               "obstacles do not establish a usable road edge");
    ExpectTrue(space.passable.size() == sample.passable.size(),
               "outside occupancy cannot create phantom gaps beyond the 2m cap");
    for (const auto& expected : sample.passable) {
      ExpectTrue(HasInterval(space.passable, expected.l_min, expected.l_max, 1e-9),
                 "complement clips partial, touching and disjoint outside occupancy");
    }
    for (const auto& expected : sample.occupied) {
      ExpectTrue(HasInterval(space.occupied, expected.l_min, expected.l_max, 1e-9),
                 "domain shrink does not erase actual obstacle occupancy");
    }
    for (const auto& interval : space.lat_search_space) {
      ExpectTrue(interval.l_min >= -0.5 - 1e-9 &&
                     interval.l_max <= 0.5 + 1e-9,
                 "search targets respect the cap after the 1.5m inset");
    }
  }
}

void TestLeaderCrossedVirtualBoundaryIsIgnoredEntirely() {
  for (bool left : {false, true}) {
    for (bool reverse : {false, true}) {
      for (double heading : {-0.2, 0.0, 0.2}) {
        const double side = left ? 1.0 : -1.0;
        WorldModel world;
        AddAngledLeadReferenceLine(&world, heading);
        AddTypedRoadBoundary(&world, left, side * 3.0, 4);
        auto& line = world.lane_lines.back();
        line.id = "crossed_virtual";
        // The actual crossing is beyond the free-l window. Even the straight
        // section near ego must disappear, not just samples around the leader.
        line.points = {{-20.0, side * 3.0, true, 4},
                       {20.0, side * 3.0, true, 4},
                       {40.0, -side * 8.0, true, 4}};
        const double c = std::cos(heading);
        const double s = std::sin(heading);
        for (auto& p : line.points) {
          const double x = p.x;
          p.x = c * x - s * p.y;
          p.y = s * x + c * p.y;
        }
        if (reverse) std::reverse(line.points.begin(), line.points.end());
        const auto baseline = BuildVirtualBoundaryTestSpace(world, 1.0);
        ExpectTrue(!baseline.occupied.empty(),
                   "uncrossed virtual line still constrains the local window");
        const auto space = BuildVirtualBoundaryTestSpace(
            world, 1.0, MakeEgo(10.0), MakeBoundaryLeader(50.0 * c, 50.0 * s));
        ExpectTrue(space.valid && space.boundary_sample_count == 0 &&
                       !space.has_left_boundary && !space.has_right_boundary &&
                       space.occupied.empty() &&
                       HasInterval(space.passable, -2.0, 2.0, 1e-6),
                   "ignore the whole virtual line and cap unknown road sides at 2m");
        ExpectTrue(space.ignored_virtual_boundary_ids ==
                       std::vector<std::string>{"crossed_virtual"},
                   "report the exact whole virtual boundary that was ignored");
        ExpectTrue(world.lane_lines.front().points.size() == 3,
                   "free-l filtering must not remove input world-model geometry");
      }
    }
  }
  WorldModel disconnected;
  AddStraightLeadReferenceLine(&disconnected);
  AddTypedRoadBoundary(&disconnected, true, 3.0, 4);
  disconnected.lane_lines.back().id = "all_virtual_runs";
  disconnected.lane_lines.back().points = {
      {-20.0, 3.0, true, 4}, {20.0, 3.0, true, 4},
      {25.0, 3.0, true, 0}, {30.0, 0.5, true, 4},
      {40.0, 0.5, true, 4}};
  const auto space = BuildVirtualBoundaryTestSpace(
      disconnected, 1.0, MakeEgo(10.0), MakeBoundaryLeader(20.0, 4.0));
  ExpectTrue(space.boundary_sample_count == 0 && space.occupied.empty(),
             "crossing one virtual run ignores every virtual run of that line");
  SafetyGuardianDebugFrame debug;
  debug.search_space.lateral_free_l = space;
  std::ostringstream jsonl;
  WriteDebugFrameJsonl(debug, &jsonl);
  ExpectTrue(jsonl.str().find(
                 "\"ignored_virtual_boundary_ids\":[\"all_virtual_runs\"]") !=
                 std::string::npos,
             "JSONL reports the exact ignored virtual boundary ID");
}

void TestLeaderIgnorePreservesOtherBoundariesAndObstacles() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  world.lane_lines.back().id = "crossed_left";
  AddTypedRoadBoundary(&world, true, 4.5, 4);
  world.lane_lines.back().id = "uncrossed_left";
  AddTypedRoadBoundary(&world, false, -3.0, 4);
  const auto leader = MakeBoundaryLeader(20.0, 4.0);
  auto space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(HasInterval(space.passable, -4.0, 5.5, 1e-9) &&
                 space.ignored_virtual_boundary_ids ==
                     std::vector<std::string>{"crossed_left"},
             "do not suppress the other side or another boundary on the same side");
  auto obstacle = MakeMovingBox(1, 0.0, 2.0, 0.0);
  obstacle.is_static = true;
  obstacle.width = 1.0;
  AddProcessedObstacle(&world, obstacle);
  space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(HasInterval(space.occupied, 1.3, 2.7, 1e-9),
             "whole-line ignore must not erase obstacle occupancy");
  for (int type : {1, 2, 3, 5}) {
    auto hard_world = world;
    AddTypedRoadBoundary(&hard_world, true, 3.0, type);
    space = BuildVirtualBoundaryTestSpace(hard_world, 1.0, MakeEgo(10.0), leader);
    ExpectTrue(HasInterval(space.passable, -4.0, 1.3, 1e-9),
               "a leader beyond a physical edge must never remove that edge");
  }
  WorldModel mixed;
  AddStraightLeadReferenceLine(&mixed);
  AddTypedRoadBoundary(&mixed, true, 3.0, 4);
  mixed.lane_lines.back().points = {
      {-20.0, 3.0, true, 4}, {20.0, 3.0, true, 4},
      {30.0, 2.0, true, 1}, {40.0, 2.0, true, 1}};
  space = BuildVirtualBoundaryTestSpace(mixed, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(space.ignored_virtual_boundary_ids.size() == 1 &&
                 HasInterval(space.passable, -2.0, 1.2, 1e-9),
             "all virtual runs are ignored but mixed-in physical samples remain");
}

void TestVirtualBoundaryIgnoreRequiresConfirmedCrossing() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  const auto baseline = BuildVirtualBoundaryTestSpace(world, 1.0);
  std::vector<PlanningSnapshot> invalid;
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().has_message = false;
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().find_valid_leading_vehicle = false;
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().timestamp_sec = 0.4;
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().timestamp_sec = 1.6;
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().timestamp_sec = std::numeric_limits<double>::quiet_NaN();
  invalid.push_back(MakeBoundaryLeader(20.0, 4.0));
  invalid.back().source_pose.Clear();
  for (const auto& p : std::vector<geometry::Point2D>{
           {-1.0, 4.0}, {151.0, 4.0}, {20.0, 0.0}, {20.0, 3.0},
           {20.0, 3.5}, {20.0, std::numeric_limits<double>::quiet_NaN()}}) {
    invalid.push_back(MakeBoundaryLeader(p.x, p.y));
  }
  for (const auto& planning : invalid) {
    const auto space = BuildVirtualBoundaryTestSpace(
        world, 1.0, MakeEgo(10.0), planning);
    ExpectTrue(space.ignored_virtual_boundary_ids.empty() &&
                   HasInterval(space.passable, -2.0, 4.0, 1e-9) &&
                   space.boundary_sample_count == baseline.boundary_sample_count,
               "missing, stale, touching or inside leader cannot remove a boundary");
  }
  // A real finite segment must be crossed; do not fabricate a boundary from
  // nearest-endpoint extrapolation or bridge a NONE gap.
  for (bool none_gap : {false, true}) {
    auto no_crossing = world;
    no_crossing.lane_lines.back().points = none_gap
        ? std::vector<WorldModelLanePoint>{{-20.0, 3.0, true, 4},
              {20.0, 3.0, true, 0}, {40.0, 3.0, true, 4}}
        : std::vector<WorldModelLanePoint>{{-20.0, 3.0, true, 4},
              {-10.0, 3.0, true, 4}};
    const auto space = BuildVirtualBoundaryTestSpace(
        no_crossing, 1.0, MakeEgo(10.0), MakeBoundaryLeader(20.0, 4.0));
    ExpectTrue(space.ignored_virtual_boundary_ids.empty(),
               "no endpoint fallback and no invented segment across NONE");
  }
  WorldModel future;
  AddStraightLeadReferenceLine(&future);
  AddTypedRoadBoundary(&future, true, 3.0, 4);
  future.lane_lines.back().points = {
      {-20.0, 3.0, true, 4}, {30.0, 3.0, true, 4},
      {50.0, -3.0, true, 4}};
  const auto space = BuildVirtualBoundaryTestSpace(
      future, 1.0, MakeEgo(10.0), MakeBoundaryLeader(20.0, 0.0));
  ExpectTrue(space.ignored_virtual_boundary_ids.empty(),
             "a future LEAD-reference crossing is not a passed leader crossing");
}

void TestVirtualBoundaryLeaderPoseAlignmentAndPerFrameReset() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  auto leader = MakeBoundaryLeader(20.0, 2.8);
  leader.source_pose.set_y(1.5);
  auto space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(space.ignored_virtual_boundary_ids.size() == 1,
             "align planning leader to current ego before checking crossing");
  leader = MakeBoundaryLeader(20.0, 4.0);
  leader.source_pose.set_y(-1.5);
  space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(space.ignored_virtual_boundary_ids.empty(),
             "an observation-frame crossing cannot override a current inside pose");
  leader = MakeBoundaryLeader(4.0, -20.0);
  leader.source_pose.set_theta(M_PI / 2.0);
  space = BuildVirtualBoundaryTestSpace(world, 1.0, MakeEgo(10.0), leader);
  ExpectTrue(space.ignored_virtual_boundary_ids.size() == 1,
             "leader alignment includes planning-origin heading");

  SafetyGuardianConfig config;
  config.lateral_escape.lateral_domain_m = 6.0;
  config.lateral_escape.no_boundary_side_domain_m = 2.0;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  SearchSpaceTask task(injector);
  Frame frame;
  GuardianOutput output;
  for (bool crossed : {true, false, true}) {
    InputSnapshot input;
    input.planning_snapshot = MakeBoundaryLeader(20.0, crossed ? 4.0 : 0.0);
    frame.Init(1, 1.0, input);
    *frame.mutable_world_model() = world;
    *frame.mutable_ego_model() = MakeEgo(10.0);
    ExpectTrue(task.Execute(&frame, &output), "reused search-space task executes");
    const auto& current = frame.safety_codriver_model().action_workspace
                              .search_space().lateral_free_l;
    ExpectTrue(current.ignored_virtual_boundary_ids.size() ==
                   (crossed ? 1U : 0U),
               "whole-boundary ignore is recalculated, never permanently latched");
    ExpectTrue(current.has_left_boundary == !crossed &&
                   !current.has_right_boundary &&
                   HasInterval(current.passable, -2.0, crossed ? 2.0 : 4.0, 1e-9),
               "missing-side cap is recomputed when the virtual boundary returns");
  }
}

void TestVirtualBoundaryExtension() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  AddTypedRoadBoundary(&world, false, -3.0, 4);
  auto ego = MakeEgo(10.0);
  ego.state.lateral_speed_mps = 0.6;
  ego.state.yaw_rate = 0.2;
  // Nonzero hard-boundary buffers and closing speed must not eat this margin.
  for (double extension : {0.0, 0.4, 1.0, 2.0, 10.0}) {
    const auto space = BuildVirtualBoundaryTestSpace(world, extension, ego);
    const double edge = std::min(6.0, 3.0 + extension);
    ExpectTrue(space.valid && space.boundary_sample_count > 0,
               "virtual boundaries participate in passable construction");
    ExpectTrue(HasInterval(space.passable, -edge, edge, 1e-9),
               "passable extends outward by configuration, within lateral domain");
    const double center_limit = edge - 1.3 - 0.2;
    ExpectTrue(HasInterval(space.lat_search_space, -center_limit, 0.0, 1e-9) &&
                   HasInterval(space.lat_search_space, 0.0, center_limit, 1e-9),
               "virtual extension still applies vehicle half-width and margin");
  }
  const auto defaults = BuildLateralFreeLSpace(world, ego);
  ExpectTrue(HasInterval(defaults.passable, -4.0, 4.0, 1e-9),
             "direct-call virtual boundary extension defaults to one metre");
  for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    const auto space = BuildVirtualBoundaryTestSpace(world, invalid);
    ExpectTrue(HasInterval(space.passable, -4.0, 4.0, 1e-9),
               "invalid direct configuration falls back to one metre");
  }
}

void TestVirtualBoundaryPreservesHardEdgesAndObstacles() {
  for (int type : {1, 2, 3, 5}) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    AddTypedRoadBoundary(&world, true, 3.0, 4);
    AddTypedRoadBoundary(&world, false, -3.0, 4);
    AddTypedRoadBoundary(&world, true, 3.5, type);
    AddTypedRoadBoundary(&world, false, -3.5, type);
    const auto space = BuildVirtualBoundaryTestSpace(world, 2.0);
    ExpectTrue(HasInterval(space.passable, -2.7, 2.7, 1e-9),
               "virtual extension never overrides physical boundary buffers");
  }
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  AddTypedRoadBoundary(&world, false, -3.0, 4);
  auto obstacle = MakeMovingBox(1, 0.0, 3.5, 0.0);
  obstacle.is_static = true;
  obstacle.width = 0.4;
  AddProcessedObstacle(&world, obstacle);
  const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
  ExpectTrue(HasInterval(space.passable, -4.0, 3.1, 1e-9) &&
                 HasInterval(space.passable, 3.9, 4.0, 1e-9),
             "obstacle occupancy is still subtracted from the expanded strip");
}

void TestVirtualBoundarySideAndReferenceHeading() {
  for (bool left : {false, true}) {
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    AddTypedRoadBoundary(&world, left, left ? -0.2 : 0.2, 4);
    const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
    ExpectTrue(HasInterval(space.passable, left ? -2.0 : -0.8,
                           left ? 0.8 : 2.0, 1e-9),
               "explicit virtual side survives crossing the lead reference");
  }
  for (double heading : {-0.2, 0.2}) {
    for (bool reverse : {false, true}) {
      WorldModel world;
      AddAngledLeadReferenceLine(&world, heading);
      for (bool left : {false, true}) {
        AddTypedRoadBoundary(&world, left, left ? 3.0 : -3.0, 4);
        auto& points = world.lane_lines.back().points;
        for (auto& p : points) {
          const double x = p.x;
          p.x = x * std::cos(heading) - p.y * std::sin(heading);
          p.y = x * std::sin(heading) + p.y * std::cos(heading);
        }
        if (reverse) std::reverse(points.begin(), points.end());
      }
      const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
      ExpectTrue(HasInterval(space.passable, -4.0, 4.0, 1e-9),
                 "virtual extension uses Frenet l independent of point order");
    }
  }
}

void TestVirtualBoundaryDoesNotBridgeUntypedGaps() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  WorldModelLaneLine line;
  line.type = "LEFT_ROAD_BOUNDARY";
  // Both virtual points are outside the s window. Joining across NONE would
  // invent a boundary throughout the window instead of leaving it unconstrained.
  line.points = {{-20.0, 3.0, true, 4}, {0.0, 3.0, true, 0},
                 {60.0, 3.0, true, 4}};
  world.has_lane_lines = true;
  world.lane_lines.push_back(line);
  const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
  ExpectTrue(space.valid && space.occupied.empty(),
             "virtual runs never bridge across NONE boundary sections");
}

void TestVirtualSamplesDoNotExhaustHardBoundaryBudget() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddTypedRoadBoundary(&world, true, 3.0, 4);
  auto& points = world.lane_lines.back().points;
  points.clear();
  for (int i = 0; i < 500; ++i) {
    points.push_back({i % 2 == 0 ? 0.0 : 10.0, 3.0, true, 4});
  }
  AddTypedRoadBoundary(&world, false, -3.0, 1);
  const auto space = BuildVirtualBoundaryTestSpace(world, 1.0);
  ExpectTrue(HasInterval(space.passable, -2.2, 4.0, 1e-9),
             "many virtual samples cannot suppress a later physical boundary");
}

void TestExplicitNoneBoundaryRemainsUnconstrained() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  WorldModelLaneLine line;
  line.type = "RIGHT_ROAD_BOUNDARY";
  line.points = {{0.0, -0.101, true, 0}, {10.0, 0.101, true, 0}};
  world.has_lane_lines = true;
  world.lane_lines.push_back(line);
  const auto space = BuildLateralFreeLSpace(world, MakeEgo(10.0));
  ExpectTrue(space.valid && space.occupied.empty() &&
                 space.boundary_sample_count == 0,
             "explicit side does not make NONE boundary constrained");
}

void TestBoundaryClosingSpeedMargin() {
  for (int kind : {0, 1, 2}) {
    for (bool reverse : {false, true}) {
      auto ego = MakeEgo(7.063802);
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, 0.0, kind, reverse), 0.0, 0.0);
      for (double side : {-1.0, 1.0}) {
        ego.state.lateral_speed_mps = side * 0.6;
        ExpectClosingBoundaryEdges(
            MakeClosingBoundarySpace(ego, 0.0, kind, reverse),
            side > 0.0 ? 0.3 : 0.0, side < 0.0 ? 0.3 : 0.0);
      }
      ego.state.lateral_speed_mps = 0.0;
      ego.state.yaw_rate = -0.071565;
      const double heading = 9.792141221770564 * std::acos(-1.0) / 180.0;
      const double closing = ego.state.speed_mps * std::sin(heading) -
          ego.state.yaw_rate *
              (6.521 * std::cos(heading) - 1.275 * std::sin(heading));
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, heading, kind, reverse),
          0.0, 0.5 * closing);
      // Mirror both the scene and motion to exercise the left front corner.
      ego.state.yaw_rate *= -1.0;
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, -heading, kind, reverse),
          0.5 * closing, 0.0);
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, -heading, kind, reverse, 0.0),
          0.0, 0.0);
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, -heading, kind, reverse, 0.25),
          0.25 * closing, 0.0);
      // The rear corner closes faster here; it must not determine the margin.
      ego.state.lateral_speed_mps = -1.0;
      ego.state.yaw_rate = 0.1;
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, 0.0, kind, reverse),
          0.0, 0.5 * (1.0 - 0.1 * 6.521));
      ego.state.yaw_rate = std::numeric_limits<double>::quiet_NaN();
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, 0.0, kind, reverse), 0.0, 0.0);
      ego.state.yaw_rate = 0.0;
      ego.state.lateral_speed_mps = std::numeric_limits<double>::infinity();
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, 0.0, kind, reverse), 0.0, 0.0);
      ego = MakeEgo(7.0);
      ego.has_state = false;
      ExpectClosingBoundaryEdges(
          MakeClosingBoundarySpace(ego, 0.0, kind, reverse), 0.0, 0.0);
      ego = MakeEgo(7.0);
      ego.state.lateral_speed_mps = 30.0;
      const auto blocked = MakeClosingBoundarySpace(ego, 0.0, kind, reverse);
      ExpectTrue(blocked.valid && blocked.lat_search_space.empty() &&
                     HasInterval(blocked.occupied, -10.0, 10.0, 1e-6),
                 "inward shift crossing LEAD retains side and can block space");
    }
  }
}

void TestBoundaryClosingNormalProjection() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  AddRoadBoundary(&world, "left", 20.0);
  AddRoadBoundary(&world, "right", -20.0);
  for (auto& line : world.lane_lines) {
    for (auto& point : line.points) point.y += 0.2 * point.x;
  }
  const auto ego = MakeEgo(10.0);
  const auto baseline = BuildLateralFreeLSpace(
      world, ego, 6.521, -1.454, 1.275, 0.2, 0.2, 0.0, 30.0, 0.8, 0.0);
  const auto dynamic = BuildLateralFreeLSpace(
      world, ego, 6.521, -1.454, 1.275, 0.2, 0.2, 0.0, 30.0, 0.8, 0.5);
  ExpectTrue(baseline.valid && dynamic.valid &&
                 baseline.occupied.size() == 2 && dynamic.occupied.size() == 2,
             "slanted boundaries retain both occupied sides");
  if (baseline.occupied.size() == 2 && dynamic.occupied.size() == 2) {
    ExpectNear(dynamic.occupied.front().l_max - baseline.occupied.front().l_max,
               0.5 * 10.0 * 0.2 / 1.04, 1e-6,
               "normal displacement is projected back onto LEAD l");
    ExpectNear(dynamic.occupied.back().l_min, baseline.occupied.back().l_min,
               1e-6, "the receding boundary gets no dynamic margin");
  }
  // Duplicate points have no tangent: retain the static boundary constraint.
  world.lane_lines.clear();
  AddRoadBoundary(&world, "right", -6.0);
  world.lane_lines.back().points = {{0.0, -6.0}, {0.0, -6.0}};
  auto closing_ego = MakeEgo(10.0);
  closing_ego.state.lateral_speed_mps = -1.0;
  const auto no_tangent = BuildLateralFreeLSpace(
      world, closing_ego, 6.521, -1.454, 1.275, 0.2, 0.2,
      0.0, 10.0, 0.8, 0.5);
  ExpectTrue(HasInterval(no_tangent.occupied, -10.0, -5.2, 1e-6),
             "missing boundary direction retains the base margin");
}

// Replay frame 565: the rear end cap of an OCC guardrail outline is slanted
// ~35 deg. Its local normal turned 16 m/s forward speed into a 9 m/s closing
// speed and pushed the right edge from l=-6.2 to -2.5, emptying lat_search.
void TestOccGuardrailClosingUsesRailAxis() {
  WorldModel world;
  AddStraightLeadReferenceLine(&world);
  WorldModelOccPolygon rail;
  rail.type = kOccGuardrailType;
  rail.sub_type = kOccGuardrailSubType;
  rail.is_static = true;
  rail.points = {{12.0, -6.2}, {11.5, -6.55}, {30.0, -6.6}, {30.0, -6.2}};
  world.has_processed_occ_polygons = true;
  world.processed_occ_polygons.push_back(rail);
  const auto ego = MakeEgo(16.0);
  const auto space = BuildLateralFreeLSpace(
      world, ego, 6.521, -1.454, 1.275, 0.2, 0.2, 0.6, 6.0, 0.8, 0.5);
  ExpectTrue(space.valid && space.occupied.size() == 1,
             "occ guardrail end cap scene keeps one right occupied interval");
  if (space.occupied.size() == 1) {
    ExpectNear(space.occupied.front().l_max, -5.4, 0.05,
               "end cap gets no forward-speed closing margin");
  }
  ExpectTrue(!space.lat_search_space.empty(),
             "parallel occ guardrail leaves lat_search space");

  // A rail approaching the path still closes along its axis.
  auto lateral_ego = MakeEgo(16.0);
  lateral_ego.state.lateral_speed_mps = -1.0;
  const auto closing = BuildLateralFreeLSpace(
      world, lateral_ego, 6.521, -1.454, 1.275, 0.2, 0.2, 0.6, 6.0, 0.8, 0.5);
  if (closing.occupied.size() == 1 && space.occupied.size() == 1) {
    ExpectNear(closing.occupied.front().l_max - space.occupied.front().l_max,
               0.5, 0.05, "ego lateral speed still closes on the rail axis");
  }

  // A blob without a dominant axis keeps only the base margin.
  rail.points = {{12.0, -6.2}, {11.0, -7.2}, {13.0, -8.2}, {14.0, -7.2}};
  world.processed_occ_polygons = {rail};
  const auto blob = BuildLateralFreeLSpace(
      world, lateral_ego, 6.521, -1.454, 1.275, 0.2, 0.2, 0.6, 6.0, 0.8, 0.5);
  ExpectTrue(HasInterval(blob.occupied, -6.0, -5.4, 1e-6),
             "occ blob without rail axis keeps the base margin");
}

void FillStraightPredictedTrajectory(EgoModel* ego, double speed_mps) {
  auto* predicted = &ego->ego_predicted_trajectory;
  predicted->source = EgoPredictedTrajectorySource::PLANNING;
  predicted->path_valid = true;
  predicted->trajectory_valid = true;
  predicted->horizon_sec = 2.0;
  predicted->sample_dt_sec = 0.1;
  for (int i = 0; i <= 20; ++i) {
    const double s = static_cast<double>(i);
    EgoPredictedPathPoint path_point;
    path_point.x = s;
    path_point.y = 0.0;
    path_point.theta = 0.0;
    path_point.s = s;
    predicted->path_points.push_back(path_point);
    EgoPredictedTrajectorySample sample;
    sample.x = s;
    sample.y = 0.0;
    sample.theta = 0.0;
    sample.path_s = s;
    sample.relative_time = s / std::max(0.1, speed_mps);
    sample.v = speed_mps;
    predicted->trajectory_samples.push_back(sample);
  }
  ego->planning_ego_predicted_trajectory = *predicted;
}

void AddFrontCollisionEvidence(Frame* frame, RiskSeverity severity,
                               uint32_t obstacle_id, double sl_l,
                               double width = 2.0);
void AddLatSearchReadyFrame(Frame* frame, double speed_mps = 6.0);

void AddSideSqueezeEvidence(Frame* frame, RiskSeverity severity) {
  RiskEvidence evidence;
  evidence.type = RiskType::SIDE_SQUEEZE;
  evidence.severity = severity;
  ObstacleNearDetails details;
  details.obstacle_id = 99991;
  details.target_id = "99991";
  details.hit_right = true;
  details.gap_m = 0.45;
  details.longitudinal_distance_m = 1.28;
  details.lateral_distance_m = 3.08;
  evidence.details = details;
  evidence.reason = "side_squeeze";
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void AddSideCollisionEvidence(Frame* frame, RiskDirection direction,
                              RiskSeverity severity,
                              uint32_t obstacle_id = 88) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle_id;
  details.direction = direction;
  details.longitudinal_distance_m = 2.0;
  details.lateral_distance_m = 1.8;
  evidence.details = details;
  evidence.reason = "side_collision";
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

void TestTrajectorySearchSamplesOnlyLatSearchSpace() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  // Stay above low_speed_front_brake_only_kph so this test hits lat search.
  constexpr double kSpeedMps = 6.0;
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(kSpeedMps);
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = kSpeedMps;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.speed_mps = kSpeedMps;
  ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
  ego->capability_limits.max_abs_steering_deg = 540.0;
  ego->capability_limits.max_abs_steering_rate_degps = 495.0;
  FillStraightPredictedTrajectory(ego, kSpeedMps);
  frame.mutable_world_model()->valid = true;
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 2.5);
  AddSideSqueezeEvidence(&frame, RiskSeverity::IMMINENT);

  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_l_m = 0.0;
  free_l->lat_search_space.push_back(LateralLInterval{-0.4, 0.6});

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  injector->internal()->set_config(config);
  TrajectorySearchTask task(injector);
  ExpectTrue(task.Init(), "trajectory search task should init");
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "trajectory search should execute on lat_search_space");

  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(!debug.candidates.empty(),
             "lat_search should produce offset candidates");
  for (const auto& candidate : debug.candidates) {
    if (candidate.direction == "LEFT") {
      ExpectTrue(candidate.lateral_shift_m <= 0.6 + 1.0e-6,
                 "left samples must stay within lat_search l_max - ego_l");
    } else if (candidate.direction == "RIGHT") {
      ExpectTrue(candidate.lateral_shift_m <= 0.4 + 1.0e-6,
                 "right samples must stay within ego_l - lat_search l_min");
    }
    ExpectTrue(candidate.lateral_shift_m > 1.0e-6,
               "zero offset is not a lat_search sample");
  }

  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  if (selected.valid) {
    const double max_shift =
        selected.direction > 0 ? 0.6 : 0.4;
    ExpectTrue(selected.lateral_shift_m <= max_shift + 1.0e-6,
               "selected offset must stay in lat_search_space");
  }
}

void TestTrajectorySearchStopsSideAfterLateralAccelReject() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame, /*speed_mps=*/10.0);
  AddStraightLeadReferenceLine(frame.mutable_world_model());
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 2.5);
  AddSideSqueezeEvidence(&frame, RiskSeverity::IMMINENT);
  frame.mutable_ego_model()->capability_limits.max_lateral_acceleration_mps2 =
      0.01;
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space.clear();
  free_l->lat_search_space.push_back(LateralLInterval{-1.2, 1.2});

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search with a tiny ay cap should still execute");
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(debug.candidates.size() == 2U,
             "left 0.2 m and right 0.2 m are evaluated, then both sides prune");
  int left_n = 0;
  int right_n = 0;
  for (const auto& candidate : debug.candidates) {
    ExpectTrue(candidate.lateral_shift_m <= 0.2 + 1.0e-6,
               "larger shifts on a side that already exceeded ay must not run");
    if (candidate.direction == "LEFT") {
      ++left_n;
    } else if (candidate.direction == "RIGHT") {
      ++right_n;
    }
  }
  ExpectTrue(left_n == 1 && right_n == 1,
             "each side keeps only the first ay-failing sample");
  ExpectTrue(debug.left.blocked_reason.find("side pruned") != std::string::npos,
             "left side debug should record ay prune");
  ExpectTrue(debug.right.blocked_reason.find("side pruned") != std::string::npos,
             "right side debug should record ay prune");
}

void TestTrajectorySearchSkipsEmptyLatSearch() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  constexpr double kSpeedMps = 6.0;
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(kSpeedMps);
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = kSpeedMps;
  FillStraightPredictedTrajectory(ego, kSpeedMps);
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 2.5);
  AddSideSqueezeEvidence(&frame, RiskSeverity::IMMINENT);
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_l_m = 0.0;

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "empty lat_search should still return true");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid, "empty lat_search should fall back to brake");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE,
             "empty lat_search should select intelligent lon brake");
  ExpectTrue(selected.reason.find("lat_search_space empty") !=
                 std::string::npos,
             "empty lat_search brake should report why search stopped");
}

void AddLatSearchReadyFrame(Frame* frame, double speed_mps) {
  // Default speed stays above low_speed_front_brake_only_kph (15) so FRONT
  // IMMINENT tests exercise lateral search unless they pass a lower speed.
  const double speed = std::max(0.0, speed_mps);
  auto* ego = frame->mutable_ego_model();
  *ego = MakeEgo(speed);
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = speed;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.speed_mps = speed;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  ego->capability_limits.min_allowed_decelerate_mps2 = -5.0;
  ego->capability_limits.max_lateral_acceleration_mps2 = 3.0;
  ego->capability_limits.max_abs_steering_deg = 540.0;
  ego->capability_limits.max_abs_steering_rate_degps = 495.0;
  FillStraightPredictedTrajectory(ego, speed);
  frame->mutable_world_model()->valid = true;

  auto* free_l = &frame->mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->valid = true;
  free_l->ego_l_m = 0.0;
  free_l->ego_half_width_m = 1.3;
  free_l->lat_search_space.push_back(LateralLInterval{-0.4, 0.6});
}

void AddFrontCollisionEvidence(Frame* frame, RiskSeverity severity,
                               uint32_t obstacle_id, double sl_l,
                               double width) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  ObstacleCollisionDetails details;
  details.obstacle_id = obstacle_id;
  details.direction = RiskDirection::FRONT;
  details.longitudinal_distance_m = 12.0;
  details.lateral_distance_m = std::fabs(sl_l);
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  WorldModelObstacle obstacle = MakeMovingBox(obstacle_id, 12.0, sl_l, 0.0);
  obstacle.width = width;
  // Bumper gap = SL_s − ego_front − L/2. Keep 12 m with default ego_front
  // 6.521 m so intelligent-brake kinematics stay a_kin ≈ v_rel² / (2·9.2).
  obstacle.sl_coordinate.SL_s = 12.0 + 6.521 + 0.5 * obstacle.length;
  obstacle.sl_coordinate.SL_l = sl_l;
  obstacle.collision_info.has_collision = true;
  obstacle.collision_info.path_s = 12.0;
  auto* world_model = frame->mutable_world_model();
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

void TestTrajectorySearchBrakesFrontCriticalOnPath() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 0.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "front critical on-path should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid, "front critical heavy overlap should select brake");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE,
             "heavy-overlap should be intelligent lon brake");
  ExpectTrue(selected.deceleration_mps2 > 1.0e-3,
             "intelligent brake should command deceleration");
  ExpectTrue(selected.deceleration_mps2 <= 5.0 + 1.0e-6,
             "brake command is capped by capability max_brake magnitude");
  ExpectTrue(selected.reason.find("heavy-overlap") != std::string::npos,
             "brake reason should mention heavy-overlap gate");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "heavy-overlap critical front should skip lateral search");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "heavy-overlap critical front should report BRAKE_ONLY mode");
}

void TestTrajectorySearchWideFrontCriticalRequiresAdmission() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 2.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  injector->internal()->set_config(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "wide front critical should evaluate lateral admission");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.reason.find("heavy-overlap") == std::string::npos,
             "small overlap should not take the heavy-overlap brake gate");
  ExpectTrue(
      frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
      "front risk without a valid brake-failure check cannot search");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE &&
                 selected.reason.find("admission denied") != std::string::npos,
             "front critical alone falls back to the existing brake request");
}

void TestTrajectorySearchBrakesFrontImminentOnPath() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddFrontCollisionEvidence(&frame, RiskSeverity::IMMINENT, 42, 0.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "front imminent on-path should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid, "front imminent heavy overlap should select brake");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE,
             "heavy-overlap imminent should be intelligent lon brake");
  ExpectTrue(selected.deceleration_mps2 > 1.0e-3,
             "intelligent brake should command deceleration");
  ExpectTrue(selected.deceleration_mps2 <= 5.0 + 1.0e-6,
             "brake command is capped by capability max_brake magnitude");
  ExpectTrue(selected.reason.find("heavy-overlap") != std::string::npos,
             "brake reason should mention heavy-overlap gate");
  ExpectTrue(selected.reason.find("low-speed front") == std::string::npos,
             "speed above low-speed gate should not use low-speed reason");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "heavy-overlap imminent front should skip lateral search");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "heavy-overlap imminent front should report BRAKE_ONLY mode");
}

void TestTrajectorySearchWideFrontImminentRequiresAdmission() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddFrontCollisionEvidence(&frame, RiskSeverity::IMMINENT, 42, 2.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  injector->internal()->set_config(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "wide front imminent should evaluate lateral admission");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.reason.find("heavy-overlap") == std::string::npos,
             "small overlap should not take the heavy-overlap brake gate");
  ExpectTrue(selected.reason.find("low-speed front") == std::string::npos,
             "speed above low-speed gate should not brake-only");
  ExpectTrue(
      frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
      "small overlap alone cannot authorize a lateral maneuver");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE &&
                 selected.reason.find("admission denied") != std::string::npos,
             "front imminent alone falls back to the existing brake request");
}

void TestTrajectorySearchLowSpeedFrontImminentBrakeOnly() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  // 2 m/s ≈ 7.2 kph < default 15 kph gate.
  constexpr double kLowSpeedMps = 2.0;
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(kLowSpeedMps);
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = kLowSpeedMps;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.speed_mps = kLowSpeedMps;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  FillStraightPredictedTrajectory(ego, kLowSpeedMps);
  AddFrontCollisionEvidence(&frame, RiskSeverity::IMMINENT, 42, 2.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  injector->internal()->set_config(config);
  // Pre-seed a followed escape; low-speed front gate must drop it.
  FollowedEscapePath followed;
  followed.valid = true;
  followed.sticky_target_valid = true;
  followed.sticky_target_l_m = 0.5;
  injector->internal()->set_followed_escape_path(followed);

  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "low-speed front imminent should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid && selected.type == ResponseTrajectoryType::BRAKE,
             "low-speed front imminent must select lon brake only");
  ExpectTrue(selected.reason.find("low-speed front") != std::string::npos,
             "brake reason should mention low-speed front gate");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "low-speed front imminent must skip lateral search");
  ExpectTrue(!injector->internal()->followed_escape_path().valid,
             "low-speed front gate must clear followed escape (no HOLD)");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "low-speed front brake-only should report BRAKE_ONLY mode");
}

double RunLowSpeedFrontIntelligentBrakeDecel(double ax, bool has_acceleration) {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  constexpr double kLowSpeedMps = 2.0;
  auto* ego = frame.mutable_ego_model();
  *ego = MakeEgo(kLowSpeedMps);
  ego->has_chassis = true;
  ego->chassis.valid = true;
  ego->chassis.speed_mps = kLowSpeedMps;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.speed_mps = kLowSpeedMps;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  FillStraightPredictedTrajectory(ego, kLowSpeedMps);
  AddFrontCollisionEvidence(&frame, RiskSeverity::IMMINENT, 42, 2.5);
  auto& obstacle =
      frame.mutable_world_model()->processed_prediction_obstacles.back();
  obstacle.has_acceleration = has_acceleration;
  obstacle.ax = ax;
  obstacle.ay = 0.0;

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig lon_brake_config;
  lon_brake_config.lon_brake.decel_gain = 1.0;
  injector->internal()->set_config(lon_brake_config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  if (!task.Execute(&frame, &output)) {
    ++g_failures;
    std::cerr << "[FAILED] low-speed front brake with lead accel should execute"
              << std::endl;
    return 0.0;
  }
  return frame.safety_codriver_model()
      .action_workspace.selected_trajectory()
      .deceleration_mps2;
}

void TestTrajectorySearchLeadBrakeAccelIncreasesDecel() {
  const double no_accel =
      RunLowSpeedFrontIntelligentBrakeDecel(0.0, /*has_acceleration=*/false);
  const double lead_braking =
      RunLowSpeedFrontIntelligentBrakeDecel(-3.0, /*has_acceleration=*/true);
  const double lead_accel =
      RunLowSpeedFrontIntelligentBrakeDecel(2.0, /*has_acceleration=*/true);
  ExpectTrue(no_accel > 1.0e-3 && no_accel <= 5.0 + 1.0e-6,
             "baseline intelligent brake should stay within capability cap");
  ExpectNear(lead_accel, no_accel, 1.0e-3,
             "positive lead accel must not reduce the brake command");
  // The baseline sits at the 2 m/s^2 command floor.
  ExpectTrue(lead_braking > no_accel + 1.0,
             "lead braking of 3 m/s^2 should raise the command");
  ExpectTrue(lead_braking <= 5.0 + 1.0e-6,
             "lead-braking command must stay within capability cap");
  ExpectTrue(lead_braking > 3.0 && lead_braking < 3.6,
             "a_req is a_kin plus 3 m/s^2 lead braking before capability clamp");
}

void TestTrajectorySearchBrakeOnlyStaysWhenFrontDropsToWarning() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;

  Frame frame1;
  frame1.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame1);
  AddFrontCollisionEvidence(&frame1, RiskSeverity::CRITICAL, 42, 0.5);
  ExpectTrue(task.Execute(&frame1, &output),
             "frame1 heavy-overlap should execute");
  ExpectTrue(frame1.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "frame1 should enter BRAKE_ONLY");

  Frame frame2;
  frame2.Init(2, 1.1, InputSnapshot{});
  AddLatSearchReadyFrame(&frame2);
  AddFrontCollisionEvidence(&frame2, RiskSeverity::WARNING, 42, 0.5);
  ExpectTrue(task.Execute(&frame2, &output),
             "frame2 warning while ACTIVE should execute");
  ExpectTrue(frame2.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "BRAKE_ONLY must stick when front drops to WARNING");
  ExpectTrue(frame2.safety_codriver_model().action_workspace.selected_trajectory()
                     .type == ResponseTrajectoryType::BRAKE,
             "sticky BRAKE_ONLY should keep lon brake");
  ExpectTrue(frame2.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "sticky BRAKE_ONLY must not start lat_search");
  ExpectTrue(frame2.safety_codriver_model()
                     .lateral_escape_debug.avoidance_reason.find("keep brake-only") !=
                 std::string::npos,
             "sticky BRAKE_ONLY should report keep reason");
}

void TestTrajectorySearchBrakeOnlySearchesOnSideSqueeze() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;

  Frame frame1;
  frame1.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame1);
  AddFrontCollisionEvidence(&frame1, RiskSeverity::CRITICAL, 42, 0.5);
  ExpectTrue(task.Execute(&frame1, &output),
             "frame1 heavy-overlap should execute");
  ExpectTrue(frame1.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "BRAKE_ONLY",
             "frame1 should enter BRAKE_ONLY");

  Frame frame2;
  frame2.Init(2, 1.1, InputSnapshot{});
  AddLatSearchReadyFrame(&frame2);
  AddSideSqueezeEvidence(&frame2, RiskSeverity::IMMINENT);
  ExpectTrue(task.Execute(&frame2, &output),
             "frame2 side squeeze should execute");
  ExpectTrue(frame2.safety_codriver_model().lateral_escape_debug.avoidance_mode !=
                 "BRAKE_ONLY",
             "SIDE_SQUEEZE ≥ IMMINENT should leave BRAKE_ONLY");
  ExpectTrue(!frame2.safety_codriver_model().lateral_escape_debug.candidates.empty() ||
                 frame2.safety_codriver_model()
                         .action_workspace.selected_trajectory()
                         .type == ResponseTrajectoryType::LATERAL_LEFT ||
                 frame2.safety_codriver_model()
                         .action_workspace.selected_trajectory()
                         .type == ResponseTrajectoryType::LATERAL_RIGHT,
             "C9 side squeeze should enter lateral SEARCH");
}

void TestTrajectorySearchBrakeOnlySearchesOnSideCollision() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;

  Frame frame1;
  frame1.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame1);
  AddFrontCollisionEvidence(&frame1, RiskSeverity::CRITICAL, 42, 0.5);
  ExpectTrue(task.Execute(&frame1, &output),
             "frame1 heavy-overlap should execute");

  Frame frame2;
  frame2.Init(2, 1.1, InputSnapshot{});
  AddLatSearchReadyFrame(&frame2);
  AddSideCollisionEvidence(&frame2, RiskDirection::LEFT, RiskSeverity::IMMINENT);
  ExpectTrue(task.Execute(&frame2, &output),
             "frame2 left collision should execute");
  ExpectTrue(frame2.safety_codriver_model().lateral_escape_debug.avoidance_mode !=
                 "BRAKE_ONLY",
             "LEFT collision ≥ IMMINENT should leave BRAKE_ONLY");
}

void TestTrajectorySearchIdleWhenWarningOnPath() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddFrontCollisionEvidence(&frame, RiskSeverity::WARNING, 42, 0.5);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "warning on-path should execute without action");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(!selected.valid,
             "severity<IMMINENT must not select search or brake");
  ExpectTrue(selected.reason.find("no risk at or above imminent") !=
                 std::string::npos,
             "idle search should report the severity gate");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "severity<IMMINENT must not start lat_search");
}

void TestTrajectorySearchIdleWithoutImminentRisk() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search without imminent risk should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(!selected.valid, "no imminent risk should leave trajectory unset");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "no imminent risk should not start lat_search");
}

void TestTrajectorySearchSideSqueezeWithLatSearchDoesNotBrake() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddSideSqueezeEvidence(&frame, RiskSeverity::IMMINENT);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "side-only imminent with lat_search should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid &&
                 (selected.type == ResponseTrajectoryType::LATERAL_LEFT ||
                  selected.type == ResponseTrajectoryType::LATERAL_RIGHT),
             "side-only with lat_search should pick a lateral dodge");
  ExpectTrue(selected.deceleration_mps2 <= 1.0e-3,
             "side-only with lat_search must not couple lon brake");
  ExpectTrue(selected.reason.find("lon brake") == std::string::npos,
             "side-only dodge reason must not mention lon brake");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.avoidance_mode ==
                 "SEARCH",
             "first feasible lat_search should stay SEARCH this frame");
}

void TestTrajectorySearchSideSqueezeWithoutLatSearchUsesFallback() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddSideSqueezeEvidence(&frame, RiskSeverity::IMMINENT);
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space.clear();

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "side-only imminent without lat_search should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid && selected.type == ResponseTrajectoryType::BRAKE,
             "side-only without lat_search should fall back to lon brake");
  ExpectNear(selected.deceleration_mps2, 3.0, 1.0e-6,
             "side-only fallback uses 3 m/s^2 even without a measured target");
  ExpectTrue(selected.reason.find("lat_search_space empty") !=
                 std::string::npos,
             "side-only brake should report empty lat_search");
}

void TestTrajectorySearchSideFallbackWithParallelTarget() {
  for (const double max_brake : {5.0, 2.0}) {
    for (const int sides : {1, 2, 3}) {
      Frame frame;
      frame.Init(572, 1.0, InputSnapshot{});
      AddLatSearchReadyFrame(&frame, 10.594618);
      auto* ego = frame.mutable_ego_model();
      ego->capability_limits.max_brake_deceleration_mps2 = -max_brake;
      ego->capability_limits.min_allowed_decelerate_mps2 = -max_brake;
      auto* free_l = &frame.mutable_safety_codriver_model()
                          ->action_workspace.mutable_search_space()
                          ->lateral_free_l;
      free_l->lat_search_space.clear();

      RiskEvidence evidence;
      evidence.type = RiskType::SIDE_SQUEEZE;
      evidence.severity = RiskSeverity::CRITICAL;
      ObstacleNearDetails details;
      details.obstacle_id = 36468;
      details.hit_left = (sides & 1) != 0;
      details.hit_right = (sides & 2) != 0;
      details.longitudinal_distance_m = -0.135088;
      details.lateral_distance_m = 3.506106;
      details.gap_m = 0.745622;
      details.ttc_lat_sec = 2.86273;
      evidence.details = details;
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
      auto obstacle = MakeMovingBox(36468, -0.133088, 3.506182, 8.317161);
      obstacle.heading = -0.017981;
      obstacle.length = 14.037394;
      obstacle.width = 2.726999;
      obstacle.sl_coordinate.SL_s = -0.135088;
      obstacle.has_acceleration = true;
      obstacle.ax = -0.867667;
      AddProcessedObstacle(frame.mutable_world_model(), obstacle);

      auto injector = std::make_shared<DependencyInjector>();
      injector->internal()->Init();
      injector->internal()->set_config(SafetyGuardianConfig{});
      injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
      TrajectorySearchTask search(injector);
      TrajectoryTrackingTask tracking(injector);
      GuardianOutput output;
      ExpectTrue(search.Execute(&frame, &output),
                 "parallel side squeeze should select a response");
      const auto& selected = frame.safety_codriver_model()
                                 .action_workspace.selected_trajectory();
      const double expected = std::min(3.0, max_brake);
      ExpectTrue(selected.valid && selected.type == ResponseTrajectoryType::BRAKE,
                 "parallel target with no lateral space selects brake");
      ExpectNear(selected.deceleration_mps2, expected, 1.0e-6,
                 "negative front gap must use the capped lateral fallback");
      ExpectTrue(tracking.Execute(&frame, &output),
                 "tracking should publish the fallback brake");
      ExpectTrue(output.decelerate_isvalid && !output.steering_isvalid,
                 "pure side fallback publishes brake only");
      ExpectNear(output.decelerate, -expected, 1.0e-6,
                 "output carries the signed fallback deceleration");
    }
  }
}

void TestTrajectorySearchMixedRiskArbitratesBrake(
    bool lat_search_available = false) {
  for (const double front_decel : {2.0, 4.5}) {
    Frame frame;
    frame.Init(1, 1.0, InputSnapshot{});
    AddLatSearchReadyFrame(&frame);
    AddSideSqueezeEvidence(&frame, RiskSeverity::CRITICAL);
    AddFrontCollisionEvidence(&frame, RiskSeverity::IMMINENT, 42, 2.5, 0.4);
    auto& target = frame.mutable_world_model()
                       ->processed_prediction_obstacles.back();
    target.is_static = true;
    // v_rel=6, d_s=3, response_time=0.5; choose gap for a known front request.
    target.sl_coordinate.SL_s = 6.521 + 0.5 * target.length + 6.0 +
                               18.0 / front_decel;
    if (!lat_search_available) {
      frame.mutable_safety_codriver_model()
          ->action_workspace.mutable_search_space()
          ->lateral_free_l.lat_search_space.clear();
    }
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    SafetyGuardianConfig config;
    config.lon_brake.safety_dist_speed_kph = {0.0, 100.0};
    config.lon_brake.safety_dist_m = {3.0, 3.0};
    config.lon_brake.decel_gain = 1.0;
    config.lon_brake.response_time_sec = 0.5;
    injector->internal()->set_config(config);
    injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
    TrajectorySearchTask task(injector);
    GuardianOutput output;
    ExpectTrue(task.Execute(&frame, &output), "mixed-risk brake should execute");
    const auto& selected = frame.safety_codriver_model()
                               .action_workspace.selected_trajectory();
    const bool expected_type = lat_search_available
        ? (selected.type == ResponseTrajectoryType::LATERAL_LEFT ||
           selected.type == ResponseTrajectoryType::LATERAL_RIGHT)
        : selected.type == ResponseTrajectoryType::BRAKE;
    ExpectTrue(selected.valid && expected_type,
               "mixed risk selects the response allowed by lateral space");
    const double expected = lat_search_available
        ? front_decel : std::max(3.0, front_decel);
    ExpectNear(selected.deceleration_mps2, expected, 1.0e-6,
               "front request and side fallback must use their own targets");
  }
}

void TestTrajectorySearchSmallOverlapRequiresAdmission() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  // ego_hw=1.3, obs_hw=0.2, |l|=1.2 → overlap=0.3 < 0.5
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 1.2, 0.4);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  injector->internal()->set_config(config);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "small overlap should evaluate lateral admission");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.reason.find("heavy-overlap") == std::string::npos,
             "overlap below brake threshold should not force brake");
  ExpectTrue(
      frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
      "overlap below brake-only threshold still needs lateral admission");
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE,
             "missing brake-failure prediction keeps a longitudinal response");
}

void TestTrajectorySearchBrakesWhenWideObstacleOverlaps() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  // ego_hw=1.3, obs_hw=3.0, |l|=2.5 → overlap=1.8 >= 0.5
  AddFrontCollisionEvidence(&frame, RiskSeverity::CRITICAL, 42, 2.5, 6.0);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "wide overlapping front should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.type == ResponseTrajectoryType::BRAKE,
             "wide obstacle with heavy overlap should brake");
  ExpectTrue(selected.reason.find("heavy-overlap") != std::string::npos,
             "wide-overlap brake should mention heavy-overlap gate");
  ExpectTrue(frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
             "wide overlapping front should skip lateral search");
}

SelectedTrajectory MakeStoredLeftEscape() {
  SelectedTrajectory selected;
  selected.valid = true;
  selected.type = ResponseTrajectoryType::LATERAL_LEFT;
  selected.direction = 1;
  selected.lateral_shift_m = 1.5;
  for (int i = 0; i <= 10; ++i) {
    ResponseTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.y = 1.5;
    point.theta = 0.0;
    point.s = static_cast<double>(i);
    point.curvature = 0.0;
    selected.points.emplace_back(point);
  }
  return selected;
}

void CoverStoredLeftEscapeInLatSearch(Frame* frame) {
  auto* free_l = &frame->mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space.clear();
  free_l->lat_search_space.push_back(LateralLInterval{-2.0, 2.0});
}

void AddPlanningPathBox(Frame* frame, double x, double y) {
  WorldModelObstacle obstacle;
  obstacle.id = 7;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = 4.0;
  obstacle.width = 2.0;
  obstacle.is_static = true;
  auto* world_model = frame->mutable_world_model();
  world_model->valid = true;
  world_model->has_processed_prediction_obstacles = true;
  world_model->processed_prediction_obstacles.push_back(obstacle);
}

void TestTrajectorySearchKeepsFollowedEscapeWhenPlanningStillHits() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  CoverStoredLeftEscapeInLatSearch(&frame);
  // Hits the planning path at y=0, misses the stored left escape at y=1.5.
  AddPlanningPathBox(&frame, 8.0, -2.0);
  auto* ego = frame.mutable_ego_model();
  const auto config = SafetyGuardianConfig{};
  const auto path = ego->PredictedTrajectory().PathPointsAsTrajectory();
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = ego->SpeedMpsOr(0.0);
  BuildEgoPredictedTrajectory(
      *ego, path, motion, config.ego_predicted_trajectory,
      config.ego_geometry, config.ego_geometry.trailer,
      &ego->planning_ego_predicted_trajectory);
  ExpectTrue(PlanningPathHasImminentCollision(frame, config),
             "hold fixture contains a real planning-body collision");

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  CaptureFollowedEscapePath(injector->internal().get(), frame,
                            MakeStoredLeftEscape());
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search while following a still-colliding planning path");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid &&
                 selected.type == ResponseTrajectoryType::LATERAL_LEFT,
             "planning-path collision should keep the stored left escape");
  ExpectTrue(selected.reason.find("planning path still collides") !=
                 std::string::npos,
             "keep reason should mention planning-path collision");
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(debug.avoidance_mode == "HOLD",
             "clear followed escape should stay in ACTIVE/HOLD");
  ExpectTrue(debug.evaluated,
             "follow should still expose the latched path for debug draw");
  ExpectTrue(debug.candidates.size() == 1U,
             "follow publishes the current path, not a new left/right search");
  ExpectTrue(debug.candidates.front().selected &&
                 debug.candidates.front().valid,
             "followed path should be the selected debug candidate");
  ExpectTrue(debug.selected_candidate_id.find("FOLLOWED") != std::string::npos,
             "debug candidate id should mark the path as followed, not searched");
  ExpectTrue(debug.candidates.front().avoidance_path.size() ==
                 selected.points.size(),
             "debug avoidance path should match the followed selected trajectory");
}

void TestTrajectorySearchHoldLonBrakeKeepsFollowedPathGeometry() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  CoverStoredLeftEscapeInLatSearch(&frame);
  auto* ego = frame.mutable_ego_model();
  ego->state.speed_mps = 10.0;
  ego->chassis.speed_mps = 10.0;
  // Replace the 6m/s fixture instead of appending another 0..20m path,
  // which would fold its regenerated endpoint back to the ego origin.
  ego->ego_predicted_trajectory = {};
  FillStraightPredictedTrajectory(ego, 10.0);
  AddPlanningPathBox(&frame, 8.0, -2.0);

  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = RiskSeverity::CRITICAL;
  ObstacleCollisionDetails details;
  details.obstacle_id = 91;
  details.direction = RiskDirection::FRONT;
  details.longitudinal_distance_m = 12.0;
  details.lateral_distance_m = 2.5;
  evidence.details = details;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);

  SelectedTrajectory stored = MakeStoredLeftEscape();
  for (auto& point : stored.points) {
    point.v = 0.0;
    point.relative_time = 0.0;
  }

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  CaptureFollowedEscapePath(injector->internal().get(), frame, stored);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "HOLD plus lon brake should still execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(selected.valid &&
                 selected.type == ResponseTrajectoryType::LATERAL_LEFT,
             "wide-front critical should keep the followed escape, not lon-only brake");
  ExpectTrue(selected.reason.find("lon brake") != std::string::npos,
             "imminent ledger should still couple lon brake onto the followed path");
  ExpectTrue(selected.points.size() >= 3U,
             "followed path after lon brake still needs geometry");
  const auto& first = selected.points.front();
  const auto& last = selected.points.back();
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(last.s > first.s + 0.5,
             "lon-brake resampling must not collapse every sample to stitch s=0");
  double prev_s = first.s;
  for (const auto& point : selected.points) {
    ExpectTrue(point.s + 1.0e-6 >= prev_s,
               "lon-brake resampling must not reverse along the path after stop");
    prev_s = point.s;
  }
  ExpectTrue(last.relative_time > first.relative_time + 0.05,
             "lon-brake resampling must keep increasing time stamps");
  const double span = std::hypot(last.x - first.x, last.y - first.y);
  ExpectTrue(span > 0.5,
             "HOLD followed avoidance_path must remain a drawable polyline");
  ExpectTrue(debug.avoidance_mode == "HOLD",
             "sticky follow with planning still colliding should stay HOLD");
  ExpectTrue(debug.candidates.front().avoidance_path.size() ==
                 selected.points.size(),
             "debug draw path should match the braked followed trajectory");
}

void TestTrajectorySearchResearchesWhenFollowedEscapeStillHits() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  // Geometry timing of this fixture is calibrated at ~2 m/s.
  AddLatSearchReadyFrame(&frame, /*speed_mps=*/2.0);
  AddStraightLeadReferenceLine(frame.mutable_world_model());
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space.clear();
  free_l->lat_search_space.push_back(LateralLInterval{-4.5, 4.5});
  // Hits the stored left escape at y=1.5, but sits ahead of the current bumper
  // so newly generated quintics that start at ego can still clear it.
  AddPlanningPathBox(&frame, 10.0, 1.5);
  frame.mutable_world_model()->processed_prediction_obstacles.back().width =
      0.8;
  frame.mutable_world_model()->processed_prediction_obstacles.back().length =
      2.0;

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SelectedTrajectory stored_hits = MakeStoredLeftEscape();
  stored_hits.sticky_target_valid = true;
  stored_hits.sticky_target_l_m = 1.5;
  CaptureFollowedEscapePath(injector->internal().get(), frame, stored_hits);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search should re-search when followed escape still collides");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(selected.valid, "re-search should still produce a lateral path");
  ExpectTrue(selected.reason.find("first feasible") != std::string::npos,
             "re-search should pick a new lat_search s_end l");
  ExpectTrue(selected.sticky_target_valid, "new path should latch sticky l");
  ExpectTrue(std::fabs(selected.sticky_target_l_m - 1.5) > 1.0e-3,
             "re-search must not keep the old colliding s_end l");
  ExpectTrue(!debug.candidates.empty(),
             "re-search should evaluate the previous sticky first");
  ExpectTrue(debug.candidates.front().candidate_id.find("1.50") !=
                 std::string::npos,
             "first evaluated sample should be the previous sticky 1.5");
  ExpectTrue(debug.candidates.size() > 1U,
             "re-search publishes lat_search candidates, not only FOLLOWED");
  ExpectTrue(debug.selected_candidate_id.find("FOLLOWED") == std::string::npos,
             "selected debug candidate should be a searched path");
  ExpectTrue(debug.avoidance_mode == "SEARCH",
             "the frame that re-searches should stay SEARCH");
  ExpectTrue(debug.avoidance_reason.find("re-search") != std::string::npos,
             "FSM reason should record that s_end l was re-searched");
}

void TestTrajectorySearchResearchesWhenHoldLLeavesLatSearch() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddStraightLeadReferenceLine(frame.mutable_world_model());
  // Stored s_end l = 1.5 is outside the current lat_search interval.
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->lat_search_space.clear();
  free_l->lat_search_space.push_back(LateralLInterval{-0.4, 0.8});
  // Planning still collides, followed escape at y=1.5 does not.
  AddPlanningPathBox(&frame, 8.0, -2.0);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SelectedTrajectory stored = MakeStoredLeftEscape();
  stored.sticky_target_valid = true;
  stored.sticky_target_l_m = 1.5;
  stored.current_target_valid = true;
  stored.current_target_l_m = 0.4;
  CaptureFollowedEscapePath(injector->internal().get(), frame, stored);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "HOLD l outside lat_search should re-search");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(selected.valid, "re-search should still produce a lateral path");
  ExpectTrue(selected.sticky_target_valid, "new path should latch sticky l");
  ExpectTrue(selected.sticky_target_l_m + 1.0e-6 >= -0.4 &&
                 selected.sticky_target_l_m - 1.0e-6 <= 0.8,
             "new s_end l must land inside the current lat_search");
  ExpectTrue(std::fabs(selected.sticky_target_l_m - 1.5) > 0.2,
             "re-search must not keep the old s_end l outside lat_search");
  ExpectTrue(std::fabs(selected.sticky_target_l_m - 0.8) < 0.15,
             "out-of-space sticky should expand toward the nearest in-seam l");
  ExpectTrue(debug.selected_candidate_id.find("FOLLOWED") == std::string::npos,
             "selected debug candidate should be a searched path");
  ExpectTrue(debug.avoidance_mode == "SEARCH",
             "the frame that re-searches should stay SEARCH");
  ExpectTrue(debug.avoidance_reason.find("lat_search") != std::string::npos,
             "FSM reason should record that hold l left lat_search");
}

void TestTrajectorySearchKeepsPreviousStickyInsteadOfSeamZero() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame, /*speed_mps=*/2.0);
  auto* world_model = frame.mutable_world_model();
  world_model->has_lead_reference_line = true;
  world_model->lead_reference_line.id = "reference_line_9999";
  world_model->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  world_model->lead_reference_line.source = "pnc_ref_lines.reference_points";
  for (double x = -30.0; x <= 60.0; x += 1.0) {
    world_model->lead_reference_line.points.push_back(
        WorldModelLanePoint{x, -0.20});
  }
  auto* free_l = &frame.mutable_safety_codriver_model()
                      ->action_workspace.mutable_search_space()
                      ->lateral_free_l;
  free_l->ego_l_m = 0.20;
  free_l->lat_search_space.clear();
  free_l->lat_search_space.push_back(LateralLInterval{-0.546, 0.0});
  free_l->lat_search_space.push_back(LateralLInterval{0.0, 4.525});
  // Hits the followed polyline at y=1.5 so C7 re-searches. 0.41 is evaluated
  // first even if this box also rejects that LTCP.
  AddPlanningPathBox(&frame, 10.0, 1.5);
  frame.mutable_world_model()->processed_prediction_obstacles.back().width =
      0.8;
  frame.mutable_world_model()->processed_prediction_obstacles.back().length =
      2.0;

  SelectedTrajectory stored = MakeStoredLeftEscape();
  stored.sticky_target_valid = true;
  stored.sticky_target_l_m = 0.41;
  stored.current_target_valid = true;
  stored.current_target_l_m = 0.41;

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  CaptureFollowedEscapePath(injector->internal().get(), frame, stored);
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "re-search with a previous non-zero sticky should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  const auto& debug = frame.safety_codriver_model().lateral_escape_debug;
  ExpectTrue(selected.valid, "should still produce a lateral path");
  ExpectTrue(!debug.candidates.empty(), "should evaluate the previous sticky");
  ExpectTrue(debug.candidates.front().candidate_id.find("0.41") !=
                 std::string::npos,
             "first evaluated sample should be previous sticky 0.41");
  ExpectTrue(debug.selected_candidate_id.find("RIGHT:0.00") ==
                 std::string::npos,
             "must not adopt the lat_search seam at 0 as the first feasible");
  ExpectTrue(std::fabs(selected.sticky_target_l_m) > 0.15,
             "selected sticky should stay near the previous left target, not 0");
  ExpectTrue(debug.avoidance_mode == "SEARCH",
             "the frame that re-searches should stay SEARCH");
}

void TestTrajectorySearchCancelsWhenPlanningPathClear() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  AddPlanningPathBox(&frame, 8.0, 20.0);

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  config.lateral_escape.planning_clear_confirm_frames = 1;
  injector->internal()->set_config(config);
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  CaptureFollowedEscapePath(injector->internal().get(), frame,
                            MakeStoredLeftEscape());
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output),
             "search with a clear planning path should execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(!selected.valid,
             "clear planning path should cancel lateral search");
  ExpectTrue(selected.reason.find("planning path has no imminent collision") !=
                 std::string::npos,
             "cancel reason should mention planning-path clearance");
}

void TestTrajectorySearchWaitsConfiguredClearFramesBeforeCancel() {
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  AddLatSearchReadyFrame(&frame);
  CoverStoredLeftEscapeInLatSearch(&frame);
  AddPlanningPathBox(&frame, 8.0, 20.0);

  SafetyGuardianConfig config;
  config.lateral_escape.planning_clear_confirm_frames = 3;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  CaptureFollowedEscapePath(injector->internal().get(), frame,
                            MakeStoredLeftEscape());
  TrajectorySearchTask task(injector);
  GuardianOutput output;
  for (uint64_t seq = 1; seq <= 2; ++seq) {
    frame.set_sequence_num(seq);
    ExpectTrue(task.Execute(&frame, &output),
               "search should keep executing during confirm frames");
    const auto& selected =
        frame.safety_codriver_model().action_workspace.selected_trajectory();
    ExpectTrue(selected.valid &&
                   selected.type == ResponseTrajectoryType::LATERAL_LEFT,
               "clear frames 1-2 should still keep the followed escape");
  }
  frame.set_sequence_num(3);
  ExpectTrue(task.Execute(&frame, &output),
             "third clear frame should still execute");
  const auto& selected =
      frame.safety_codriver_model().action_workspace.selected_trajectory();
  ExpectTrue(!selected.valid,
             "third consecutive clear frame should cancel search");
  ExpectTrue(selected.reason.find("planning path has no imminent collision") !=
                 std::string::npos,
             "confirmed cancel should mention planning-path clearance");
}

void TestSideVruCurrentFrontOverlapBrakesBeforeSearchOrHold() {
  struct Sample {
    double x;
    double y;
    double heading;
    double length;
    double width;
    double threshold;
    bool brake;
  };
  const std::vector<Sample> samples = {
      {14.607442, -1.239332, 1.589956, 1.2719, 0.95157, 0.1, true},
      {14.433893, -1.325143, 0.255542, 1.802882, 0.868785, 0.1, true},
      {14.297, -1.458264, -0.102699, 1.914412, 0.847411, 0.1, true},
      {14.026275, -1.567015, 0.0, 1.903557, 0.872583, 0.1, true},
      // The rotated length creates overlap even though width alone does not.
      {14.0, -2.0, M_PI / 2.0, 4.0, 0.2, 0.1, true},
      {14.0, -1.675, 0.0, 2.0, 1.0, 0.1, true},  // Exactly 0.1 m.
      {14.0, -1.676, 0.0, 2.0, 1.0, 0.1, false},
      {0.0, 0.0, 0.0, 2.0, 1.0, 0.1, false},  // Beside the ego body.
      {14.0, 0.0, 0.0, 2.0, 1.0, -1.0, false},
  };
  for (const auto& sample : samples) {
    for (const bool following : {false, true}) {
      Frame frame;
      frame.Init(1, 1.0, InputSnapshot{});
      AddLatSearchReadyFrame(&frame, 2.5);
      frame.mutable_safety_codriver_model()->action_workspace
          .mutable_search_space()->lateral_free_l.ego_half_width_m = 1.275;
      auto obstacle = MakeMovingBox(800929, sample.x, sample.y, 0.0);
      obstacle.heading = sample.heading;
      obstacle.length = sample.length;
      obstacle.width = sample.width;
      obstacle.type = WorldModelObstacle::ObstacleType::PEDESTRIAN;
      // A shifted escape path's l must not hide current-body overlap.
      obstacle.sl_coordinate.SL_s = sample.x;
      obstacle.sl_coordinate.SL_l = -2.775;
      AddProcessedObstacle(frame.mutable_world_model(), obstacle);
      RiskEvidence evidence;
      evidence.type = RiskType::SIDE_VRU;
      evidence.severity = RiskSeverity::CRITICAL;
      ObstacleNearDetails near;
      near.obstacle_id = obstacle.id;
      near.hit_right = true;
      evidence.details = near;
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
      auto injector = std::make_shared<DependencyInjector>();
      injector->internal()->Init();
      auto config = SafetyGuardianConfig{};
      config.lateral_escape.front_critical_overlap_brake_m = sample.threshold;
      injector->internal()->set_config(config);
      if (following) {
        injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
        CaptureFollowedEscapePath(injector->internal().get(), frame,
                                  MakeStoredLeftEscape());
      }
      TrajectorySearchTask task(injector);
      GuardianOutput output;
      ExpectTrue(task.Execute(&frame, &output), "side VRU overlap gate executes");
      const auto& selected = frame.safety_codriver_model().action_workspace
                                 .selected_trajectory();
      const bool heavy = selected.reason.find("heavy-overlap") !=
                         std::string::npos;
      ExpectTrue(heavy == sample.brake,
                 "front geometry and threshold decide the overlap gate");
      if (sample.brake) {
        ExpectTrue(selected.valid &&
                       selected.type == ResponseTrajectoryType::BRAKE &&
                       selected.deceleration_mps2 > 0.0,
                   "front side-VRU risk issues longitudinal braking");
        ExpectTrue(frame.safety_codriver_model()
                       .lateral_escape_debug.candidates.empty(),
                   "heavy current overlap skips lateral search and HOLD");
        ExpectTrue(!injector->internal()->followed_escape_path().valid &&
                       injector->internal()->search_fsm_mode() ==
                           SearchFsmMode::BRAKE_ONLY,
                   "heavy overlap clears followed escape before braking");
        TrajectoryTrackingTask tracking(injector);
        ExpectTrue(tracking.Execute(&frame, &output),
                   "front body overlap brake reaches tracking");
        ExpectTrue(output.decelerate_isvalid && output.decelerate < 0.0 &&
                       !output.steering_isvalid,
                   "current heavy overlap publishes braking without steering");
      }
    }
  }
}

}  // namespace safety_guardian
}  // namespace deepway

static int RunLegacyMain(int argc, char** argv) {
  const std::string source_path = __FILE__;
  FLAGS_truck_config_file =
      source_path.substr(0, source_path.find_last_of('/')) +
      "/../../../configs/common/truck_config.pb.txt";
  deepway::safety_guardian::TestRearVehiclePreservesCurrentEgoLOnFutureEntry();
  deepway::safety_guardian::TestRearVehicleKeepsOccupancyOutsideEgoCorridor();
  deepway::safety_guardian::TestOtherOccupancyCanStillExcludeCurrentEgoL();
  deepway::safety_guardian::
      TestRearVehicleProtectionUsesCurrentBodyAndActiveRear();
  deepway::safety_guardian::TestFreeLSplitsAroundTwoObstaclesInsideBoundaries();
  deepway::safety_guardian::TestFrontWindowMinIsConfigurable();
  deepway::safety_guardian::TestLatSearchUsesConfiguredHalfWidthAndBuffer();
  deepway::safety_guardian::TestLatSearchKeepsNearestGapEachSide();
  deepway::safety_guardian::TestLatSearchPicksNearestWhenEgoInsideOccupied();
  deepway::safety_guardian::TestLatSearchDropsNarrowIntervals();
  deepway::safety_guardian::TestFreeLRespectsConfiguredLateralDomain();
  deepway::safety_guardian::TestFreeLExpandsWhenObstacleEntersLater();
  deepway::safety_guardian::TestFreeLStopsHalfSecondAfterObstacleCollision();
  deepway::safety_guardian::TestFreeLOccupiesStaticAtT0Only();
  deepway::safety_guardian::TestFreeLUsesVruObstacleBuffer();
  deepway::safety_guardian::TestFreeLUsesPerTypeDynamicHorizon();
  deepway::safety_guardian::TestFreeLLateralHorizonFreezesDriftOnly();
  deepway::safety_guardian::TestFreeLLateralHorizonKeepsLongitudinalTiming();
  deepway::safety_guardian::TestFreeLLateralHorizonSkipsCrossing();
  deepway::safety_guardian::TestFreeLLateralHorizonPerType();
  deepway::safety_guardian::TestFreeLLateralHorizonOnAngledReference();
  deepway::safety_guardian::TestLateralHorizonConfigLoads();
  deepway::safety_guardian::TestFreeLOccupiesStaticInside3sWindow();
  deepway::safety_guardian::TestBoundariesUseStatic3sWindow();
  deepway::safety_guardian::TestFreeLStaticOutsideWindowDoesNotOccupy();
  deepway::safety_guardian::TestFreeLIgnoresRawPredictionObstacles();
  deepway::safety_guardian::TestFreeLIgnoresNonPrimaryDebugObstacles();
  deepway::safety_guardian::TestFreeLOccupiesOccGuardrailLikeBoundary();
  deepway::safety_guardian::TestFreeLIgnoresNonGuardrailOcc();
  deepway::safety_guardian::TestFreeLRequiresLeadReferenceLine();
  deepway::safety_guardian::TestFreeLDoesNotLeakLWhenLeadIsAngled();
  deepway::safety_guardian::TestFreeLOccupiesApproachingObstacleInFuture();
  deepway::safety_guardian::TestOccupiedUsesObstacleBuffer();
  deepway::safety_guardian::TestSearchSpaceTaskStoresFreeL();
  deepway::safety_guardian::TestSearchSpaceUsesBoundaryBuffer();
  deepway::safety_guardian::TestExplicitBoundarySideSurvivesZeroCrossing();
  deepway::safety_guardian::TestExplicitBoundarySideControlsClosingMargin();
  deepway::safety_guardian::TestExplicitNoneBoundaryRemainsUnconstrained();
  deepway::safety_guardian::TestNoBoundarySideDomainDefaultsAndFallback();
  deepway::safety_guardian::TestNoBoundarySideDomainConfigurationReachesTask();
  deepway::safety_guardian::TestMissingBoundaryCapsEachSide();
  deepway::safety_guardian::TestUnusableBoundaryDoesNotDisableSideCap();
  deepway::safety_guardian::TestIgnoredVirtualBoundaryUsesMissingSideCap();
  deepway::safety_guardian::TestMissingBoundaryDomainNeverExpandsConfiguredDomain();
  deepway::safety_guardian::TestMissingBoundaryComplementClipsOutsideOccupancy();
  deepway::safety_guardian::TestLeaderCrossedVirtualBoundaryIsIgnoredEntirely();
  deepway::safety_guardian::TestLeaderIgnorePreservesOtherBoundariesAndObstacles();
  deepway::safety_guardian::TestVirtualBoundaryIgnoreRequiresConfirmedCrossing();
  deepway::safety_guardian::TestVirtualBoundaryLeaderPoseAlignmentAndPerFrameReset();
  deepway::safety_guardian::TestVirtualBoundaryExtension();
  deepway::safety_guardian::TestVirtualBoundaryPreservesHardEdgesAndObstacles();
  deepway::safety_guardian::TestVirtualBoundarySideAndReferenceHeading();
  deepway::safety_guardian::TestVirtualBoundaryDoesNotBridgeUntypedGaps();
  deepway::safety_guardian::TestVirtualSamplesDoNotExhaustHardBoundaryBudget();
  deepway::safety_guardian::TestBoundaryClosingSpeedMargin();
  deepway::safety_guardian::TestBoundaryClosingNormalProjection();
  deepway::safety_guardian::TestOccGuardrailClosingUsesRailAxis();
  if (argc > 1 && std::string(argv[1]) == "--free-l-only") {
    using namespace deepway::safety_guardian;
    WorldModel world;
    AddStraightLeadReferenceLine(&world);
    auto obstacle = MakeMovingBox(99, 0.0, 3.0, 100.0);
    obstacle.collision_prediction_cached = true;
    WorldModelObstacle::PredictionTrajectory selected;
    for (int i = 0; i <= 10; ++i) {
      WorldModelObstacle::TrajectoryPoint p;
      p.relative_time = i * 0.2;
      p.y = 3.0 - 1.5 * p.relative_time;
      selected.points.push_back(p);
    }
    obstacle.collision_prediction_trajectories = {selected};
    world.has_processed_prediction_obstacles = true;
    world.processed_prediction_obstacles.push_back(obstacle);
    const auto space = BuildLateralFreeLSpace(world, MakeEgo(0.0), 6.521, -1.454);
    bool contains_zero = false;
    for (const auto& interval : space.occupied) {
      contains_zero |= interval.l_min <= 0.0 && interval.l_max >= 0.0;
    }
    ExpectTrue(space.valid && contains_zero,
               "occupied uses selected inward prediction despite conflicting raw velocity");
    world.processed_prediction_obstacles.front().collision_prediction_cached = false;
    const auto missing = BuildLateralFreeLSpace(world, MakeEgo(0.0), 6.521, -1.454);
    ExpectTrue(!missing.valid,
               "missing selected prediction cannot be silently treated as free space");
    return g_failures == 0 ? 0 : 1;
  }
  deepway::safety_guardian::TestTrajectorySearchSamplesOnlyLatSearchSpace();
  deepway::safety_guardian::
      TestTrajectorySearchStopsSideAfterLateralAccelReject();
  deepway::safety_guardian::TestTrajectorySearchSkipsEmptyLatSearch();
  deepway::safety_guardian::TestTrajectorySearchBrakesFrontCriticalOnPath();
  deepway::safety_guardian::
      TestTrajectorySearchWideFrontCriticalRequiresAdmission();
  deepway::safety_guardian::TestTrajectorySearchBrakesFrontImminentOnPath();
  deepway::safety_guardian::
      TestTrajectorySearchWideFrontImminentRequiresAdmission();
  deepway::safety_guardian::TestTrajectorySearchLowSpeedFrontImminentBrakeOnly();
  deepway::safety_guardian::
      TestTrajectorySearchLeadBrakeAccelIncreasesDecel();
  deepway::safety_guardian::
      TestTrajectorySearchBrakeOnlyStaysWhenFrontDropsToWarning();
  deepway::safety_guardian::
      TestTrajectorySearchBrakeOnlySearchesOnSideSqueeze();
  deepway::safety_guardian::
      TestTrajectorySearchBrakeOnlySearchesOnSideCollision();
  deepway::safety_guardian::TestTrajectorySearchIdleWhenWarningOnPath();
  deepway::safety_guardian::TestTrajectorySearchIdleWithoutImminentRisk();
  deepway::safety_guardian::
      TestTrajectorySearchSideSqueezeWithLatSearchDoesNotBrake();
  deepway::safety_guardian::
      TestTrajectorySearchSideSqueezeWithoutLatSearchUsesFallback();
  deepway::safety_guardian::TestTrajectorySearchSideFallbackWithParallelTarget();
  deepway::safety_guardian::TestTrajectorySearchMixedRiskArbitratesBrake();
  deepway::safety_guardian::TestTrajectorySearchMixedRiskArbitratesBrake(true);
  deepway::safety_guardian::TestTrajectorySearchSmallOverlapRequiresAdmission();
  deepway::safety_guardian::TestTrajectorySearchBrakesWhenWideObstacleOverlaps();
  deepway::safety_guardian::TestSideVruCurrentFrontOverlapBrakesBeforeSearchOrHold();
  deepway::safety_guardian::
      TestTrajectorySearchKeepsFollowedEscapeWhenPlanningStillHits();
  deepway::safety_guardian::
      TestTrajectorySearchHoldLonBrakeKeepsFollowedPathGeometry();
  deepway::safety_guardian::
      TestTrajectorySearchResearchesWhenFollowedEscapeStillHits();
  deepway::safety_guardian::
      TestTrajectorySearchResearchesWhenHoldLLeavesLatSearch();
  deepway::safety_guardian::
      TestTrajectorySearchKeepsPreviousStickyInsteadOfSeamZero();
  deepway::safety_guardian::TestTrajectorySearchCancelsWhenPlanningPathClear();
  deepway::safety_guardian::
      TestTrajectorySearchWaitsConfiguredClearFramesBeforeCancel();
  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures << " failure(s)\n";
    return 1;
  }
  std::cout << "lateral_free_l_space_unit_test passed\n";
  return 0;
}

TEST(lateral_free_l_space_unit_test, Default) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char* args[] = {arg0, nullptr};
  EXPECT_EQ(RunLegacyMain(1, args), 0);
}

TEST(lateral_free_l_space_unit_test, ModeFreeLOnly) {
  deepway::safety_guardian::g_failures = 0;
  char arg0[] = "legacy_test";
  char arg1[] = "--free-l-only";
  char* args[] = {arg0, arg1, nullptr};
  EXPECT_EQ(RunLegacyMain(2, args), 0);
}

