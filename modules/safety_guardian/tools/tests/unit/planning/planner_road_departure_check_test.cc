/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/risk/planning/planner_road_departure_check.h"

#include "common/frame/frame.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

geometry::Polygon2D Box(double x, double y) {
  return {{x - 2.0, y - 1.0}, {x + 2.0, y - 1.0},
          {x + 2.0, y + 1.0}, {x - 2.0, y + 1.0}};
}

void FillFrame(Frame* frame, double lateral_offset) {
  auto* ego = frame->mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_heading = 0.0;
  ego->state.speed_mps = 10.0;
  auto* trajectory = &ego->ego_predicted_trajectory;
  trajectory->trajectory_valid = true;
  for (int i = 0; i <= 10; ++i) {
    EgoPredictedTrajectorySample sample;
    sample.relative_time = 0.2 * i;
    sample.x = 2.0 * i;
    sample.y = lateral_offset;
    sample.theta = 0.0;
    sample.path_s = sample.x;
    sample.tractor_polygon = Box(sample.x, lateral_offset);
    trajectory->trajectory_samples.push_back(sample);
  }

  auto* world = frame->mutable_world_model();
  world->valid = true;
  for (double side : {-2.0, 2.0}) {
    WorldModelLaneLine line;
    line.id = side > 0 ? "left" : "right";
    line.type = "ROAD_BOUNDARY";
    line.source = "unit_test";
    for (int i = -5; i <= 25; ++i) {
      WorldModelLanePoint point;
      point.x = 2.0 * i;
      point.y = side;
      point.has_boundary_type = true;
      point.boundary_type = 1;
      line.points.push_back(point);
    }
    world->lane_lines.push_back(line);
  }
}

TEST(PlannerRoadDepartureCheckTest, StraightAndDepartingPaths) {
  PlanningMonitorConfig config;
  config.road_departure_enabled = true;
  config.road_departure_upgrade_enabled = true;
  config.road_departure_margin_m = 0.15;
  config.road_departure_upgrade_margin_m = 0.15;
  config.road_departure_consecutive_frames = 1;
  config.road_departure_plan_cross_check_enabled = true;

  for (double offset : {0.0, 1.5, 2.5}) {
    Frame frame;
    FillFrame(&frame, offset);
    PlannerRoadDepartureCheck check;
    const auto result = check.Check(frame, config, 1.0, 0.0, 0.0);
    if (offset < 1.0) {
      EXPECT_FALSE(result.triggered);
    }
    EXPECT_FALSE(result.reason.empty() && result.triggered);
  }
}

TEST(PlannerRoadDepartureCheckTest, DisabledConfigAndEmptyFrame) {
  PlanningMonitorConfig config;
  config.road_departure_enabled = false;
  Frame frame;
  PlannerRoadDepartureCheck check;
  EXPECT_FALSE(check.Check(frame, config, 1.0, 0.0, 0.0).triggered);
  EXPECT_FALSE(check.Check(Frame{}, PlanningMonitorConfig{}, 1.0, 0.0, 0.0)
                   .triggered);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway