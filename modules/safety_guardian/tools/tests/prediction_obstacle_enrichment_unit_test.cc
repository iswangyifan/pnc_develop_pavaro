/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <string>
#include <vector>

#include "common/types/ego_state.h"
#include "common/types/trajectory_point.h"
#include "common/world/ego_region_map.h"
#include "common/world/world_model.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"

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

geometry::Polygon2D MakeBox(double x_min, double x_max, double y_min,
                            double y_max) {
  return {{x_max, y_max}, {x_max, y_min}, {x_min, y_min}, {x_min, y_max}};
}

EgoState MakeEgo() {
  EgoState ego;
  ego.valid = true;
  ego.loc_x = 0.0;
  ego.loc_y = 0.0;
  ego.loc_heading = 0.0;
  ego.speed_mps = 4.0;
  return ego;
}

EgoRegionMap MakeRegionMap() {
  EgoRegionMap region_map;
  region_map.valid = true;
  region_map.has_trailer = true;
  region_map.tractor_polygon = MakeBox(-1.454, 6.521, -1.3, 1.3);
  region_map.trailer_polygon = MakeBox(-12.37, 0.55, -1.275, 1.275);
  region_map.front_blind_area = MakeBox(6.521, 13.521, -1.3, 1.3);
  region_map.front_driving_area = MakeBox(0.0, 14.0, -1.8, 1.8);
  region_map.ego_rear_area = MakeBox(-20.0, 0.0, -5.0, 5.0);
  region_map.ego_right_area = MakeBox(-1.454, 9.521, -8.8, -1.3);
  region_map.ego_right_high_risk_area = MakeBox(-1.454, 6.521, -3.3, -1.3);
  region_map.right_crossing_area = MakeBox(6.521, 16.2, -19.0, 0.0);
  region_map.right_front_cut_in_area = MakeBox(6.521, 26.521, -5.05, -1.3);
  return region_map;
}

WorldModelObstacle MakeBoxObstacle(uint32_t id, double x, double y,
                                   double length, double width) {
  WorldModelObstacle obstacle;
  obstacle.id = id;
  obstacle.x = x;
  obstacle.y = y;
  obstacle.heading = 0.0;
  obstacle.length = length;
  obstacle.width = width;
  obstacle.vx = 0.0;
  obstacle.vy = 0.0;
  return obstacle;
}

WorldModelObstacle Enrich(WorldModelObstacle obstacle,
                          const EgoRegionMap& region_map) {
  PredictionObstacleEnrichmentOptions options;
  EnrichPredictionObstacle(MakeEgo(), 4.0, 1.0,
                           std::vector<WorldModelTrajectoryPoint>{},
                           &region_map, options, nullptr, nullptr, &obstacle);
  return obstacle;
}

bool OnlyEgoBody(const WorldModelObstacle::Region& region) {
  return region.ego_body_area && !region.front_blind_area &&
         !region.front_driving_area && !region.ego_rear_area &&
         !region.ego_left_area && !region.ego_right_area &&
         !region.ego_left_high_risk_area && !region.ego_right_high_risk_area &&
         !region.left_crossing_area && !region.right_crossing_area &&
         !region.left_front_cut_in_area && !region.right_front_cut_in_area;
}

void TestTractorOverlapIsExclusiveEgoBody() {
  // Same geometry as debug 4091: rear-left of the box clips the tractor
  // front-right corner, and also sits in blind / high-risk / right / driving.
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(4091, 7.66, -1.83, 4.0, 1.6), MakeRegionMap());
  ExpectTrue(OnlyEgoBody(obstacle.region),
             "tractor overlap must keep only ego_body_area");
}

void TestTrailerOverlapIsExclusiveEgoBody() {
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(10, -6.0, 0.0, 2.0, 1.0), MakeRegionMap());
  ExpectTrue(OnlyEgoBody(obstacle.region),
             "trailer overlap must keep only ego_body_area");
}

void TestSideHighRiskWithoutBodyStillClassifies() {
  // Right of the tractor, outside the body, inside the high-risk strip.
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(11, 3.0, -2.3, 2.0, 1.0), MakeRegionMap());
  ExpectTrue(!obstacle.region.ego_body_area,
             "right-side obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.ego_right_high_risk_area,
             "right-side obstacle should keep high-risk");
  ExpectTrue(obstacle.region.ego_right_area,
             "right-side obstacle should keep right area");
}

void TestFrontBlindWithoutBodyStillClassifies() {
  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(12, 8.0, 0.0, 1.0, 1.0), MakeRegionMap());
  ExpectTrue(!obstacle.region.ego_body_area,
             "ahead-of-bumper obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.front_blind_area,
             "ahead-of-bumper obstacle should keep front blind");
}

void TestHitchGapIsNotEgoBody() {
  // Artificial split so a gap exists. Production tractor/trailer boxes overlap
  // at the fifth wheel; this only checks the "gap is not body" rule.
  EgoRegionMap region_map;
  region_map.valid = true;
  region_map.has_trailer = true;
  region_map.tractor_polygon = MakeBox(0.0, 6.521, -1.3, 1.3);
  region_map.trailer_polygon = MakeBox(-12.37, -2.0, -1.275, 1.275);
  region_map.ego_rear_area = MakeBox(-20.0, 1.0, -5.0, 5.0);

  const WorldModelObstacle obstacle =
      Enrich(MakeBoxObstacle(13, -1.0, 0.0, 0.4, 0.4), region_map);
  ExpectTrue(!obstacle.region.ego_body_area,
             "hitch-gap obstacle must not be tagged as ego body");
  ExpectTrue(obstacle.region.ego_rear_area,
             "hitch-gap obstacle may still sit in rear corridor");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestTractorOverlapIsExclusiveEgoBody();
  deepway::safety_guardian::TestTrailerOverlapIsExclusiveEgoBody();
  deepway::safety_guardian::TestHitchGapIsNotEgoBody();
  deepway::safety_guardian::TestSideHighRiskWithoutBodyStillClassifies();
  deepway::safety_guardian::TestFrontBlindWithoutBodyStillClassifies();
  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures << " test(s) failed"
              << std::endl;
    return 1;
  }
  std::cout << "prediction obstacle enrichment tests passed." << std::endl;
  return 0;
}
