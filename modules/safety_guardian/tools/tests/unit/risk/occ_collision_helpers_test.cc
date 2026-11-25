/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <string>
#include <vector>

#include "common/geometry/collision_query_engine.h"
#include "common/world/world_model.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace occ_collision_test_hooks {
int ContactRegionToRiskDirectionForTest(CollisionContactRegion);
int DecisionStageRankForTest(const std::string&);
void FillBodyCollisionInfoForTest(WorldModelOccPolygon::CollisionInfo*,
                                  const CollisionContactDetail&, double);
bool BetterOccAlarmHitForTest(const WorldModelOccPolygon&,
                              const WorldModelOccPolygon&);
bool IsDynamicOccPolygonForTest(const WorldModelOccPolygon&, double);
geometry::Aabb2D ToAabbForTest(bool, double, double, double, double);
void CollectOccCountsForTest(const WorldModel&, int*, int*);
geometry::Polygon2D TranslatePolygonForTest(const geometry::Polygon2D&, double, double);
}  // namespace occ_collision_test_hooks

namespace {

WorldModelOccPolygon MakePolygon(int id, bool dynamic, uint32_t type,
                                 uint32_t sub_type) {
  WorldModelOccPolygon polygon;
  polygon.id = id;
  polygon.has_id = true;
  polygon.is_static = !dynamic;
  polygon.has_velocity = dynamic;
  polygon.vx = dynamic ? 5.0 : 0.0;
  polygon.vy = 0.0;
  polygon.type = type;
  polygon.sub_type = sub_type;
  WorldModelOccPoint point;
  point.x = 10.0;
  point.y = 0.0;
  polygon.points.push_back(point);
  WorldModelOccPoint point2;
  point2.x = 12.0;
  point2.y = 1.0;
  polygon.points.push_back(point2);
  return polygon;
}

TEST(OccCollisionHelpersTest, RegionAndStageMapping) {
  using namespace occ_collision_test_hooks;
  for (int i = 0; i <= 8; ++i) {
    (void)ContactRegionToRiskDirectionForTest(
        static_cast<CollisionContactRegion>(i));
  }
  EXPECT_GT(DecisionStageRankForTest("precise"), 0);
  EXPECT_GT(DecisionStageRankForTest("coarse_window"), 0);
  EXPECT_GT(DecisionStageRankForTest("coarse_aabb"), 0);
  EXPECT_EQ(DecisionStageRankForTest("unknown"), 0);
}

TEST(OccCollisionHelpersTest, CollisionInfoAndCandidateComparison) {
  using namespace occ_collision_test_hooks;
  WorldModelOccPolygon::CollisionInfo info;
  CollisionContactDetail contact;
  FillBodyCollisionInfoForTest(&info, contact, 1.0);
  EXPECT_FALSE(info.has_collision);
  FillBodyCollisionInfoForTest(nullptr, contact, 1.0);

  contact.valid = true;
  contact.region = CollisionContactRegion::FRONT_LEFT;
  contact.body = "TRAILER";
  FillBodyCollisionInfoForTest(&info, contact, 1.0);
  EXPECT_TRUE(info.has_collision);
  EXPECT_EQ(info.contact_body, "TRAILER");

  WorldModelOccPolygon candidate;
  WorldModelOccPolygon selected;
  candidate.collision_info.ttc_sec = 1.0;
  selected.collision_info.ttc_sec = 2.0;
  EXPECT_TRUE(BetterOccAlarmHitForTest(candidate, selected));
  candidate.collision_info.ttc_sec = 2.0;
  candidate.collision_info.path_s = 5.0;
  selected.collision_info.path_s = 10.0;
  EXPECT_TRUE(BetterOccAlarmHitForTest(candidate, selected));
  candidate.collision_info.path_s = 20.0;
  EXPECT_FALSE(BetterOccAlarmHitForTest(candidate, selected));
}

TEST(OccCollisionHelpersTest, DynamicAndAabb) {
  using namespace occ_collision_test_hooks;
  auto dynamic = MakePolygon(1, true, 1, 1);
  auto static_polygon = MakePolygon(2, false, 1, 1);
  EXPECT_TRUE(IsDynamicOccPolygonForTest(dynamic, 1.0));
  EXPECT_FALSE(IsDynamicOccPolygonForTest(static_polygon, 1.0));
  EXPECT_FALSE(IsDynamicOccPolygonForTest(dynamic, 100.0));
  dynamic.has_velocity = false;
  EXPECT_FALSE(IsDynamicOccPolygonForTest(dynamic, 1.0));

  const auto valid = ToAabbForTest(true, -1.0, 2.0, -3.0, 4.0);
  EXPECT_TRUE(valid.valid);
  const auto invalid = ToAabbForTest(false, 0.0, 1.0, 0.0, 1.0);
  EXPECT_FALSE(invalid.valid);

  const auto translated = TranslatePolygonForTest(
      geometry::Polygon2D{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}}, 2.0,
      3.0);
  ASSERT_EQ(translated.size(), 3U);
  EXPECT_DOUBLE_EQ(translated.front().x, 2.0);
  EXPECT_DOUBLE_EQ(translated.front().y, 3.0);
}

TEST(OccCollisionHelpersTest, CollectOccPolygons) {
  using namespace occ_collision_test_hooks;
  WorldModel world;
  int static_count = 0;
  int dynamic_count = 0;
  CollectOccCountsForTest(world, &static_count, &dynamic_count);
  EXPECT_EQ(static_count + dynamic_count, 0);

  world.processed_occ_polygons.push_back(MakePolygon(1, false, 1, 1));
  world.processed_occ_polygons.push_back(MakePolygon(2, true, 1, 1));
  world.processed_occ_polygons.push_back(MakePolygon(3, false, 3, 28));
  CollectOccCountsForTest(world, &static_count, &dynamic_count);
  EXPECT_GE(static_count + dynamic_count, 1);
  CollectOccCountsForTest(world, nullptr, nullptr);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway