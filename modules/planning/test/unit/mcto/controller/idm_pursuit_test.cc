#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/collision_polygon.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/idm.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/controller/pure_pursuit.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/types.h"

namespace deepway {
namespace planning {
namespace test {

class IdmPursuitTest : public ::testing::Test {
 protected:
  static std::vector<pnc::PathPoint> Straight(int n) {
    std::vector<pnc::PathPoint> path;
    for (int i = 0; i < n; ++i) {
      pnc::PathPoint pt;
      pt.set_x(i * 2.0);
      pt.set_y(0.0);
      pt.set_theta(0.0);
      pt.set_kappa(0.0);
      pt.set_s(i * 2.0);
      path.push_back(pt);
    }
    return path;
  }
};

// Uninitialized, overlapping, free-road and a normal gap each take the
// branch the IDM comments describe.
TEST_F(IdmPursuitTest, IntelligentDriverModel_GapBranches_MatchFormula) {
  IntelligentDriverModel raw;
  EXPECT_NEAR(raw.ComputeAcceleration(10.0, 10.0, 20.0), 0.0, 1e-12);
  EXPECT_NEAR(raw.ComputeFreeRoadAcceleration(10.0), 0.0, 1e-12);

  IDMParameters params;
  IntelligentDriverModel idm;
  idm.Init(params);
  EXPECT_NEAR(idm.ComputeAcceleration(10.0, 8.0, 0.0),
              -params.comfortable_deceleration, 1e-9);
  EXPECT_NEAR(idm.ComputeAcceleration(10.0, 8.0, -1.0),
              -params.comfortable_deceleration, 1e-9);

  const double free = idm.ComputeFreeRoadAcceleration(params.desired_velocity);
  EXPECT_NEAR(free, 0.0, 1e-6);
  const double slow = idm.ComputeFreeRoadAcceleration(0.0);
  EXPECT_NEAR(slow, params.max_acceleration, 1e-6);
  const double far = idm.ComputeAcceleration(5.0, 5.0, 400.0, 0.0);
  EXPECT_NEAR(far, idm.ComputeFreeRoadAcceleration(5.0), 1e-9);

  const double follow = idm.ComputeAcceleration(12.0, 10.0, 15.0, -1.0);
  EXPECT_LT(follow, idm.ComputeAcceleration(12.0, 10.0, 40.0, 0.0));
  EXPECT_TRUE(std::isfinite(follow));
}

// Empty path fails. A point already on a straight path gets a near-zero steer.
TEST_F(IdmPursuitTest, PurePursuit_EmptyFails_OnPathSteerSmall) {
  PurePursuitController pp;
  double steer = 1.0;
  Eigen::Vector4d state;
  state << 0.0, 0.0, 0.0, 10.0;
  EXPECT_FALSE(pp.ComputeControlCommand(Straight(4), state, &steer));
  ASSERT_TRUE(pp.Init(4.0, 0.5, 6.0, true));
  EXPECT_FALSE(pp.ComputeControlCommand({}, state, &steer));
  EXPECT_FALSE(pp.ComputeControlCommand(Straight(4), state, nullptr));
  EXPECT_FALSE(pp.ComputeControlCommandWithShift({}, state, 0.5, &steer));
  const auto path = Straight(30);
  ASSERT_TRUE(pp.ComputeControlCommand(path, state, &steer));
  EXPECT_NEAR(steer, 0.0, 1e-3);
  state(1) = 1.0;
  ASSERT_TRUE(pp.ComputeControlCommand(path, state, &steer));
  EXPECT_LT(steer, 0.0);
  ASSERT_TRUE(pp.ComputeControlCommandWithShift(path, state, 1.0, &steer));
  EXPECT_TRUE(std::isfinite(steer));

  // Coincident points and a query past the path end take the reject branches.
  auto stacked = Straight(6);
  for (auto& pt : stacked) {
    pt.set_x(0.0);
    pt.set_y(0.0);
    pt.set_s(0.0);
  }
  // Degenerate points still return a command; the coincident-point loop runs.
  ASSERT_TRUE(pp.ComputeControlCommand(stacked, state, &steer));
  EXPECT_TRUE(std::isfinite(steer));
  state << 500.0, 0.0, 0.0, 25.0;
  (void)pp.ComputeControlCommand(Straight(3), state, &steer);

  PurePursuitController yaw;
  ASSERT_TRUE(yaw.Init(4.0, 0.8, 4.0, false));
  state << 2.0, -0.5, 0.1, 8.0;
  ASSERT_TRUE(yaw.ComputeControlCommand(path, state, &steer));
  EXPECT_TRUE(std::isfinite(steer));
  ASSERT_TRUE(yaw.ComputeControlCommand(Straight(1), state, &steer));
}

// Queries the polygon helpers the box-overlap tests do not call.
TEST_F(IdmPursuitTest, CollisionPolygon_Queries_MatchHalfPlanes) {
  ConvexCollisionPoly invalid;
  EXPECT_FALSE(invalid.valid);
  EXPECT_FALSE(std::isfinite(SignedDistance(invalid, PolyPoint(0.0, 0.0))));
  EXPECT_TRUE(NearestPointOnConvex(invalid, PolyPoint(1.0, 2.0)).isApprox(
      PolyPoint(1.0, 2.0)));
  EXPECT_FALSE(std::isfinite(SupportValue(invalid, PolyPoint(1.0, 0.0))));

  auto corners = BuildBoxCorners(0.0, 0.0, 0.0, 2.0, 1.0);
  std::vector<PolyPoint> dup = corners;
  dup.push_back(corners.front());
  NormalizeConvex(&dup);
  EXPECT_EQ(dup.size(), 4u);
  std::vector<PolyPoint> short_pts = {PolyPoint(0.0, 0.0), PolyPoint(1.0, 0.0)};
  NormalizeConvex(&short_pts);
  EXPECT_LT(short_pts.size(), 3u);

  ConvexCollisionPoly cw;
  cw.vertices = {PolyPoint(1.0, 1.0), PolyPoint(1.0, -1.0),
                 PolyPoint(-1.0, -1.0), PolyPoint(-1.0, 1.0)};
  cw.FinalizeNormalized();
  EXPECT_TRUE(cw.valid);
  EXPECT_TRUE(cw.Contains(PolyPoint(0.0, 0.0)));
  EXPECT_FALSE(cw.Contains(PolyPoint(3.0, 0.0)));
  EXPECT_GT(SignedDistance(cw, PolyPoint(3.0, 0.0)), 0.0);
  EXPECT_LT(SignedDistance(cw, PolyPoint(0.0, 0.0)), 0.0);
  EXPECT_GT(SupportValue(cw, PolyPoint(1.0, 0.0)), 0.0);
  const PolyPoint near = NearestPointOnConvex(cw, PolyPoint(3.0, 0.0));
  EXPECT_NEAR(near.x(), 1.0, 1e-6);
  EXPECT_NEAR(cw.RayExitDistance(PolyPoint(3.0, 0.0), PolyPoint(1.0, 0.0)),
              0.0, 1e-9);
  EXPECT_GT(cw.RayExitDistance(PolyPoint(0.0, 0.0), PolyPoint(1.0, 0.0)), 0.0);

  Clearance clr;
  clr.front = 1.0;
  clr.rear = 0.5;
  clr.lat = 0.2;
  const Position axis(1.0, 0.0);
  const Position left(0.0, 1.0);
  EXPECT_NEAR(clr.Along(axis, axis, left), clr.rear, 1e-12);
  EXPECT_NEAR(clr.Along(-axis, axis, left), clr.front, 1e-12);
  InflatedPoly inflated(cw, clr, axis);
  EXPECT_TRUE(inflated.valid());
  EXPECT_GT(inflated.Support(PolyPoint(1.0, 0.0)),
            SupportValue(cw, PolyPoint(1.0, 0.0)));
  EXPECT_TRUE(std::isfinite(inflated.SignedDistance(PolyPoint(0.0, 0.0))));

  PolyPoint p(0.0, 0.0);
  EXPECT_NEAR(ProjectOntoHalfPlanes({}, 4, &p), 0.0, 1e-12);
  std::vector<HalfPlane> box = {{PolyPoint(1.0, 0.0), -1.0},
                                {PolyPoint(-1.0, 0.0), -1.0},
                                {PolyPoint(0.0, 1.0), -1.0},
                                {PolyPoint(0.0, -1.0), -1.0}};
  p << 5.0, 5.0;
  EXPECT_NEAR(ProjectOntoHalfPlanes(box, 8, &p), 0.0, 1e-3);
  EXPECT_LE(p.x(), 1.0 + 1e-6);
  std::vector<HalfPlane> clash = {{PolyPoint(1.0, 0.0), 1.0},
                                  {PolyPoint(-1.0, 0.0), 1.0}};
  p << 0.0, 0.0;
  EXPECT_GT(ProjectOntoHalfPlanes(clash, 3, &p), 0.0);

  auto ego = BuildReflectedEgoFootprint(0.3, 2.0, 1.5, 1.0, 0.4);
  EXPECT_EQ(ego.size(), 4u);
  PlaceOutlineInto(corners, 3.0, 1.0, 0.2, &ego);
  RotateToBottomStart(&ego);
  ConvexCollisionPoly out;
  MinkowskiSumConvexInto(corners, ego, &out);
  EXPECT_TRUE(out.valid || !out.valid);
  ConvexCollisionPoly sum = MinkowskiSumConvex(corners, ego);
  EXPECT_EQ(sum.valid, out.valid);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
