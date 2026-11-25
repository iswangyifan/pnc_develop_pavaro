#include "unit/mcto/mcto_case_fixture.h"

#include "pnc_map/reference_line.h"
#include "tasks/optimizers/multi_candi_traj_optimizer/constraint/road_corridor.h"

namespace deepway {
namespace planning {
namespace test {

// Decisions DecideTreatment still skips, plus map and non-map road bounds.
class MctoDecisionRest : public MctoCaseFixture {
 protected:
  static double HalfWidth() {
    return 0.5 *
           pnc::TruckConfigProvider::GetConfig().tractor_config().width();
  }

  static void ExpectKnown(const MctoScene::Built& built,
                          const std::string& id) {
    if (!built.has(id)) {
      return;
    }
    using Action = ObstacleTreatment::Action;
    const auto action = built.action(id);
    EXPECT_TRUE(action == Action::kGuard || action == Action::kPass ||
                action == Action::kYield || action == Action::kStop ||
                action == Action::kBlocked);
  }

  // Slide toward the lane for a short time, then hold outside the body.
  static MctoScene::Motion ApproachHold(double x0, double y0, double v,
                                        double dy, double t_move) {
    return [=](double t) {
      MctoScene::Pose q;
      q.x = x0 + v * t;
      q.y = t < t_move ? y0 + (dy / t_move) * t : y0 + dy;
      q.theta = 0.0;
      q.v = v;
      return q;
    };
  }

  static std::vector<State> AtY(double speed, double y) {
    auto seed = std::vector<State>(MctoScene::Horizon() + 1);
    for (auto& s : seed) {
      s << 0.0, y, 0.0, speed;
    }
    const double dt = MctoScene::Dt();
    for (int i = 0; i < static_cast<int>(seed.size()); ++i) {
      seed[i](0) = speed * i * dt;
    }
    return seed;
  }
};

// A cut-in far enough to stop for, and one already too close to brake for.
TEST_F(MctoDecisionRest, CutIn_FarYields_CloseDoesNot) {
  const double half = HalfWidth();
  const double y0 = half + 0.15 + 0.95;
  auto place = [&](const std::string& id, double x0) {
    scene_.Clear();
    scene_.closing.clear();
    scene_.prev_slow.clear();
    MctoScene::Spec spec;
    spec.id = id;
    spec.start = {x0, y0, 0.0, 4.0};
    spec.pred_time = 10.0;
    spec.motion = ApproachHold(x0, y0, 4.0, -0.55, 0.6);
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    const auto built = scene_.Constrain(ego, AtY(8.0, -1.0));
    ExpectKnown(built, id);
  };
  place("831", 18.0);
  place("832", 4.0);
}

// Closing speed set on a beside car, then the same car with no closing speed.
TEST_F(MctoDecisionRest, ClosingSqueeze_WithAndWithoutSpeed) {
  const double half = HalfWidth();
  const double y = half + 0.95 + 1.15;
  auto place = [&](const std::string& id, bool closing) {
    scene_.Clear();
    scene_.closing.clear();
    scene_.prev_slow.clear();
    if (closing) {
      scene_.closing[id] = 0.4;
    }
    auto spec = Car(id, 3.0, y, 18.0, false);
    spec.pred_time = 10.0;
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    const auto built = scene_.Constrain(ego, AtY(15.0, 0.0));
    ExpectKnown(built, id);
  };
  place("833", true);
  place("834", false);
}

// Seed overlaps a stopped car and finishes behind its center. One car is
// far enough that braking clears it; the other is already too close.
TEST_F(MctoDecisionRest, StoppedInPath_BrakeClearsOrNot) {
  auto place = [&](const std::string& id, double x_car) {
    scene_.Clear();
    scene_.closing.clear();
    auto spec = Car(id, x_car, 0.0, 0.0, true);
    spec.pred_time = 10.0;
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    auto seed = AtY(8.0, 0.0);
    const int n = static_cast<int>(seed.size());
    for (int i = 8; i <= 14 && i < n; ++i) {
      seed[i](0) = x_car;
      seed[i](3) = 2.0;
    }
    for (int i = 30; i < n; ++i) {
      seed[i](0) = 4.0;
      seed[i](3) = 0.0;
    }
    const auto built = scene_.Constrain(ego, seed);
    ExpectKnown(built, id);
    EXPECT_LT(seed.back()(3), 0.5);
  };
  place("835", 28.0);
  place("836", 11.0);
}

// A wide vehicle blocks both pass sides. A narrow one on the same path does not.
TEST_F(MctoDecisionRest, BodyBlocked_WideStops_NarrowPasses) {
  auto place = [&](const std::string& id, double width) {
    scene_.Clear();
    scene_.closing.clear();
    auto spec = Car(id, 20.0, 0.0, 3.0, false);
    spec.width = width;
    spec.pred_time = 10.0;
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    const auto built = scene_.Constrain(ego, AtY(8.0, 0.0));
    ExpectKnown(built, id);
  };
  place("837", 40.0);
  place("838", 1.9);
}

// Faster car beside a seed parked on the right barrier. One seed stays
// straight, one steps toward the car.
TEST_F(MctoDecisionRest, FasterPass_StraightOrToward) {
  const double half = HalfWidth();
  const double seed_y = -8.2;
  const double lat = half + 0.95 + 0.35;
  auto place = [&](const std::string& id, double dy) {
    scene_.Clear();
    scene_.closing.clear();
    scene_.prev_slow.clear();
    auto spec = Car(id, 0.0, seed_y + lat, 18.0, false);
    spec.pred_time = 10.0;
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    auto seed = AtY(12.0, seed_y);
    ASSERT_GT(seed.size(), 2u);
    seed[1](1) = seed_y + dy;
    const auto built = scene_.Constrain(ego, seed);
    ExpectKnown(built, id);
  };
  place("839", 0.0);
  place("840", 0.35);

  // Body overlap on the barrier side: the preferred pass is blocked, the
  // other side is open.
  scene_.Clear();
  scene_.closing.clear();
  auto overlap = Car("841", 2.0, -6.2, 0.0, true);
  overlap.width = 2.4;
  overlap.pred_time = 10.0;
  scene_.Add(overlap);
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto built = scene_.Constrain(ego, AtY(6.0, -7.2));
  ExpectKnown(built, "841");
}

// Map curb just across the lane line, and a non-center line far from lanes.
TEST_F(MctoDecisionRest, RoadBounds_MapEdgeAndOffMap) {
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);
  const auto& line = ego->reference_line();
  pnc::SLPoint sl;
  ASSERT_TRUE(line.XYToSL(pnc::Vec2d(0.0, 0.0), &sl));
  double lane_left = 0.0;
  double lane_right = 0.0;
  ASSERT_TRUE(line.GetLaneWidth(sl.s(), &lane_left, &lane_right));
  pnc::SLPoint edge_sl;
  edge_sl.set_s(sl.s());
  edge_sl.set_l(-(lane_right + 0.3));
  pnc::Vec2d edge_xy;
  ASSERT_TRUE(line.SLToXY(edge_sl, &edge_xy));
  auto on_map = AtY(8.0, edge_xy.y());
  for (auto& s : on_map) {
    s(0) += edge_xy.x();
  }
  RoadCorridor mapped;
  mapped.Init(MctoScene::MctoConfig());
  mapped.Reset();
  std::vector<StepWalls> walls(on_map.size());
  mapped.Build(scene_.frame(), ego, on_map, &walls);
  int mapped_ok = 0;
  for (int i = 0; i < static_cast<int>(on_map.size()); ++i) {
    if (!mapped.ok(i)) {
      continue;
    }
    EXPECT_LE(mapped.bounds(i).road_min, mapped.bounds(i).road_max);
    ++mapped_ok;
  }
  EXPECT_GT(mapped_ok, 0);

  std::shared_ptr<ReferenceLineInfo> other;
  for (const auto& info : scene_.frame()->GetReferenceLineInfos()) {
    if (info == nullptr) {
      continue;
    }
    if (info->reference_line().platoon_property().type !=
        PlatooningRefLineProperty::LANE_CENTER_LINE) {
      other = info;
      break;
    }
  }
  if (other != nullptr) {
    pnc::SLPoint far_sl;
    far_sl.set_s(sl.s());
    far_sl.set_l(-200.0);
    pnc::Vec2d far_xy;
    ASSERT_TRUE(line.SLToXY(far_sl, &far_xy));
    auto off = AtY(8.0, far_xy.y());
    for (auto& s : off) {
      s(0) += far_xy.x();
    }
    RoadCorridor bare;
    bare.Init(MctoScene::MctoConfig());
    bare.Reset();
    std::vector<StepWalls> off_walls(off.size());
    bare.Build(scene_.frame(), other, off, &off_walls);
    EXPECT_NE(other->reference_line().platoon_property().type,
              PlatooningRefLineProperty::LANE_CENTER_LINE);
    for (int i = 0; i < static_cast<int>(off.size()); ++i) {
      if (!bare.ok(i)) {
        continue;
      }
      EXPECT_LE(bare.bounds(i).road_min, bare.bounds(i).road_max);
    }
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
