#include "unit/mcto/mcto_case_fixture.h"

#include <chrono>
#include <thread>

#include "common/obstacle/obstacle.h"
#include "common/time/time.h"
#include "platoon/lead_vehicle.h"

namespace deepway {
namespace planning {
namespace test {

// Hand-built seeds for obstacle decisions the coast rollout never combines.
class MctoDecisionGaps : public MctoCaseFixture {
 protected:
  static double HalfWidth() {
    return 0.5 *
           pnc::TruckConfigProvider::GetConfig().tractor_config().width();
  }

  static double PredT0(const Frame* frame) {
    if (!FLAGS_enable_obstacle_time_alignment || frame == nullptr) {
      return 0.0;
    }
    return frame->planning_start_point().relative_time();
  }

  // Parked at the origin, then optionally overwritten per step.
  static std::vector<State> Parked(double speed) {
    const int n = MctoScene::Horizon();
    std::vector<State> seed(n + 1);
    for (auto& s : seed) {
      s << 0.0, 0.0, 0.0, speed;
    }
    return seed;
  }

  // Axle x matches a car whose step-0 pose is x_at_0. The spec start absorbs t0.
  static void TrackCar(std::vector<State>* seed, double x_at_0, double speed) {
    const double dt = MctoScene::Dt();
    for (int i = 0; i < static_cast<int>(seed->size()); ++i) {
      (*seed)[i](0) = x_at_0 + speed * i * dt;
    }
  }

  static MctoScene::Spec CarAt(const std::string& id, double x, double y,
                               double v) {
    auto spec = Car(id, x, y, v, v < 0.5);
    spec.pred_time = 10.0;
    return spec;
  }

  static pnc::TaskConfig CheapTask(int horizon, int admm, int ilqr) {
    pnc::TaskConfig cfg = MctoScene::MctoTaskConfig();
    auto* m = cfg.mutable_multi_candi_traj_optimizer_config();
    m->set_horizon(horizon);
    m->mutable_admm_ilqr_solver_config()->set_max_admm_iter(admm);
    m->mutable_admm_ilqr_solver_config()->set_max_ilqr_iter(ilqr);
    return cfg;
  }

  // Constant controls. The checked rollout then has equal segment lengths,
  // which is the last-segment case HoldLowestSpeed almost never sees.
  static void Flatten(EudmData* eudm, double x0, double y0, double theta,
                      double speed) {
    if (eudm == nullptr) {
      return;
    }
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    auto rewrite = [&](auto* traj) {
      if (traj == nullptr || traj->size() < 2) {
        return;
      }
      const double t0 = traj->Get(0).relative_time();
      for (int i = 0; i < traj->size(); ++i) {
        const double t = std::max(0.0, traj->Get(i).relative_time() - t0);
        auto* pt = traj->Mutable(i);
        pt->mutable_path_point()->set_x(x0 + speed * t * c);
        pt->mutable_path_point()->set_y(y0 + speed * t * s);
        pt->mutable_path_point()->set_theta(theta);
        pt->set_v(std::max(1.0, speed));
        pt->set_a(0.0);
        pt->set_delta(0.0);
      }
    };
    for (int i = 0; i < eudm->opt_future_size(); ++i) {
      auto* future = eudm->mutable_opt_future(i);
      if (future->realized_scenarios_size() == 0) {
        continue;
      }
      rewrite(future->mutable_realized_scenarios(0)->mutable_ego_trajectory());
    }
    if (eudm->has_backup_future() &&
        eudm->backup_future().realized_scenarios_size() > 0) {
      rewrite(eudm->mutable_backup_future()
                  ->mutable_realized_scenarios(0)
                  ->mutable_ego_trajectory());
    }
  }
};

// Faster car stays beyond lon_margin for 3 s, then the axle only clips the
// lateral margin. The paired seed clips that margin inside the 3 s window.
TEST_F(MctoDecisionGaps, StaysAhead_LoopRunsWhenGapHolds) {
  const double half = HalfWidth();
  const double lat = half + 0.95 + 0.35;
  const double t0 = PredT0(scene_.frame());
  const double dt = MctoScene::Dt();
  const double car_v = 14.0;
  auto spec = CarAt("931", 40.0 - car_v * t0, lat, car_v);
  scene_.Clear();
  scene_.Add(spec);
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  auto ahead = Parked(10.0);
  for (int i = 40; i <= 50 && i < static_cast<int>(ahead.size()); ++i) {
    ahead[i](0) = 40.0 + car_v * i * dt;
    ahead[i](1) = 0.0;
  }
  scene_.Constrain(ego, ahead);
  EXPECT_GT(ahead.size(), 30u);

  auto early = Parked(10.0);
  early[15](0) = 40.0 + car_v * 15.0 * dt;
  early[15](1) = 0.0;
  scene_.Constrain(ego, early);
  EXPECT_GT(early.size(), 30u);
}

// Slow car beside a seed already against the right barrier. One id was
// held last frame, so the two calls take opposite sides of the lat gap.
TEST_F(MctoDecisionGaps, SlowOvertake_ReachesLatGap) {
  const double half = HalfWidth();
  const double gap = 0.95;
  const double lat = half + 0.95 + gap;
  const double t0 = PredT0(scene_.frame());
  const double car_v = 16.0;
  const double seed_y = -8.15;
  const char* ids[] = {"921", "922"};
  for (int held = 0; held < 2; ++held) {
    scene_.Clear();
    scene_.prev_slow.clear();
    if (held == 1) {
      scene_.prev_slow.insert(ids[held]);
    }
    scene_.Add(CarAt(ids[held], 0.0 - car_v * t0, seed_y + lat, car_v));
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    auto seed = Parked(20.0);
    for (auto& s : seed) {
      s(1) = seed_y;
    }
    TrackCar(&seed, 0.0, car_v);
    scene_.Constrain(ego, seed);
    EXPECT_GT(seed.size(), 10u);
  }
}

// Long truck 3.3 m/s faster beside a barrier seed, its front at the ego axle:
// it cannot get ahead within the faster-pass window, so it is held beside
// instead of braking behind it (L4-46936). A small gap without last frame's
// hold, or a seed stepping toward it, does not hold.
TEST_F(MctoDecisionGaps, FasterLongTruck_HoldsBeside) {
  using Reason = ObstacleTreatment::Reason;
  struct Case {
    const char* id;
    double gap;
    bool held;
    double toward;
    bool hold;
  };
  const Case cases[] = {{"961", 1.05, false, 0.0, true},
                        {"962", 0.95, false, 0.0, false},
                        {"963", 0.95, true, 0.0, true},
                        {"964", 1.05, false, 0.30, false}};
  const double half = HalfWidth();
  const double t0 = PredT0(scene_.frame());
  const double ego_v = 11.7;
  const double truck_v = 15.0;
  const double truck_len = 12.8;
  const double truck_half = 1.35;
  const double seed_y = -8.15;
  for (const auto& c : cases) {
    scene_.Clear();
    scene_.prev_slow.clear();
    if (c.held) {
      scene_.prev_slow.insert(c.id);
    }
    auto spec = CarAt(c.id, -0.5 * truck_len - truck_v * t0,
                      seed_y + half + truck_half + c.gap, truck_v);
    spec.length = truck_len;
    spec.width = 2.0 * truck_half;
    scene_.Add(spec);
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    auto seed = Parked(ego_v);
    for (int i = 0; i < static_cast<int>(seed.size()); ++i) {
      seed[i](1) = seed_y + (i > 0 ? c.toward : 0.0);
    }
    TrackCar(&seed, 0.0, ego_v);
    auto treat = scene_.Decide(ego, seed);
    ASSERT_EQ(treat.count(c.id), 1u) << c.id;
    const auto& t = treat[c.id];
    if (c.hold) {
      EXPECT_EQ(t.reason, Reason::kSlowOvertake) << c.id;
      EXPECT_EQ(t.action, ObstacleTreatment::Action::kPass) << c.id;
      EXPECT_TRUE(t.lat.stay) << c.id;
    } else {
      EXPECT_NE(t.reason, Reason::kSlowOvertake) << c.id;
    }
  }
}

// Same barrier seed, faster car beside the axle. One seed steps toward +y
// and one toward -y, so exactly one of them moves toward the car.
TEST_F(MctoDecisionGaps, SeedMovesToward_LoopBothWays) {
  const double half = HalfWidth();
  const double gap = 0.45;
  const double lat = half + 0.95 + gap;
  const double t0 = PredT0(scene_.frame());
  const double car_v = 24.0;
  const double seed_y = -8.15;
  const double shift[] = {0.30, -0.30};
  const char* ids[] = {"923", "924"};
  for (int k = 0; k < 2; ++k) {
    scene_.Clear();
    scene_.prev_slow.clear();
    scene_.Add(CarAt(ids[k], 0.0 - car_v * t0, seed_y + lat, car_v));
    ASSERT_TRUE(scene_.Build());
    auto ego = scene_.EgoLane();
    ASSERT_NE(ego, nullptr);
    auto seed = Parked(20.0);
    for (auto& s : seed) {
      s(1) = seed_y;
    }
    TrackCar(&seed, 0.0, car_v);
    ASSERT_GT(seed.size(), 2u);
    seed[1](1) = seed_y + shift[k];
    scene_.Constrain(ego, seed);
  }
}

// Seed drives through a stopped car, then finishes behind its center.
// The second car is only clipped by the body, so its l range misses the axle.
TEST_F(MctoDecisionGaps, StoppedInPath_FrontStaysBehindCenter) {
  const double half = HalfWidth();
  auto on_path = CarAt("951", 20.0, 0.0, 0.0);
  const double clip_y = (half - 0.40) + 0.95;
  auto clipped = CarAt("952", 40.0, clip_y, 0.0);
  scene_.Clear();
  scene_.Add(on_path);
  scene_.Add(clipped);
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  auto seed = Parked(8.0);
  const int n = static_cast<int>(seed.size());
  for (int i = 6; i <= 12 && i < n; ++i) {
    seed[i](0) = 20.0;
    seed[i](1) = 0.0;
    seed[i](3) = 2.0;
  }
  for (int i = 16; i <= 22 && i < n; ++i) {
    seed[i](0) = 40.0;
    seed[i](1) = 0.0;
    seed[i](3) = 2.0;
  }
  for (int i = 30; i < n; ++i) {
    seed[i](0) = 4.0;
    seed[i](1) = 0.0;
    seed[i](3) = 0.0;
  }
  scene_.Constrain(ego, seed);
  EXPECT_LT(seed.back()(3), 0.5);
  EXPECT_GT(seed.back()(0), 0.0);
}

// Two-point occ is not convex. A square occ takes the outline that succeeds.
// A sized vehicle never stores a non-convex polygon: the constructor hulls it,
// so PolygonBodyLocal's reject side has no public input.
TEST_F(MctoDecisionGaps, OccOutline_FewCornersRejected) {
  MctoScene::Spec square;
  square.id = "961";
  square.is_static = true;
  square.pred_time = 0.0;
  square.polygon = {{6.0, -0.5}, {10.0, -0.5}, {10.0, 1.5}, {6.0, 1.5}};
  scene_.Clear();
  scene_.Add(square);
  ASSERT_TRUE(scene_.Build());
  auto ego = scene_.EgoLane();
  ASSERT_NE(ego, nullptr);

  pnc::PerceptionObstacle raw;
  raw.set_id(962);
  raw.mutable_position()->set_x(3.5);
  raw.mutable_position()->set_y(4.0);
  raw.set_heading(0.0);
  raw.mutable_velocity()->set_x(0.0);
  raw.mutable_velocity()->set_y(0.0);
  raw.set_length(0.0);
  raw.set_width(0.0);
  raw.set_type(pnc::PerceptionObstacle::UNKNOWN_UNMOVABLE);
  auto* a = raw.add_polygon_point();
  a->set_x(3.0);
  a->set_y(4.0);
  auto* b = raw.add_polygon_point();
  b->set_x(4.0);
  b->set_y(4.0);
  Obstacle thin("962", raw, true, false, true);
  EXPECT_FALSE(thin.polygon().is_convex());
  EXPECT_LT(thin.polygon().corners().size(), 3u);
  ASSERT_NE(ego->AddObstacle(&thin), nullptr);

  const auto seed = scene_.Seed(8.0);
  scene_.Constrain(ego, seed);
  EXPECT_GE(square.polygon.size(), 3u);
}

// Flat rejected rollout, then a leader that has already crossed: chassis
// speed is driven to 0 through the public localization and chassis fields.
TEST_F(MctoDecisionGaps, HoldTailAndLeaderSpeed) {
  const auto& start0 = scene_.frame()->planning_start_point().path_point();
  const double c0 = std::cos(start0.theta());
  const double s0 = std::sin(start0.theta());
  auto clip = Car("971", start0.x() + 6.0 * c0 - 1.6 * s0,
                  start0.y() + 6.0 * s0 + 1.6 * c0, 0.0, true);
  clip.width = 1.2;
  clip.length = 4.8;
  scene_.Add(clip);
  ASSERT_TRUE(scene_.Build());
  ASSERT_TRUE(scene_.RunEudm());
  auto ego = scene_.StageLine();
  ASSERT_NE(ego, nullptr);
  const auto& start = scene_.frame()->planning_start_point().path_point();
  const double speed =
      std::max(8.0, scene_.frame()->planning_start_point().v());
  auto* task = scene_.Mcto(CheapTask(20, 0, 1));
  Flatten(scene_.frame()->mutable_eudm_data(), start.x(), start.y(),
          start.theta(), speed);
  ego->mutable_brake_risk_info()->fallback = false;
  const bool rejected = task->Process(ego, scene_.frame());
  if (rejected) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->path_data().planned_path().empty() ||
                ego->brake_risk_info().fallback);
  }

  auto& view = scene_.local_view();
  ASSERT_TRUE(view.lead_vehicles != nullptr);
  ASSERT_TRUE(view.platoon_state != nullptr);
  pnc::LeadVehicles saved = *view.lead_vehicles;
  pnc::LeadVehicles shifted = saved;
  ASSERT_GT(shifted.lead_vehicles_size(), 0);
  for (auto& vehicle : *shifted.mutable_lead_vehicles()) {
    vehicle.mutable_position()->set_y(vehicle.position().y() - 25.0);
  }
  pnc::Localization v2v;
  if (view.v2v_localization != nullptr) {
    v2v = *view.v2v_localization;
  }
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(), shifted,
                                      *view.platoon_state, v2v);
  ego->mutable_brake_risk_info()->fallback = false;
  const bool outside = task->Process(ego, scene_.frame());
  if (outside) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().empty());
  }
  LeadVehicle::Instance()->UpdateInfo(pnc::Time::NowInSeconds(), saved,
                                      *view.platoon_state, v2v);

  // Median filter keeps three samples. Chassis speed is set too, because a
  // 1 m/s disagreement replaces the localization speed.
  bool slowed = false;
  if (view.localization != nullptr && view.chassis_info != nullptr) {
    view.localization->mutable_linear_velocity()->set_x(0.0);
    view.localization->mutable_linear_velocity()->set_y(0.0);
    if (view.chassis_info->has_vehicle_speed_info()) {
      view.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
    }
    pnc::TrailerDetection trailer;
    if (view.trailer_detection != nullptr) {
      trailer = *view.trailer_detection;
    }
    slowed = true;
    for (int i = 0; i < 3; ++i) {
      slowed = pnc::TruckStateProvider::Update(*view.localization,
                                               *view.chassis_info, trailer) &&
               slowed;
    }
    slowed = slowed && pnc::TruckStateProvider::speed() <= 0.2;
  }
  if (!slowed) {
    return;
  }
  EXPECT_LE(pnc::TruckStateProvider::speed(), 0.2);
  ego->mutable_brake_risk_info()->fallback = false;
  const bool stopping = task->Process(ego, scene_.frame());
  if (stopping) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().empty());
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(2100));
  ego->mutable_brake_risk_info()->fallback = false;
  const bool released = task->Process(ego, scene_.frame());
  if (released) {
    EXPECT_GE(ego->path_data().planned_path().size(), 2u);
  } else {
    EXPECT_TRUE(ego->brake_risk_info().fallback ||
                ego->path_data().planned_path().empty());
  }
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
