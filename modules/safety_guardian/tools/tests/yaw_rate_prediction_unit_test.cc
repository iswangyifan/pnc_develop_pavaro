/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "common/types/ego_state.h"
#include "common/ego/ego_predicted_trajectory.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/types/trajectory_point.h"
#include "common/world/prediction_obstacle_utils.h"
#include "common/world/world_model.h"
#include "tasks/builders/prediction_obstacle_enrichment.h"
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

void ExpectNear(double value, double expected, double tol,
                const std::string& message) {
  ExpectTrue(std::fabs(value - expected) <= tol,
             message + " value=" + std::to_string(value) +
                 " expected=" + std::to_string(expected));
}

std::vector<WorldModelTrajectoryPoint> MakeStraightPath() {
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = -50; i <= 150; ++i) {
    WorldModelTrajectoryPoint point;
    point.x = static_cast<double>(i);
    point.s = static_cast<double>(i);
    path.push_back(point);
  }
  return path;
}

struct TurnSample {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
};

// Exact constant-turn-rate motion in the world frame.
TurnSample TurnAt(double x0, double y0, double h0, double v, double w,
                  double t) {
  TurnSample s;
  s.heading = h0 + w * t;
  s.x = x0 + v / w * (std::sin(s.heading) - std::sin(h0));
  s.y = y0 - v / w * (std::cos(s.heading) - std::cos(h0));
  return s;
}

// Ego drives straight along world +x at 10 m/s; the target turns in from the
// left at heading h0 with yaw rate w. heading_noise(i) perturbs body heading.
template <typename Noise>
WorldModelObstacle RunTurningTarget(double h0, double w, Noise heading_noise,
                                    double final_length = 4.4) {
  ObstacleHistoryBuffer history;
  ObstacleAccelFilterState filter;
  PredictionObstacleEnrichmentOptions options;
  options.direction_source = ObstacleDirectionSource::kFitted;
  const auto path = MakeStraightPath();
  constexpr double kSpeed = 7.0;
  WorldModelObstacle obstacle;
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.1 * static_cast<double>(i);
    EgoState ego;
    ego.valid = true;
    ego.speed_mps = 10.0;
    ego.world_x = 10.0 * t;
    const TurnSample target = TurnAt(30.0, 9.0, h0, kSpeed, w, t);
    obstacle = WorldModelObstacle{};
    obstacle.id = 11985;
    obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
    obstacle.x = target.x - ego.world_x;
    obstacle.y = target.y;
    obstacle.heading = target.heading + heading_noise(i);
    obstacle.length = i == 10 ? final_length : 4.4;
    obstacle.width = 1.8;
    obstacle.vx = kSpeed * std::cos(target.heading);
    obstacle.vy = kSpeed * std::sin(target.heading);
    EnrichPredictionObstacle(ego, 10.0, t, path, nullptr, options, &filter,
                             nullptr, &obstacle, nullptr, &history);
  }
  return obstacle;
}

void TestYawRateFitFromHeadingHistory() {
  const auto obstacle =
      RunTurningTarget(-0.5, 0.2, [](int) { return 0.0; });
  ExpectTrue(obstacle.has_fitted_direction, "turning target has direction");
  ExpectTrue(obstacle.has_history_yaw_rate, "turning target has yaw rate");
  ExpectNear(obstacle.history_yaw_rate_radps, 0.2, 1e-6, "fitted yaw rate");
  ExpectNear(obstacle.history_heading, -0.3, 1e-6,
             "smoothed heading at latest sample");
  ExpectNear(obstacle.history_reference_heading, 0.0, 1e-9,
             "straight ego path tangent");
}

void TestYawRateRejectsFlippedBox() {
  const auto obstacle = RunTurningTarget(
      -0.5, 0.2, [](int i) { return i == 6 ? M_PI : 0.0; });
  ExpectTrue(!obstacle.has_history_yaw_rate, "pi flip rejects yaw rate");
}

void TestYawRateHeadingStepLimit() {
  for (double step_deg : {9.9, 10.1}) {
    // The smooth motion already turns 0.02 rad between observations.
    const double noise = step_deg * M_PI / 180.0 - 0.02;
    const auto obstacle = RunTurningTarget(
        -0.5, 0.2, [noise](int i) { return i == 6 ? noise : 0.0; });
    ExpectTrue(obstacle.has_fitted_direction,
               "heading jump retains the valid position direction fit");
    ExpectTrue(obstacle.has_history_yaw_rate == (step_deg < 10.0),
               "world heading step above 10 degrees rejects yaw rate: " +
                   std::to_string(step_deg));
  }
}

void TestYawRateDimensionChangeLimit() {
  // For a 4.4 m target, 20% allows 0.88 m of length change.
  for (double final_length : {4.89, 5.27, 5.29}) {
    const auto obstacle = RunTurningTarget(
        -0.5, 0.2, [](int) { return 0.0; }, final_length);
    const bool accepted = final_length < 5.28;
    ExpectTrue(obstacle.history_dimensions_stable == accepted &&
                   obstacle.has_fitted_direction == accepted &&
                   obstacle.has_history_yaw_rate == accepted,
               "20 percent dimension gate applies to yaw-rate eligibility: " +
                   std::to_string(final_length));
  }
}

void TestYawRateRejectsNoisyHeading() {
  const auto obstacle = RunTurningTarget(
      -0.5, 0.2, [](int i) { return i % 2 == 0 ? 0.07 : -0.07; });
  ExpectTrue(!obstacle.has_history_yaw_rate, "noisy heading fails residual");
  ExpectTrue(obstacle.history_yaw_rate_residual_rad > 3.0 * M_PI / 180.0,
             "residual reported");
}

// Frame 567 of the 11985 intersection turn-in: XY/Frenet straight geometry
// crossed two lanes into the ego front-left corner within 1.75 s.
HistoryFitPrediction MakeStraightFit(const WorldModelObstacle& obstacle,
                                     double horizon) {
  HistoryFitPrediction fit;
  fit.valid = true;
  fit.mode = "FRENET";
  const double speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
  for (int i = 0; i <= static_cast<int>(std::ceil(horizon / 0.2)); ++i) {
    HistoryFitPoint p;
    p.t = std::min(horizon, 0.2 * i);
    p.x = obstacle.x + speed * std::cos(obstacle.fitted_heading) * p.t;
    p.y = obstacle.y + speed * std::sin(obstacle.fitted_heading) * p.t;
    fit.prediction.push_back(p);
  }
  return fit;
}

WorldModelObstacle Make11985() {
  WorldModelObstacle obstacle;
  obstacle.id = 11985;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.x = 16.23;
  obstacle.y = 7.44;
  obstacle.heading = -0.32;
  obstacle.length = 4.4;
  obstacle.width = 1.8;
  obstacle.vx = 7.02;
  obstacle.vy = -2.96;
  obstacle.native_vx = 7.02;
  obstacle.native_vy = -2.96;
  obstacle.has_fitted_direction = true;
  obstacle.fitted_heading = -0.40;
  obstacle.has_history_yaw_rate = true;
  obstacle.history_yaw_rate_radps = 0.174;
  obstacle.history_heading = -0.32;
  obstacle.history_reference_heading = 0.0;
  obstacle.frenet_fit = MakeStraightFit(obstacle, 5.5);
  return obstacle;
}

constexpr double kMinRate = 3.0 * M_PI / 180.0;
constexpr double kMinRelative = 5.0 * M_PI / 180.0;

bool BuildStraight(const WorldModelObstacle& obstacle,
                   HistoryFitPrediction* fit) {
  return BuildYawRateHistoryFit(obstacle, MakeStraightPath(), 5.5, kMinRate,
                                kMinRelative, fit);
}

void Test11985AlignsInsteadOfCrossing() {
  const auto obstacle = Make11985();
  const auto straight_end = obstacle.frenet_fit.prediction.back();
  ExpectTrue(straight_end.y < -3.0, "straight fit crosses ego lane");
  HistoryFitPrediction fit;
  ExpectTrue(BuildStraight(obstacle, &fit),
             "11985 builds yaw-rate fit");
  ExpectTrue(fit.valid && fit.motion_model == "YAW_RATE" &&
                 fit.reference_type == "EGO_PATH",
             "yaw-rate fit marked");
  ExpectNear(obstacle.frenet_fit.prediction.back().y, straight_end.y, 0.0,
             "frenet_fit untouched");
  ExpectNear(fit.prediction.front().x, obstacle.x, 1e-9, "starts at target");
  ExpectNear(fit.prediction.front().y, obstacle.y, 1e-9, "starts at target");
  ExpectNear(fit.prediction.back().t, 5.5, 1e-9, "covers horizon");
  // Lateral travel until parallel: v * (1 - cos(psi0)) / w.
  const double speed = std::hypot(obstacle.native_vx, obstacle.native_vy);
  const double settle = obstacle.y - speed * (1.0 - std::cos(0.32)) / 0.174;
  ExpectNear(fit.prediction.back().y, settle, 0.02, "settles parallel");
  const auto& a = fit.prediction[fit.prediction.size() - 2];
  const auto& b = fit.prediction.back();
  ExpectNear(b.y - a.y, 0.0, 1e-9, "holds parallel after aligning");
  ExpectNear(b.x - a.x, speed * (b.t - a.t), 1e-6, "keeps native speed");
}

void TestTurningAwayCapsAtPerpendicular() {
  auto obstacle = Make11985();
  obstacle.y = 3.0;
  obstacle.history_heading = 0.3;
  obstacle.heading = 0.3;
  obstacle.history_yaw_rate_radps = 0.6;
  HistoryFitPrediction fit;
  ExpectTrue(BuildStraight(obstacle, &fit),
             "diverging target builds yaw-rate fit");
  const auto& a = fit.prediction[fit.prediction.size() - 2];
  const auto& b = fit.prediction.back();
  ExpectNear(b.x - a.x, 0.0, 1e-9, "capped at perpendicular");
  ExpectTrue(b.y > a.y, "keeps moving left");
}

void TestOncomingConvergesToReverseParallel() {
  auto obstacle = Make11985();
  obstacle.history_heading = M_PI - 0.3;  // Turning toward -x.
  obstacle.heading = obstacle.history_heading;
  obstacle.history_yaw_rate_radps = 0.3;
  HistoryFitPrediction fit;
  ExpectTrue(BuildStraight(obstacle, &fit),
             "oncoming target builds yaw-rate fit");
  ExpectNear(fit.relative_heading_deg, -0.3 * 180.0 / M_PI, 1e-6,
             "relative to reverse direction");
  const auto& a = fit.prediction[fit.prediction.size() - 2];
  const auto& b = fit.prediction.back();
  ExpectNear(b.y - a.y, 0.0, 1e-9, "holds reverse parallel");
  ExpectTrue(b.x < a.x, "travels toward -x");
}

void TestNotBuiltCases() {
  HistoryFitPrediction fit;
  {
    auto obstacle = Make11985();
    obstacle.history_yaw_rate_radps = 0.01;
    ExpectTrue(!BuildStraight(obstacle, &fit) &&
                   fit.reason == "yaw_rate_below_min",
               "small yaw rate");
  }
  {
    auto obstacle = Make11985();
    obstacle.history_heading = 0.05;
    ExpectTrue(!BuildStraight(obstacle, &fit) &&
                   fit.reason == "aligned_with_path",
               "aligned target");
  }
  {
    auto obstacle = Make11985();
    obstacle.has_history_yaw_rate = false;
    ExpectTrue(!BuildStraight(obstacle, &fit) &&
                   fit.reason == "no_yaw_rate",
               "no yaw rate");
  }
  {
    auto obstacle = Make11985();
    obstacle.frenet_fit = HistoryFitPrediction{};
    ExpectTrue(!BuildStraight(obstacle, &fit) &&
                   fit.reason == "no_history_prediction",
               "no usable history prediction");
  }
  ExpectTrue(!fit.valid, "rejected fit stays invalid");
}

// Ego path curving right on a 200 m radius: center (0, -R).
std::vector<WorldModelTrajectoryPoint> MakeRightArcPath(double radius) {
  std::vector<WorldModelTrajectoryPoint> path;
  for (int i = -50; i <= 150; ++i) {
    const double phi = static_cast<double>(i) / radius;
    WorldModelTrajectoryPoint point;
    point.x = radius * std::sin(phi);
    point.y = -radius * (1.0 - std::cos(phi));
    point.s = static_cast<double>(i);
    path.push_back(point);
  }
  return path;
}

void TestAlignedTargetFollowsCurvedPath() {
  constexpr double kRadius = 200.0;
  const auto obstacle = Make11985();
  const auto arc = MakeRightArcPath(kRadius);
  HistoryFitPrediction fit;
  ExpectTrue(BuildYawRateHistoryFit(obstacle, arc, 5.5, kMinRate,
                                    kMinRelative, &fit),
             "curved path builds yaw-rate fit");
  const auto radial = [&](const HistoryFitPoint& p) {
    return std::hypot(p.x, p.y + kRadius);  // R + lateral offset (left).
  };
  // Aligned after ~1.2 s (relative rate includes the path's own turn).
  const double settled = radial(fit.prediction[15]);
  for (std::size_t i = 15; i < fit.prediction.size(); ++i) {
    ExpectNear(radial(fit.prediction[i]), settled, 0.05,
               "keeps constant offset along the curve");
  }
  ExpectTrue(settled - kRadius > 4.0, "settles in its own lane on the left");
  HistoryFitPrediction fixed;
  ExpectTrue(BuildYawRateHistoryFit(obstacle, {}, 5.5, kMinRate, kMinRelative,
                                    &fixed) &&
                 fixed.reference_type == "FIXED_TANGENT",
             "no path falls back to fixed tangent");
  ExpectTrue(radial(fixed.prediction.back()) - settled > 1.0,
             "fixed tangent drifts to the outside of the curve");
}

PredictionObstacleCollisionConfig HistoryFitConfig() {
  PredictionObstacleCollisionConfig config;
  config.obstacle_trajectory_source = "history_fit";
  config.future_trajectory_horizon_sec = 5.5;
  return config;
}

// Primary = straight history fit, relief = yaw-rate path, both cached the
// same way PredictionObstacleProcessTask does.
WorldModelObstacle MakeCached11985(bool with_relief) {
  auto obstacle = Make11985();
  const auto config = HistoryFitConfig();
  if (with_relief) {
    BuildStraight(obstacle, &obstacle.yaw_rate_fit);
  }
  obstacle.collision_prediction_cached = true;
  obstacle.collision_prediction_trajectories = SelectCollisionTrajectories(
      obstacle, config, &obstacle.collision_prediction_source,
      &obstacle.collision_prediction_reason);
  obstacle.yaw_rate_relief_trajectories =
      SelectYawRateReliefTrajectories(obstacle, config);
  return obstacle;
}

// One ego sample at t=2 s occupying the given box.
EgoPredictedTrajectory EgoBoxAt2s(double x_min, double x_max, double y_min,
                                  double y_max) {
  EgoPredictedTrajectory ego;
  ego.trajectory_valid = true;
  EgoPredictedTrajectorySample sample;
  sample.relative_time = 2.0;
  sample.x = 0.5 * (x_min + x_max);
  sample.y = 0.5 * (y_min + y_max);
  sample.tractor_polygon = {
      {x_min, y_min}, {x_max, y_min}, {x_max, y_max}, {x_min, y_max}};
  ego.trajectory_samples.push_back(sample);
  return ego;
}

bool BodyHit(const PredictionObstacleFutureCollision& result) {
  return result.valid && result.body_clearance_m <= 1e-9;
}

// Relief uses the primary's longitudinal model: an active front lon-CA gate
// re-times the yaw-rate path with the same deceleration as the primary.
void TestReliefSharesPrimaryLonCa() {
  auto obstacle = Make11985();
  BuildStraight(obstacle, &obstacle.yaw_rate_fit);
  obstacle.lon_ca_active = true;
  obstacle.lon_ca_a_mps2 = -2.0;
  obstacle.lon_ca_heading = std::atan2(obstacle.vy, obstacle.vx);
  auto config = HistoryFitConfig();
  config.lon_ca_sample_dt_sec = 0.2;
  std::string source, reason;
  SelectCollisionTrajectories(obstacle, config, &source, &reason);
  ExpectTrue(source == "history_frenet_ca", "primary uses history lon-CA");
  const auto relief = SelectYawRateReliefTrajectories(obstacle, config);
  ExpectTrue(relief.size() == 1, "relief built under lon-CA");
  if (relief.size() != 1) return;
  const double v0 = std::hypot(obstacle.native_vx, obstacle.native_vy);
  double arc = 0.0;
  const WorldModelObstacle::TrajectoryPoint* at_2s = nullptr;
  for (std::size_t i = 1; i < relief.front().points.size(); ++i) {
    const auto& a = relief.front().points[i - 1];
    const auto& b = relief.front().points[i];
    if (b.relative_time > 2.0 + 1e-9) break;
    arc += std::hypot(b.x - a.x, b.y - a.y);
    at_2s = &b;
  }
  ExpectTrue(at_2s != nullptr, "relief reaches 2 s");
  if (at_2s == nullptr) return;
  ExpectNear(arc, v0 * 2.0 - 0.5 * 2.0 * 4.0, 0.1,
             "travels the decelerated distance along the yaw-rate path");
  ExpectNear(at_2s->v, v0 - 4.0, 1e-6, "same deceleration as primary");
  double off_path = std::numeric_limits<double>::infinity();
  const auto& path = obstacle.yaw_rate_fit.prediction;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
    const double u = std::clamp(((at_2s->x - path[i - 1].x) * dx +
                                 (at_2s->y - path[i - 1].y) * dy) /
                                    (dx * dx + dy * dy),
                                0.0, 1.0);
    off_path = std::min(off_path, std::hypot(path[i - 1].x + u * dx - at_2s->x,
                                             path[i - 1].y + u * dy - at_2s->y));
  }
  ExpectNear(off_path, 0.0, 1e-6, "stays on the yaw-rate geometry");
}

void TestReliefOnlyCancelsCollisions() {
  const auto config = HistoryFitConfig();
  EgoGeometryConfig geometry;
  TrailerCollisionConfig trailer;
  const auto relief_obstacle = MakeCached11985(true);
  const auto plain_obstacle = MakeCached11985(false);
  ExpectTrue(relief_obstacle.collision_prediction_source == "history_frenet",
             "primary source unchanged by yaw-rate fit");
  ExpectTrue(relief_obstacle.yaw_rate_relief_trajectories.size() == 1,
             "relief trajectory cached");
  ExpectTrue(plain_obstacle.yaw_rate_relief_trajectories.empty(),
             "no relief without yaw-rate fit");

  // Straight path reaches (30.3, 1.5) at 2 s; the yaw-rate path is near
  // (31.2, 5.2), parallel in its own lane.
  const auto straight_only = EgoBoxAt2s(29.0, 31.5, 0.5, 2.5);
  const auto plain = EvaluatePredictionObstacleFutureCollision(
      plain_obstacle, straight_only, geometry, config, trailer, false, nullptr);
  ExpectTrue(BodyHit(plain), "straight history fit collides");
  const auto relieved = EvaluatePredictionObstacleFutureCollision(
      relief_obstacle, straight_only, geometry, config, trailer, false,
      nullptr);
  ExpectTrue(!BodyHit(relieved) && relieved.yaw_rate_relieved,
             "yaw-rate path cancels the straight-only collision");
  ExpectNear(relieved.yaw_rate_relieved_time_sec, plain.time_sec, 1e-9,
             "cancelled primary time recorded");

  const auto both = EgoBoxAt2s(28.0, 33.0, 0.0, 6.5);
  const auto both_plain = EvaluatePredictionObstacleFutureCollision(
      plain_obstacle, both, geometry, config, trailer, false, nullptr);
  const auto both_relief = EvaluatePredictionObstacleFutureCollision(
      relief_obstacle, both, geometry, config, trailer, false, nullptr);
  ExpectTrue(BodyHit(both_relief) && !both_relief.yaw_rate_relieved,
             "collision on both paths is kept");
  ExpectNear(both_relief.time_sec, both_plain.time_sec, 1e-9,
             "kept collision uses the primary time");

  const auto yaw_only = EgoBoxAt2s(30.0, 32.5, 4.6, 5.8);
  const auto yaw_only_plain = EvaluatePredictionObstacleFutureCollision(
      plain_obstacle, yaw_only, geometry, config, trailer, false, nullptr);
  const auto yaw_only_relief = EvaluatePredictionObstacleFutureCollision(
      relief_obstacle, yaw_only, geometry, config, trailer, false, nullptr);
  ExpectTrue(!BodyHit(yaw_only_plain), "straight path misses this box");
  ExpectTrue(!BodyHit(yaw_only_relief),
             "yaw-rate path never adds a collision");
}

void TestVruCannotCancelPrimaryCollision() {
  using Type = WorldModelObstacle::ObstacleType;
  using SubType = WorldModelObstacle::ObstacleSubType;
  struct TargetClass {
    Type type;
    SubType sub_type;
  };
  const TargetClass targets[] = {
      {Type::PEDESTRIAN, SubType::ST_PEDESTRIAN},
      {Type::BICYCLE, SubType::ST_UNKNOWN},
      {Type::VEHICLE, SubType::ST_PEDESTRIAN},
      {Type::VEHICLE, SubType::ST_CART},
      {Type::VEHICLE, SubType::ST_MOTORCYCLE},
      {Type::VEHICLE, SubType::ST_TRICYCLE},
      {Type::PEDESTRIAN, SubType::ST_CAR},
      {Type::BICYCLE, SubType::ST_CAR},
      {Type::UNKNOWN, SubType::ST_CAR},
      {Type::ANIMAL, SubType::ST_LARGE_ANIMAL},
  };
  const auto config = HistoryFitConfig();
  EgoGeometryConfig geometry;
  TrailerCollisionConfig trailer;
  const auto ego = EgoBoxAt2s(29.0, 31.5, 0.5, 2.5);
  for (const auto& target : targets) {
    auto obstacle = MakeCached11985(false);
    obstacle.type = target.type;
    obstacle.sub_type = target.sub_type;
    ExpectTrue(BuildStraight(obstacle, &obstacle.yaw_rate_fit),
               "non-vehicle yaw-rate fit remains available for diagnostics");
    const auto primary = EvaluatePredictionObstacleFutureCollision(
        obstacle, ego, geometry, config, trailer, false, nullptr);
    ExpectTrue(BodyHit(primary), "regression scene has a primary collision");
    obstacle.yaw_rate_relief_trajectories =
        SelectYawRateReliefTrajectories(obstacle, config);
    ExpectTrue(obstacle.yaw_rate_relief_trajectories.empty(),
               "non-vehicle and VRU subtypes cannot select relief");
    const auto result = EvaluatePredictionObstacleFutureCollision(
        obstacle, ego, geometry, config, trailer, false, nullptr);
    ExpectTrue(BodyHit(result) && !result.yaw_rate_relieved,
               "non-vehicle keeps the primary collision despite valid yaw fit");
    ExpectNear(result.time_sec, primary.time_sec, 1e-9,
               "non-vehicle primary collision TTC is preserved");
  }
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(yaw_rate_prediction_unit_test, TestYawRateFitFromHeadingHistory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateFitFromHeadingHistory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestYawRateRejectsFlippedBox) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateRejectsFlippedBox();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestYawRateHeadingStepLimit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateHeadingStepLimit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestYawRateDimensionChangeLimit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateDimensionChangeLimit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestYawRateRejectsNoisyHeading) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestYawRateRejectsNoisyHeading();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, Test11985AlignsInsteadOfCrossing) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::Test11985AlignsInsteadOfCrossing();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestTurningAwayCapsAtPerpendicular) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestTurningAwayCapsAtPerpendicular();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestOncomingConvergesToReverseParallel) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOncomingConvergesToReverseParallel();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestNotBuiltCases) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNotBuiltCases();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestAlignedTargetFollowsCurvedPath) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAlignedTargetFollowsCurvedPath();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestReliefSharesPrimaryLonCa) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestReliefSharesPrimaryLonCa();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestReliefOnlyCancelsCollisions) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestReliefOnlyCancelsCollisions();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(yaw_rate_prediction_unit_test, TestVruCannotCancelPrimaryCollision) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestVruCannotCancelPrimaryCollision();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

