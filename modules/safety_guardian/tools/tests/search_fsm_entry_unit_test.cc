/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>

#include "common/config/safety_guardian_config_loader.h"
#include "common/ego/planning_path_collision.h"
#include "common/frame/frame.h"
#include "common/foundation/safety_internal.h"
#include "common/geometry/prediction_obstacle_path_collision.h"
#include "common/guardian/guardian_output.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/action/control/trajectory_tracking_task.h"
#include "tasks/action/trajectory_search_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"

using namespace deepway::safety_guardian;
namespace deepway {
namespace safety_guardian {
class TrajectorySearchTaskTestPeer {
 public:
  static double Update(TrajectorySearchTask* task, const Frame& frame,
                       bool active = true) {
    task->UpdateSqueezeSeparationBrake(frame, active);
    return task->squeeze_brake_mps2_;
  }
};
}  // namespace safety_guardian
}  // namespace deepway

namespace {

Frame MakeFutureOverlapFrame(const SafetyGuardianConfig& config) {
  Frame frame;
  frame.Init(562, 10.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 7.553168;
  ego->has_capability_limits = true;
  ego->capability_limits.valid = true;
  ego->capability_limits.max_brake_deceleration_mps2 = -5.0;
  auto& predicted = ego->ego_predicted_trajectory;
  predicted.path_valid = true;
  predicted.trajectory_valid = true;
  predicted.horizon_sec = 4.0;
  for (int i = 0; i <= 20; ++i) {
    EgoPredictedPathPoint path;
    path.x = path.s = i * 2.0;
    predicted.path_points.push_back(path);
    EgoPredictedTrajectorySample sample;
    sample.relative_time = i * 0.2;
    sample.x = sample.path_s = ego->state.speed_mps * sample.relative_time;
    sample.v = ego->state.speed_mps;
    sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
        {sample.x, 0.0}, 0.0,
        config.ego_geometry.ego_front_offset_m,
        config.ego_geometry.ego_rear_offset_m,
        config.ego_geometry.ego_half_width_m);
    predicted.trajectory_samples.push_back(sample);
  }
  frame.mutable_world_model()->valid = true;
  frame.mutable_world_model()->has_processed_prediction_obstacles = true;
  return frame;
}

WorldModelObstacle MakeCrossingObstacle() {
  WorldModelObstacle obstacle;
  obstacle.id = 33587;
  obstacle.x = 17.656778;
  obstacle.y = -9.249268;
  obstacle.heading = 0.788022;
  obstacle.length = 13.353464;
  obstacle.width = 2.778774;
  obstacle.vx = 3.228124;
  obstacle.vy = 2.858832;
  obstacle.type = WorldModelObstacle::ObstacleType::VEHICLE;
  obstacle.is_debug_obstacle = 1;
  obstacle.collision_prediction_cached = true;
  WorldModelObstacle::PredictionTrajectory trajectory;
  trajectory.probability = 1.0;
  for (int i = 0; i <= 10; ++i) {
    WorldModelObstacle::TrajectoryPoint point;
    point.relative_time = i * 0.5;
    point.x = obstacle.x + obstacle.vx * point.relative_time;
    point.y = obstacle.y + obstacle.vy * point.relative_time;
    point.theta = 0.724803;
    trajectory.points.push_back(point);
  }
  obstacle.collision_prediction_trajectories.push_back(trajectory);
  return obstacle;
}

void AddFutureFrontEvidence(Frame* frame, RiskSeverity severity) {
  RiskEvidence evidence;
  evidence.type = RiskType::FRONT_VEHICLE;
  evidence.severity = severity;
  evidence.evidence_id = "future_front_overlap_test";
  ObstacleCollisionDetails details;
  details.obstacle_id = 33587;
  details.target_id = "33587";
  details.direction = RiskDirection::FRONT;
  details.ttc_sec = 2.2;
  evidence.details = details;
  frame->mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
}

template <typename Check>
void TestRoadDepartureUpgradeSwitchGatesElka(Check check) {
  for (bool upgrade_enabled : {false, true}) {
    SafetyGuardianConfig config;
    config.planning_monitor.road_departure_upgrade_enabled = upgrade_enabled;
    config.elka.enabled = true;
    config.elka.min_severity = RiskSeverity::WARNING;
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    TrajectorySearchTask search(injector);
    auto frame = MakeFutureOverlapFrame(config);
    auto* ego = frame.mutable_ego_model();
    ego->ego_lane_centerline_trajectory_valid = true;
    for (double x : {0.0, 20.0, 40.0}) {
      WorldModelTrajectoryPoint point;
      point.x = point.s = x;
      point.y = 1.0;
      point.v = ego->state.speed_mps;
      point.relative_time = x / point.v;
      ego->ego_lane_centerline_trajectory.push_back(point);
    }
    RiskEvidence evidence;
    evidence.type = RiskType::EGO_ROAD_DEPARTURE;
    evidence.severity = RiskSeverity::WARNING;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    GuardianOutput output;
    check(search.Execute(&frame, &output), "road departure ELKA gate executes");
    const auto& selected =
        frame.safety_codriver_model().action_workspace.selected_trajectory();
    check(selected.valid == upgrade_enabled,
          "disabled road departure upgrade blocks ELKA even at WARNING threshold");
  }
}

template <typename Check>
void TestFutureFrontOverlap(Check check) {
  SafetyGuardianConfig config;
  config.ego_geometry.ego_half_width_m = 1.275;
  config.lateral_escape.front_critical_overlap_brake_m = 0.1;
  config.prediction_obstacle_collision.future_trajectory_horizon_sec = 4.0;
  config.prediction_obstacle_collision.yaw_rate_collision_horizon_sec = 0.0;
  auto make_injector = [](const SafetyGuardianConfig& config) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    injector->internal()->set_config(config);
    return injector;
  };
  auto injector = make_injector(config);
  auto frame = MakeFutureOverlapFrame(config);
  frame.mutable_world_model()->processed_prediction_obstacles.push_back(
      MakeCrossingObstacle());
  GuardianOutput output;
  PredictionObstacleCollisionTask collision_task(injector);
  check(collision_task.Execute(&frame, &output), "crossing collision executes");
  const auto& collision = frame.world_model()
                              .processed_prediction_obstacles.front()
                              .collision_info;
  check(collision.has_collision && collision.ttc_sec > 0.0 &&
            collision.future_overlap_valid &&
            std::fabs(collision.future_lateral_overlap_m - 2.55) < 1e-6,
        "future crossing overlap uses selected future poses and raw body width");
  check(collision.ego_trajectory_source ==
            EgoCollisionTrajectorySource::PREDICTED,
        "future overlap follows selected collision trajectory source");
  AddFutureFrontEvidence(&frame, RiskSeverity::CRITICAL);
  TrajectorySearchTask search(injector);
  check(search.Execute(&frame, &output),
        "crossing future overlap search executes");
  check(frame.safety_codriver_model().action_workspace.selected_trajectory()
                .reason.find("future front overlap") != std::string::npos &&
            injector->internal()->search_fsm_mode() == SearchFsmMode::BRAKE_ONLY &&
            frame.safety_codriver_model().lateral_escape_debug.candidates.empty(),
        "crossing future overlap enters brake-only before lateral search");
  TrajectoryTrackingTask tracking(injector);
  check(tracking.Execute(&frame, &output) && output.decelerate_isvalid &&
            output.decelerate < 0.0 && !output.steering_isvalid,
        "future overlap braking does not request steering");

  // Verify the coordinates returned by collision detection match the refined
  // TTC, rather than the original 0.2s occupancy sample.
  const auto future = EvaluatePredictionObstacleFutureCollision(
      MakeCrossingObstacle(), frame.ego_model().PredictedTrajectory(),
      config.ego_geometry, config.prediction_obstacle_collision,
      config.ego_geometry.trailer, false, nullptr);
  check(future.contact_detail.valid &&
            std::fabs(future.ego_x - future.contact_detail.ego_reference.x) <
                1e-9 &&
            std::fabs(future.ego_heading - future.contact_detail.ego_heading) <
                1e-9 &&
            std::fabs(future.obstacle_y -
                      (-9.249268 + 2.858832 * future.time_sec)) < 1e-9,
        "future collision poses remain synchronized after contact refinement");

  // A rotated future ego pose and selected obstacle heading produce exactly
  // 0.5m raw overlap. Current pose and buffered dimensions give other values.
  auto rotated_frame = MakeFutureOverlapFrame(config);
  auto& rotated_samples = rotated_frame.mutable_ego_model()
                              ->ego_predicted_trajectory.trajectory_samples;
  rotated_samples.resize(1);
  auto& rotated_sample = rotated_samples.front();
  rotated_sample.relative_time = 1.0;
  rotated_sample.x = 10.0;
  rotated_sample.y = 5.0;
  rotated_sample.theta = std::acos(-1.0) * 0.5;
  rotated_sample.tractor_polygon = geometry::BuildVehicleBoxFromReference(
      {10.0, 5.0}, rotated_sample.theta,
      config.ego_geometry.ego_front_offset_m,
      config.ego_geometry.ego_rear_offset_m, 1.275);
  auto rotated_obstacle = MakeCrossingObstacle();
  rotated_obstacle.length = 4.0;
  rotated_obstacle.width = 2.0;
  auto& rotated_prediction =
      rotated_obstacle.collision_prediction_trajectories.front().points;
  rotated_prediction.resize(2);
  rotated_prediction.back().relative_time = 1.0;
  rotated_prediction.back().x = 11.775;
  rotated_prediction.back().y = 11.0;
  rotated_prediction.back().theta = rotated_sample.theta;
  rotated_frame.mutable_world_model()->processed_prediction_obstacles.push_back(
      rotated_obstacle);
  check(collision_task.Execute(&rotated_frame, &output),
        "rotated future collision executes");
  const auto& rotated_info = rotated_frame.world_model()
                                 .processed_prediction_obstacles.front()
                                 .collision_info;
  check(rotated_info.future_overlap_valid &&
            std::fabs(rotated_info.future_lateral_overlap_m - 0.5) < 1e-9,
        "future overlap uses translated rotated poses without buffer inflation");

  struct Case {
    double overlap;
    double threshold;
    bool valid;
    CollisionContactRegion region;
    const char* body;
    RiskSeverity severity;
    bool brake;
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Case cases[] = {
      {0.5, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::IMMINENT, true},
      {0.49, 0.5, true, CollisionContactRegion::FRONT_RIGHT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {0.51, 0.5, true, CollisionContactRegion::FRONT_LEFT, "TRACTOR",
       RiskSeverity::CRITICAL, true},
      {2.55, -1.0, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, false, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {nan, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::RIGHT, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::REAR, "TRACTOR",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::FRONT, "TRAILER",
       RiskSeverity::CRITICAL, false},
      {2.55, 0.5, true, CollisionContactRegion::FRONT, "TRACTOR",
       RiskSeverity::WARNING, false},
  };
  for (const auto& sample : cases) {
    for (bool holding : {false, true}) {
      auto case_config = config;
      case_config.lateral_escape.future_front_overlap_brake_m = sample.threshold;
      auto case_injector = make_injector(case_config);
      auto case_frame = MakeFutureOverlapFrame(case_config);
      auto obstacle = MakeCrossingObstacle();
      auto& info = obstacle.collision_info;
      info.has_collision = true;
      info.ttc_sec = 2.2;
      info.contact_region = sample.region;
      info.contact_body = sample.body;
      info.future_overlap_valid = sample.valid;
      info.future_lateral_overlap_m = sample.overlap;
      case_frame.mutable_world_model()->processed_prediction_obstacles.push_back(
          obstacle);
      AddFutureFrontEvidence(&case_frame, sample.severity);
      if (holding) {
        FollowedEscapePath followed;
        followed.valid = true;
        case_injector->internal()->set_followed_escape_path(followed);
        case_injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
        case_injector->internal()->set_search_fsm_mode(SearchFsmMode::HOLD);
      }
      TrajectorySearchTask case_search(case_injector);
      check(case_search.Execute(&case_frame, &output),
            "future overlap boundary case executes");
      const auto& selected = case_frame.safety_codriver_model().action_workspace
                                 .selected_trajectory();
      check((selected.reason.find("future front overlap") != std::string::npos) ==
                sample.brake,
            "future overlap threshold, contact, validity and severity gate independently");
      if (sample.brake) {
        check(selected.type == ResponseTrajectoryType::BRAKE &&
                  !case_injector->internal()->followed_escape_path().valid &&
                  case_frame.safety_codriver_model()
                      .lateral_escape_debug.candidates.empty(),
              "future overlap gate clears HOLD and skips lateral search");
      }
    }
  }
  const char* path = "/tmp/future_front_overlap_config_test.conf";
  {
    std::ofstream stream(path);
    stream << "lateral_escape.future_front_overlap_brake_m = -1.0\n"
           << "lateral_escape.front_critical_overlap_brake_m = 0.1\n";
  }
  SafetyGuardianConfig loaded;
  std::string error;
  check(LoadSafetyGuardianConfig(path, &loaded, &error) &&
            loaded.lateral_escape.future_front_overlap_brake_m == -1.0 &&
            loaded.lateral_escape.front_critical_overlap_brake_m == 0.1 &&
            SafetyGuardianConfig{}.lateral_escape.future_front_overlap_brake_m ==
                0.5,
        "future overlap config loads independently and defaults to 0.5m");
  std::remove(path);
}

}  // namespace

int main() {
  SafetyInternal internal;
  internal.Init();
  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto risk = [&]() {
    RiskEvidence evidence;
    evidence.severity = RiskSeverity::IMMINENT;
    frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  };
  int failures = 0;
  auto check = [&](bool ok, const char* message) {
    if (!ok) { ++failures; std::cerr << message << '\n'; }
  };
  TestFutureFrontOverlap(check);
  TestRoadDepartureUpgradeSwitchGatesElka(check);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "no evidence stays idle");
  frame.set_sequence_num(2);
  RiskEvidence warning;
  warning.severity = RiskSeverity::WARNING;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(warning);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "warning does not activate");
  frame.set_sequence_num(3);
  risk();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "confirmed imminent activates immediately");
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "same frame retains activation");
  internal.reset_search_fsm();
  frame.set_sequence_num(4);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  RiskEvidence critical;
  critical.severity = RiskSeverity::CRITICAL;
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(critical);
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::ACTIVE, "critical activates immediately after reset");
  internal.reset_search_fsm();
  frame.set_sequence_num(5);
  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  check(UpdateSearchFsm(frame, &internal) == SearchFsmState::IDLE, "reset without evidence stays idle");
  // A clear planning path cannot release already confirmed obstacle risk.
  SafetyInternal clear_internal;
  clear_internal.Init();
  Frame clear_frame;
  clear_frame.Init(200, 20.0, InputSnapshot{});
  auto* clear_ego = clear_frame.mutable_ego_model();
  clear_ego->has_state = true;
  clear_ego->state.valid = true;
  clear_ego->state.speed_mps = 6.0;
  clear_ego->planning_ego_predicted_trajectory.trajectory_valid = true;
  clear_ego->planning_ego_predicted_trajectory.trajectory_samples.resize(2);
  clear_ego->planning_ego_predicted_trajectory.trajectory_samples.back()
      .relative_time = 1.0;
  auto* clear_ledger = &clear_frame.mutable_safety_codriver_model()->risk_ledger;
  RiskEvidence ongoing_risk;
  ongoing_risk.type = RiskType::SIDE_VRU;
  ongoing_risk.severity = RiskSeverity::CRITICAL;
  clear_ledger->AddEvidence(ongoing_risk);
  for (uint64_t seq = 200; seq <= 204; ++seq) {
    clear_frame.set_sequence_num(seq);
    check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE,
          "planning clear with ongoing critical risk cannot exit");
    check(clear_internal.planning_clear_exit_count() == 0,
          "ongoing risk does not accumulate planning-clear confirmation");
  }
  clear_ledger->Clear();
  for (uint64_t seq = 205; seq <= 206; ++seq) {
    clear_frame.set_sequence_num(seq);
    check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE,
          "risk-free planning needs all three release frames");
  }
  ongoing_risk.severity = RiskSeverity::IMMINENT;
  clear_ledger->AddEvidence(ongoing_risk);
  clear_frame.set_sequence_num(207);
  check(UpdateSearchFsm(clear_frame, &clear_internal) == SearchFsmState::ACTIVE &&
            clear_internal.planning_clear_exit_count() == 0,
        "reappearing imminent risk resets two accumulated clear frames");
  clear_ledger->Clear();
  ongoing_risk.severity = RiskSeverity::WARNING;
  clear_ledger->AddEvidence(ongoing_risk);
  for (uint64_t seq = 208; seq <= 210; ++seq) {
    clear_frame.set_sequence_num(seq);
    const auto expected = seq == 210 ? SearchFsmState::IDLE
                                    : SearchFsmState::ACTIVE;
    check(UpdateSearchFsm(clear_frame, &clear_internal) == expected,
          "warning-only planning releases after three new clear frames");
    const auto count = clear_internal.planning_clear_exit_count();
    check(UpdateSearchFsm(clear_frame, &clear_internal) == expected &&
              clear_internal.planning_clear_exit_count() == count,
          "same-frame search and tracking calls do not count release twice");
  }
  SafetyInternal curve_internal;
  curve_internal.Init();
  uint64_t sequence = 20;
  auto curve = [&](double now, double kappa, bool spike = false,
                   bool far = false, bool missing = false) {
    InputSnapshot input;
    input.planning_snapshot.has_message = !missing;
    input.planning_snapshot.timestamp_sec = now;
    for (int i = 0; i <= 30; ++i) {
      PlanningTrajectoryPointSnapshot point;
      point.relative_time = i * 0.1;
      point.kappa = spike ? (i == 5 ? kappa : 0.0) :
                    far ? (i > 20 ? kappa : 0.0) : kappa;
      input.planning_snapshot.trajectory_points.push_back(point);
    }
    Frame current;
    current.Init(sequence++, now, input);
    return UpdateTightCurveBrakeOnly(current, &curve_internal);
  };
  check(!curve(1.0, 0.01), "radius exactly 100m does not enter");
  check(!curve(1.1, 0.02, true), "single curvature spike does not enter");
  check(!curve(1.2, 0.02, false, true), "far future curve does not enter");
  check(curve(1.3, -0.02), "sustained negative curvature enters brake-only");
  check(curve(1.4, 0.0, false, false, true), "missing planning retains inhibition");
  check(curve(1.5, 0.009), "radius between thresholds retains inhibition");
  check(curve(1.6, 0.0), "clear curve begins exit hold");
  check(curve(2.0, 0.0), "exit needs 0.5s continuous clear");
  check(!curve(2.1, 0.0), "clear for 0.5s releases inhibition");
  check(curve(2.2, 0.02), "positive tight curve re-enters");
  check(curve(1.0, 0.0), "time rollback does not bypass exit hold");
  curve_internal.set_search_fsm_state(SearchFsmState::ACTIVE);
  FollowedEscapePath ongoing;
  ongoing.valid = true;
  ongoing.type = ResponseTrajectoryType::LATERAL_RIGHT;
  curve_internal.set_followed_escape_path(ongoing);
  check(!curve(3.0, 0.02), "already started lateral avoidance ignores tight curve gate");
  curve_internal.clear_followed_escape_path();
  check(!curve(3.1, 0.02), "exemption survives path rebuild in same avoidance episode");
  curve_internal.set_search_fsm_state(SearchFsmState::IDLE);
  check(curve(3.2, 0.02), "next avoidance episode again checks tight curve admission");
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  injector->internal()->set_search_fsm_mode(SearchFsmMode::HOLD);
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.timestamp_sec = 10.0;
  for (int i = 0; i <= 20; ++i) {
    PlanningTrajectoryPointSnapshot point;
    point.relative_time = i * 0.1;
    point.kappa = 0.02;
    input.planning_snapshot.trajectory_points.push_back(point);
  }
  Frame active_frame;
  active_frame.Init(100, 10.0, input);
  auto* ego = active_frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 10.0;
  RiskEvidence evidence;
  evidence.type = RiskType::SIDE_SQUEEZE;
  evidence.severity = RiskSeverity::IMMINENT;
  active_frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
  TrajectorySearchTask search(injector);
  GuardianOutput output;
  check(search.Execute(&active_frame, &output), "tight curve search executes");
  const auto& selected = active_frame.safety_codriver_model()
                             .action_workspace.selected_trajectory();
  check(injector->internal()->search_fsm_mode() == SearchFsmMode::BRAKE_ONLY,
        "tight curve replaces hold with brake-only");
  check(selected.valid &&
        (selected.type == ResponseTrajectoryType::BRAKE ||
         selected.type == ResponseTrajectoryType::EMERGENCY_BRAKE),
        "tight curve selects longitudinal response");
  Frame no_risk_frame;
  no_risk_frame.Init(101, 10.0, input);
  no_risk_frame.mutable_ego_model()->has_state = true;
  no_risk_frame.mutable_ego_model()->state.valid = true;
  no_risk_frame.mutable_ego_model()->state.speed_mps = 10.0;
  check(search.Execute(&no_risk_frame, &output), "active tight curve without risk executes");
  const auto& no_risk_selected = no_risk_frame.safety_codriver_model()
      .action_workspace.selected_trajectory();
  check(!no_risk_selected.valid && no_risk_selected.deceleration_mps2 == 0.0,
        "ACTIVE tight curve alone cannot force maximum brake without evidence");
  auto separation_injector = std::make_shared<DependencyInjector>();
  separation_injector->internal()->Init();
  TrajectorySearchTask separation_task(separation_injector);
  auto separation_frame = [&](double time, double x, double vx, uint32_t id) {
    Frame sample;
    sample.Init(static_cast<uint64_t>(time * 10), time, InputSnapshot{});
    sample.mutable_ego_model()->has_state = true;
    sample.mutable_ego_model()->state.valid = true;
    sample.mutable_ego_model()->state.speed_mps = 10.0;
    WorldModelObstacle target;
    target.id = id;
    target.x = x;
    target.y = 3.0;
    target.length = 4.0;
    target.width = 2.0;
    target.vx = vx;
    sample.mutable_world_model()->processed_prediction_obstacles.push_back(target);
    RiskEvidence evidence;
    evidence.type = RiskType::SIDE_SQUEEZE;
    evidence.severity = RiskSeverity::IMMINENT;
    ObstacleNearDetails details;
    details.obstacle_id = id;
    evidence.details = details;
    sample.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    return TrajectorySearchTaskTestPeer::Update(&separation_task, sample);
  };
  check(separation_frame(0.9, 0.0, 12.0, 7711) == 0.0,
        "pure lateral faster squeeze does not force separation braking");
  check(separation_frame(1.0, 7.0, 9.0, 7711) == 3.0,
        "slower side-front vehicle also acquires separation brake");
  check(separation_frame(1.1, 7.0, 12.0, 7711) == 3.0,
        "faster side squeeze requires 3mps2 before body separation");
  check(separation_frame(1.2, 30.0, 12.0, 8822) == 3.0,
        "different evidence target cannot release locked target brake");
  const double release_x = separation_injector->internal()->config()
      .ego_geometry.ego_front_offset_m + 2.0 + 3.5;
  check(separation_frame(1.25, release_x - 0.01, 12.0, 7711) == 3.0,
        "body gap below 3.5m retains brake");
  check(separation_frame(1.3, release_x, 12.0, 7711) == 3.0,
        "first frame at 3.5m still retains brake");
  const double released = separation_frame(1.4, release_x, 12.0, 7711);
  check(released < 3.0 && released > 2.7,
        "confirmed body separation smoothly releases braking floor");
  check(separation_frame(1.5, 10.0, 12.0, 7711) == 3.0,
        "separation lost restores minimum brake");
  check(separation_frame(1.55, 0.0, 12.0, 7711) == 0.0,
        "locked target becoming purely lateral removes separation braking");
  separation_task.Reset();
  check(separation_frame(1.6, 0.0, 12.0, 7711) == 0.0,
        "episode reset clears locked target and brake floor");
  return failures ? 1 : 0;
}
