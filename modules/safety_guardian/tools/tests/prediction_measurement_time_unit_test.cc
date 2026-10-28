/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <memory>

#include "common/debug/debug_frame_builder.h"
#include "common/frame/frame.h"
#include "common/world/prediction_obstacle_utils.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "tasks/builders/world_model_task.h"
#include "virtual_scene/virtual_scene_offset.h"

using namespace deepway::safety_guardian;
namespace pnc = deepway::pnc;
namespace {
int failures = 0;
void Check(bool valid, const char *message) {
  if (!valid) {
    ++failures;
    std::cerr << message << '\n';
  }
}
void Add(pnc::PredictionObstacles *batch, int id, double x, double y) {
  auto *prediction = batch->add_prediction_obstacle();
  auto *p = prediction->mutable_perception_obstacle();
  p->set_id(id);
  p->set_length(4);
  p->set_width(2);
  p->set_fusion_state(32);
  p->set_is_debug_obstacle(1);
  p->mutable_position()->set_x(x);
  p->mutable_position()->set_y(y);
  p->mutable_velocity()->set_x(10);
}
const WorldModelObstacle *Find(const std::vector<WorldModelObstacle> &obs,
                               unsigned id) {
  for (const auto &o : obs)
    if (o.id == id) return &o;
  return nullptr;
}

void TestRotatedObservationFrame() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  config.prediction_obstacle_collision.obstacle_direction_source =
      ObstacleDirectionSource::kNative;
  // Spatial transform only; time alignment is covered separately.
  config.prediction_obstacle_processing.time_alignment_enabled = false;
  injector->internal()->set_config(config);
  WorldModelTask world_task(injector);
  PredictionObstacleProcessTask process(injector);
  InputSnapshot input;
  input.prediction.received = input.localization.received = true;
  input.prediction.last_receive_time_sec = 100;
  input.localization.last_receive_time_sec = 100.08;
  auto *loc = &input.localization_snapshot;
  loc->mutable_header()->set_timestamp_sec(100.08);
  loc->mutable_position()->set_x(10);
  loc->mutable_position()->set_y(20);
  loc->mutable_eular_angles()->set_x(M_PI / 2);
  loc->mutable_linear_velocity()->set_x(8);
  auto *batch = &input.prediction_snapshot;
  batch->mutable_header()->set_timestamp_sec(100);
  auto *origin = batch->mutable_localization_pose();
  // This unstamped field must not replace the timestamp-matched pose.
  origin->set_x(111);
  origin->set_y(-222);
  origin->set_theta(0.7);
  Add(batch, 42, 8, 3);
  auto *prediction = batch->mutable_prediction_obstacle(0);
  auto *obstacle = prediction->mutable_perception_obstacle();
  obstacle->set_heading(0.2);
  obstacle->mutable_acceleration()->set_x(2);
  obstacle->mutable_acceleration()->set_y(1);
  auto *contour = obstacle->add_polygon_point();
  contour->set_x(9);
  contour->set_y(4);
  auto *point = prediction->add_prediction_trajectory()
                    ->mutable_trajectory()
                    ->add_trajectory_point();
  point->mutable_path_point()->set_x(10);
  point->mutable_path_point()->set_y(5);
  point->mutable_path_point()->set_theta(0.3);
  point->set_relative_time(0.5);
  point->set_v(10);
  point->set_a(2);
  InputSnapshot seed;
  seed.localization.received = true;
  seed.localization.last_receive_time_sec = 100;
  auto *seed_loc = &seed.localization_snapshot;
  seed_loc->mutable_header()->set_timestamp_sec(100);
  seed_loc->mutable_position()->set_x(11);
  seed_loc->mutable_position()->set_y(18);
  seed_loc->mutable_eular_angles()->set_x(0);
  seed_loc->mutable_linear_velocity()->set_x(8);
  Frame seed_frame;
  seed_frame.Init(1, 100, seed);
  GuardianOutput output;
  world_task.Execute(&seed_frame, &output);
  process.Execute(&seed_frame, &output);
  Frame frame;
  frame.Init(2, 100.08, input);
  world_task.Execute(&frame, &output);
  process.Execute(&frame, &output);
  const auto *aligned = Find(frame.world_model().prediction_obstacles, 42);
  const auto *processed =
      Find(frame.world_model().processed_prediction_obstacles, 42);
  Check(aligned && processed, "rotated observation is processed");
  if (!aligned || !processed) return;
  Check(std::abs(aligned->x - 1) < 1e-9 && std::abs(aligned->y + 9) < 1e-9,
        "measurement-time localization aligns center to current ego");
  Check(std::abs(aligned->heading - (0.2 - M_PI / 2)) < 1e-9 &&
            std::abs(aligned->vx) < 1e-9 && std::abs(aligned->vy + 10) < 1e-9 &&
            std::abs(aligned->ax - 1) < 1e-9 &&
            std::abs(aligned->ay + 2) < 1e-9,
        "headings and vectors rotate without translation");
  Check(aligned->polygon_points.size() == 1 &&
            std::abs(aligned->polygon_points[0].x - 2) < 1e-9 &&
            std::abs(aligned->polygon_points[0].y + 10) < 1e-9,
        "contour uses same coordinate transform");
  const auto &future = aligned->prediction_trajectories[0].points[0];
  Check(
      std::abs(future.x - 3) < 1e-9 && std::abs(future.y + 11) < 1e-9 &&
          std::abs(future.theta - (0.3 - M_PI / 2)) < 1e-9 &&
          future.relative_time == 0.5 && future.v == 10 && future.a == 2,
      "upstream trajectory transforms spatially without motion extrapolation");
  Check(
      processed->history_ego_frame.size() == 1 &&
          std::abs(processed->history_ego_frame.back().x - aligned->x) < 1e-9 &&
          std::abs(processed->history_ego_frame.back().y - aligned->y) < 1e-9,
      "latest history and current center share frame without double rotation");
  const auto debug = BuildSafetyGuardianDebugFrame(1, frame, config, output);
  Check(debug.prediction_obstacles.size() == 1 &&
            std::abs(debug.prediction_obstacles[0].x - aligned->x) < 1e-9 &&
            std::abs(debug.prediction_obstacles[0].y - aligned->y) < 1e-9,
        "debug center uses same frame as processed geometry");
  process.Execute(&frame, &output);
  aligned = Find(frame.world_model().prediction_obstacles, 42);
  processed = Find(frame.world_model().processed_prediction_obstacles, 42);
  Check(aligned && processed && std::abs(aligned->x - 1) < 1e-9 &&
            std::abs(aligned->y + 9) < 1e-9 &&
            processed->history_ego_frame.size() == 1,
        "reprocessing neither transforms twice nor adds duplicate history");
  Check(frame.input_snapshot()
                .prediction_snapshot.prediction_obstacle(0)
                .perception_obstacle()
                .position()
                .x() == 8,
        "input measurement remains unchanged");

  // Older inputs without a coordinate origin use the existing timestamped
  // localization history, with exactly the same transform for body and history.
  input.prediction_snapshot.clear_localization_pose();
  loc->mutable_position()->set_x(0.8);
  loc->mutable_position()->set_y(0);
  loc->mutable_eular_angles()->set_x(0);
  loc->mutable_linear_velocity()->set_x(10);
  process.Reset();
  Frame fallback;
  fallback.Init(2, 100.08, input);
  world_task.Execute(&fallback, &output);
  process.Execute(&fallback, &output);
  processed = Find(fallback.world_model().processed_prediction_obstacles, 42);
  Check(processed && std::abs(processed->x - 7.2) < 1e-9 &&
            std::abs(processed->y - 3) < 1e-9 &&
            processed->history_ego_frame.size() == 1 &&
            std::abs(processed->history_ego_frame[0].x - processed->x) < 1e-9,
        "missing source pose falls back to timestamp-matched localization");
}
void TestFrame43HistoryPreserved() {
  // Road-test frame 43: prediction.localization_pose is asynchronously older
  // than its header. Replacing measurement-time localization with this pose
  // raises the two targets' longitudinal fit residuals to 0.69/0.65m.
  struct Sample {
    double t, ego_x, ego_y, ego_heading;
    double x_99286, y_99286, x_99613, y_99613;
    double message_x, message_y, message_heading;
  };
  const Sample samples[] = {
      {1792750310.20053, 2287.730737927552, -2489.968756767760, 2.291652403695,
       10.3288338477581, 3.42782842178866, 18.6097967382916, 3.39287479681832,
       2291.05436761612, -2493.77532340842, 2.2911288262249},
      {1792750310.33403, 2286.593408173360, -2488.671727776260, 2.292175981166,
       11.2602174000422, 3.41366178380822, 19.5266046506324, 3.37328292911421,
       2289.42423984988, -2491.90764303152, 2.29130339643435},
      {1792750310.48989, 2285.297727404285, -2487.191048304242, 2.292820008967,
       11.6703688332959, 3.41002518842052, 19.9697045617582, 3.35992088004652,
       2288.59328329354, -2490.95617470114, 2.29130339643435},
      {1792750310.58638, 2284.399691940698, -2486.168693159056, 2.293048699055,
       12.0455408930086, 3.39874845865032, 20.3524219137774, 3.32944851067652,
       2287.71221113292, -2489.94753337, 2.29165240369521},
      {1792750310.69287, 2283.545172437820, -2485.196997295040, 2.293048699055,
       13.1715369529985, 3.38469568470737, 21.3122653837166, 3.30591020786947,
       2285.99958828932, -2487.99540397489, 2.29235055137497},
      {1792750310.81019, 2282.565135871534, -2484.076028203330, 2.293344187352,
       13.7946136614457, 3.37140747642428, 21.7820791327118, 3.28814641868721,
       2285.20501233401, -2487.08572677368, 2.29269969179388},
      {1792750310.94048, 2281.485953635656, -2482.843751592483, 2.293612047501,
       14.1980587167439, 3.33637922630627, 22.1777868525971, 3.26987789389669,
       2284.30662348608, -2486.06387956937, 2.29287412884528},
      {1792750311.08189, 2280.213261358266, -2481.401473578503, 2.293119608912,
       14.5932870555073, 3.31952155938445, 22.6226800465523, 3.26242982628344,
       2283.49432714274, -2485.13919209989, 2.29304869905474},
  };
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  SafetyGuardianConfig config;
  config.prediction_obstacle_processing.fitted_min_dt_sec = 0.6;
  config.prediction_obstacle_collision.obstacle_trajectory_source =
      "history_fit";
  config.prediction_obstacle_collision.obstacle_direction_source =
      ObstacleDirectionSource::kFitted;
  injector->internal()->set_config(config);
  WorldModelTask world_task(injector);
  PredictionObstacleProcessTask process(injector);
  uint64_t sequence = 0;
  for (const auto &sample : samples) {
    InputSnapshot input;
    input.localization.received = input.prediction.received = true;
    input.localization.last_receive_time_sec = sample.t;
    input.prediction.last_receive_time_sec = sample.t;
    auto *loc = &input.localization_snapshot;
    loc->mutable_header()->set_timestamp_sec(sample.t);
    loc->mutable_position()->set_x(sample.ego_x);
    loc->mutable_position()->set_y(sample.ego_y);
    loc->mutable_eular_angles()->set_x(sample.ego_heading);
    loc->mutable_linear_velocity()->set_x(12.8);
    auto *batch = &input.prediction_snapshot;
    batch->mutable_header()->set_timestamp_sec(sample.t);
    auto *pose = batch->mutable_localization_pose();
    pose->set_x(sample.message_x);
    pose->set_y(sample.message_y);
    pose->set_theta(sample.message_heading);
    Add(batch, 99286, sample.x_99286, sample.y_99286);
    Add(batch, 99613, sample.x_99613, sample.y_99613);
    for (auto &prediction : *batch->mutable_prediction_obstacle()) {
      prediction.mutable_perception_obstacle()->mutable_velocity()->set_x(
          17.19);
    }
    Frame frame;
    frame.Init(++sequence, sample.t, input);
    GuardianOutput output;
    world_task.Execute(&frame, &output);
    process.Execute(&frame, &output);
    if (sequence != 8) continue;
    for (const auto &obstacle :
         frame.world_model().processed_prediction_obstacles) {
      Check(obstacle.has_fitted_direction && obstacle.history_motion_valid &&
                obstacle.history_speed_mps > 15 &&
                obstacle.history_speed_mps < 20 &&
                obstacle.history_fit_residual_m < 0.3,
            "frame 43 retains valid historical motion despite stale message "
            "pose");
      Check(obstacle.collision_prediction_source == "history_xy",
            "frame 43 keeps history-fit collision trajectory");
    }
  }
}
// Replay frame 684: the same 14.7 m/s measurement was reused one cycle later.
// Pose alignment alone moved it back by ego travel (1.5 m) and made a parallel
// adjacent truck look like a close front target.
InputSnapshot MakeAlignmentInput(double loc_time, double ego_x,
                                 double prediction_time) {
  InputSnapshot input;
  input.prediction.received = input.localization.received = true;
  input.prediction.last_receive_time_sec = prediction_time;
  input.localization.last_receive_time_sec = loc_time;
  auto *loc = &input.localization_snapshot;
  loc->mutable_header()->set_timestamp_sec(loc_time);
  loc->mutable_position()->set_x(ego_x);
  loc->mutable_position()->set_y(0);
  loc->mutable_eular_angles()->set_x(0);
  loc->mutable_linear_velocity()->set_x(15);
  auto *batch = &input.prediction_snapshot;
  batch->mutable_header()->set_timestamp_sec(prediction_time);
  Add(batch, 42, 16.4, 3.6);
  auto *moving = batch->mutable_prediction_obstacle(0);
  moving->mutable_perception_obstacle()->mutable_velocity()->set_x(14.7);
  auto *contour = moving->mutable_perception_obstacle()->add_polygon_point();
  contour->set_x(10);
  contour->set_y(2.2);
  auto *trajectory = moving->add_prediction_trajectory()->mutable_trajectory();
  for (int k = 0; k <= 2; ++k) {
    auto *point = trajectory->add_trajectory_point();
    point->mutable_path_point()->set_x(16.4 + 7.35 * k);
    point->mutable_path_point()->set_y(3.6 - 0.1 * k);
    point->set_relative_time(0.5 * k);
    point->set_v(14.7);
  }
  Add(batch, 43, 30, -3.6);
  batch->mutable_prediction_obstacle(1)
      ->mutable_perception_obstacle()
      ->mutable_velocity()
      ->set_x(0.3);
  return input;
}

void TestTimeAlignmentAdvancesMotion() {
  for (bool enabled : {true, false}) {
    auto injector = std::make_shared<DependencyInjector>();
    injector->internal()->Init();
    SafetyGuardianConfig config;
    config.prediction_obstacle_collision.obstacle_direction_source =
        ObstacleDirectionSource::kNative;
    config.prediction_obstacle_processing.time_alignment_enabled = enabled;
    injector->internal()->set_config(config);
    WorldModelTask world_task(injector);
    PredictionObstacleProcessTask process(injector);
    GuardianOutput output;
    Frame seed;
    seed.Init(1, 100.0, MakeAlignmentInput(100.0, 0.0, 100.0));
    world_task.Execute(&seed, &output);
    process.Execute(&seed, &output);
    // Reused measurement: localization is 0.1 s newer, ego moved 1.5 m.
    Frame frame;
    frame.Init(2, 100.1, MakeAlignmentInput(100.1, 1.5, 100.0));
    world_task.Execute(&frame, &output);
    process.Execute(&frame, &output);
    const auto *moving = Find(frame.world_model().prediction_obstacles, 42);
    const auto *slow = Find(frame.world_model().prediction_obstacles, 43);
    const auto *processed =
        Find(frame.world_model().processed_prediction_obstacles, 42);
    Check(moving && slow && processed, "time alignment targets are processed");
    if (!moving || !slow || !processed) continue;
    if (!enabled) {
      Check(std::abs(moving->x - 14.9) < 1e-9 &&
                moving->time_alignment_dt_sec == 0.0,
            "disabled alignment keeps the pose-only position");
      continue;
    }
    Check(std::abs(moving->x - 16.37) < 1e-9 &&
              std::abs(moving->y - 3.6) < 1e-9 &&
              std::abs(moving->time_alignment_dt_sec - 0.1) < 1e-9,
          "reused measurement advances by its own motion over the latency");
    Check(moving->polygon_points.size() == 1 &&
              std::abs(moving->polygon_points[0].x - 9.97) < 1e-9 &&
              std::abs(moving->polygon_points[0].y - 2.2) < 1e-9,
          "contour moves with the center");
    const auto &points = moving->prediction_trajectories[0].points;
    Check(points.size() == 3 && points[0].relative_time == 0.0 &&
              std::abs(points[0].x - 16.37) < 1e-9 &&
              std::abs(points[0].y - 3.58) < 1e-9 &&
              std::abs(points[1].relative_time - 0.4) < 1e-9 &&
              std::abs(points[2].relative_time - 0.9) < 1e-9 &&
              std::abs(points[2].x - 29.6) < 1e-9,
          "prediction times shift with t=0 interpolated, poses unchanged");
    Check(std::abs(slow->x - 28.5) < 1e-9 && slow->time_alignment_dt_sec == 0.0,
          "slow target below 0.5 m/s is not advanced");
    Check(!processed->history_ego_frame.empty() &&
              std::abs(processed->history_ego_frame.back().x - 14.9) < 1e-9,
          "history keeps the measured pose at measurement time");
    process.Execute(&frame, &output);
    moving = Find(frame.world_model().prediction_obstacles, 42);
    Check(moving && std::abs(moving->x - 16.37) < 1e-9,
          "reprocessing does not advance twice");
  }
  WorldModelObstacle obstacle;
  obstacle.x = 1.0;
  obstacle.vx = 10.0;
  Check(!AdvancePredictionObstacleTime(0.0, &obstacle) &&
            !AdvancePredictionObstacleTime(-0.1, &obstacle) &&
            obstacle.x == 1.0 && obstacle.time_alignment_dt_sec == 0.0,
        "non-positive latency leaves the obstacle unchanged");
}
}  // namespace
int main() {
  TestRotatedObservationFrame();
  TestFrame43HistoryPreserved();
  TestTimeAlignmentAdvancesMotion();
  SafetyGuardianConfig config;
  config.virtual_scene.offset.enabled = true;
  config.virtual_scene.offset.y_offset = -3.75;
  config.virtual_scene.roi_offset.x_min = 0;
  config.virtual_scene.roi_offset.x_max = 80;
  config.virtual_scene.roi_offset.y_min = 0;
  config.virtual_scene.roi_offset.y_max = 5;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  WorldModelTask world_task(injector);
  PredictionObstacleProcessTask process(injector);
  for (int i = 0; i < 15; ++i) {
    const double measured = 100 + i * 0.1;
    const double generated = measured + 0.08;
    InputSnapshot input;
    input.prediction.received = input.localization.received = true;
    input.prediction.last_receive_time_sec = measured;
    input.localization.last_receive_time_sec = generated;
    input.prediction_snapshot.mutable_header()->set_timestamp_sec(measured);
    auto *source_pose = input.prediction_snapshot.mutable_localization_pose();
    source_pose->set_x(10 * (measured - 100));
    source_pose->set_y(0);
    source_pose->set_theta(0);
    Add(&input.prediction_snapshot, 42, 20, 2);
    auto *loc = &input.localization_snapshot;
    loc->mutable_header()->set_timestamp_sec(generated);
    loc->mutable_position()->set_x(10 * (generated - 100));
    loc->mutable_eular_angles()->set_x(0);
    loc->mutable_linear_velocity()->set_x(10);
    input.has_virtual_prediction = true;
    input.virtual_prediction_snapshot.mutable_header()->set_timestamp_sec(
        generated);
    auto *virtual_pose =
        input.virtual_prediction_snapshot.mutable_localization_pose();
    virtual_pose->set_x(10 * (generated - 100));
    virtual_pose->set_y(0);
    virtual_pose->set_theta(0);
    Add(&input.virtual_prediction_snapshot, 700001, 40, 2);
    input.virtual_prediction_measurement_times[700001] = generated;
    AppendLateralOffsetObstacles(config.virtual_scene, VirtualSceneEgoInput{},
                                 input.prediction_snapshot,
                                 &input.virtual_prediction_snapshot,
                                 &input.virtual_prediction_measurement_times);
    Check(input.virtual_prediction_measurement_times[800042] == measured,
          "offset retains source time alongside newer scene header");
    // Stale copy in an otherwise fresh generated batch must be dropped.
    Add(&input.virtual_prediction_snapshot, 900001, 50, 1);
    input.virtual_prediction_measurement_times[900001] = measured - 5;
    Frame frame;
    frame.Init(i + 1, generated, input);
    GuardianOutput output;
    Check(world_task.Execute(&frame, &output), "world model executes");
    Check(Find(frame.world_model().prediction_obstacles, 900001) == nullptr,
          "per-object freshness rejects stale copied measurement");
    Check(process.Execute(&frame, &output), "processing executes");
    const auto &obstacles = frame.world_model().processed_prediction_obstacles;
    const auto *real = Find(obstacles, 42);
    const auto *offset = Find(obstacles, 800042);
    const auto *scene = Find(obstacles, 700001);
    Check(real && offset && scene, "all three sources use common pipeline");
    if (!real || !offset || !scene) continue;
    Check(real->measurement_timestamp_sec == measured &&
              offset->measurement_timestamp_sec == measured &&
              scene->measurement_timestamp_sec == generated,
          "mixed measurement times retained");
    Check(std::abs(real->x - offset->x) < 1e-12 &&
              std::abs(offset->y - real->y + 3.75) < 1e-12,
          "pure lateral geometry");
    // Ego and target both move at 10 m/s with a constant 20 m gap: the
    // 80 ms old measurement is advanced to the current ego pose time.
    Check(std::abs(real->x - 20.0) < 1e-9 && std::abs(scene->x - 40) < 1e-9,
          "real and copied targets advance from measurement time, spawned "
          "target uses own time");
    Check(std::abs(real->time_alignment_dt_sec - 0.08) < 1e-9 &&
              scene->time_alignment_dt_sec == 0.0,
          "time alignment covers only the measurement latency");
    Check(
        !real->history_ego_frame.empty() &&
            std::abs(real->history_ego_frame.back().x - 19.2) < 1e-9 &&
            std::abs(offset->history_ego_frame.back().x - 19.2) < 1e-9,
        "delayed measurements keep the measured pose in history");
    if (i >= 6) {
      Check(real->has_fitted_direction && offset->has_fitted_direction &&
                scene->has_fitted_direction,
            "all sources fit valid aligned histories");
      Check(std::abs(real->history_timestamp_sec - measured) < 1e-9 &&
                std::abs(offset->history_timestamp_sec - measured) < 1e-9 &&
                std::abs(scene->history_timestamp_sec - generated) < 1e-9,
            "history uses own measurement time");
      Check(std::abs(real->fitted_heading - offset->fitted_heading) < 1e-8,
            "straight-road offset and original fitted direction agree");
    }
    if (i == 7) {
      Frame empty_frame;
      empty_frame.Init(100, generated + 0.01, input);
      Check(process.Execute(&empty_frame, &output), "empty frame executes");
    }
    if (i == 8) {
      Check(real->history_ego_frame.size() >= 8,
            "one empty frame preserves accumulated history");
    }
  }
  InputSnapshot future_input;
  future_input.prediction_snapshot.mutable_header()->set_timestamp_sec(200.2);
  Add(&future_input.prediction_snapshot, 42, 20, 2);
  GuardianOutput future_output;
  Frame accepted;
  accepted.Init(200, 200.0, future_input);
  world_task.Execute(&accepted, &future_output);
  Check(Find(accepted.world_model().prediction_obstacles, 42) != nullptr,
        "measurement 200ms ahead accepted by default");
  Frame rejected;
  rejected.Init(201, 199.69, future_input);
  world_task.Execute(&rejected, &future_output);
  Check(Find(rejected.world_model().prediction_obstacles, 42) == nullptr,
        "measurement more than 500ms ahead rejected");
  if (!failures) std::cout << "prediction measurement time tests passed\n";
  return failures ? 1 : 0;
}
