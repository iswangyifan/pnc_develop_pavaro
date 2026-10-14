/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <memory>

#include "common/frame/frame.h"
#include "tasks/builders/world_model_task.h"
#include "tasks/builders/processing/prediction_obstacle_process_task.h"
#include "virtual_scene/virtual_scene_offset.h"

using namespace deepway::safety_guardian;
namespace pnc = deepway::pnc;
namespace {
int failures = 0;
void Check(bool valid, const char* message) {
  if (!valid) { ++failures; std::cerr << message << '\n'; }
}
void Add(pnc::PredictionObstacles* batch, int id, double x, double y) {
  auto* prediction = batch->add_prediction_obstacle();
  auto* p = prediction->mutable_perception_obstacle();
  p->set_id(id); p->set_length(4); p->set_width(2);
  p->set_fusion_state(32); p->set_is_debug_obstacle(1);
  p->mutable_position()->set_x(x); p->mutable_position()->set_y(y);
  p->mutable_velocity()->set_x(10);
}
const WorldModelObstacle* Find(const std::vector<WorldModelObstacle>& obs, unsigned id) {
  for (const auto& o : obs) if (o.id == id) return &o;
  return nullptr;
}
}  // namespace
int main() {
  SafetyGuardianConfig config;
  config.virtual_scene.offset.enabled = true;
  config.virtual_scene.offset.y_offset = -3.75;
  config.virtual_scene.roi_offset.x_min = 0;
  config.virtual_scene.roi_offset.x_max = 80;
  config.virtual_scene.roi_offset.y_min = 0;
  config.virtual_scene.roi_offset.y_max = 5;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init(); injector->internal()->set_config(config);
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
    Add(&input.prediction_snapshot, 42, 20, 2);
    auto* loc = &input.localization_snapshot;
    loc->mutable_header()->set_timestamp_sec(generated);
    loc->mutable_position()->set_x(10 * (generated - 100));
    loc->mutable_eular_angles()->set_x(0);
    loc->mutable_linear_velocity()->set_x(10);
    input.has_virtual_prediction = true;
    input.virtual_prediction_snapshot.mutable_header()->set_timestamp_sec(generated);
    Add(&input.virtual_prediction_snapshot, 700001, 40, 2);
    input.virtual_prediction_measurement_times[700001] = generated;
    AppendLateralOffsetObstacles(config.virtual_scene, VirtualSceneEgoInput{},
        input.prediction_snapshot, &input.virtual_prediction_snapshot,
        &input.virtual_prediction_measurement_times);
    Check(input.virtual_prediction_measurement_times[800042] == measured,
          "offset retains source time alongside newer scene header");
    // Stale copy in an otherwise fresh generated batch must be dropped.
    Add(&input.virtual_prediction_snapshot, 900001, 50, 1);
    input.virtual_prediction_measurement_times[900001] = measured - 5;
    Frame frame; frame.Init(i + 1, generated, input);
    GuardianOutput output;
    Check(world_task.Execute(&frame, &output), "world model executes");
    Check(Find(frame.world_model().prediction_obstacles, 900001) == nullptr,
          "per-object freshness rejects stale copied measurement");
    Check(process.Execute(&frame, &output), "processing executes");
    const auto& obstacles = frame.world_model().processed_prediction_obstacles;
    const auto* real = Find(obstacles, 42);
    const auto* offset = Find(obstacles, 800042);
    const auto* scene = Find(obstacles, 700001);
    Check(real && offset && scene, "all three sources use common pipeline");
    if (!real || !offset || !scene) continue;
    Check(real->measurement_timestamp_sec == measured &&
          offset->measurement_timestamp_sec == measured &&
          scene->measurement_timestamp_sec == generated, "mixed measurement times retained");
    Check(std::abs(real->x - offset->x) < 1e-12 &&
          std::abs(offset->y - real->y + 3.75) < 1e-12, "pure lateral geometry");
    if (i >= 6) {
      Check(real->has_fitted_direction && offset->has_fitted_direction &&
            scene->has_fitted_direction, "all sources fit valid aligned histories");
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
