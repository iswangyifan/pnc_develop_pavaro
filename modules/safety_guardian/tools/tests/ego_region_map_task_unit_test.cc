/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/guardian/guardian_output.h"
#include "tasks/builders/ego_region_map_task.h"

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

std::shared_ptr<DependencyInjector> MakeInjector() {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(SafetyGuardianConfig{});
  return injector;
}

WorldModelHistoryPoint MakeHistoryPoint(double x, double y, double theta,
                                        double s) {
  WorldModelHistoryPoint point;
  point.x = x;
  point.y = y;
  point.theta = theta;
  point.s = s;
  point.v = 5.0;
  return point;
}

void TestRearCorridorIsPavedInLocFrame() {
  EgoRegionMapTask task(MakeInjector());
  ExpectTrue(task.Init(), "region map init");

  Frame frame;
  frame.Init(1, 1.0, InputSnapshot{});
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.loc_x = 0.0;
  ego->state.loc_y = 0.0;
  ego->state.loc_heading = 0.0;
  ego->state.world_x = -1721.5;
  ego->state.world_y = -286.84;
  ego->state.world_heading = M_PI;
  ego->state.speed_mps = 5.0;

  auto* world_model = frame.mutable_world_model();
  world_model->has_ego_history_path = true;
  world_model->ego_history_path.valid = true;
  // World path along -x, current pose at the newest point.
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1671.5, -286.84, M_PI, 0.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1696.5, -286.84, M_PI, 25.0));
  world_model->ego_history_path.points.push_back(
      MakeHistoryPoint(-1721.5, -286.84, M_PI, 50.0));

  GuardianOutput output;
  ExpectTrue(task.Execute(&frame, &output), "region map execute");

  const auto& rear = frame.world_model().QueryEgoRegionMap().ego_rear_area;
  ExpectTrue(rear.size() >= 4U, "rear corridor should have a polygon");

  double min_x = 1.0e9;
  double max_x = -1.0e9;
  double min_y = 1.0e9;
  double max_y = -1.0e9;
  bool stays_in_loc = !rear.empty();
  for (const auto& point : rear) {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
    min_y = std::min(min_y, point.y);
    max_y = std::max(max_y, point.y);
    if (std::fabs(point.x) > 80.0 || std::fabs(point.y) > 20.0) {
      stays_in_loc = false;
    }
  }

  ExpectTrue(stays_in_loc,
             "rear corridor must be in loc, not world / UTM");
  ExpectTrue(min_x < -20.0, "rear corridor should extend behind ego");
  ExpectTrue(max_x < 20.0, "rear corridor should not stretch far ahead");
  ExpectTrue(min_y > -10.0 && max_y < 10.0,
             "rear corridor lateral extent should stay near ego lane");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestRearCorridorIsPavedInLocFrame();
  if (deepway::safety_guardian::g_failures > 0) {
    std::cerr << deepway::safety_guardian::g_failures << " test(s) failed"
              << std::endl;
    return 1;
  }
  std::cout << "ego_region_map_task_unit_test passed" << std::endl;
  return 0;
}
