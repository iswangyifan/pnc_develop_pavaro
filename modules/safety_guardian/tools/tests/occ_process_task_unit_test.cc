/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "tasks/builders/processing/occ_process_task.h"
#include "gtest/gtest.h"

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

void ExpectEqualSize(std::size_t actual, std::size_t expected,
                     const std::string& message) {
  if (actual != expected) {
    ++g_failures;
    std::cerr << "[FAILED] " << message << ": actual=" << actual
              << " expected=" << expected << std::endl;
  }
}

std::shared_ptr<DependencyInjector> MakeInjector(double static_speed_threshold) {
  SafetyGuardianConfig config;
  config.free_space.static_obstacle_speed_threshold_mps = static_speed_threshold;
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

WorldModelOccPolygon MakeOccPolygon(uint32_t id, double center_x,
                                    double speed_mps) {
  WorldModelOccPolygon polygon;
  polygon.id = id;
  polygon.has_id = true;
  polygon.source = "/perception/em/occ_polygons";
  polygon.has_velocity = true;
  polygon.vx = speed_mps;
  polygon.vy = 0.0;
  polygon.points.push_back(WorldModelOccPoint{center_x - 0.5, -0.5});
  polygon.points.push_back(WorldModelOccPoint{center_x + 0.5, -0.5});
  polygon.points.push_back(WorldModelOccPoint{center_x + 0.5, 0.5});
  polygon.points.push_back(WorldModelOccPoint{center_x - 0.5, 0.5});
  return polygon;
}

void TestClassifiesStaticAndDynamicOccPolygons() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_occ_polygons = true;
  world_model->occ_polygons.emplace_back(MakeOccPolygon(1, 0.0, 0.1));
  world_model->occ_polygons.emplace_back(MakeOccPolygon(2, 5.0, 0.2));
  world_model->occ_polygons.emplace_back(MakeOccPolygon(3, 10.0, 0.4));

  GuardianOutput output;
  OccProcessTask task(MakeInjector(0.2));
  ExpectTrue(task.Execute(&frame, &output), "OccProcessTask execute");

  ExpectEqualSize(world_model->QueryOccPolygons().size(), 3,
                  "raw occ polygons should remain unchanged");
  ExpectTrue(world_model->HasProcessedOccPolygons(),
             "processed occ polygons should be valid");
  ExpectEqualSize(world_model->QueryProcessedOccPolygons().size(), 3,
                  "all valid OCC polygons should be processed");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[0].id == 1 &&
                 world_model->QueryProcessedOccPolygons()[0].is_static,
             "slow occ polygon should be static");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[1].id == 2 &&
                 world_model->QueryProcessedOccPolygons()[1].is_static,
             "threshold-speed occ polygon should be static");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[2].id == 3 &&
                 !world_model->QueryProcessedOccPolygons()[2].is_static,
             "fast occ polygon should be dynamic");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[0].has_occ_source_index,
             "processed occ should preserve source index flag");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[0].occ_source_index == 0,
             "slow occ should preserve raw source index");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[1].occ_source_index == 1,
             "threshold-speed occ should preserve raw source index");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[2].occ_source_index == 2,
             "fast occ should preserve raw source index");
}

void TestClearsClassificationWhenNoOccInput() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_processed_occ_polygons = true;
  world_model->processed_occ_polygons.emplace_back(MakeOccPolygon(1, 0.0, 0.0));
  world_model->processed_occ_polygons.emplace_back(MakeOccPolygon(2, 5.0, 1.0));

  GuardianOutput output;
  OccProcessTask task(MakeInjector(0.2));
  ExpectTrue(task.Execute(&frame, &output),
             "OccProcessTask execute without occ input");
  ExpectTrue(!world_model->HasProcessedOccPolygons(),
             "processed occ should be cleared");
  ExpectEqualSize(world_model->processed_occ_polygons.size(), 0,
                  "processed occ vector should be empty");
}

void TestFiltersInvalidOccGeometry() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_occ_polygons = true;
  world_model->occ_polygons.emplace_back(MakeOccPolygon(1, 0.0, 0.0));

  WorldModelOccPolygon too_few_points;
  too_few_points.id = 2;
  too_few_points.has_id = true;
  too_few_points.points.push_back(WorldModelOccPoint{0.0, 0.0});
  too_few_points.points.push_back(WorldModelOccPoint{1.0, 0.0});
  world_model->occ_polygons.emplace_back(too_few_points);

  WorldModelOccPolygon non_finite = MakeOccPolygon(3, 5.0, 0.0);
  non_finite.points.front().x = std::numeric_limits<double>::quiet_NaN();
  world_model->occ_polygons.emplace_back(non_finite);

  WorldModelOccPolygon zero_area;
  zero_area.id = 4;
  zero_area.has_id = true;
  zero_area.points.push_back(WorldModelOccPoint{0.0, 0.0});
  zero_area.points.push_back(WorldModelOccPoint{1.0, 0.0});
  zero_area.points.push_back(WorldModelOccPoint{2.0, 0.0});
  world_model->occ_polygons.emplace_back(zero_area);

  GuardianOutput output;
  OccProcessTask task(MakeInjector(0.2));
  ExpectTrue(task.Execute(&frame, &output),
             "OccProcessTask execute with invalid geometry");
  ExpectEqualSize(world_model->QueryOccPolygons().size(), 4,
                  "raw OCC polygons should remain unchanged");
  ExpectEqualSize(world_model->QueryProcessedOccPolygons().size(), 1,
                  "only valid OCC polygon should be processed");
  ExpectTrue(world_model->QueryProcessedOccPolygons().front().id == 1 &&
                 world_model->QueryProcessedOccPolygons().front().is_static,
             "valid processed OCC should keep id and is_static");
  ExpectEqualSize(world_model->issues.size(), 3,
                  "invalid OCC polygons should create model issues");
}

void TestKeepsOccGuardrailPolyline() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_occ_polygons = true;

  WorldModelOccPolygon guardrail;
  guardrail.id = 100;
  guardrail.has_id = true;
  guardrail.type = 3;
  guardrail.sub_type = 28;
  guardrail.points.push_back(WorldModelOccPoint{-5.0, 1.2});
  guardrail.points.push_back(WorldModelOccPoint{5.0, 1.2});
  world_model->occ_polygons.emplace_back(guardrail);

  WorldModelOccPolygon collinear_guardrail = guardrail;
  collinear_guardrail.points.push_back(WorldModelOccPoint{0.0, 1.2});
  world_model->occ_polygons.emplace_back(collinear_guardrail);

  WorldModelOccPolygon short_guardrail = guardrail;
  short_guardrail.points.clear();
  short_guardrail.points.push_back(WorldModelOccPoint{0.0, 1.2});
  world_model->occ_polygons.emplace_back(short_guardrail);

  WorldModelOccPolygon non_guardrail_line = guardrail;
  non_guardrail_line.id = 7;
  non_guardrail_line.type = 0;
  non_guardrail_line.sub_type = 0;
  world_model->occ_polygons.emplace_back(non_guardrail_line);

  GuardianOutput output;
  OccProcessTask task(MakeInjector(0.2));
  ExpectTrue(task.Execute(&frame, &output),
             "OccProcessTask execute with guardrail");
  ExpectEqualSize(world_model->QueryProcessedOccPolygons().size(), 2,
                  "guardrail polylines should survive the area filter");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[0].type == 3 &&
                 world_model->QueryProcessedOccPolygons()[0].sub_type == 28,
             "processed guardrail should keep barrier type/subtype");
  ExpectTrue(world_model->QueryProcessedOccPolygons()[1].type == 3 &&
                 world_model->QueryProcessedOccPolygons()[1].sub_type == 28,
             "degenerate-area guardrail should also be kept");
}

void TestKeepsVirtualOccMixedWithReal() {
  Frame frame;
  frame.Init(1, 0.0, InputSnapshot{});
  auto* world_model = frame.mutable_world_model();
  world_model->has_occ_polygons = true;
  world_model->occ_polygons.emplace_back(MakeOccPolygon(42, 1.5, 0.0));
  auto virtual_occ = MakeOccPolygon(900002, 25.0, 0.0);
  virtual_occ.is_virtual = true;
  virtual_occ.source = "/pnc/virtual_scene/occ";
  world_model->occ_polygons.emplace_back(virtual_occ);

  GuardianOutput output;
  OccProcessTask task(MakeInjector(0.2));
  ExpectTrue(task.Execute(&frame, &output),
             "OccProcessTask virtual mix execute");
  ExpectEqualSize(world_model->QueryProcessedOccPolygons().size(), 2,
                  "virtual OCC should enter processed with real polygons");
  bool kept_virtual = false;
  bool kept_real = false;
  for (const auto& polygon : world_model->QueryProcessedOccPolygons()) {
    if (polygon.id == 900002) {
      kept_virtual = polygon.is_virtual &&
                     polygon.source == "/pnc/virtual_scene/occ";
    }
    if (polygon.id == 42) {
      kept_real = !polygon.is_virtual;
    }
  }
  ExpectTrue(kept_virtual && kept_real,
             "processed OCC should keep virtual flag and real polygon");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(occ_process_task_unit_test, TestClassifiesStaticAndDynamicOccPolygons) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestClassifiesStaticAndDynamicOccPolygons();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(occ_process_task_unit_test, TestClearsClassificationWhenNoOccInput) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestClearsClassificationWhenNoOccInput();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(occ_process_task_unit_test, TestFiltersInvalidOccGeometry) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFiltersInvalidOccGeometry();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(occ_process_task_unit_test, TestKeepsOccGuardrailPolyline) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKeepsOccGuardrailPolyline();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(occ_process_task_unit_test, TestKeepsVirtualOccMixedWithReal) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestKeepsVirtualOccMixedWithReal();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

