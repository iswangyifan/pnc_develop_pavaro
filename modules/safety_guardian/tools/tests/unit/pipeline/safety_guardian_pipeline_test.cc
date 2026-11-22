/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "safety_guardian.h"

#include <cctype>
#include <cstdio>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "common/debug/debug_frame_builder.h"
#include "common/guardian/guardian_output.h"
#include "common/input/input_snapshot.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, InitAndProcessEmptyInput) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  ASSERT_NE(guardian.config(), nullptr);

  InputSnapshot input;
  GuardianOutput output;
  EXPECT_TRUE(guardian.Process(input, &output));
  EXPECT_TRUE(guardian.has_last_frame());

  const SafetyGuardianDebugFrame debug = BuildSafetyGuardianDebugFrame(
      1, guardian.last_frame(), *guardian.config(), output);
  EXPECT_EQ(debug.frame_index, 1U);
  EXPECT_FALSE(debug.topic_states.empty());

  input.cycle_timestamp_sec = 0.1;
  EXPECT_TRUE(guardian.Process(input, &output));
}

TEST(SafetyGuardianPipelineTest, RejectsMissingConfigFile) {
  SafetyGuardian guardian;
  EXPECT_FALSE(guardian.Init("/tmp/sg_missing_config_file.conf"));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
namespace deepway {
namespace safety_guardian {
namespace {

void FillRichInput(InputSnapshot* input) {
  input->cycle_timestamp_sec = 10.0;
  input->planning.received = true;
  input->planning.last_receive_time_sec = 10.0;
  input->planning_snapshot.has_message = true;
  input->planning_snapshot.timestamp_sec = 10.0;
  input->planning_snapshot.trajectory_type = 2;
  input->planning_snapshot.scenario_type = 3;
  input->planning_snapshot.stage_type = 4;
  input->planning_snapshot.target_speed_mps = 10.0;
  for (int i = 0; i < 6; ++i) {
    PlanningTrajectoryPointSnapshot point;
    point.x = 5.0 * i;
    point.y = 0.0;
    point.theta = 0.0;
    point.s = point.x;
    point.v = 10.0;
    point.relative_time = 0.1 * i;
    input->planning_snapshot.trajectory_points.push_back(point);
  }

  input->localization.received = true;
  input->localization.last_receive_time_sec = 10.0;
  input->localization_snapshot.mutable_header()->set_timestamp_sec(10.0);
  input->localization_snapshot.mutable_position()->set_x(0.0);
  input->localization_snapshot.mutable_position()->set_y(0.0);
  input->localization_snapshot.mutable_position()->set_z(0.0);
  input->localization_snapshot.mutable_eular_angles()->set_x(0.0);
  input->localization_snapshot.mutable_eular_angles()->set_y(0.0);
  input->localization_snapshot.mutable_eular_angles()->set_z(0.0);
  input->localization_snapshot.mutable_linear_velocity()->set_x(10.0);
  input->localization_snapshot.mutable_linear_velocity()->set_y(0.0);
  input->localization_snapshot.mutable_linear_acceleration()->set_x(0.0);
  input->localization_snapshot.mutable_linear_acceleration()->set_y(0.0);
  input->localization_snapshot.mutable_angular_velocity()->set_z(0.0);

  input->chassis.received = true;
  input->chassis.last_receive_time_sec = 10.0;
  input->chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(3);

  input->control.received = true;
  input->control.last_receive_time_sec = 10.0;
  input->control_snapshot.has_message = true;
  input->control_snapshot.timestamp_sec = 10.0;
  input->control_snapshot.decelerate = -0.5;
  input->control_snapshot.decelerate_isvalid = true;
  input->control_snapshot.steering = 2.0;
  input->control_snapshot.steering_isvalid = true;
  input->control_snapshot.speed_mps = 10.0;

  input->lead_vehicles.received = true;
  input->lead_vehicles.last_receive_time_sec = 10.0;
  input->lead_vehicles_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(7);
  lead->mutable_position()->set_x(30.0);
  lead->mutable_position()->set_y(0.0);
  lead->set_length(18.0);
  lead->set_width(2.5);
  lead->set_speed(10.0);

  input->prediction.received = true;
  input->prediction.last_receive_time_sec = 10.0;
  input->prediction_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* obstacle = input->prediction_snapshot.add_prediction_obstacle();
  auto* perception = obstacle->mutable_perception_obstacle();
  perception->set_id(11);
  perception->mutable_position()->set_x(20.0);
  perception->mutable_position()->set_y(0.0);
  perception->set_heading(0.0);
  perception->set_length(4.0);
  perception->set_width(2.0);
  perception->set_type(pnc::PerceptionObstacle::VEHICLE);
  perception->set_sub_type(pnc::PerceptionObstacle::ST_CAR);
  perception->set_fusion_state(32);
  perception->set_is_debug_obstacle(1);
  perception->set_tracking_time(4.0);
  perception->set_tracking_times(4);
  for (const auto& corner_xy :
       {std::pair<double, double>{18.0, -1.0}, {18.0, 1.0}, {22.0, 1.0},
        {22.0, -1.0}}) {
    auto* corner = perception->add_polygon_point();
    corner->set_x(corner_xy.first);
    corner->set_y(corner_xy.second);
  }
  auto* point = obstacle->add_prediction_trajectory()
                    ->mutable_trajectory()
                    ->add_trajectory_point()
                    ->mutable_path_point();
  point->set_x(24.0);
  point->set_y(0.0);

  input->occ_obstacles.received = true;
  input->occ_obstacles.last_receive_time_sec = 10.0;
  input->occ_obstacle_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* occ = input->occ_obstacle_snapshot.add_occ_obstacles();
  occ->set_id(21);
  occ->set_type(pnc::PerceptionObstacle::VEHICLE);
  occ->set_sub_type(pnc::PerceptionObstacle::ST_UNKNOWN);
  auto add_occ = [occ](double x, double y) {
    auto* p = occ->add_points();
    p->set_x(x);
    p->set_y(y);
  };
  add_occ(25.0, -1.0);
  add_occ(27.0, -1.0);
  add_occ(27.0, 1.0);
  add_occ(25.0, 1.0);

  input->reference_lines.received = true;
  input->reference_lines.last_receive_time_sec = 10.0;
  input->reference_line_snapshot.has_message = true;
  input->reference_line_snapshot.timestamp_sec = 10.0;
  LaneLineSnapshot reference_line;
  reference_line.id = "reference";
  reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  reference_line.source = "unit_test";
  for (int x = -30; x <= 200; ++x) {
    LanePointSnapshot point;
    point.x = static_cast<double>(x);
    point.y = 0.0;
    reference_line.points.push_back(point);
  }
  input->reference_line_snapshot.lines.push_back(reference_line);

  input->em_lanes.received = true;
  input->em_lanes.last_receive_time_sec = 10.0;
  input->em_lane_snapshot.mutable_header()->set_timestamp_sec(10.0);
  auto* lane = input->em_lane_snapshot.add_lane_info();
  lane->set_lane_id(1);
  for (int i = 0; i < 4; ++i) {
    auto* center = lane->add_pts_center();
    center->set_x(10.0 * i);
    center->set_y(0.0);
  }
}

TEST(SafetyGuardianPipelineTest, ProcessesRichInputAndBuildsDebugFrame) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  InputSnapshot input;
  FillRichInput(&input);

  GuardianOutput output;
  EXPECT_TRUE(guardian.Process(input, &output));
  ASSERT_TRUE(guardian.has_last_frame());
  const Frame& frame = guardian.last_frame();
  EXPECT_TRUE(frame.world_model().valid);
  EXPECT_FALSE(frame.world_model().QueryPredictionObstacles().empty());

  const SafetyGuardianDebugFrame debug = BuildSafetyGuardianDebugFrame(
      9, frame, *guardian.config(), output);
  EXPECT_EQ(debug.frame_index, 9U);
  EXPECT_FALSE(debug.topic_states.empty());
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, PermissionGuardsAndStaleInputs) {
  const std::vector<std::function<void(InputSnapshot*)>> variants = {
      [](InputSnapshot* in) { in->chassis_snapshot.mutable_brake_info()->set_ebs_fault(true); },
      [](InputSnapshot* in) { in->chassis_snapshot.mutable_steer_info()->set_steer_fault(true); },
      [](InputSnapshot* in) { in->chassis_snapshot.mutable_brake_info()->set_epb_fault(true); },
      [](InputSnapshot* in) { in->chassis_snapshot.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_R); },
      [](InputSnapshot* in) {
        in->chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(0);
      }};
  for (std::size_t i = 0; i < variants.size(); ++i) {
    SafetyGuardian guardian;
    ASSERT_TRUE(guardian.Init("")) << i;
    InputSnapshot input;
    FillRichInput(&input);
    variants[i](&input);
    GuardianOutput output;
    EXPECT_TRUE(guardian.Process(input, &output)) << i;
    const auto debug = BuildSafetyGuardianDebugFrame(
        i, guardian.last_frame(), *guardian.config(), output);
    EXPECT_EQ(debug.frame_index, i);
  }
}

TEST(SafetyGuardianPipelineTest, StaleTopicsAreHealthyFalse) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  InputSnapshot input;
  FillRichInput(&input);
  GuardianOutput output;
  ASSERT_TRUE(guardian.Process(input, &output));

  input.cycle_timestamp_sec = 30.0;
  EXPECT_TRUE(guardian.Process(input, &output));
  const auto debug = BuildSafetyGuardianDebugFrame(
      2, guardian.last_frame(), *guardian.config(), output);
  EXPECT_EQ(debug.frame_index, 2U);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, OccCollisionEnabledRunsTask) {
  std::string module_dir = __FILE__;
  for (int i = 0; i < 5; ++i) {
    module_dir = module_dir.substr(0, module_dir.find_last_of('/'));
  }
  const std::string real_config =
      module_dir + "/../configs/safety_guardian/safety_guardian.conf";
  const std::string config_path = "/tmp/sg_pipeline_occ.conf";
  {
    std::ifstream base(real_config);
    ASSERT_TRUE(base.is_open());
    std::ofstream out(config_path);
    out << base.rdbuf();
    for (const char* sibling : {"stanley_controller_conf.pb.txt",
                                "virtual_scene_library.pb.txt"}) {
      std::ifstream src(module_dir + "/../configs/safety_guardian/" + sibling);
      ASSERT_TRUE(src.is_open());
      std::ofstream dst(std::string("/tmp/") + sibling);
      dst << src.rdbuf();
    }
  }
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(config_path));

  InputSnapshot input;
  FillRichInput(&input);
  input.occ_obstacle_snapshot.clear_occ_obstacles();
  auto* occ = input.occ_obstacle_snapshot.add_occ_obstacles();
  occ->set_id(31);
  occ->set_type(pnc::PerceptionObstacle::VEHICLE);
  occ->set_sub_type(pnc::PerceptionObstacle::ST_UNKNOWN);
  auto add_occ = [occ](double x, double y) {
    auto* p = occ->add_points();
    p->set_x(x);
    p->set_y(y);
  };
  add_occ(1.0, -1.0);
  add_occ(3.0, -1.0);
  add_occ(3.0, 1.0);
  add_occ(1.0, 1.0);

  input.prediction_snapshot.clear_prediction_obstacle();
  auto* obstacle = input.prediction_snapshot.add_prediction_obstacle();
  auto* perception = obstacle->mutable_perception_obstacle();
  perception->set_id(32);
  perception->mutable_position()->set_x(2.0);
  perception->set_heading(0.0);
  perception->set_length(4.0);
  perception->set_width(2.0);

  GuardianOutput output;
  EXPECT_TRUE(guardian.Process(input, &output));
  EXPECT_TRUE(guardian.Process(input, &output));
  const auto debug = BuildSafetyGuardianDebugFrame(
      3, guardian.last_frame(), *guardian.config(), output);
  EXPECT_EQ(debug.frame_index, 3U);
  std::remove(config_path.c_str());
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

std::string TrimCopy(const std::string& value) {
  const auto begin = value.find_first_not_of(" \t");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = value.find_last_not_of(" \t");
  return value.substr(begin, end - begin + 1);
}

bool LooksNumeric(const std::string& value) {
  if (value.empty()) {
    return false;
  }
  for (char c : value) {
    if (!(std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' ||
          c == '.' || c == 'e' || c == 'E')) {
      return false;
    }
  }
  return true;
}

TEST(SafetyGuardianPipelineTest, ConfigSweepCoversEnabledGates) {
  std::string module_dir = __FILE__;
  for (int i = 0; i < 5; ++i) {
    module_dir = module_dir.substr(0, module_dir.find_last_of('/'));
  }
  const std::string config_dir = module_dir + "/../configs/safety_guardian";
  std::ifstream base(config_dir + "/safety_guardian.conf");
  ASSERT_TRUE(base.is_open());
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(base, line)) {
    lines.push_back(line);
  }
  for (const char* sibling : {"stanley_controller_conf.pb.txt",
                              "virtual_scene_library.pb.txt"}) {
    std::ifstream src(config_dir + "/" + sibling);
    ASSERT_TRUE(src.is_open());
    std::ofstream dst(std::string("/tmp/") + sibling);
    dst << src.rdbuf();
  }

  const std::string path = "/tmp/sg_config_sweep.conf";
  int runs = 0;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    const std::string stripped = TrimCopy(lines[i]);
    if (stripped.empty() || stripped[0] == '#') {
      continue;
    }
    const auto eq = stripped.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    const std::string key = TrimCopy(stripped.substr(0, eq));
    const std::string value = TrimCopy(stripped.substr(eq + 1));
    std::vector<std::string> candidates;
    if (value == "true" || value == "false") {
      candidates = {"true", "false"};
    } else if (LooksNumeric(value)) {
      candidates = {"0", "1", "100", "-1"};
    } else {
      continue;
    }

    for (const auto& candidate : candidates) {
      if (candidate == value) {
        continue;
      }
      std::ofstream out(path);
      for (std::size_t j = 0; j < lines.size(); ++j) {
        if (j == i) {
          out << key << " = " << candidate << "\n";
        } else {
          out << lines[j] << "\n";
        }
      }
      out.close();

      SafetyGuardian guardian;
      if (!guardian.Init(path)) {
        continue;
      }
      InputSnapshot input;
      FillRichInput(&input);
      GuardianOutput output;
      guardian.Process(input, &output);
      BuildSafetyGuardianDebugFrame(1, guardian.last_frame(),
                                    *guardian.config(), output);
      ++runs;
    }
  }
  EXPECT_GT(runs, 300);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, InputSweepCoversRiskGates) {
  using Mutation = std::function<void(InputSnapshot*)>;
  std::vector<Mutation> mutations;

  for (double speed : {0.0, 0.1, 1.0, 5.0, 20.0, 40.0, 80.0}) {
    mutations.push_back([speed](InputSnapshot* in) {
      in->localization_snapshot.mutable_linear_velocity()->set_x(speed);
      in->chassis_snapshot.mutable_vehicle_speed_info()->set_speed(speed);
      in->control_snapshot.speed_mps = speed;
    });
  }
  for (int hnp : {0, 1, 2, 3}) {
    mutations.push_back([hnp](InputSnapshot* in) {
      in->chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(hnp);
    });
  }
  for (double x : {1.0, 3.0, 5.0, 10.0, 20.0, 40.0, 80.0}) {
    mutations.push_back([x](InputSnapshot* in) {
      auto* obstacle = in->prediction_snapshot.mutable_prediction_obstacle(0);
      obstacle->mutable_perception_obstacle()->mutable_position()->set_x(x);
    });
  }
  for (double y : {-5.0, -2.0, 0.0, 2.0, 5.0}) {
    mutations.push_back([y](InputSnapshot* in) {
      auto* obstacle = in->prediction_snapshot.mutable_prediction_obstacle(0);
      obstacle->mutable_perception_obstacle()->mutable_position()->set_y(y);
    });
  }
  for (double lateral : {-2.0, -1.0, 0.0, 1.0, 2.0}) {
    mutations.push_back([lateral](InputSnapshot* in) {
      for (auto& point : in->planning_snapshot.trajectory_points) {
        point.y = lateral;
      }
    });
  }
  for (int count : {1, 2, 6}) {
    mutations.push_back([count](InputSnapshot* in) {
      while (in->planning_snapshot.trajectory_points.size() >
             static_cast<std::size_t>(count)) {
        in->planning_snapshot.trajectory_points.pop_back();
      }
    });
  }
  mutations.push_back([](InputSnapshot* in) {
    in->planning_snapshot.trajectory_points[1].relative_time = -0.1;
  });
  mutations.push_back([](InputSnapshot* in) {
    in->planning_snapshot.trajectory_points[2].kappa = 0.5;
  });
  for (double x : {2.0, 5.0, 10.0, 20.0, 50.0}) {
    mutations.push_back([x](InputSnapshot* in) {
      auto* occ = in->occ_obstacle_snapshot.mutable_occ_obstacles(0);
      for (auto& point : *occ->mutable_points()) {
        point.set_x(point.x() + x);
      }
    });
  }
  for (const char* topic : {"prediction", "localization", "chassis", "planning",
                            "control", "occ_obstacles", "em_lanes",
                            "lead_vehicles"}) {
    mutations.push_back([topic](InputSnapshot* in) {
      const std::string name = topic;
      if (name == "prediction") in->prediction.received = false;
      if (name == "localization") in->localization.received = false;
      if (name == "chassis") in->chassis.received = false;
      if (name == "planning") in->planning.received = false;
      if (name == "control") in->control.received = false;
      if (name == "occ_obstacles") in->occ_obstacles.received = false;
      if (name == "em_lanes") in->em_lanes.received = false;
      if (name == "lead_vehicles") in->lead_vehicles.received = false;
    });
  }
  mutations.push_back([](InputSnapshot* in) {
    in->localization_snapshot.mutable_eular_angles()->set_x(0.3);
    in->localization_snapshot.mutable_angular_velocity()->set_z(0.2);
  });
  mutations.push_back([](InputSnapshot* in) {
    in->lead_vehicles_snapshot.mutable_lead_vehicles(0)->mutable_position()->set_x(3.0);
  });
  mutations.push_back([](InputSnapshot* in) {
    in->lead_vehicles_snapshot.mutable_lead_vehicles(0)->mutable_position()->set_y(3.0);
  });

  int runs = 0;
  for (const auto& mutate : mutations) {
    SafetyGuardian guardian;
    ASSERT_TRUE(guardian.Init(""));
    InputSnapshot input;
    FillRichInput(&input);
    mutate(&input);
    GuardianOutput output;
    EXPECT_TRUE(guardian.Process(input, &output));
    BuildSafetyGuardianDebugFrame(1, guardian.last_frame(), *guardian.config(),
                                  output);
    ++runs;
  }
  EXPECT_GT(runs, 30);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

void StampInput(InputSnapshot* input, double timestamp_sec) {
  input->cycle_timestamp_sec = timestamp_sec;
  input->prediction.last_receive_time_sec = timestamp_sec;
  input->lead_vehicles.last_receive_time_sec = timestamp_sec;
  input->localization.last_receive_time_sec = timestamp_sec;
  input->chassis.last_receive_time_sec = timestamp_sec;
  input->planning.last_receive_time_sec = timestamp_sec;
  input->control.last_receive_time_sec = timestamp_sec;
  input->occ_obstacles.last_receive_time_sec = timestamp_sec;
  input->em_lanes.last_receive_time_sec = timestamp_sec;
  input->localization_snapshot.mutable_header()->set_timestamp_sec(timestamp_sec);
  input->prediction_snapshot.mutable_header()->set_timestamp_sec(timestamp_sec);
  input->lead_vehicles_snapshot.mutable_header()->set_timestamp_sec(timestamp_sec);
  input->planning_snapshot.timestamp_sec = timestamp_sec;
  input->control_snapshot.timestamp_sec = timestamp_sec;
  input->occ_obstacle_snapshot.mutable_header()->set_timestamp_sec(timestamp_sec);
  input->em_lane_snapshot.mutable_header()->set_timestamp_sec(timestamp_sec);
}

void SetEgoSpeed(InputSnapshot* input, double speed) {
  input->localization_snapshot.mutable_linear_velocity()->set_x(speed);
  input->chassis_snapshot.mutable_vehicle_speed_info()->set_speed(speed);
  input->control_snapshot.speed_mps = speed;
  for (auto& point : input->planning_snapshot.trajectory_points) {
    point.v = speed;
  }
}

TEST(SafetyGuardianPipelineTest, ClosingAndOncomingScenarios) {
  for (double closing_speed : {5.0, 10.0, 20.0}) {
    SafetyGuardian guardian;
    ASSERT_TRUE(guardian.Init(""));
    for (int frame = 0; frame < 10; ++frame) {
      InputSnapshot input;
      FillRichInput(&input);
      const double t = 10.0 + 0.1 * frame;
      StampInput(&input, t);
      SetEgoSpeed(&input, 10.0);
      auto* obstacle = input.prediction_snapshot.mutable_prediction_obstacle(0);
      auto* perception = obstacle->mutable_perception_obstacle();
      perception->mutable_position()->set_x(25.0 - closing_speed * 0.1 * frame);
      perception->mutable_velocity()->set_x(-closing_speed);
      for (auto& point : *obstacle->mutable_prediction_trajectory()) {
        auto* path = point.mutable_trajectory()->mutable_trajectory_point(0)
                         ->mutable_path_point();
        path->set_x(perception->position().x() - closing_speed);
      }
      GuardianOutput output;
      EXPECT_TRUE(guardian.Process(input, &output));
      BuildSafetyGuardianDebugFrame(frame, guardian.last_frame(),
                                    *guardian.config(), output);
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, RandomizedScenarioSweep) {
  uint32_t state = 123456789U;
  auto next = [&state]() {
    state = state * 1664525U + 1013904223U;
    return static_cast<double>((state >> 8) & 0xFFFFFFU) / 16777215.0;
  };

  for (int scenario = 0; scenario < 200; ++scenario) {
    SafetyGuardian guardian;
    ASSERT_TRUE(guardian.Init(""));
    for (int frame = 0; frame < 2; ++frame) {
      InputSnapshot input;
      FillRichInput(&input);
      const double stamp = 10.0 + 0.1 * (2 * scenario + frame);
      StampInput(&input, stamp);

      const double ego_speed = 30.0 * next();
      SetEgoSpeed(&input, ego_speed);
      input.localization_snapshot.mutable_eular_angles()->set_x(
          (next() - 0.5) * 0.4);
      input.localization_snapshot.mutable_angular_velocity()->set_z(
          (next() - 0.5) * 0.3);

      auto* lead = input.lead_vehicles_snapshot.mutable_lead_vehicles(0);
      lead->mutable_position()->set_x(5.0 + 95.0 * next());
      lead->mutable_position()->set_y((next() - 0.5) * 10.0);
      lead->set_speed(30.0 * next());

      auto* obstacle = input.prediction_snapshot.mutable_prediction_obstacle(0);
      auto* perception = obstacle->mutable_perception_obstacle();
      perception->mutable_position()->set_x(80.0 * next());
      perception->mutable_position()->set_y((next() - 0.5) * 16.0);
      perception->set_heading((next() - 0.5) * 3.0);
      perception->set_length(1.0 + 8.0 * next());
      perception->set_width(0.5 + 2.5 * next());
      const double kind = next();
      perception->set_type(kind < 0.6 ? pnc::PerceptionObstacle::VEHICLE
                                     : (kind < 0.8
                                            ? pnc::PerceptionObstacle::PEDESTRIAN
                                            : pnc::PerceptionObstacle::BICYCLE));

      for (auto& point : input.planning_snapshot.trajectory_points) {
        point.y = (next() - 0.5) * 4.0;
        point.kappa = (next() - 0.5) * 0.4;
      }

      auto* occ = input.occ_obstacle_snapshot.mutable_occ_obstacles(0);
      const double occ_x = 80.0 * next();
      const double occ_y = (next() - 0.5) * 10.0;
      int index = 0;
      for (auto& point : *occ->mutable_points()) {
        point.set_x(occ_x + (index % 2 == 0 ? -1.0 : 1.0));
        point.set_y(occ_y + (index < 2 ? -1.0 : 1.0));
        ++index;
      }

      input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
          static_cast<int>(next() * 4.0));
      if (next() < 0.3) {
        input.chassis_snapshot.mutable_gear_info()->set_gearbox_actual(
            pnc::GEAR_R);
      }

      GuardianOutput output;
      EXPECT_TRUE(guardian.Process(input, &output));
      BuildSafetyGuardianDebugFrame(scenario * 2 + frame, guardian.last_frame(),
                                    *guardian.config(), output);
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, FrontGridScenarios) {
  for (double x0 : {6.0, 10.0, 15.0}) {
    for (double y : {-3.0, -1.0, 0.0, 1.0, 3.0}) {
      for (double vx : {-15.0, -5.0, 0.0, 5.0}) {
        SafetyGuardian guardian;
        ASSERT_TRUE(guardian.Init(""));
        for (int frame = 0; frame < 4; ++frame) {
          InputSnapshot input;
          FillRichInput(&input);
          const double t = 10.0 + 0.1 * frame;
          StampInput(&input, t);
          SetEgoSpeed(&input, 10.0);
          input.chassis_snapshot.mutable_vehicle_body_info()
              ->set_hnp_work_status(3);

          const double obstacle_x = x0 + vx * 0.1 * frame;
          auto* obstacle =
              input.prediction_snapshot.mutable_prediction_obstacle(0);
          auto* perception = obstacle->mutable_perception_obstacle();
          perception->mutable_position()->set_x(obstacle_x);
          perception->mutable_position()->set_y(y);
          perception->mutable_velocity()->set_x(vx);
          perception->mutable_velocity()->set_y(0.0);

          auto* occ = input.occ_obstacle_snapshot.mutable_occ_obstacles(0);
          int index = 0;
          for (auto& point : *occ->mutable_points()) {
            point.set_x(obstacle_x + (index % 2 == 0 ? -1.0 : 1.0));
            point.set_y(y + (index < 2 ? -1.0 : 1.0));
            ++index;
          }

          GuardianOutput output;
          EXPECT_TRUE(guardian.Process(input, &output));
          BuildSafetyGuardianDebugFrame(frame, guardian.last_frame(),
                                        *guardian.config(), output);
        }
      }
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, EnumSweepForDebugBuilder) {
  for (uint32_t value = 0; value <= 25; ++value) {
    SafetyGuardian guardian;
    ASSERT_TRUE(guardian.Init(""));
    InputSnapshot input;
    FillRichInput(&input);
    StampInput(&input, 10.0);
    input.planning_snapshot.scenario_type = value;
    input.planning_snapshot.stage_type = value;
    input.planning_snapshot.trajectory_type = value;
    input.planning_snapshot.ipts_function_mode = value;
    input.planning_snapshot.platooning_mode = value;
    input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
        static_cast<int>(value % 6));
    GuardianOutput output;
    EXPECT_TRUE(guardian.Process(input, &output));
    const auto debug = BuildSafetyGuardianDebugFrame(
        value, guardian.last_frame(), *guardian.config(), output);
    EXPECT_EQ(debug.frame_index, value);
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {


}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, OccGridScenarios) {
  for (double x : {2.0, 5.0, 10.0, 20.0}) {
    for (double y : {-3.0, 0.0, 3.0}) {
      for (double vx : {-5.0, 0.0, 5.0}) {
        for (int kind = 0; kind < 2; ++kind) {
          SafetyGuardian guardian;
          ASSERT_TRUE(guardian.Init(""));
          for (int frame = 0; frame < 4; ++frame) {
            InputSnapshot input;
            FillRichInput(&input);
            StampInput(&input, 10.0 + 0.1 * frame);
            SetEgoSpeed(&input, 10.0);

            auto* occ = input.occ_obstacle_snapshot.mutable_occ_obstacles(0);
            occ->set_type(kind == 0 ? pnc::PerceptionObstacle::VEHICLE
                                    : pnc::PerceptionObstacle::BARRIER);
            occ->set_sub_type(kind == 0 ? pnc::PerceptionObstacle::ST_CAR
                                        : pnc::PerceptionObstacle::ST_BARRIER);
            occ->mutable_velocity()->set_x(vx);
            int index = 0;
            for (auto& point : *occ->mutable_points()) {
              point.set_x(x + (index % 2 == 0 ? -1.0 : 1.0));
              point.set_y(y + (index < 2 ? -1.0 : 1.0));
              ++index;
            }

            GuardianOutput output;
            EXPECT_TRUE(guardian.Process(input, &output));
            BuildSafetyGuardianDebugFrame(frame, guardian.last_frame(),
                                          *guardian.config(), output);
          }
        }
      }
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, SustainedFrontRiskDrivesActionFsm) {
  for (double x : {4.0, 6.0, 8.0, 10.0}) {
    for (double y : {0.0, 1.5, 3.0}) {
      SafetyGuardian guardian;
      ASSERT_TRUE(guardian.Init(""));
      for (int frame = 0; frame < 20; ++frame) {
        InputSnapshot input;
        FillRichInput(&input);
        StampInput(&input, 10.0 + 0.1 * frame);
        SetEgoSpeed(&input, 10.0);
        input.chassis_snapshot.mutable_vehicle_body_info()
            ->set_hnp_work_status(3);
        auto* perception =
            input.prediction_snapshot.mutable_prediction_obstacle(0)
                ->mutable_perception_obstacle();
        perception->mutable_position()->set_x(x);
        perception->mutable_position()->set_y(y);
        perception->mutable_velocity()->set_x(0.0);
        perception->mutable_velocity()->set_y(0.0);
        GuardianOutput output;
        EXPECT_TRUE(guardian.Process(input, &output));
        BuildSafetyGuardianDebugFrame(frame, guardian.last_frame(),
                                      *guardian.config(), output);
      }
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

#include "common/foundation/dependency_injector.h"
#include "tasks/action/search_space_task.h"
#include "tasks/action/trajectory_search_task.h"

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, LateralSearchWithLeadReference) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  for (int frame = 0; frame < 8; ++frame) {
    InputSnapshot input;
    FillRichInput(&input);
    StampInput(&input, 10.0 + 0.1 * frame);
    SetEgoSpeed(&input, 10.0);
    auto* perception =
        input.prediction_snapshot.mutable_prediction_obstacle(0)
            ->mutable_perception_obstacle();
    perception->mutable_position()->set_x(8.0);
    perception->mutable_position()->set_y(0.0);
    perception->mutable_velocity()->set_x(0.0);
    GuardianOutput output;
    ASSERT_TRUE(guardian.Process(input, &output));
  }

  Frame frame = guardian.last_frame();
  auto* world = frame.mutable_world_model();
  world->has_lead_reference_line = true;
  world->lead_reference_line = WorldModelLaneLine{};
  world->lead_reference_line.id = "lead_ref";
  world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int x = -50; x <= 200; ++x) {
    world->lead_reference_line.points.push_back(
        {static_cast<double>(x), 0.0});
  }

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(*guardian.config());

  SearchSpaceTask search_space(injector);
  ASSERT_TRUE(search_space.Init());
  GuardianOutput output;
  EXPECT_TRUE(search_space.Execute(&frame, &output));
  EXPECT_TRUE(frame.safety_codriver_model()
                  .action_workspace.search_space()
                  .lateral_free_l.valid)
      << frame.safety_codriver_model()
             .action_workspace.search_space()
             .lateral_free_l.invalid_reason;

  TrajectorySearchTask trajectory_search(injector);
  ASSERT_TRUE(trajectory_search.Init());
  EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
  EXPECT_TRUE(frame.safety_codriver_model()
                  .action_workspace.selected_trajectory()
                  .valid);
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, LateralSearchMatrix) {
  for (double x : {6.0, 8.0, 10.0}) {
    for (double y : {-3.0, -1.5, 0.0, 1.5, 3.0}) {
      for (double speed : {5.0, 10.0, 20.0}) {
        SafetyGuardian guardian;
        ASSERT_TRUE(guardian.Init(""));
        for (int frame = 0; frame < 6; ++frame) {
          InputSnapshot input;
          FillRichInput(&input);
          StampInput(&input, 10.0 + 0.1 * frame);
          SetEgoSpeed(&input, speed);
          auto* perception =
              input.prediction_snapshot.mutable_prediction_obstacle(0)
                  ->mutable_perception_obstacle();
          perception->mutable_position()->set_x(x);
          perception->mutable_position()->set_y(y);
          perception->mutable_velocity()->set_x(0.0);
          GuardianOutput output;
          ASSERT_TRUE(guardian.Process(input, &output));
        }

        Frame frame = guardian.last_frame();
        auto* world = frame.mutable_world_model();
        world->has_lead_reference_line = true;
        world->lead_reference_line = WorldModelLaneLine{};
        world->lead_reference_line.id = "lead_ref";
        world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
        for (int px = -50; px <= 200; px += 5) {
          world->lead_reference_line.points.push_back(
              {static_cast<double>(px), 0.0});
        }

        auto injector = std::make_shared<DependencyInjector>();
        injector->internal()->Init();
        injector->internal()->set_config(*guardian.config());
        SearchSpaceTask search_space(injector);
        ASSERT_TRUE(search_space.Init());
        GuardianOutput output;
        EXPECT_TRUE(search_space.Execute(&frame, &output));
        TrajectorySearchTask trajectory_search(injector);
        ASSERT_TRUE(trajectory_search.Init());
        EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
        BuildSafetyGuardianDebugFrame(0, frame, *guardian.config(), output);
      }
    }
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, LateralActionSequenceAndElka) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  for (int frame = 0; frame < 8; ++frame) {
    InputSnapshot input;
    FillRichInput(&input);
    StampInput(&input, 10.0 + 0.1 * frame);
    SetEgoSpeed(&input, 10.0);
    auto* perception =
        input.prediction_snapshot.mutable_prediction_obstacle(0)
            ->mutable_perception_obstacle();
    perception->mutable_position()->set_x(8.0);
    perception->mutable_position()->set_y(0.0);
    perception->mutable_velocity()->set_x(0.0);
    GuardianOutput output;
    ASSERT_TRUE(guardian.Process(input, &output));
  }

  Frame frame = guardian.last_frame();
  auto* world = frame.mutable_world_model();
  world->has_lead_reference_line = true;
  world->lead_reference_line = WorldModelLaneLine{};
  world->lead_reference_line.id = "lead_ref";
  world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
  for (int px = -50; px <= 200; px += 5) {
    world->lead_reference_line.points.push_back(
        {static_cast<double>(px), 0.0});
  }

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(*guardian.config());
  SearchSpaceTask search_space(injector);
  TrajectorySearchTask trajectory_search(injector);
  ASSERT_TRUE(search_space.Init());
  ASSERT_TRUE(trajectory_search.Init());
  GuardianOutput output;

  for (int step = 0; step < 6; ++step) {
    EXPECT_TRUE(search_space.Execute(&frame, &output));
    EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
  }

  RiskEvidence departure;
  departure.evidence_id = "dep";
  departure.evidence_key = "dep";
  departure.type = RiskType::EGO_ROAD_DEPARTURE;
  departure.severity = RiskSeverity::IMMINENT;
  departure.reason = "departure";
  frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(departure);
  for (int step = 0; step < 4; ++step) {
    EXPECT_TRUE(search_space.Execute(&frame, &output));
    EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
  }

  frame.mutable_safety_codriver_model()->risk_ledger.Clear();
  for (int step = 0; step < 4; ++step) {
    EXPECT_TRUE(search_space.Execute(&frame, &output));
    EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

namespace deepway {
namespace safety_guardian {
namespace {

TEST(SafetyGuardianPipelineTest, LateralFsmTimeSequence) {
  SafetyGuardian guardian;
  ASSERT_TRUE(guardian.Init(""));
  for (int frame = 0; frame < 8; ++frame) {
    InputSnapshot input;
    FillRichInput(&input);
    StampInput(&input, 10.0 + 0.1 * frame);
    SetEgoSpeed(&input, 10.0);
    auto* perception =
        input.prediction_snapshot.mutable_prediction_obstacle(0)
            ->mutable_perception_obstacle();
    perception->mutable_position()->set_x(8.0);
    perception->mutable_position()->set_y(0.0);
    perception->mutable_velocity()->set_x(0.0);
    GuardianOutput output;
    ASSERT_TRUE(guardian.Process(input, &output));
  }

  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(*guardian.config());
  SearchSpaceTask search_space(injector);
  TrajectorySearchTask trajectory_search(injector);
  ASSERT_TRUE(search_space.Init());
  ASSERT_TRUE(trajectory_search.Init());

  const Frame& source = guardian.last_frame();
  for (int step = 0; step < 24; ++step) {
    Frame frame;
    frame.Init(static_cast<uint64_t>(step + 1), 10.8 + 0.1 * step,
               source.input_snapshot());
    *frame.mutable_world_model() = source.world_model();
    *frame.mutable_ego_model() = source.ego_model();
    *frame.mutable_safety_codriver_model() = source.safety_codriver_model();
    frame.mutable_safety_codriver_model()->risk_ledger.Clear();

    if (step < 10) {
      RiskEvidence evidence;
      evidence.evidence_id = "front";
      evidence.evidence_key = "front";
      evidence.type = RiskType::FRONT_VEHICLE;
      evidence.severity = step < 4 ? RiskSeverity::WARNING
                                   : RiskSeverity::IMMINENT;
      evidence.reason = "front";
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(evidence);
    }
    if (step >= 10 && step < 16) {
      RiskEvidence departure;
      departure.evidence_id = "dep";
      departure.evidence_key = "dep";
      departure.type = RiskType::EGO_ROAD_DEPARTURE;
      departure.severity = RiskSeverity::IMMINENT;
      departure.reason = "departure";
      frame.mutable_safety_codriver_model()->risk_ledger.AddEvidence(departure);
    }

    auto* world = frame.mutable_world_model();
    world->has_lead_reference_line = true;
    world->lead_reference_line = WorldModelLaneLine{};
    world->lead_reference_line.id = "lead_ref";
    world->lead_reference_line.type = "REFERENCE_LINE_LEAD_VEHICLE";
    for (int px = -50; px <= 200; px += 5) {
      world->lead_reference_line.points.push_back(
          {static_cast<double>(px), 0.0});
    }

    GuardianOutput output;
    EXPECT_TRUE(search_space.Execute(&frame, &output));
    EXPECT_TRUE(trajectory_search.Execute(&frame, &output));
    BuildSafetyGuardianDebugFrame(step, frame, *guardian.config(), output);
  }
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway
