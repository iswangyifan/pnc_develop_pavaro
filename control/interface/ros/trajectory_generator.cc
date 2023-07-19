
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/trajectory_generator.h"

#include <fstream>

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/time/time.h"

namespace deepway {
namespace control {

void TrajectoryGenerator::GenerateStraightTrajectoryByHybridAStar() {
  uint32_t rows = 260;
  double x[rows] = {0};
  double y[rows] = {0};
  double phi[rows] = {0};
  double s[rows] = {0};
  double kappa[rows] = {0};
  double v[rows] = {0};
  double a[rows] = {0};
  double steer[rows] = {0};
  double relative_time[rows] = {0};
  double is_forward[rows] = {0};

  std::string planning_path =
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
      "straight_line_planning.txt";
  std::ifstream cal_table;
  cal_table.open(planning_path, std::ios::in);
  int l = 0;
  if (!cal_table.is_open()) {
    AERROR << "open file failed.";
  }

  while (cal_table >> x[l] >> y[l] >> phi[l] >> s[l] >> kappa[l] >> v[l] >>
         a[l] >> steer[l] >> relative_time[l] >> is_forward[l]) {
    l++;
  }

  cal_table.close();

  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  trajectory_.mutable_estop()->set_is_estop(false);
  trajectory_.set_total_path_length(s[rows - 1]);
  trajectory_.set_total_path_time(relative_time[rows - 1]);

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < rows; i++) {
    point.set_relative_time(relative_time[i]);

    point.set_v(v[i]);
    point.set_a(a[i]);

    point.mutable_path_point()->set_x(x[i]);
    point.mutable_path_point()->set_y(y[i]);
    point.mutable_path_point()->set_theta(phi[i]);
    point.mutable_path_point()->set_kappa(kappa[i]);
    point.mutable_path_point()->set_s(s[i]);

    if (i < 50 || i > 200) {
      ADEBUG << "[ControlNode] created_trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  // trajectory_.set_trajectory_type(deepway::planning::ADCTrajectory::TrajectoryType::NORMAL);
  trajectory_.set_direction(deepway::pnc::Direction::FORWARD);
}

void TrajectoryGenerator::GenerateStraightTrajectory() {
  double start_x = 0;
  double start_y = 0;
  double start_heading = 0;

  const double count = 500;
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  trajectory_.mutable_estop()->set_is_estop(false);
  trajectory_.set_total_path_length(100);
  trajectory_.set_total_path_time(count * 0.1);

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;
  const double acc = 1.0;

  for (size_t i = 0; i < count; i++) {
    point.set_relative_time(i * 0.1);

    point.set_v(5);
    point.set_a(0);

    point.mutable_path_point()->set_x(start_x + point.v() * i * 0.1);
    point.mutable_path_point()->set_y(start_y);
    point.mutable_path_point()->set_theta(start_heading);
    point.mutable_path_point()->set_kappa(0.00001);
    point.mutable_path_point()->set_s(point.path_point().x() - start_x);

    // if (i < 50 || i > 450 ) {
    //   ADEBUG << "[ControlNode] trajectory_point: " <<
    //   point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  // trajectory_.set_trajectory_type(deepway::planning::ADCTrajectory::TrajectoryType::NORMAL);
  trajectory_.set_direction(deepway::pnc::Direction::FORWARD);
  //-----------------simple trajectory is not smooth-----------------
}

}  // namespace control
}  // namespace deepway