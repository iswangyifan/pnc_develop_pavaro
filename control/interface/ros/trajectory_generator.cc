
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/interface/ros/trajectory_generator.h"

#include <fstream>

#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"
#include "common/time/time.h"

namespace deepway {
namespace control {

void TrajectoryGenerator::GenerateStraightTrajectoryByHybridAStar() {
  uint32_t rows = 230;
  // uint32_t rows = 387;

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
      "low_speed_straight_line_planning.txt";

  // std::string planning_path =
  //     "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
  //     "high_speed_straight_planning.txt";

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
    // point.mutable_path_point()->set_y(y[i]);
    point.mutable_path_point()->set_y(y[i] + 1.0);
    point.mutable_path_point()->set_theta(phi[i]);
    point.mutable_path_point()->set_kappa(kappa[i]);
    point.mutable_path_point()->set_s(s[i]);

    if (i < 50 || i > 200) {
      ADEBUG << "[TrajectoryGenerator] created_trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// straight line, const speed
void TrajectoryGenerator::GenerateStraightTrajectory() {
  double start_x = 0;
  double start_y = 0;
  double start_heading = 0;

  const double count = 300;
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

    point.set_v(25);
    point.set_a(0);

    point.mutable_path_point()->set_x(start_x + point.v() * i * 0.1);
    point.mutable_path_point()->set_y(start_y);
    point.mutable_path_point()->set_theta(start_heading);
    point.mutable_path_point()->set_kappa(0.00001);
    point.mutable_path_point()->set_s(point.path_point().x() - start_x);

    // if (i < 50 || i > 450 ) {
    //   ADEBUG << "[TrajectoryGenerator]  trajectory_point: " <<
    //   point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.set_direction(deepway::pnc::Direction::FORWARD);
}

void TrajectoryGenerator::GenerateStraightTrajectoryAccSimple() {
  double start_x = 0;
  double start_y = 0;
  double start_heading = 0;

  const double count = 200;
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

    point.set_a(1);
    point.set_v(point.a() * i * 0.1);

    point.mutable_path_point()->set_x(start_x + point.v() * i * 0.1 +
                                      0.5 * point.a() * i * 0.1 * i * 0.1);
    point.mutable_path_point()->set_y(start_y);
    point.mutable_path_point()->set_theta(start_heading);
    point.mutable_path_point()->set_kappa(0.00001);
    point.mutable_path_point()->set_s(point.path_point().x() - start_x);

    if (i < 50 || i > 150) {
      ADEBUG << "[TrajectoryGenerator] trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.set_direction(deepway::pnc::Direction::FORWARD);
}

void TrajectoryGenerator::GenerateStraightTrajectoryAcc() {
  trajectory_.mutable_estop()->set_is_estop(false);

  // set acc
  std::vector<double> acc;
  for (size_t i = 0; i <= 10; i++) {
    acc.push_back(i * 0.1);
  }
  for (size_t i = 0; i < 100; i++) {
    acc.push_back(1);
  }
  for (size_t i = 0; i <= 10; i++) {
    acc.push_back(1 - i * 0.1);
  }
  for (size_t i = 0; i < 100; i++) {
    acc.push_back(0);
  }

  // set speed and x
  std::vector<double> speed(acc.size(), 0);
  std::vector<double> x(acc.size(), 0);
  for (size_t i = 0; i < acc.size(); i++) {
    double temp_speed = speed[i - 1];
    speed[i] = temp_speed + acc[i] * 0.1;
    double temp_x = x[i - 1];

    x[i] = temp_x + speed[i] * 0.1 + 0.5 * acc[i] * 0.1 * 0.1;
  }

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < acc.size(); i++) {
    point.set_relative_time(i * 0.1);

    point.set_a(acc[i]);
    point.set_v(speed[i]);

    point.mutable_path_point()->set_x(x[i]);
    point.mutable_path_point()->set_y(0.0);
    point.mutable_path_point()->set_theta(0.0);
    point.mutable_path_point()->set_kappa(0.00001);
    point.mutable_path_point()->set_s(point.path_point().x());

    if (i < 50 || i > 150) {
      ADEBUG << "[TrajectoryGenerator] trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});

  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// vehicle init position, 50.0 0, 1.57; const speed = 10
void TrajectoryGenerator::GenerateCircularMotionTrajectory() {
  double circular_radius = 50.0;
  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < 300; i++) {
    point.set_v(10);
    point.set_a(0);

    double index = i * M_PI / 150.0;

    point.mutable_path_point()->set_x(circular_radius * std::cos(index));
    point.mutable_path_point()->set_y(circular_radius * std::sin(index));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(M_PI / 2 + index));
    point.mutable_path_point()->set_kappa(1 / circular_radius);
    point.mutable_path_point()->set_s(2 * M_PI * circular_radius * i / 300);

    point.set_relative_time(2 * M_PI * circular_radius * i / 3000);

    if (i < 50 || i > 250) {
      ADEBUG << "[TrajectoryGenerator]  trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// vehicle init position, 50.0 0, 1.57
void TrajectoryGenerator::GenerateCircularMotionTrajectoryAcc() {
  uint32_t rows = 230;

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
      "low_speed_straight_line_planning.txt";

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

  trajectory_.mutable_estop()->set_is_estop(false);
  trajectory_.set_total_path_length(s[rows - 1]);
  trajectory_.set_total_path_time(relative_time[rows - 1]);

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  double circular_radius = 50.0;

  for (size_t i = 0; i < rows; i++) {
    point.set_relative_time(relative_time[i]);

    point.set_v(v[i]);
    point.set_a(a[i]);

    double index = 2 * M_PI * s[i] / (2 * M_PI * circular_radius);

    point.mutable_path_point()->set_x(circular_radius * std::cos(index));
    point.mutable_path_point()->set_y(circular_radius * std::sin(index));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(M_PI / 2 + index));
    point.mutable_path_point()->set_kappa(1 / circular_radius);
    point.mutable_path_point()->set_s(s[i]);

    if (i < 50 || i > 200) {
      ADEBUG << "[TrajectoryGenerator] created_trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// vehicle init position, 0.0 0.0, 1.35007; const speed = 10
void TrajectoryGenerator::GenerateSineWaveTrajectory() {
  double amplitude = 2.0;
  double omega = 0.125 / 2.0;
  pre_heading_ = std::sin(3 * M_PI / 18.75) / (3 * M_PI / 18.75);
  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < 300; i++) {
    point.set_v(5);
    point.set_a(0);

    double index = 3 * i * M_PI / 18.75;

    point.mutable_path_point()->set_x(index);
    point.mutable_path_point()->set_y(amplitude * std::sin(omega * index));

    double heading_f = std::sin(3 * M_PI / 18.75) / (3 * M_PI / 18.75);

    double heading = heading_f * std::cos(omega * index);

    // point.mutable_path_point()->set_theta(pnc::NormalizeAngle(heading));  //
    // ??
    double delta_x = point.path_point().x() - pre_x_;
    if (std::fabs(delta_x) < 0.001) {
      delta_x = 0.001;
    }

    double tan_theta =
        (point.path_point().y() - pre_y_) / delta_x;
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(std::atan(tan_theta)));

    //-----------------------------------------

    double dis = std::pow((std::pow((point.path_point().x() - pre_x_), 2) +
                           std::pow((point.path_point().y() - pre_y_), 2)),
                          0.5);

    point.mutable_path_point()->set_s(pre_s_ + dis);
    point.set_relative_time(point.path_point().s() / 5);

    if (dis < 0.001) {
      dis = 0.001;
    }

    double kappa = (point.path_point().theta() - pre_heading_) / dis;
    point.mutable_path_point()->set_kappa(kappa);

    pre_x_ = point.path_point().x();
    pre_y_ = point.path_point().y();
    pre_s_ = point.path_point().s();
    pre_heading_ = point.path_point().theta();

    if (i < 50 || i > 250) {
      ADEBUG << "[TrajectoryGenerator]  trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

}  // namespace control
}  // namespace deepway