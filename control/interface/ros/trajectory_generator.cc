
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
// can change between low speed and high speed
void TrajectoryGenerator::GenerateStraightTrajectoryByHybridAStar() {
  // uint32_t rows = 230;
  uint32_t rows = 387;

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

  // std::string planning_path =
  //     "/deepway/asw/swcs/algorithm/pnc/control/tasks/mpc_optimizer_test_data/"
  //     "low_speed_straight_line_planning.txt";
  std::string planning_path =
      "/deepway/asw/swcs/algorithm/pnc/control/tasks/"
      "mpc_optimizer_test_data/"
      "high_speed_straight_planning.txt";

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
    point.mutable_path_point()->set_y(y[i]);
    // point.mutable_path_point()->set_y(y[i] + 1.0);
    point.mutable_path_point()->set_theta(phi[i]);
    point.mutable_path_point()->set_kappa(kappa[i]);
    point.mutable_path_point()->set_s(s[i]);

    // if (i < 50 || i > 200) {
    //   ADEBUG << "[TrajectoryGenerator] created_trajectory_point: "
    //          << point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  trajectory_.mutable_localize_pose()->set_x(0.0);
  trajectory_.mutable_localize_pose()->set_y(0.0);
  trajectory_.mutable_localize_pose()->set_theta(0.0);
}

// straight line, const speed
void TrajectoryGenerator::GenerateStraightTrajectoryConstSpeed() {
  const double vehicle_speed = 20;

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < 600; i++) {
    point.set_relative_time(i * 0.1);

    point.set_v(vehicle_speed);
    point.set_a(0.0);

    point.mutable_path_point()->set_x(point.v() * i * 0.1);
    point.mutable_path_point()->set_y(0.0);
    point.mutable_path_point()->set_theta(0.0);
    point.mutable_path_point()->set_kappa(0.00001);
    point.mutable_path_point()->set_s(point.path_point().x());

    // if (i < 50 || i > 250) {
    //   ADEBUG << "[GenerateStraightTrajectoryConstSpeed]  trajectory_point: "
    //          << point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  trajectory_.mutable_header()->set_sequence_num(1);
  trajectory_.mutable_localize_pose()->set_x(0.0);
  trajectory_.mutable_localize_pose()->set_y(0.0);
  trajectory_.mutable_localize_pose()->set_theta(0.0);
}

// straight line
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

// vehicle init position, 50.0 0, 1.57; const speed = vehicle_speed
void TrajectoryGenerator::GenerateCircularMotionTrajectoryConstSpeed() {
  const double vehicle_speed = 10.0;
  const double circular_radius = 50.0;

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < 300; i++) {
    point.set_v(vehicle_speed);
    point.set_a(0);

    double index = i * M_PI / 150.0;

    point.mutable_path_point()->set_x(circular_radius * std::cos(index));
    point.mutable_path_point()->set_y(circular_radius * std::sin(index));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(M_PI / 2 + index));
    point.mutable_path_point()->set_kappa(1 / circular_radius);
    point.mutable_path_point()->set_s(2 * M_PI * circular_radius * i / 300);

    point.set_relative_time(point.path_point().s() / vehicle_speed);

    // if (i < 50 || i > 250) {
    //   ADEBUG
    //       << "[GenerateCircularMotionTrajectoryConstSpeed]  trajectory_point:
    //       "
    //       << point.ShortDebugString();
    // }

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
  trajectory_.mutable_localize_pose()->set_x(0.0);
  trajectory_.mutable_localize_pose()->set_y(0.0);
  trajectory_.mutable_localize_pose()->set_theta(0.0);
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
      "/deepway/deepway_l4/asw/swcs/algorithm/pnc/control/tasks/"
      "mpc_optimizer_test_data/"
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

// vehicle init position, 0.0 0.0, 0.896; const speed = 10
void TrajectoryGenerator::GenerateSineWaveTrajectoryConstSpeed() {
  double vehicle_speed = 10.0;
  double amplitude = 20.0;
  double omega = 0.125 / 2.0;

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  // save trajectory to table
  deepway::pnc::Interpolation1D::DataType table_x;
  deepway::pnc::Interpolation1D::DataType table_y;
  deepway::pnc::Interpolation1D::DataType table_theta;
  deepway::pnc::Interpolation1D::DataType table_kappa;

  // int count = 300;

  // for acc high speed
  int count = 600;

  for (size_t i = 0; i < count; i++) {
    point.set_v(vehicle_speed);
    point.set_a(0);

    double index = 6 * i * M_PI / 18.75;

    point.mutable_path_point()->set_x(index);
    point.mutable_path_point()->set_y(amplitude * std::sin(omega * index));

    if (i == 0) {
      double tan_theta_first =
          amplitude * std::sin(omega * 6 * M_PI / 18.75) / (6 * M_PI / 18.75);
      point.mutable_path_point()->set_theta(
          pnc::NormalizeAngle(std::atan(tan_theta_first)));
    } else {
      double delta_x = point.path_point().x() - pre_x_;
      if (std::fabs(delta_x) < 0.001) {
        delta_x = 0.001;
      }
      double tan_theta = (point.path_point().y() - pre_y_) / delta_x;
      point.mutable_path_point()->set_theta(
          pnc::NormalizeAngle(std::atan(tan_theta)));
    }

    double dis = std::pow((std::pow((point.path_point().x() - pre_x_), 2) +
                           std::pow((point.path_point().y() - pre_y_), 2)),
                          0.5);

    point.mutable_path_point()->set_s(pre_s_ + dis);

    table_x.push_back(
        std::make_pair(point.path_point().s(), point.path_point().x()));
    table_y.push_back(
        std::make_pair(point.path_point().s(), point.path_point().y()));
    table_theta.push_back(
        std::make_pair(point.path_point().s(), point.path_point().theta()));
    table_kappa.push_back(
        std::make_pair(point.path_point().s(), point.path_point().kappa()));

    point.set_relative_time(point.path_point().s() / vehicle_speed);

    if (dis < 0.001) {
      dis = 0.001;
    }

    if (i == 0) {
      pre_heading_ = point.path_point().theta();
    }
    double kappa = (point.path_point().theta() - pre_heading_) / dis;

    point.mutable_path_point()->set_kappa(kappa);

    pre_x_ = point.path_point().x();
    pre_y_ = point.path_point().y();
    pre_s_ = point.path_point().s();
    pre_heading_ = point.path_point().theta();

    if (i < 50 || i > (count - 50)) {
      ADEBUG << "[GenerateSineWaveTrajectoryConstSpeed]  trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }

  if (!s_x_.Init(table_x)) {
    AERROR << "[TrajectoryGenerator] s_x_.Init failed.";
  }
  if (!s_y_.Init(table_y)) {
    AERROR << "[TrajectoryGenerator] s_y_.Init failed.";
  }
  if (!s_theta_.Init(table_theta)) {
    AERROR << "[TrajectoryGenerator] s_theta_.Init failed.";
  }
  if (!s_kappa_.Init(table_kappa)) {
    AERROR << "[TrajectoryGenerator] s_kappa_.Init failed.";
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

void TrajectoryGenerator::GenerateSineWaveTrajectoryAcc() {
  GenerateSineWaveTrajectoryConstSpeed();
  trajectory_.Clear();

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
      "/deepway/deepway_l4/asw/swcs/algorithm/pnc/control/tasks/"
      "mpc_optimizer_test_data/"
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

  for (size_t i = 0; i < rows; i++) {
    point.set_relative_time(relative_time[i]);

    point.set_v(v[i]);
    point.set_a(a[i]);

    point.mutable_path_point()->set_s(s[i]);

    point.mutable_path_point()->set_x(s_x_.Interpolate(s[i]));
    point.mutable_path_point()->set_y(s_y_.Interpolate(s[i]));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(s_theta_.Interpolate(s[i])));
    point.mutable_path_point()->set_kappa(s_kappa_.Interpolate(s[i]));

    if (i < 50 || i > (rows - 50)) {
      ADEBUG << "[GenerateSineWaveTrajectoryAcc] trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// test scenario not reasonable
void TrajectoryGenerator::GenerateSineWaveTrajectoryAccHighSpeed() {
  GenerateSineWaveTrajectoryConstSpeed();
  trajectory_.Clear();

  uint32_t rows = 387;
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
      "/deepway/deepway_l4/asw/swcs/algorithm/pnc/control/tasks/"
      "mpc_optimizer_test_data/"
      "high_speed_straight_planning.txt";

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

    point.mutable_path_point()->set_s(s[i]);

    point.mutable_path_point()->set_x(s_x_.Interpolate(s[i]));
    point.mutable_path_point()->set_y(s_y_.Interpolate(s[i]));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(s_theta_.Interpolate(s[i])));
    point.mutable_path_point()->set_kappa(s_kappa_.Interpolate(s[i]));

    if (i < 50 || i > (rows - 50)) {
      ADEBUG << "[GenerateSineWaveTrajectoryAccHighSpeed] trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }
  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// vehicle init position, 0.0 0.0, 0; const speed = vehicle_speed
void TrajectoryGenerator::GenerateDoubleLaneChangeTrajectoryConstSpeed() {
  const double vehicle_speed = 10.0;

  double shape = 2.4;
  double dx1 = 25.0;
  double dx2 = 21.95;
  double dy1 = 4.05;
  double dy2 = 5.7;
  double x_s1 = 27.19;
  double x_s2 = 56.46;

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  // save trajectory to table
  deepway::pnc::Interpolation1D::DataType table_x;
  deepway::pnc::Interpolation1D::DataType table_y;
  deepway::pnc::Interpolation1D::DataType table_theta;
  deepway::pnc::Interpolation1D::DataType table_kappa;

  for (size_t i = 0; i < 310; i++) {
    point.set_v(vehicle_speed);
    point.set_a(0);
    point.mutable_path_point()->set_x(point.v() * i * 0.05);
    // point.mutable_path_point()->set_x(point.v() * i * 0.05 + 0.05);

    double z1 = shape / dx1 * (point.path_point().x() - x_s1) - shape / 2;
    double z2 = shape / dx2 * (point.path_point().x() - x_s2) - shape / 2;

    point.mutable_path_point()->set_y(dy1 / 2 * (1 + std::tanh(z1)) -
                                      dy2 / 2 * (1 + std::tanh(z2)));

    point.mutable_path_point()->set_theta(pnc::NormalizeAngle(std::atan(
        dy1 * (1 / std::cosh(z1)) * (1 / std::cosh(z1)) * 1.2 / dx1 -
        dy2 * (1 / std::cosh(z2)) * (1 / std::cosh(z2)) * 1.2 / dx2)));

    double dis = std::pow((std::pow((point.path_point().x() - pre_x_), 2) +
                           std::pow((point.path_point().y() - pre_y_), 2)),
                          0.5);

    point.mutable_path_point()->set_s(pre_s_ + dis);
    point.set_relative_time(point.path_point().s() / vehicle_speed);

    if (dis < 0.001) {
      dis = 0.001;
    }
    if (i == 0) {
      pre_heading_ = point.path_point().theta();
    }

    double kappa = (point.path_point().theta() - pre_heading_) / dis;

    point.mutable_path_point()->set_kappa(kappa);

    table_x.push_back(
        std::make_pair(point.path_point().s(), point.path_point().x()));
    table_y.push_back(
        std::make_pair(point.path_point().s(), point.path_point().y()));
    table_theta.push_back(
        std::make_pair(point.path_point().s(), point.path_point().theta()));
    table_kappa.push_back(
        std::make_pair(point.path_point().s(), point.path_point().kappa()));

    pre_x_ = point.path_point().x();
    pre_y_ = point.path_point().y();
    pre_s_ = point.path_point().s();
    pre_heading_ = point.path_point().theta();

    if (i < 50 || i > 250) {
      ADEBUG << "[GenerateDoubleLaneChangeTrajectoryConstSpeed]  "
                "trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }

  if (!s_x_.Init(table_x)) {
    AERROR << "[TrajectoryGenerator] s_x_.Init failed.";
  }
  if (!s_y_.Init(table_y)) {
    AERROR << "[TrajectoryGenerator] s_y_.Init failed.";
  }
  if (!s_theta_.Init(table_theta)) {
    AERROR << "[TrajectoryGenerator] s_theta_.Init failed.";
  }
  if (!s_kappa_.Init(table_kappa)) {
    AERROR << "[TrajectoryGenerator] s_kappa_.Init failed.";
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

void TrajectoryGenerator::GenerateDoubleLaneChangeTrajectoryAcc() {
  GenerateDoubleLaneChangeTrajectoryConstSpeed();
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
      "/deepway/deepway_l4/asw/swcs/algorithm/pnc/control/tasks/"
      "mpc_optimizer_test_data/"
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

  for (size_t i = 0; i < rows; i++) {
    point.set_relative_time(relative_time[i]);
    point.set_v(v[i]);
    point.set_a(a[i]);
    point.mutable_path_point()->set_s(s[i]);

    point.mutable_path_point()->set_x(s_x_.Interpolate(s[i]));
    point.mutable_path_point()->set_y(s_y_.Interpolate(s[i]));
    point.mutable_path_point()->set_theta(
        pnc::NormalizeAngle(s_theta_.Interpolate(s[i])));
    point.mutable_path_point()->set_kappa(s_kappa_.Interpolate(s[i]));

    if (i < 50 || i > (rows - 50)) {
      ADEBUG << "[GenerateDoubleLaneChangeTrajectoryAcc]  trajectory_point: "
             << point.ShortDebugString();
    }

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// vehicle init position, 0.0 0.0, 0.124; const speed = vehicle_speed
void TrajectoryGenerator::GenerateDoubleLaneChangeTrajectoryConstSpeedB() {
  const double vehicle_speed = 10.0;

  double amplitude = 1.0;
  double ratio = 2.0;

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < 100; i++) {
    point.set_v(vehicle_speed);
    point.set_a(0);
    point.mutable_path_point()->set_x(ratio * point.v() * i * 0.05);
    point.mutable_path_point()->set_y(
        amplitude * std::cos(point.path_point().x() / ratio / 5.0) *
        point.path_point().x() / 4.0 / ratio);

    if (i == 0) {
      double tan_theta_first =
          amplitude * std::cos(point.v() * 1 * 0.05 / 5.0) * point.v() * 1 *
          0.05 / 4.0 / (ratio * point.v() * 1 * 0.05);

      point.mutable_path_point()->set_theta(
          pnc::NormalizeAngle(std::atan(tan_theta_first)));
    } else {
      double delta_x = point.path_point().x() - pre_x_;
      if (std::fabs(delta_x) < 0.001) {
        delta_x = 0.001;
      }
      double tan_theta = (point.path_point().y() - pre_y_) / delta_x;
      point.mutable_path_point()->set_theta(
          pnc::NormalizeAngle(std::atan(tan_theta)));
    }

    double dis = std::pow((std::pow((point.path_point().x() - pre_x_), 2) +
                           std::pow((point.path_point().y() - pre_y_), 2)),
                          0.5);

    point.mutable_path_point()->set_s(pre_s_ + dis);
    point.set_relative_time(point.path_point().s() / vehicle_speed);

    if (dis < 0.001) {
      dis = 0.001;
    }
    if (i == 0) {
      pre_heading_ = point.path_point().theta();
    }

    double kappa = (point.path_point().theta() - pre_heading_) / dis;

    point.mutable_path_point()->set_kappa(kappa);

    pre_x_ = point.path_point().x();
    pre_y_ = point.path_point().y();
    pre_s_ = point.path_point().s();
    pre_heading_ = point.path_point().theta();

    ADEBUG << "[GenerateDoubleLaneChangeTrajectoryConstSpeedB]  "
              "trajectory_point: "
           << point.ShortDebugString();

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

// five order splines, vehicle init position, 0.0 0.0, 0; const speed =
// vehicle_speed
void TrajectoryGenerator::GenerateTrajectoryByFiveOrderSplines() {
  const double sx = 0;
  const double sy = 0;
  // const double syaw = pnc::NormalizeAngle(10.0 * 180 / M_PI);  // 10.0
  const double syaw = pnc::NormalizeAngle(0.0);  // 10.0
  const double sv = 0;
  const double sa = 0;

  const double gx = 600;
  const double gy = 0.0;
  const double gyaw = pnc::NormalizeAngle(0.0);
  const double gv = 0;
  const double ga = 0;

  const double max_accel = 2.0;
  const double max_jerk = 2;
  const double max_speed = 27;
  const double dt = 0.1;

  bool result =
      QuinticPolynomialsPlanner(sx, sy, syaw, sv, sa, gx, gy, gyaw, gv, ga,
                                max_accel, max_jerk, max_speed, dt);

  if (!result) {
    ADEBUG << "[GenerateTrajectoryByFiveOrderSplines] "
              "QuinticPolynomialsPlanner failed !";
    return;
  }

  deepway::pnc::TrajectoryPoint point;
  std::vector<deepway::pnc::TrajectoryPoint> cal_trajectory;

  for (size_t i = 0; i < time_.size(); i++) {
    point.set_relative_time(time_[i]);
    point.mutable_path_point()->set_x(rx_[i]);
    point.mutable_path_point()->set_y(ry_[i]);
    point.mutable_path_point()->set_theta(ryaw_[i]);
    point.set_v(rv_[i]);
    point.set_a(ra_[i]);

    double dis = std::pow((std::pow((point.path_point().x() - pre_x_), 2) +
                           std::pow((point.path_point().y() - pre_y_), 2)),
                          0.5);
    point.mutable_path_point()->set_s(pre_s_ + dis);

    if (dis < 0.001) {
      dis = 0.001;
    }
    if (i == 0) {
      pre_heading_ = syaw;
      pre_x_ = sx;
      pre_y_ = sy;
    }
    double kappa = (point.path_point().theta() - pre_heading_) / dis;
    point.mutable_path_point()->set_kappa(kappa);

    pre_x_ = point.path_point().x();
    pre_y_ = point.path_point().y();
    pre_s_ = point.path_point().s();
    pre_heading_ = point.path_point().theta();

    ADEBUG << "[GenerateTrajectoryByFiveOrderSplines]  "
              "trajectory_point: "
           << point.ShortDebugString();

    cal_trajectory.emplace_back(point);
  }

  trajectory_.mutable_trajectory_point()->CopyFrom(
      {cal_trajectory.begin(), cal_trajectory.end()});
  trajectory_.mutable_header()->set_timestamp_sec(
      deepway::pnc::Time::NowInSeconds());
}

bool TrajectoryGenerator::QuinticPolynomialsPlanner(
    const double sx, const double sy, const double syaw, const double sv,
    const double sa, const double gx, const double gy, const double gyaw,
    const double gv, const double ga, const double max_accel,
    const double max_jerk, const double max_speed, const double dt) {
  const double max_time = 200.0;
  const double min_time = 5.0;
  bool calculate_status = false;

  const double vxs = sv * std::cos(syaw);
  const double vys = sv * std::sin(syaw);
  const double vxg = gv * std::cos(gyaw);
  const double vyg = gv * std::sin(gyaw);

  const double axs = sa * std::cos(syaw);
  const double ays = sa * std::sin(syaw);
  const double axg = ga * std::cos(gyaw);
  const double ayg = ga * std::sin(gyaw);

  for (double i = min_time; i < max_time; i += min_time) {
    auto x_curve = QuinticPolynomials(sx, vxs, axs, gx, vxg, axg, i);
    auto y_curve = QuinticPolynomials(sy, vys, ays, gy, vyg, ayg, i);
    time_.clear();
    rx_.clear();
    ry_.clear();
    ryaw_.clear();
    rv_.clear();
    ra_.clear();
    rj_.clear();

    for (double j = 0; j < i + dt; j += dt) {
      time_.push_back(j);
      rx_.push_back(x_curve.CalculatePoint(j));
      ry_.push_back(y_curve.CalculatePoint(j));

      const double vx = x_curve.CalculateFirstDerivative(j);
      const double vy = y_curve.CalculateFirstDerivative(j);
      const double v = std::pow((vx * vx + vy * vy), 0.5);
      const double yaw = std::atan2(vy, vx);
      rv_.push_back(v);
      ryaw_.push_back(yaw);

      const double ax = x_curve.CalculateSecondDerivative(j);
      const double ay = y_curve.CalculateSecondDerivative(j);
      double a = std::pow((ax * ax + ay * ay), 0.5);
      const size_t length = rv_.size();
      if ((length >= 2) && (rv_[length - 1] - rv_[length - 2] < 0.0)) {
        a *= -1;
      }
      ra_.push_back(a);

      const double jx = x_curve.CalculateThirdDerivative(j);
      const double jy = y_curve.CalculateThirdDerivative(j);
      double jerk = std::pow((jx * jx + jy * jy), 0.5);
      const size_t length_a = ra_.size();
      if ((length_a >= 2) && (ra_[length_a - 1] - ra_[length_a - 2] < 0.0)) {
        jerk *= -1;
      }
      rj_.push_back(jerk);
    }

    auto real_max_acc = std::max_element(ra_.begin(), ra_.end());
    auto real_min_acc = std::min_element(ra_.begin(), ra_.end());
    auto real_max_jerk = std::max_element(rj_.begin(), rj_.end());
    auto real_min_jerk = std::min_element(rj_.begin(), rj_.end());

    auto real_speed = std::max_element(rv_.begin(), rv_.end());

    const double real_acc = *real_max_acc > std::fabs(*real_min_acc)
                                ? *real_max_acc
                                : std::fabs(*real_min_acc);
    const double real_jerk = *real_max_jerk > std::fabs(*real_min_jerk)
                                 ? *real_max_jerk
                                 : std::fabs(*real_min_jerk);

    if ((real_acc <= max_jerk) && (real_jerk <= max_accel) &&
        (*real_speed < max_speed)) {
      AINFO << "find path !!";
      calculate_status = true;
      break;
    }
  }

  if (calculate_status) {
    AINFO << "time size: " << time_.size();
    AINFO << "time back: " << time_.back();
    AINFO << "x back: " << rx_.back();

    return true;
  }
  AINFO << "QuinticPolynomialsPlanner failed!";
  return false;
}

}  // namespace control
}  // namespace deepway