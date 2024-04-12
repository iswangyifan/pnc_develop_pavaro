/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <dirent.h>
#include <sys/types.h>

#include <fstream>
#include <memory>
#include <vector>

#include "benchmark/benchmark.h"
#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "gtest/gtest.h"
#include "planning/common/planning_gflags/planning_gflags.h"
// #include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"
#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_osqp.h"
#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_phralm.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class SpeedOptimizerBM : public benchmark::Fixture {
 public:
  void SetUp() {
    FLAGS_log_dir = "/deepway/qlqp_log";
    FLAGS_v = 4;
    static std::shared_ptr<deepway::pnc::GlogHelper> gh_ptr{
        new deepway::pnc::GlogHelper{"ql_qp"}};
  }

  void getFiles(std::vector<std::string>& filenames) {
    std::string path = "/deepway/qlqp_log/speed_data/";
    DIR* pDir;
    struct dirent* ptr;
    if (!(pDir = opendir(path.c_str()))) {
      ADEBUG << "Folder doesn't Exist!" << std::endl;
      return;
    }
    while ((ptr = readdir(pDir)) != 0) {
      if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0) {
        filenames.push_back(path + ptr->d_name);
      }
    }
    closedir(pDir);
  }

  void reset() {
    s_init_ = {0, 0, 0};
    ref_s_.clear();
    ref_ds_.clear();
    ref_kappa_.clear();
    s_bounds_.clear();
    ds_bounds_.clear();
  }

  void ReadData(std::string name) {
    std::string dir = name;
    std::ifstream csv_data(dir.c_str(), std::ios::in);
    std::vector<std::string> words;
    std::string line;

    std::getline(csv_data, line);

    std::getline(csv_data, line);
    std::stringstream ss(line);
    std::string str;
    std::getline(ss, str, ',');
    num_of_knots_ = std::stoi(str);
    std::getline(ss, str, ',');
    s_init_[0] = std::stod(str);
    std::getline(ss, str, ',');
    s_init_[1] = std::stod(str);
    std::getline(ss, str, ',');
    s_init_[2] = std::stod(str);
    std::getline(csv_data, line);

    // weights

    std::getline(csv_data, line);

    std::getline(ss, str, ',');
    weight_dds_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_ddds_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_a_c_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_s_ref_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_ds_ref_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_dds_slack_ = std::stoi(str);
    std::getline(ss, str, ',');
    weight_ddds_slack_ = std::stoi(str);
    
    std::getline(csv_data, line);

    while (std::getline(csv_data, line)) {
      std::stringstream data_ss(line);
      // ref_s
      std::getline(data_ss, str, ',');
      ref_s_.push_back(std::stod(str));
      // ref_v
      std::getline(data_ss, str, ',');
      ref_ds_.push_back(std::stod(str));
      // ref_a
      std::getline(data_ss, str, ',');
      ref_dds_.push_back(std::stod(str));
      // ref_k
      std::getline(data_ss, str, ',');
      ref_kappa_.push_back(std::stod(str));
      // s_lb
      std::getline(data_ss, str, ',');
      double s_lb = std::stod(str);
      // s_ub
      std::getline(data_ss, str, ',');
      double s_ub = std::stod(str);
      s_bounds_.emplace_back(s_lb, s_ub);
      // v_lb
      std::getline(data_ss, str, ',');
      double v_lb = std::stod(str);
      // v_ub
      std::getline(data_ss, str, ',');
      double v_ub = std::stod(str);
      ds_bounds_.emplace_back(v_lb, v_ub);

    }
  }

  void SetStartCondition() {
    // weight

    /**************************ql_speed_optimizer************************/
    SpeedOptimizerWeights config;
    config.set_dds(weight_dds_);
    config.set_ddds(weight_ddds_);
    config.set_a_c(weight_a_c_);
    config.set_s_ref(weight_s_ref_);
    config.set_ds_ref(weight_ds_ref_);
    config.set_dds_slack(weight_dds_slack_);
    config.set_ddds_slack(weight_ddds_slack_);
    ql_speed_optimizer_->set_weight(config);

    // s_bounds
    ql_speed_optimizer_->set_s_bounds(s_bounds_);

    // ds_bounds
    ql_speed_optimizer_->set_ds_bounds(ds_bounds_);

    // dds_bounds
    ql_speed_optimizer_->set_dds_bounds(
        FLAGS_longitudinal_acceleration_lower_bound,
        FLAGS_longitudinal_acceleration_upper_bound);

    // ddds_bounds
    ql_speed_optimizer_->set_ddds_bounds(FLAGS_longitudinal_jerk_lower_bound,
                                         FLAGS_longitudinal_jerk_upper_bound);

    // s_ref   // ds_ref  // kappa_ref  // start_s
    ql_speed_optimizer_->set_s_ref(ref_s_);
    ql_speed_optimizer_->set_ds_ref(ref_ds_);
    ql_speed_optimizer_->set_kappa_ref(ref_kappa_);

    // /***********************piecewise_jerk_speed_optimizer******************/
    // piecewise_jerk_speed_optimizer_->set_weight(config);

    // // s_bounds
    // piecewise_jerk_speed_optimizer_->set_s_bounds(s_bounds_);

    // // ds_bounds
    // piecewise_jerk_speed_optimizer_->set_ds_bounds(ds_bounds_);

    // // dds_bounds
    // piecewise_jerk_speed_optimizer_->set_dds_bounds(
    //     FLAGS_longitudinal_acceleration_lower_bound,
    //     FLAGS_longitudinal_acceleration_upper_bound);

    // // ddds_bounds
    // piecewise_jerk_speed_optimizer_->set_ddds_bounds(FLAGS_longitudinal_jerk_lower_bound,
    //                                      FLAGS_longitudinal_jerk_upper_bound);

    // // slack_bounds
    // piecewise_jerk_speed_optimizer_->set_dds_slack_bounds(0, 0);
    // piecewise_jerk_speed_optimizer_->set_ddds_slack_bounds(0, 0);

    // // s_ref   // ds_ref  // kappa_ref  // start_s
    // piecewise_jerk_speed_optimizer_->set_s_ref(ref_s_);
    // piecewise_jerk_speed_optimizer_->set_ds_ref(ref_ds_);
    // piecewise_jerk_speed_optimizer_->set_kappa_ref(ref_kappa_);
    // std::vector<double> start_s(5 * num_of_knots_ - 1, 0.0);
    // for (int i = 0; i < num_of_knots_; i++) {
    //   start_s[i] = ref_s_[i];
    //   start_s[num_of_knots_ + i] = ref_ds_[i];
    //   start_s[2 * num_of_knots_ + i] = ref_dds_[i];
    // }

    // piecewise_jerk_speed_optimizer_->set_warm_start_val(start_s);
  }

 protected:
  int num_of_knots_;
  double delta_t_ = 0.1;
  std::array<double, 3> s_init_;
  std::vector<double> ref_s_, ref_ds_, ref_dds_, ref_kappa_;
  std::vector<std::pair<double, double>> s_bounds_, ds_bounds_;
  std::shared_ptr<PiecewiseJerkPhrAlm> ql_speed_optimizer_;
  double weight_dds_;
  double weight_ddds_;
  double weight_a_c_;
  double weight_s_ref_;
  double weight_ds_ref_;
  double weight_dds_slack_;
  double weight_ddds_slack_;
  std::string filename =
      "/deepway/log/speed_optimizer_log/2024-04-11-183919_speed_opt_filed_data.csv";
};

BENCHMARK_F(SpeedOptimizerBM, BM_AlmSpeedOptimizerTest)(benchmark::State& state) {
  for (auto _ : state) {
    reset();

    ReadData(filename);
    int num_of_constriants_ = 8 * num_of_knots_ - 2;
    double warm_start = false;
    ql_speed_optimizer_ = std::make_shared<PiecewiseJerkPhrAlm>(
        num_of_knots_,delta_t_, s_init_, warm_start);

    SetStartCondition();
    std::vector<double> opt_s;
    std::vector<double> opt_ds;
    std::vector<double> opt_dds;
    std::vector<double> opt_ddds;
    double qlqp_time = 0.0;

    bool res = ql_speed_optimizer_->Optimize(&opt_s, &opt_ds, &opt_dds);
  }
}


// BENCHMARK_REGISTER_F(SpeedOptimizerBM, BM_AlmSpeedOptimizerTest)->Iterations(1000);

// Run the benchmark
BENCHMARK_MAIN();
}  // namespace planning
}  // namespace deepway