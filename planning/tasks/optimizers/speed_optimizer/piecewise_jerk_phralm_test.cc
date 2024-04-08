/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/speed_optimizer/Phralm_speed_optimizer.h"

#include <dirent.h>
#include <sys/types.h>

#include <fstream>
#include <memory>
#include <vector>

#include "common/logger/glog_helper.h"
#include "common/logger/logger.h"
#include "gtest/gtest.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning_task_config.pb.h"

namespace deepway {
namespace planning {

class PhrAlmSpeedOptimizerTest : public ::testing::Test {
 public:
  virtual void SetUp() {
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
    SpeedOptimizerWeights config;
    config.set_dds(20.0);
    config.set_ddds(3000.0);
    config.set_a_c(500.0);
    config.set_s_ref(5.0);
    config.set_ds_ref(1.0);
    config.set_dds_slack(0.0);
    config.set_ddds_slack(0.0);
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
    std::vector<double> start_s(num_of_knots_ - 1, 0.0);
    ql_speed_optimizer_->SetWarmStartX(start_s);
  }

 protected:
  int num_of_knots_;
  double delta_t_ = 0.1;
  std::array<double, 3> s_init_;
  std::vector<double> ref_s_, ref_ds_, ref_dds_, ref_kappa_;
  std::vector<std::pair<double, double>> s_bounds_, ds_bounds_;
  std::shared_ptr<PhrAlmSpeedOptimizer> ql_speed_optimizer_;
};

TEST_F(PhrAlmSpeedOptimizerTest, Optimize) {
#if 0
  std::vector<std::string> filenames;
  getFiles(filenames);
  for (const auto& filename : filenames) {
    reset();
    ReadData(filename);
    int num_of_constriants_ = 8 * num_of_knots_ - 2;
    double warm_start = false;
    ql_speed_optimizer_ = std::make_shared<PhrAlmSpeedOptimizer>(
        num_of_knots_, num_of_constriants_, delta_t_, warm_start, s_init_);
    SetStartCondition();
    std::vector<double> opt_s;
    std::vector<double> opt_ds;
    std::vector<double> opt_dds;
    std::vector<double> opt_ddds;

    bool res = ql_speed_optimizer_->Optimize(&opt_s, &opt_ds, &opt_dds, &opt_ddds);

    AERROR << "PhrAlmSpeedOptimizerTest res: " << res;
    AINFO << "qlqp optimize filename is " << filename;

    // for (int i = 0; i < opt_s.size(); ++i) {
    //   AINFO << "s: " << opt_s.at(i)
    //         << ", ds: " << opt_ds.at(i)
    //         << ", dds: " << opt_dds.at(i);
    // }
    EXPECT_TRUE(res);
  }
#endif

#if 1
  reset();
  std::string filename =
        "/deepway/qlqp_log/speed_data/speed_optimizer_data_0.csv";
  ReadData(filename);
  int num_of_constriants_ = 8 * num_of_knots_ - 2;
  double warm_start = false;
  ql_speed_optimizer_ = std::make_shared<PhrAlmSpeedOptimizer>(
      num_of_knots_, num_of_constriants_, delta_t_, warm_start, s_init_);
  SetStartCondition();
  std::vector<double> opt_s;
  std::vector<double> opt_ds;
  std::vector<double> opt_dds;
  std::vector<double> opt_ddds;
  double time = 0.0;

  bool res =
      ql_speed_optimizer_->Optimize(&opt_s, &opt_ds, &opt_dds, &opt_ddds);
  for (int i = 1; i < opt_s.size(); ++i) {
    ADEBUG << "i: " << i << " , s " << opt_s[i] << " , ds: " << opt_ds[i]
           << " , dds: " << opt_dds[i] << " , ddds: " << opt_ddds[i];
  }
  AERROR << "PhrAlmSpeedOptimizerTest res: " << res;
  EXPECT_TRUE(res);
#endif
}

}  // namespace planning
}  // namespace deepway