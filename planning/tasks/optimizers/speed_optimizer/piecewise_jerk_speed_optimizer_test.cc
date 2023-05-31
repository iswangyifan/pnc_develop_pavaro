/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/optimizers/speed_optimizer/piecewise_jerk_speed_optimizer.h"

#include <memory>
#include <vector>

#include "common/logger/logger.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
class PiecewiseJerkSpeedOptimizerTest : public ::testing::Test {
 public:
  virtual void SetUp() {
    num_of_knots_ = 5;
    delta_t_ = 0.1;
    s_init_ = {0.0, 10.0, 1.0};
    piecewise_jerk_speed_optimizer_ =
        std::make_shared<PiecewiseJerkSpeedOptimizer>(num_of_knots_, delta_t_,
                                                      s_init_);
    SetStartCondition();
  }

  void SetStartCondition() {
    // piecewise_jerk_speed_optimizer_->set_scale_factor({1.0, 10.0, 100.0});

    // weight
    piecewise_jerk_speed_optimizer_->set_weight_dds(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_ddds(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_a_c(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_s_ref(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_ds_ref(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_ds_stack(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_dds_stack(1.0);
    piecewise_jerk_speed_optimizer_->set_weight_ddds_stack(1.0);

    // s_bounds
    std::vector<std::pair<double, double>> s_bounds;
    for (int i = 0; i < num_of_knots_; i++) {
      s_bounds.emplace_back(0.0, 1000.0);
    }
    piecewise_jerk_speed_optimizer_->set_s_bounds(s_bounds);

    // ds_bounds
    std::vector<std::pair<double, double>> ds_bounds;
    for (int i = 0; i < num_of_knots_; i++) {
      ds_bounds.emplace_back(0.0, 28.0);
    }
    piecewise_jerk_speed_optimizer_->set_ds_bounds(ds_bounds);

    // dds_bounds
    piecewise_jerk_speed_optimizer_->set_dds_bounds(-3.0, 3.0);

    // ddds_bounds
    piecewise_jerk_speed_optimizer_->set_ddds_bounds(-10.0, 10.0);

    // stack_bounds
    piecewise_jerk_speed_optimizer_->set_ds_stack_bounds();
    piecewise_jerk_speed_optimizer_->set_dds_stack_bounds();
    piecewise_jerk_speed_optimizer_->set_ddds_stack_bounds();

    // s_ref   // ds_ref  // kappa_ref  // start_s
    std::vector<double> s_ref(num_of_knots_);
    std::vector<double> ds_ref(num_of_knots_);
    std::vector<double> kappa_ref(num_of_knots_);
    std::vector<double> start_s(6 * num_of_knots_ - 1, 0.0);
    for (int i = 0; i < num_of_knots_; i++) {
      double t = delta_t_ * i;
      s_ref[i] = s_init_[0] + s_init_[1] * t + 0.5 * s_init_[2] * t * t;
      ds_ref[i] = s_init_[1] + s_init_[2] * t;
      kappa_ref[i] = 0.0;
      start_s[i] = s_ref[i];
      start_s[num_of_knots_ + i] = ds_ref[i];
      start_s[2 * num_of_knots_ + i] = s_init_[2];
      // start_s[3 * num_of_knots_ + i] = 0.0;
      // start_s[4 * num_of_knots_ + i] = 0.0;
      // start_s[5 * num_of_knots_ + i] = 0.0;
    }
    piecewise_jerk_speed_optimizer_->set_s_ref(s_ref);
    piecewise_jerk_speed_optimizer_->set_ds_ref(ds_ref);
    piecewise_jerk_speed_optimizer_->set_kappa_ref(kappa_ref);
    piecewise_jerk_speed_optimizer_->set_start_s(start_s);
  }

 protected:
  int num_of_knots_;
  double delta_t_;
  std::array<double, 3> s_init_;
  std::shared_ptr<PiecewiseJerkSpeedOptimizer> piecewise_jerk_speed_optimizer_;
};

TEST_F(PiecewiseJerkSpeedOptimizerTest, Optimize) {
  std::vector<double> opt_s;
  std::vector<double> opt_ds;
  std::vector<double> opt_dds;
  bool res = piecewise_jerk_speed_optimizer_->Optimize(opt_s, opt_ds, opt_dds);
  EXPECT_TRUE(res);
}

}  // namespace planning
}  // namespace deepway