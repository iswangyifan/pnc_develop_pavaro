/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <fstream>
#include <memory>
#include <vector>
#include <unistd.h>
#include "chart_msgs/msg/debug.hpp"
#include "piecewise_jerk_speed_optimizer.h"
#include "planning_task_config.pb.h"
#include "rclcpp/rclcpp.hpp"

class SpeedOptimizerDebug : public rclcpp::Node {
 public:
  SpeedOptimizerDebug() : Node("speed_optimizer_debug") {}

  bool LoadData() {
    if (param_data_dir_ == "param_xxx.csv") {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                  "has not load data dir param !!");
      return false;
    }

    if (data_dir_ == param_data_dir_) {
      return true;
    } else {
      data_dir_ = param_data_dir_;
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "being load data !!!");
    }

    // clear
    ref_s_.clear();
    ref_ds_.clear();
    ref_dds_.clear();
    ref_kappa_.clear();
    s_bounds_.clear();
    ds_bounds_.clear();
    // GetData
    std::ifstream csv_data(data_dir_.c_str(), std::ios::in);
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

    piecewise_jerk_speed_optimizer_ = nullptr;
    piecewise_jerk_speed_optimizer_ =
        std::make_shared<deepway::planning::PiecewiseJerkSpeedOptimizer>(
            num_of_knots_, delta_t_, s_init_);

    return true;
  }

  void GetParam() {
    static bool declare_flag = false;
    if (!declare_flag) {
      declare_flag = true;
      this->declare_parameter<double>("dds_weight", 1);
      this->declare_parameter<double>("ddds_weight", 1);
      this->declare_parameter<double>("a_c_weight", 1);
      this->declare_parameter<double>("s_ref_weight", 1);
      this->declare_parameter<double>("ds_ref_weight", 1);
      this->declare_parameter<double>("dds_slack_weight", 1000);
      this->declare_parameter<double>("ddds_slack_weight", 1000);
      this->declare_parameter<std::string>("data_dir", "param_xxx.csv");
    }

    this->get_parameter("dds_weight", dds_weight_);
    this->get_parameter("ddds_weight", ddds_weight_);
    this->get_parameter("a_c_weight", a_c_weight_);
    this->get_parameter("s_ref_weight", s_ref_weight_);
    this->get_parameter("ds_ref_weight", ds_ref_weight_);
    this->get_parameter("dds_slack_weight", dds_slack_weight_);
    this->get_parameter("ddds_slack_weight", ddds_slack_weight_);
    this->get_parameter("data_dir", param_data_dir_);

    // if exist ?
    if (access(param_data_dir_.c_str(), F_OK) != 0) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), (param_data_dir_ + " data_dir error !!").c_str());
      param_data_dir_ = "param_xxx.csv";
    }
  }

  void SetStartCondition() {
    // weight
    deepway::planning::SpeedOptimizerWeights config;
    config.set_dds(dds_weight_);
    config.set_ddds(ddds_weight_);
    config.set_a_c(a_c_weight_);
    config.set_s_ref(s_ref_weight_);
    config.set_ds_ref(ds_ref_weight_);
    config.set_dds_slack(dds_slack_weight_);
    config.set_ddds_slack(ddds_slack_weight_);
    piecewise_jerk_speed_optimizer_->set_weight(config);

    // s_bounds
    piecewise_jerk_speed_optimizer_->set_s_bounds(s_bounds_);

    // ds_bounds
    piecewise_jerk_speed_optimizer_->set_ds_bounds(ds_bounds_);

    // dds_bounds
    piecewise_jerk_speed_optimizer_->set_dds_bounds(com_la_bound_,
                                                    com_ua_bound_);

    // ddds_bounds
    piecewise_jerk_speed_optimizer_->set_ddds_bounds(com_lj_bound_,
                                                     com_uj_bound_);

    // slack_bounds
    piecewise_jerk_speed_optimizer_->set_dds_slack_bounds(
        la_bound_ - com_la_bound_, ua_bound_ - com_ua_bound_);

    piecewise_jerk_speed_optimizer_->set_ddds_slack_bounds(
        lj_bound_ - com_lj_bound_, uj_bound_ - com_uj_bound_);

    // s_ref   // ds_ref  // kappa_ref  // start_s
    piecewise_jerk_speed_optimizer_->set_s_ref(ref_s_);
    piecewise_jerk_speed_optimizer_->set_ds_ref(ref_ds_);
    piecewise_jerk_speed_optimizer_->set_kappa_ref(ref_kappa_);
    std::vector<double> start_s(5 * num_of_knots_ - 1, 0.0);
    for (int i = 0; i < num_of_knots_; i++) {
      start_s[i] = ref_s_[i];
      start_s[num_of_knots_ + i] = ref_ds_[i];
      start_s[2 * num_of_knots_ + i] = ref_dds_[i];
    }

    piecewise_jerk_speed_optimizer_->set_warm_start_val(start_s);
  }

  void Optimize() {
    opt_s_.clear();
    opt_ds_.clear();
    opt_dds_.clear();
    opt_ddds_.clear();
    if (!(piecewise_jerk_speed_optimizer_->Optimize(&opt_s_, &opt_ds_,
                                                    &opt_dds_))) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "optimize failed !");
    } else {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "optimize succeed !");
      opt_ddds_.push_back(0.0);
      for (int i = 1; i < opt_dds_.size(); i++) {
        opt_ddds_.push_back((opt_dds_[i] - opt_dds_[i - 1]) / delta_t_);
      }
      if (opt_ddds_.size() > 1) {
        opt_ddds_.front() = opt_ddds_[1];
      }
    }
  }

  void PublishChartDisplay() {
    chart_msgs::msg::Debug debug_info;
    //(1)s-t
    chart_msgs::msg::Chart s_t_chart;
    s_t_chart.title = "s-t";
    s_t_chart.options.x.label_string = "t(s)";
    s_t_chart.options.y.label_string = "s(m)";
    s_t_chart.options.y.max = 100;
    s_t_chart.options.y.min = -1;
    s_t_chart.options.x.max = 8.1;
    s_t_chart.options.x.min = 0.0;
    // s_bound
    chart_msgs::msg::Line ls_bound_line;
    chart_msgs::msg::Line us_bound_line;
    ls_bound_line.label = "ls_bound";
    us_bound_line.label = "us_bound";
    ls_bound_line.line_type = 1;
    us_bound_line.line_type = 1;
    ls_bound_line.color.b = 1;  // blue
    us_bound_line.color.b = 1;  // blue
    for (int i = 0; i < s_bounds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = s_bounds_[i].first;
      ls_bound_line.point.push_back(point);
      point.y = s_bounds_[i].second;
      us_bound_line.point.push_back(point);
    }
    s_t_chart.lines.push_back(ls_bound_line);
    s_t_chart.lines.push_back(us_bound_line);

    // ref_s
    chart_msgs::msg::Line ref_s_line;
    ref_s_line.label = "ref_s";
    ref_s_line.line_type = 0;
    ref_s_line.color.r = 0;
    ref_s_line.color.g = 1;
    ref_s_line.color.b = 0;
    ref_s_line.color.a = 1.0;
    for (int i = 0; i < ref_s_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = ref_s_[i];
      ref_s_line.point.push_back(point);
    }
    s_t_chart.lines.push_back(ref_s_line);

    // s
    chart_msgs::msg::Line s_line;
    s_line.label = "qp";
    s_line.line_type = 0;
    s_line.color.r = 1;
    s_line.color.g = 0;
    s_line.color.b = 0;
    s_line.color.a = 1;
    for (int i = 0; i < opt_s_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = opt_s_[i];
      s_line.point.push_back(point);
    }
    s_t_chart.lines.push_back(s_line);

    debug_info.charts.push_back(s_t_chart);
    //(2)v-t
    chart_msgs::msg::Chart v_t_chart;
    v_t_chart.title = "v-t";
    v_t_chart.options.y.label_string = "v(m/s)";
    v_t_chart.options.x.label_string = "t(s)";
    v_t_chart.options.x.min = 0;
    v_t_chart.options.x.max = 8.1;
    v_t_chart.options.y.min = -0.2;
    v_t_chart.options.y.max = 24;
    // v_bound
    chart_msgs::msg::Line lv_bound_line;
    chart_msgs::msg::Line uv_bound_line;
    lv_bound_line.label = "lv_bound";
    uv_bound_line.label = "uv_bound";
    lv_bound_line.line_type = 1;
    uv_bound_line.line_type = 1;
    lv_bound_line.color.b = 1;
    uv_bound_line.color.b = 1;
    for (int i = 0; i < ds_bounds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = ds_bounds_[i].first;
      lv_bound_line.point.push_back(point);
      point.y = ds_bounds_[i].second;
      uv_bound_line.point.push_back(point);
    }
    v_t_chart.lines.push_back(lv_bound_line);
    v_t_chart.lines.push_back(uv_bound_line);
    // ref_v
    chart_msgs::msg::Line ref_v_line;
    ref_v_line.label = "ref_v";
    ref_v_line.line_type = 0;
    ref_v_line.color.r = 0;
    ref_v_line.color.g = 1;
    ref_v_line.color.b = 0;
    ref_v_line.color.a = 1.0;
    for (int i = 0; i < ref_ds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = ref_ds_[i];
      ref_v_line.point.push_back(point);
    }
    v_t_chart.lines.push_back(ref_v_line);
    // v
    chart_msgs::msg::Line v_line;
    v_line.label = "qp";
    v_line.line_type = 0;
    v_line.color.r = 1;
    v_line.color.g = 0;
    v_line.color.b = 0;
    v_line.color.a = 1;
    for (int i = 0; i < opt_ds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = opt_ds_[i];
      v_line.point.push_back(point);
    }
    v_t_chart.lines.push_back(v_line);

    debug_info.charts.push_back(v_t_chart);

    //(3)a-t
    chart_msgs::msg::Chart a_t_chart;
    a_t_chart.title = "a-t";
    a_t_chart.options.y.label_string = "a(m/s^2)";
    a_t_chart.options.x.label_string = "t(s)";
    a_t_chart.options.x.min = 0;
    a_t_chart.options.x.max = 8.1;
    a_t_chart.options.y.min = la_bound_ * 1.2;
    a_t_chart.options.y.max = ua_bound_ * 1.2;
    // ref_a
    chart_msgs::msg::Line ref_a_line;
    ref_a_line.label = "ref_v";
    ref_a_line.line_type = 0;
    ref_a_line.color.r = 0;
    ref_a_line.color.g = 1;
    ref_a_line.color.b = 0;
    ref_a_line.color.a = 1.0;
    for (int i = 0; i < ref_dds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = ref_dds_[i];
      ref_a_line.point.push_back(point);
    }
    a_t_chart.lines.push_back(ref_a_line);
    // a
    chart_msgs::msg::Line a_line;
    a_line.label = "qp";
    a_line.line_type = 0;
    a_line.color.r = 1;
    a_line.color.g = 0;
    a_line.color.b = 0;
    a_line.color.a = 1;
    for (int i = 0; i < opt_dds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = opt_dds_[i];
      a_line.point.push_back(point);
    }
    a_t_chart.lines.push_back(a_line);

    debug_info.charts.push_back(a_t_chart);

    //(4)j-t
    chart_msgs::msg::Chart j_t_chart;
    j_t_chart.title = "j-t";
    j_t_chart.options.y.label_string = "j(m/s^3)";
    j_t_chart.options.x.label_string = "t(s)";
    j_t_chart.options.x.min = 0;
    j_t_chart.options.x.max = 8.1;
    j_t_chart.options.y.min = lj_bound_ * 1.2;
    j_t_chart.options.y.max = uj_bound_ * 1.2;
    // j
    chart_msgs::msg::Line j_line;
    j_line.label = "qp";
    j_line.line_type = 0;
    j_line.color.r = 1;
    j_line.color.g = 0;
    j_line.color.b = 0;
    j_line.color.a = 1;
    for (int i = 0; i < opt_ddds_.size(); i++) {
      common_msgs::msg::Point2D point;
      point.x = i * delta_t_;
      point.y = opt_ddds_[i];
      j_line.point.push_back(point);
    }
    j_t_chart.lines.push_back(j_line);
    debug_info.charts.push_back(j_t_chart);

    chart_display_pub_->publish(debug_info);
  }

  std::string DebugString() {
    std::stringstream ss;
    ss << std::fixed << "\n"
       << "data_dir: " << param_data_dir_ << "\n"
       << "dds_weight: " << dds_weight_ << "\n"
       << "ddds_weight: " << ddds_weight_ << "\n"
       << "s_c_weight: " << a_c_weight_ << "\n"
       << "s_ref_weight: " << s_ref_weight_ << "\n"
       << "ds_ref_weight: " << ds_ref_weight_ << "\n"
       << "dds_slack_weight: " << dds_slack_weight_ << "\n"
       << "ddds_slack_weight: " << ddds_slack_weight_ << "\n"
       << "a_bound: [" << la_bound_ << " " << ua_bound_ << "] "
       << "com_a_bound: [" << com_la_bound_ << " " << com_ua_bound_ << "]\n"
       << "j_bound: [" << lj_bound_ << " " << uj_bound_ << "] "
       << "com_j_bound: [" << com_lj_bound_ << " " << com_uj_bound_ << "]\n";
    for (int i = 0; i < opt_s_.size(); i++) {
      ss << "t: " << i * delta_t_ << " s: " << opt_s_[i] << " v: " << opt_ds_[i]
         << " a: " << opt_dds_[i] << " j: " << opt_ddds_[i] << "\n";
    }
    return ss.str();
  }

  void TimerCallback1Hz() {
    //(1)get param
    GetParam();
    //(2)load data
    if (LoadData()) {
      //(2)set start condition
      SetStartCondition();
      //(3)optimize
      Optimize();
      //(4)publish chart display
      PublishChartDisplay();
      //(5)debug string
      auto str = DebugString();
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), str.c_str());
    }
  }

 private:
  double dds_weight_ = 1.0;
  double ddds_weight_ = 1.0;
  double a_c_weight_ = 1.0;
  double s_ref_weight_ = 1.0;
  double ds_ref_weight_ = 1.0;
  double dds_slack_weight_ = 1000.0;
  double ddds_slack_weight_ = 10000.0;

  double la_bound_ = -3.0;
  double ua_bound_ = 3.0;
  double lj_bound_ = -4.0;
  double uj_bound_ = 2.0;

  double com_la_bound_ = -2.0;
  double com_ua_bound_ = 1.5;
  double com_lj_bound_ = -2.0;
  double com_uj_bound_ = 1.0;

  int num_of_knots_;
  double delta_t_ = 0.1;
  std::array<double, 3> s_init_;
  std::vector<double> ref_s_, ref_ds_, ref_dds_, ref_kappa_;
  std::vector<std::pair<double, double>> s_bounds_, ds_bounds_;
  std::shared_ptr<deepway::planning::PiecewiseJerkSpeedOptimizer>
      piecewise_jerk_speed_optimizer_;

  std::vector<double> opt_s_;
  std::vector<double> opt_ds_;
  std::vector<double> opt_dds_;
  std::vector<double> opt_ddds_;

  rclcpp::Publisher<chart_msgs::msg::Debug>::SharedPtr chart_display_pub_ =
      this->create_publisher<chart_msgs::msg::Debug>("/chart_display", 1);

  rclcpp::TimerBase::SharedPtr timer_1Hz_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::milliseconds(1000),
      std::bind(&SpeedOptimizerDebug::TimerCallback1Hz, this));

  std::string data_dir_ = "xxx.csv";
  std::string param_data_dir_ = "param_xxx.csv";
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpeedOptimizerDebug>());
  rclcpp::shutdown();
  return 0;
}