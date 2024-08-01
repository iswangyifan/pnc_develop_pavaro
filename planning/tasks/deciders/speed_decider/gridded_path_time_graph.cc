/******************************************************************************
 * Copyright 2024 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/planning_gflags/planning_gflags.h"
#include "tasks/deciders/speed_decider/gridded_path_time_graph.h"


namespace deepway {
namespace planning {
namespace {
  static constexpr double kDoubleEpsilon = 1.0e-6;
}

using BoundaryType = STBoundary::BoundaryType;
using SpeedPoint = pnc::SpeedPoint;
using PointFactory = pnc::PointFactory;
using TrajectoryPoint = pnc::TrajectoryPoint;

GriddedPathTimeGraph::GriddedPathTimeGraph(
    const StGraphData& st_graph_data,
    const IndexedObstacles& obstacles,
    const TrajectoryPoint& init_point,
    const std::shared_ptr<ReferenceLineInfo>& reference_line_info)
    : st_graph_data_(st_graph_data),
      obstacles_(obstacles),
      init_point_(init_point),
      reference_line_info_(reference_line_info) {
  // 参数暂时先给定
  total_length_t_ = FLAGS_trajectory_time_length; 
  unit_t_ = 1.0;
  total_length_s_ = st_graph_data_.path_length();
  dense_unit_s_ = 0.1;
  sparse_unit_s_ = 0.5;
  dense_dimension_s_ = 101;
  max_acceleration_ = FLAGS_comfortable_longitudinal_acceleration_upper_bound; // 0.8
  max_deceleration_ = -2.5;

  dp_st_cost_ = std::make_shared<DpStCost>(
      unit_t_, total_length_t_, total_length_s_, obstacles_, init_point_);
}

/******
 * dp搜索主流程：
 * 1.初始化CostTable
 * 2.初始化限速查询表
 * 3.计算所有cost，更新CostTable
 * 4.回溯，得到SpeedProfile
 ******/
bool GriddedPathTimeGraph::Search(SpeedData* const speed_data) {
  static constexpr double kBounadryEpsilon = 1e-2;
  for (const auto& boundary : st_graph_data_.st_boundaries()) {
    // 不会影响车辆行进，不予考虑
    if (boundary->boundary_type() == BoundaryType::KEEP_CLEAR) {
      continue;
    }

    // 如果起点在boundary内部，则车辆此时不能移动，[0, t]范围内s=0
    if (boundary->IsPointInBoundary({0.0, 0.0}) ||
        (std::fabs(boundary->min_t()) < kBounadryEpsilon &&
         std::fabs(boundary->min_s()) < kBounadryEpsilon)) {
      dimension_t_ = static_cast<uint32_t>(std::ceil(
                     total_length_t_ / static_cast<double>(unit_t_))) + 1;
      std::vector<SpeedPoint> speed_profile;
      double t = 0.0;
      for (uint32_t i = 0; i < dimension_t_; ++i, t += unit_t_) {
        speed_profile.push_back(PointFactory::ToSpeedPoint(0, t));
      }
      *speed_data = SpeedData(speed_profile);
      return true;
    }

  }

  // 1.初始化CostTable
  if (!InitCostTable()) {
    AERROR << "Initialize cost table failed.";
    return false;
  }

  // 2.初始化限速查询表
  if (!InitSpeedLimitLookUp()) {
    AERROR << "Initialize speed limit lookup table failed.";
    return false;
  }

  // 3.计算所有cost, 更新CostTable
  if (!CalculateTotalCost()) {
    AERROR << "Calculate total cost failed.";
    return false;
  }

  // 4.回溯，得到SpeedProfile
  if (!RetrieveSpeedProfile(speed_data)) {
    AERROR << "Retrieve best speed profile failed.";
    return false;
  }

  return true;
}

/******
 * cost_table初始化：
 * 1.t和s方向的初始化
 * 2.两层for循环完成初始化
 ******/
bool GriddedPathTimeGraph::InitCostTable() {
  // Sanity check for numerical stability
  if (unit_t_ < kDoubleEpsilon) {
    AERROR << "unit_t is smaller than the kDoubleEpsilon.";
    return false;
  }
  // Sanity check on s dimension setting
  if (dense_dimension_s_ < 1) {
    AERROR << "dense_dimension_s is at least 1.";
    return false;
  }

  // t方向的离散化
  dimension_t_ = static_cast<uint32_t>(std::ceil(
      total_length_t_ / static_cast<double>(unit_t_))) + 1;
  
  // s方向的离散化
  double sparse_length_s = total_length_s_ - 
      static_cast<double>(dense_dimension_s_ - 1) * dense_unit_s_;

  // 稀疏和稠密距离计算
  sparse_dimension_s_ = 
      sparse_length_s > std::numeric_limits<double>::epsilon() ?
      static_cast<uint32_t>(std::ceil(sparse_length_s / sparse_unit_s_)) : 0;
  
  dense_dimension_s_ = 
      sparse_length_s > std::numeric_limits<double>::epsilon() ?
      dense_dimension_s_ : 
      static_cast<uint32_t>(std::ceil(total_length_s_ / dense_unit_s_)) + 1;
  
  dimension_s_ = dense_dimension_s_ + sparse_dimension_s_;

  // Sanity Check
  if (dimension_t_ < 1 || dimension_s_ < 1) {
    AERROR << "Dp st cost table size incorrect.";
    return false;
  }

  // cost_table_为双层vector，外层是t，内层是s
  cost_table_ = std::vector<std::vector<StGraphPoint>>(
      dimension_t_, std::vector<StGraphPoint>(dimension_s_, StGraphPoint()));

  double curr_t = 0.0;
  for (uint32_t i = 0; i < cost_table_.size(); ++i, curr_t += unit_t_) {
    auto& cost_table_i = cost_table_[i];
    double curr_s = 0.0;
    // 初始化稠密区
    for (uint32_t j = 0; j < dense_dimension_s_; ++j, curr_s += dense_unit_s_) {
      cost_table_i[j].Init(i, j, STPoint(curr_s, curr_t));
    }
    curr_s = static_cast<double>(dense_dimension_s_ - 1) * dense_unit_s_ +
        sparse_unit_s_;
    // 初始化稀疏区
    for (uint32_t j = dense_dimension_s_; j < cost_table_i.size(); 
         ++j, curr_s += sparse_unit_s_) {
      cost_table_i[j].Init(i, j, STPoint(curr_s, curr_t));
    }
  }

  // spatial_distance_by_index_为 cost_table_的第一列的s值，方便后续计算
  const auto& cost_table_0 = cost_table_[0];
  spatial_distance_by_index_ = std::vector<double>(cost_table_0.size(), 0);
  for (uint32_t i = 0; i < cost_table_0.size(); ++i) {
    spatial_distance_by_index_[i] = cost_table_0[i].point().s();
  }
 
  return true;
}

/******
 * 初始化限速信息：
 * 1.参考线上的限速
 * 2.某些固定位置的限速
 ******/
bool GriddedPathTimeGraph::InitSpeedLimitLookUp() {
  speed_limit_by_index_.clear();
  speed_limit_by_index_.resize(dimension_s_);
  const auto& speed_limit = st_graph_data_.speed_limit();
  for (uint32_t i = 0; i < dimension_s_; ++i) {
    speed_limit.GetSpeedLimitByS(cost_table_[0][i].point().s(), &speed_limit_by_index_[i]);
    speed_limit_by_index_[i] = 
        std::fmin(speed_limit_by_index_[i], reference_line_info_->cruise_speed());
    // ADEBUG << "s, speed_limit: " 
    //        << cost_table_[0][i].point().s() << ", " << speed_limit_by_index_[i];
  }

  return true;
}

/******
 * 动态规划的主体
 * 两层for循环遍历cost_table, t外循环, s内循环
 * 调用CalculateCostAt()计算total_cost
 ******/
bool GriddedPathTimeGraph::CalculateTotalCost() {
  // 通过GetRowRange()计算出s的范围，剪枝操作
  size_t next_highest_row = 0;
  size_t next_lowest_row = 0;

  // 外循环，每一列的index，即每一个t
  static constexpr bool kEnableMultiThreadInDpStGraph = false; // 多线程标志位
  // ADEBUG << "(c, r) = " << cost_table_.size() << ", " << cost_table_[0].size();
  for (size_t c = 0; c < cost_table_.size(); ++c) {
    // ADEBUG << "外循环c";
    size_t highest_row = 0;
    size_t lowest_row = cost_table_.back().size() - 1;
    // ADEBUG << "c, h_r, l_r = " << c << ", " << highest_row << ", " << lowest_row;

    // count为每一列的点数
    int count = static_cast<int>(next_highest_row) - static_cast<int>(next_lowest_row) + 1;
    // ADEBUG << "count: " << count;
    if (count > 0) {
      // 多线程
      std::vector<std::future<void>> results;
      // 内循环，每行的index，即每一个s
      for (size_t r = next_lowest_row; r <= next_highest_row; ++r) {
        auto msg = std::make_shared<StGraphMessage>(c, r);
        // ADEBUG << "内循环r";
        if (kEnableMultiThreadInDpStGraph) {
          results.push_back(
            std::async(std::launch::async, &GriddedPathTimeGraph::CalculateCostAt, this, msg));
        } else {
          CalculateCostAt(msg);
          
        }
      }
      if (kEnableMultiThreadInDpStGraph) {
        for (auto& result : results) {
          result.get();
        }
      }
    }

    // 下一轮循环的准备工作
    // 遍历当前列中行号在[next_lowest_row,next_highest_row] 的点，
    // 找到 highest_row 和 lowest_row，
    // 以此来更新下一轮循环需要的next_highest_row、next_lowest_row
    for (size_t r = next_lowest_row; r <= next_highest_row; ++r) {
      const auto& cost_cr = cost_table_[c][r];
      if (cost_cr.total_cost() < std::numeric_limits<double>::infinity()) {
        size_t h_r = 0;
        size_t l_r = 0;
        GetRowRange(cost_cr, &h_r, &l_r);
        // ADEBUG << "cost_cr, h_r, l_r = " << cost_cr.total_cost() << ", " << h_r << ", " << l_r;
        highest_row = std::max(highest_row, h_r);
        lowest_row = std::min(lowest_row, l_r);
      }
    }
    next_highest_row = highest_row;
    next_lowest_row = lowest_row;
    // ADEBUG << "next_highest_row, next_lowest_row = " << next_highest_row << ", " << next_lowest_row;
  }

  return true;
}

/******
 * 回溯，得到最优 speed_data
 ******/
bool GriddedPathTimeGraph::RetrieveSpeedProfile(SpeedData* const speed_data) {
  double min_cost = std::numeric_limits<double>::infinity();
  const StGraphPoint* best_end_point = nullptr;
  // 从cost_table_最后一列找 min_cost
  for (const StGraphPoint& cur_point : cost_table_.back()) {
    if (!std::isinf(cur_point.total_cost()) && cur_point.total_cost() < min_cost) {
      best_end_point = &cur_point;
      min_cost = cur_point.total_cost();
    }
  }

  // 遍历每一列的最后一个点，找正在的best_end_point，并更新min_cost
  // 这里不直接将最后一列的min_cost点作为最佳终点呢？
  // 因为采样时间是一个预估时间，在此之前的各列最后一个点可能已经到达终点
  for (const auto& row : cost_table_) {
    const StGraphPoint& cur_point = row.back();
    if (!std::isinf(cur_point.total_cost()) && cur_point.total_cost() < min_cost) {
      best_end_point = &cur_point;
      min_cost = cur_point.total_cost();
    }
  }

  if (best_end_point == nullptr) {
    AERROR << "Fail to find the best feasible trajectory.";;
    return false;
  }

  // 回溯，得到最优的 speed_profile
  std::vector<SpeedPoint> speed_profile;
  const StGraphPoint* cur_point = best_end_point;
  while (cur_point != nullptr) {
    SpeedPoint speed_point;
    speed_point.set_s(cur_point->point().s());
    speed_point.set_t(cur_point->point().t());
    speed_profile.push_back(speed_point);
    
    // ADEBUG << "t, obstacle_cost, spatial_potential_cost, total_cost: " 
    //        << cur_point->point().t() << ", " 
    //        << cur_point->obstacle_cost() << ", " 
    //        << cur_point->spatial_potential_cost() << ", "
    //        << cur_point->total_cost();

    cur_point = cur_point->pre_point();
  }
  std::reverse(speed_profile.begin(), speed_profile.end());

  static constexpr double kEpsilon = std::numeric_limits<double>::epsilon();
  if (speed_profile.front().t() > kEpsilon || speed_profile.front().s() > kEpsilon) {
    AERROR << "Fail to retrieve speed profile.";
    return false;
  }

  // 计算每个点的速度 v
  for (size_t i = 0; i < speed_profile.size(); ++i) {
    double v = 0.0;
    if (i >= 1) {
      v = (speed_profile[i].s() - speed_profile[i - 1].s()) /
          (speed_profile[i].t() - speed_profile[i - 1].t() + 1e-3);
    } else {
      v = init_point_.v();
    }
    speed_profile[i].set_v(v);
  }

  // 计算每个点的加速度a
  for (size_t i = 0; i < speed_profile.size(); ++i) {
    double a = 0.0;
    if (i >= 1) {
      a = (speed_profile[i].v() - speed_profile[i - 1].v()) /
          (speed_profile[i].t() - speed_profile[i - 1].t() + 1e-3);
    } else {
      a = init_point_.a();
    }
    speed_profile[i].set_a(a);
  }

  // 计算每个点的加加速度da
  for (size_t i = 0; i < speed_profile.size(); ++i) {
    double da = 0.0;
    if (i >= 1) {
      da = (speed_profile[i].a() - speed_profile[i - 1].a()) /
           (speed_profile[i].t() - speed_profile[i - 1].t() + 1e-3);
    } else {
      da = init_point_.da();
    }
    
    speed_profile[i].set_da(da);
  }

  // 填充直到8s的点
    if (speed_profile.back().t() < FLAGS_trajectory_time_length) {
    double s = speed_profile.back().s();
    double v = speed_profile.back().v();
    for (double t = speed_profile.back().t() + unit_t_; 
         t <= FLAGS_trajectory_time_length;
         t += unit_t_) {
      s += speed_profile.back().v() * unit_t_;
      SpeedPoint speed_point;
      speed_point.set_t(t);
      speed_point.set_s(s);
      speed_point.set_v(v);
      speed_point.set_a(0.0);
      speed_point.set_da(0.0);
      speed_profile.push_back(speed_point);
    }
  }

  *speed_data = SpeedData(speed_profile);

  for (size_t i = 0; i < speed_profile.size(); ++i) {
    ADEBUG << "t, s, v: " 
            << speed_profile[i].t() << ", " 
            << speed_profile[i].s() << ", " 
            << speed_profile[i].v() << ", ";
  }

  return true;
}

void GriddedPathTimeGraph::CalculateCostAt(const std::shared_ptr<StGraphMessage>& msg) {
  const uint32_t c = msg->c;
  const uint32_t r = msg->r;
  auto& cost_cr = cost_table_[c][r];

  // 计算空间潜在cost
  cost_cr.SetSpatialPotentialCost(dp_st_cost_->GetSpatialPotentialCost(cost_cr));

  const auto& cost_init = cost_table_[0][0];
  // 第0列的特殊处理，设置起始点的TotalCost为0
  if (c == 0) {
    cost_cr.SetTotalCost(0.0);
    cost_cr.SetOptimalSpeed(init_point_.v());
    // ADEBUG << "c, cost: " << c << ", " << cost_cr.total_cost();
    return;
  }

  const double speed_limit = speed_limit_by_index_[r];
  const double cruise_speed = reference_line_info_->cruise_speed();
  const double min_s_consider_speed = dense_unit_s_ * dimension_t_;

  // 第一列的特殊处理
  if (c == 1) {
    const double acc = 
        2 * (cost_cr.point().s() / unit_t_ - init_point_.v()) / unit_t_;
    //加速度、减速度超出范围，返回
    if (acc < max_deceleration_ || acc > max_acceleration_) {
      return;
    }
    if (init_point_.v() + acc * unit_t_ < -kDoubleEpsilon &&
        cost_cr.point().s() > min_s_consider_speed) {
      return;
    }
    // 当前点与起始点的连线与stboundary有重叠，返回
    if (CheckOverlapOnDpStGraph(st_graph_data_.st_boundaries(), cost_cr, cost_init)) {
      return;
    }
    // 计算obstale_cost，如果为无穷大，则停止
    cost_cr.SetPrePoint(cost_init);
    cost_cr.SetObstacleCost(dp_st_cost_->GetObstacleCost(cost_cr));
    if (cost_cr.obstacle_cost() > std::numeric_limits<double>::max()) {
      return;
    }
    cost_cr.SetPrePoint(cost_init);
    // 计算当前点的total_cost
    double total_cost = cost_cr.obstacle_cost() + cost_cr.spatial_potential_cost() +
                        cost_init.total_cost() +
                        CalculateEdgeCostForSecondCol(r, speed_limit, cruise_speed);
    cost_cr.SetTotalCost(total_cost);
    cost_cr.SetPrePoint(cost_init);
    cost_cr.SetOptimalSpeed(init_point_.v() + acc * unit_t_);
    return;
  }

  static constexpr double kSpeedRangeBuffer = 0.20;
  // 由当前点推出能到达该点的前一列最小的s
  // 将当前点的s缩小[r_low,r]
  // TODO: FLAGS_planning_upper_speed_limit由cruise_speed替代
  const double pre_lowest_s = 
      cost_cr.point().s() - cruise_speed * (1 + kSpeedRangeBuffer) * unit_t_;
  const auto pre_lowest_itr = std::lower_bound(spatial_distance_by_index_.begin(),
                                               spatial_distance_by_index_.end(),
                                               pre_lowest_s);
  // 计算pre_lowest_s的index
  uint32_t r_low = 0;
  if (pre_lowest_itr == spatial_distance_by_index_.end()) {
    r_low = dimension_s_ - 1;
  } else {
    r_low = static_cast<uint32_t>(
        std::distance(spatial_distance_by_index_.begin(), pre_lowest_itr));
  }

  const uint32_t r_pre_size = r - r_low + 1;
  const auto& pre_col = cost_table_[c - 1];
  double curr_speed_limit = speed_limit;

  // 第二列的特殊处理
  if (c == 2) {
    // 对于前一列，遍历从r->r_low的点， 
    // 依据重新算得的cost，当前点的pre_point，也就是DP过程的状态转移方程
    for (uint32_t i = 0; i < r_pre_size; ++i) {
      uint32_t r_pre = r - i;
      if (std::isinf(pre_col[r_pre].total_cost()) ||
          pre_col[r_pre].pre_point() == nullptr) {
        continue;
      }
      // 当前点的加速度
      // TODO: 这个公式乘以2感觉怪怪的
      const double curr_a = 
          2 * ((cost_cr.point().s() - pre_col[r_pre].point().s()) / unit_t_ -
          pre_col[r_pre].GetOptimalSpeed()) / unit_t_;
      if (curr_a < (max_deceleration_ - 0.1) || curr_a > (max_acceleration_ + 0.1)) {
        continue;
      }
      if (pre_col[r_pre].GetOptimalSpeed() + curr_a * unit_t_ < -kDoubleEpsilon &&
          cost_cr.point().s() > min_s_consider_speed) {
        continue;
      }

      // 当前点与前一个点的连线是不是在boundary里
      if (CheckOverlapOnDpStGraph(st_graph_data_.st_boundaries(), 
                                  cost_cr, 
                                  pre_col[r_pre])) {
        continue;
      }
      // 计算obstale_cost，如果为无穷大，则停止
      cost_cr.SetPrePoint(pre_col[r_pre]);
      cost_cr.SetObstacleCost(dp_st_cost_->GetObstacleCost(cost_cr));
      if (cost_cr.obstacle_cost() > std::numeric_limits<double>::max()) {
        return;
      }
      curr_speed_limit = std::fmin(curr_speed_limit, speed_limit_by_index_[r_pre]);

      const double cost = cost_cr.obstacle_cost() +
                          cost_cr.spatial_potential_cost() +
                          pre_col[r_pre].total_cost() +
                          CalculateEdgeCostForThirdCol(
                              r, r_pre, curr_speed_limit, cruise_speed);
      // ADEBUG << "c, cost: " << c << ", " << cost;
      if (cost < cost_cr.total_cost()) {
        cost_cr.SetTotalCost(cost);
        cost_cr.SetPrePoint(pre_col[r_pre]);    //找到每一个当前点的pre_point
        cost_cr.SetOptimalSpeed(pre_col[r_pre].GetOptimalSpeed() + curr_a * unit_t_);
      }
    }
    return;
  }

  // 第三列，及以后列的处理
  // 依据重新算得的cost，当前点的pre_point，也就是DP过程的状态转移方程
  for (uint32_t i = 0; i < r_pre_size; ++i) {
    uint32_t r_pre = r - i;
    if (std::isinf(pre_col[r_pre].total_cost()) ||
        pre_col[r_pre].pre_point() == nullptr) {
      continue;
    }
    const double curr_a = 
        2 * ((cost_cr.point().s() - pre_col[r_pre].point().s()) / unit_t_ -
        pre_col[r_pre].GetOptimalSpeed()) / unit_t_;
    if (curr_a > max_acceleration_ || curr_a < max_deceleration_) {
      continue;
    }
    if (pre_col[r_pre].GetOptimalSpeed() + curr_a * unit_t_ < -kDoubleEpsilon &&
        cost_cr.point().s() > min_s_consider_speed) {
      continue;
    }
    if (CheckOverlapOnDpStGraph(st_graph_data_.st_boundaries(), 
                                cost_cr,
                                pre_col[r_pre])) {
      continue;
    }
    uint32_t r_prepre = pre_col[r_pre].pre_point()->index_s();
    const StGraphPoint& prepre_graph_point = cost_table_[c - 2][r_prepre];
    if (std::isinf(prepre_graph_point.total_cost())) {
      continue;
    }
    if (!prepre_graph_point.pre_point()) {
      continue;
    }
    // 计算obstale_cost，如果为无穷大，则停止
    cost_cr.SetPrePoint(pre_col[r_pre]);
    cost_cr.SetObstacleCost(dp_st_cost_->GetObstacleCost(cost_cr));
    if (cost_cr.obstacle_cost() > std::numeric_limits<double>::max()) {
      return;
    }
    //上上上个点，上上个点，上个点，当前点
    const STPoint& triple_pre_point = prepre_graph_point.pre_point()->point(); 
    const STPoint& prepre_point = prepre_graph_point.point(); 
    const STPoint& pre_point = pre_col[r_pre].point(); 
    const STPoint& curr_point = cost_cr.point();
    curr_speed_limit = std::fmin(curr_speed_limit, speed_limit_by_index_[r_pre]);
    double cost = cost_cr.obstacle_cost() + cost_cr.spatial_potential_cost() +
                  pre_col[r_pre].total_cost() +
                  CalculateEdgeCost(triple_pre_point, prepre_point, pre_point,
                                    curr_point, curr_speed_limit, cruise_speed);
    // ADEBUG << "c, cost: " << c << ", " << cost;
    if (cost < cost_cr.total_cost()) {
      cost_cr.SetTotalCost(cost);
      cost_cr.SetPrePoint(pre_col[r_pre]);
      cost_cr.SetOptimalSpeed(pre_col[r_pre].GetOptimalSpeed() + curr_a * unit_t_);
    }
  }
}

/******
 * EdgeCost，包含 速度、加速度、jerk三部分
 ******/
double GriddedPathTimeGraph::CalculateEdgeCost(
    const STPoint& first, const STPoint& second, const STPoint& third,
    const STPoint& forth, const double speed_limit, const double cruise_speed) {
  double cost = dp_st_cost_->GetSpeedCost(third, forth, speed_limit, cruise_speed) +
                dp_st_cost_->GetAccelCostByThreePoints(second, third, forth) +
                dp_st_cost_->GetJerkCostByFourPoints(first, second, third, forth);
  return cost;
}

/******
 * 边界情况，第二列的特殊处理
 ******/
double GriddedPathTimeGraph::CalculateEdgeCostForSecondCol(
    const uint32_t row, const double speed_limit, const double cruise_speed) {
  double init_speed = init_point_.v();
  double init_acc = init_point_.a();
  const STPoint& pre_point = cost_table_[0][0].point();
  const STPoint& curr_point = cost_table_[1][row].point();
  double cost = dp_st_cost_->GetSpeedCost(pre_point, curr_point, speed_limit, cruise_speed) +
                dp_st_cost_->GetAccelCostByTwoPoints(init_speed, pre_point, curr_point) +
                dp_st_cost_->GetJerkCostByTwoPoints(init_speed, init_acc, pre_point,curr_point);
  // ADEBUG << "speed_limit, cruise_speed, init_speed: " << speed_limit << ", " << cruise_speed << ", " << init_speed;
  // ADEBUG << "cost speed, accel, jerk: "
  //        << dp_st_cost_->GetSpeedCost(pre_point, curr_point, speed_limit, cruise_speed) << ", "
  //        << dp_st_cost_->GetAccelCostByTwoPoints(init_speed, pre_point, curr_point) << ", "
  //        << dp_st_cost_->GetJerkCostByTwoPoints(init_speed, init_acc, pre_point,curr_point);
  return cost;
}

/******
 * 边界情况，第三列的特殊处理
 ******/
double GriddedPathTimeGraph::CalculateEdgeCostForThirdCol(const uint32_t curr_row, 
                                                          const uint32_t pre_row, 
                                                          const double speed_limit,
                                                          const double cruise_speed) {
  double init_speed = init_point_.v();
  const STPoint& first = cost_table_[0][0].point();
  const STPoint& second = cost_table_[1][pre_row].point();
  const STPoint& third = cost_table_[2][curr_row].point();
  double cost = dp_st_cost_->GetSpeedCost(second, third, speed_limit, cruise_speed) +
                dp_st_cost_->GetAccelCostByThreePoints(first, second, third) +
                dp_st_cost_->GetJerkCostByThreePoints(init_speed, first, second, third);
  return cost;
}

/******
 * 找到s的范围
 ******/
void GriddedPathTimeGraph::GetRowRange(const StGraphPoint& point, 
                                       size_t* next_highest_row, 
                                       size_t* next_lowest_row) {
  double v0 = 0.0;
  double acc_coeff = 0.5;
  if (!point.pre_point()) {
    v0 = init_point_.v();
  } else {
    v0 = point.GetOptimalSpeed();
  }

  const auto max_s_size = dimension_s_ - 1;
  const double t_squared = unit_t_ * unit_t_;
  const double s_upper_bound = v0 * unit_t_ +
                               acc_coeff * max_acceleration_ * t_squared +
                               point.point().s();
  const auto next_highest_itr = 
      std::lower_bound(spatial_distance_by_index_.begin(),
                       spatial_distance_by_index_.end(),
                       s_upper_bound);
  if (next_highest_itr == spatial_distance_by_index_.end()) {
    *next_highest_row = max_s_size;
  } else {
    *next_highest_row = 
        std::distance(spatial_distance_by_index_.begin(), next_highest_itr);
  }

  const double s_lower_bound = 
      std::fmax(0.0, v0 * unit_t_ + acc_coeff * max_deceleration_ * t_squared) +
      point.point().s();
  const auto next_lowest_itr = 
      std::lower_bound(spatial_distance_by_index_.begin(),
                       spatial_distance_by_index_.end(),
                       s_lower_bound);
  if (next_lowest_itr == spatial_distance_by_index_.end()) {
    *next_lowest_row = max_s_size;
  } else {
    *next_lowest_row = std::distance(spatial_distance_by_index_.begin(), next_lowest_itr);
  }
}

/******
 * 使用线性插值作为闭环动力学的连续时间碰撞检查
 ******/
bool GriddedPathTimeGraph::CheckOverlapOnDpStGraph(const std::vector<const STBoundary*>& boundaries,
                                                   const StGraphPoint& p1, 
                                                   const StGraphPoint& p2) {
  for (const auto* boundary : boundaries) {
    if (boundary->boundary_type() == BoundaryType::KEEP_CLEAR) {
      continue;
    }
    // 检查矩形和线段之间是否有碰撞
    if (boundary->HasOverlap({p1.point(), p2.point()})) {
      return true;
    }
  }
  return false;
}


} // namespace planning
} // namespace deepway