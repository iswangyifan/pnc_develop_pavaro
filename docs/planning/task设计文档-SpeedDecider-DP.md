# task设计文档-SpeedDecider-DP

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-SpeedDecider设计文档**

|  编制：  |   |  日期：  |   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  杨海泉  |   2024-07-24   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

3.1 DP搜索1

3.1.1 离散化1

3.1.2 正向递推1

3.1.3 回溯搜索1

3.2 障碍物决策1

3.3 速度曲线重采样1

## 1 模块功能描述

 `SpeedDecider`的主要目的是根据上游计算出的`StGraphData`信息、障碍物信息 `Obsatcles`生成一条粗糙的`SpeedData`信息给到下游优化模块，并对障碍物添加决策信息`SetBoundaryType`

## 2 接口说明

```plaintext
class SpeedDecider : public Decider {
 public:
  SpeedDecider(const pnc::TaskConfig& config, 
               const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* frame) override;
};
```

当前 task 以 `Process()` 函数为计算主函数，具体如下：

1.  输入：
    

*   从`reference_line_info` 中获取 `StGraphDecider` 生成的 `StGraphData` 
    
*   从`reference_line_info`中获取`Obstacles`
    

1.  输出：
    

*   将计算结果赋值到 `reference_line_info`中的`speed_data`中；
    
*   设置 `STBoundary`中障碍物的决策 `BoundaryType`信息；
    

## 3 算法设计

## 3.1 DP搜索

### 3.1.1 离散化

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/1GXn4BNRvzwbODQ4/img/b4070f0a-e9d1-4436-a7b2-71d12ef1667d.png?x-oss-process=image/crop,x_0,y_0,w_876,h_652/ignore-error,1)

将连续的ST域进行离散化，使用两层for循环完成任务，S轴包含稠密区和稀疏区，T轴按固定间隔，如下

*   外层为T，分辨率为unit\_t\_
    
*   内层为S，分辨率为dense\_unit\_s\_(稠密)和sparse\_unit\_s\_(稀疏)
    

```c++
// cost_table_为双层vector，外层是t，内层是s，
cost_table_ = std::vector<std::vector<StGraphPoint>>(
                dimension_t_, std::vector<StGraphPoint>(dimension_s_, StGraphPoint()));

double curr_t = 0.0;        // 起点 t = 0
for (uint32_t i = 0; i < cost_table_.size(); ++i, curr_t += unit_t_) {
    auto& cost_table_i = cost_table_[i];
    double curr_s = 0.0;
    //先对dense_s 初始化
    for (uint32_t j = 0; j < dense_dimension_s_; ++j, curr_s += 
         dense_unit_s_) {
      cost_table_i[j].Init(i, j, STPoint(curr_s, curr_t));    
    }
    curr_s = static_cast<double>(dense_dimension_s_ - 1) * dense_unit_s_ +
             sparse_unit_s_;
    //再对sparse_s 初始化
    for (uint32_t j = dense_dimension_s_; j < cost_table_i.size();
         ++j, curr_s += sparse_unit_s_) {
      cost_table_i[j].Init(i, j, STPoint(curr_s, curr_t));    
    }
  }
```

### 3.1.2 正向递推

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/1GXn4BNRvzwbODQ4/img/3ebec15a-6e22-4a60-b984-7ae3ac50dc2e.png?x-oss-process=image/crop,x_949,y_0,w_864,h_638/ignore-error,1)

正向递推，即从前往后递推计算。在递推子节点时，需要使用GetRowRange()函数进行剪枝，该函数根据max\_acceleration\_（最大加速度）和max\_deceleration\_（最大减速度）计算下一时间点可能到达的s，即得到s的范围\[next\_lowest\_row， next\_highest\_row\]

```c++
// 下一轮循环的准备工作，更新范围 [next_lowest_row, next_highest_row]
for (size_t r = next_lowest_row; r <= next_highest_row; ++r) {
  const auto& cost_cr = cost_table_[c][r];
  if (cost_cr.total_cost() < std::numeric_limits<double>::infinity()) {
    size_t h_r = 0;
    size_t l_r = 0;
    GetRowRange(cost_cr, &h_r, &l_r);
    highest_row = std::max(highest_row, h_r);
    lowest_row  = std::min( lowest_row, l_r);
  }
}
next_highest_row = highest_row;
next_lowest_row  = lowest_row;
```
```c++
void GriddedPathTimeGraph::GetRowRange(const StGraphPoint& point,
                                       size_t* next_highest_row,
                                       size_t* next_lowest_row) {
  ...
  double acc_coeff = 0.5;
  ...
  const double s_upper_bound = v0 * unit_t_ +
                             acc_coeff * max_acceleration_ * t_squared +
                             point.point().s();
  ...
  const double s_lower_bound =
    std::fmax(0.0, v0 * unit_t_ + acc_coeff * max_deceleration_ * t_squared) +
    point.point().s();
}
```

使用CalculateCostAt( )函数计算每一个点的total\_cost，并更新父节点。

每一个点的total\_cost由四个部分组成，分别是

*   obstacle\_cost，障碍物cost
    
*   spatial\_potential\_cost，空间位置cost，与终点s的差值
    
*   pre\_total\_cost，前一个点的total\_cost
    
*   edge\_cost，由speed\_cost、acceleration\_cost、jerk\_cost组成
    

```c++
void GriddedPathTimeGraph::CalculateCostAt(
    const std::shared_ptr<StGraphMessage>& msg) {
  cost_cr.SetObstacleCost(dp_st_cost_.GetObstacleCost(cost_cr));
  ...
  cost_cr.SetSpatialPotentialCost(
      dp_st_cost_.GetSpatialPotentialCost(cost_cr));
  ...
  double cost = cost_cr.obstacle_cost() + 
                cost_cr.spatial_potential_cost() +
                pre_col[r_pre].total_cost() +
                CalculateEdgeCost(triple_pre_point, prepre_point, pre_point,
                                  curr_point, curr_speed_limit, 
                                  cruise_speed);
  ...
  if (cost < cost_cr.total_cost()) {
    cost_cr.SetTotalCost(cost);
    cost_cr.SetPrePoint(pre_col[r_pre]);    //找到每一个当前点的pre_point
    cost_cr.SetOptimalSpeed(pre_col[r_pre].GetOptimalSpeed() +
                            curr_a * unit_t_);
  }
}
```

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/1GXn4BNRvzwbODQ4/img/a7813ecd-e920-449d-9305-6a5f227f3331.png?x-oss-process=image/crop,x_948,y_712,w_884,h_647/ignore-error,1)

在更新当前节点的父节点时，使用速度上限得到前一个节点的最小的pre\_lowest\_s，将前一个节点的s范围限制在\[r\_low, r\]，其中r为当前节点行号。这么做的原因是因为不考虑倒车场景，s值只能不变或者递增。

```c++
static constexpr double kSpeedRangeBuffer = 0.20;
const double pre_lowest_s = 
    cost_cr.point().s() -
    FLAGS_planning_upper_speed_limit * (1 + kSpeedRangeBuffer) * unit_t_;
```

### 3.1.3 回溯搜索

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/1GXn4BNRvzwbODQ4/img/515bf2d4-2acd-46e1-ae6d-bce44f11fab9.png?x-oss-process=image/crop,x_0,y_711,w_880,h_648/ignore-error,1)

选择回溯起点，遍历每一列最后一个点，保存最小total\_cost的点，更新min\_cost。

找到min\_cost之后，依次回溯前一节点pre\_point，直至起点。

```c++
// 寻找best_end_point，并更新min_cost
for (const auto& row : cost_table_) {
  const StGraphPoint& cur_point = row.back();
  if (!std::isinf(cur_point.total_cost()) && cur_point.total_cost() < min_cost) {
    best_end_point = &cur_point;
    min_cost = cur_point.total_cost();
  }
}
// 回溯，得到最优的 speed_profile
std::vector<SpeedPoint> speed_profile;
const StGraphPoint* cur_point = best_end_point;
while (cur_point != nullptr) {
  SpeedPoint speed_point;
  speed_point.set_s(cur_point->point().s());
  speed_point.set_t(cur_point->point().t());
  speed_profile.push_back(speed_point);
  
  cur_point = cur_point->pre_point();
}
std::reverse(speed_profile.begin(), speed_profile.end());
```

## 3.2 障碍物决策

基于上一步搜索得到的速度曲线，对障碍物添加纵向决策。

**相关数据结构定义**

```plaintext
 enum BoundaryType {
    UNKNOWN,
    STOP,
    FOLLOW,
    YEILD,
    OVERTAKE,
    KEEP_CLEAR,
  };
```

**主要步骤**

遍历所有的`st_boundary`，判断每个`st_boundary`同速度曲线的位置关系`STLocation`

**相关数据结构定义**

```plaintext
  enum STLocation {
    ABOVE = 1,
    BELOW = 2,
  };
```

1.  位置关系判断
    

*   计算速度曲线在`st_boundary.min_t`时刻的`s_0`
    
*   根据 `s_0`同`s_lower = bottom_left_point().s()`及`s_lower = upper_left_point().s()`的关系设置`st_location`
    

`STLocation st_location = BELOW` 

*   如果 `s_0  < s_lower`, 则为`BELOW`
    
*   如果 `s_0  > s_lower`, 则为`ABOVE`
    

1.  更新障碍物决策
    

*   如果已经有`stop`的决策：`BoundaryType`为`stop` 跳过循环
    

*   如果障碍物`st_boundary`在速度曲线上方， 
    
    *    添加`follow`的纵向决策
        

*   如果障碍物`st_boundary`在 速度曲线下方
    
    *   添加`overtake`的纵向决策
        

## 3.3 速度曲线重采样

DP搜索的时间间隔与速度曲线要求的时间间隔不同，需要对DP搜索的结果进行重采样。

```c++
bool SpeedDecider::ResampleSpeedData(SpeedData* const speed_data) {
  std::vector<SpeedPoint> speed_profile;
  int index = 1;
  for (double t = 0; t <= t_length; t+= t_step) {
    if (t > speed_data->at(index).t()) {
      index++l;
    }
    if (index < speed_data->size()) {
      speed_profile.push_back(pnc::Interpolate(
        speed_data->at(index - 1), speed_data->at(index), t));
    }
  }
  *speed_data = SpeedData(speed_profile);
}
```