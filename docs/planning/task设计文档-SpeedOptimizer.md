# task设计文档-SpeedOptimizer

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-SpeedOptimizer设计文档**

|  编制：  |  马朋涛  |  日期：  |   2023-04-17   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  马朋涛  |   2023-04-17   |  v1.0.0  |  初版设计文档  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

4 接口补充1

5 问题讨论1

## 1 模块功能描述

`SpeedOptimizer`模块根据`SpeedDecider`得到速度曲线和`StGraphData`的`StBoundary`边界信息，使用`piecewise_jerk`的方法进行速度曲线优化。

## 2 接口说明

## 3 算法设计

### 3.1 算法原理

采用`Apollo piecewise_jer`速度规划方法。

1.  优化目标：
    
    1.  纵向加速度优化目标；
        
    2.  纵向冲击度(加加速度)优化目标；
        
    3.  向心加速度优化目标，其中$\kappa\_{s\_i}$通过`SpeedDecider`得到的速度曲线初值得到，在时刻$t\_i$可以从速度曲线初值上得到$s\_i$，通过$s\_i$可以得到此点处的$\kappa$。对非线性曲率约束的简化处理。
        
    4.  速度曲线初值的位移跟踪误差优化目标；
        
    5.  速度曲线初值的速度跟踪误差优化目标；
        

$J = w\_{\ddot{s}} \* \sum^{n-1}\_{i=0}{\ddot{s}^2\_{i}} +      w\_{\dddot{s}} \* \sum^{n-2}\_{i=0}{\ddddot{s}^2\_{i \rightarrow i+1}} +      w\_{a\_{c}} \* \sum^{n-1}\_{i=0}{\dot{s}^2\_{i} \* \kappa (s\_{i})} \\ +     w\_{s\_{ref}} \* \sum^{n-1}\_{i=0}({s\_{i} - s\_{i,ref})^2} +     w\_{\dot{s}\_{ref}} \* \sum^{n-1}\_{i=0}{(\dot{s\_{i}} - \dot{s}\_{i,ref})^2}  \tag{1-1}$

2.  不等式约束：
    

车辆在不同速度段的加速能力是不同的，在此做了简化处理，即车辆在所有速度上的加速能力是相同的。

$s\_i \in s\_{free}(i \* \Delta t)  \\ \dot{s}\_{i} \in \[0, \dot{s}\_{max}\]  \\ \ddot{s}\_{i} \in \[\ddot{s}\_{min}, \ddot{s}\_{max}\]  \\ \dddot{s}\_{i \rightarrow i+1} \in \[\dddot{s}\_{min}, \dddot{s}\_{max}\]  \\ a\_{c\_i} \in \[-a\_{c\_{max}}, a\_{c\_{max}}\], a\_{c\_i} = \dot{s}^2\_{i} \* \kappa(s\_{i}) \tag{1-2}$

3.  等式约束：
    

$\begin{align} \ddot{s}\_{i+1} &= \ddot{s}\_{i} + \int^{\Delta t}\_{0} {\dddot{s}\_{i \rightarrow i+1}} dt                           = \ddot{s}\_{i} + \dddot{s}\_{i \rightarrow i+1} \times \Delta t \\ \dot{s}\_{i+1} &= \dot{s}\_{i} + \int^{\Delta t}\_{0} {\ddot{s}\_{i \rightarrow i+1}} dt                    = \dot{s}\_{i} + \ddot{s}\_{i} \times \Delta t                    + \frac{1}{2} \dddot{s}\_{i \rightarrow i+1} \times {\Delta t}^2 \\ s\_{i+1} &= s\_{i} + \int^{\Delta t}\_{0} {\dot{s}\_{i \rightarrow i+1}} dt           = s\_{i} + \dot{s}\_{i} \times \Delta t + \frac{1}{2} \ddot{s}\_{i} \times {\Delta t}^2          + \frac{1}{6} \dddot{s}\_{i \rightarrow i+1} \times {\Delta t}^3 \end{align} \tag{1-3}$

### 3.2 代码实现

#### 3.2.1 成员变量

```text/x-c++src
// 车辆配置参数，获取车辆速度加速度限制，在Init()函数中进行赋值
TruckConfig truck_config_;
// osqp热启动需要的参数，speeddata
std::vector<double> osqp_warm_start_x_;
std::vector<double> osqp_warm_start_y_;
```

#### 3.2.2 异常退出逻辑

1.  到达终点；
    
2.  路径规划得到的`path`为空；
    
3.  速度决策得到的`speeddata`为空；
    
4.  某一处的速度约束上边界小于下边界值；
    
5.  速度优化求解失败；
    

#### 3.2.3 位移约束

$s\_i$的约束通过`st_graph_data`上`st_boundary`的在时刻$t\_i$的上下限约束及其对应的决策类型确定。

1.  `STOP、YIELD、FOLLOW`决策类型：取`st_boundary`的下边界；
    
2.  `OVERTAKE`决策类型：取`st_boundary`的上边界；
    

```text/x-c++src
std::vector<std::pair<double, double>> s_bounds;
for (int i = 0; i < num_of_knots_; ++i) {
  double curr_t = i * delta_t;
  double s_lower_bound = 0.0;
  double s_upper_bound = path_length;
  for (const STBoundary* boundary : st_graph_data.st_boundaries()) {
    double s_lower = 0.0;
    double s_upper = 0.0;
    if (!boundary->GetUnblockSRange(curr_t, &s_upper, &s_lower)) {
        continue;
    }
    // buffer 从决策取
    switch (boundary->boundary_type()) {
        case STBoundary::BoundaryType::STOP:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KStopBuffer);
          break;
        case STBoundary::BoundaryType::YIELD:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KYieldBuffer);
          break;
        case STBoundary::BoundaryType::FOLLOW:
          s_upper_bound = std::fmin(s_upper_bound, s_upper - KFollowBuffer);
          break;
        case STBoundary::BoundaryType::OVERTAKE:
          s_lower_bound = std::fmax(s_lower_bound + KOverTakeBuffer, s_lower);
          break;
        default:
          break;
    }
    if (s_lower_bound > s_upper_bound) {
      return false;
    }
    s_bounds.emplace_back(s_lower_bound, s_upper_bound);
  }
}
```

#### 3.2.4 速度约束

我们知道限速约束是$v$关于位移$s$的函数，是非线性约束，在不采用$NLP$求解方法的情况下，采用`Apollo`的方式，通过`SpeedDecider`得到的速度曲线初值得到，在时刻$t\_i$可以从速度曲线初值上得到$s\_i$，通过$s\_i$可以得到此点处的$v\_{limit}$。

##### ①先要判断有没有超出约束，车速超过约束范围，需要根据起点的v和a放宽前几个点的速度约束；

②加松弛因子；

```text/x-c++src
std::vector<double> ref_x;
std::vector<double> centripetal_acc;
std::vector<std::pair<double, double>> s_dot_bounds;

const SpeedLimit& speed_limit = st_graph_data.speed_limit();

for (int i = 0; i < num_of_knots; ++i) {
  double curr_t = i * delta_t;
  pnc::SpeedPoint speed_point;
  speed_data.EvaluateByTime(curr_t, speed_point);
  const double s = speed_point.s();
  ref_x.push_back(s);
  pnc::PathPoint path_point = path_data.GetPathPointByS(s);
  centripetal_acc.push_back(std::fabs(path_point.kappa()) * 
                            config_.centripetal_acc_weight());
  double v_upper_limit = speed_limit.GetSpeedLimitByS(s);
  s_dot_bounds.emplace_back(0.0, v_upper_limit);
}
```

#### 3.2.4 优化求解

转到`OSQP`接口进行求解，略...

#### 3.2.5 输出结果

1.  清空`SpeedDecider`的结果；
    
2.  `Append`新的求解结果；
    
3.  补全到规划时域内轨迹点：和`osqp`最后一个点的值相同；
    

```text/x-c++src
// 情况原有数据
speed_data->clear();
// 增加新得到的结果(t, s, ds, dds, ddds)
speed_data->AppendSpeedPoint(0.0, s[0], ds[0], dds[0], 0.0);
for (int i = 1; i < num_of_knots; ++i) {
  if (ds[i] <= 0) {
    break;
  }
  speed_data->AppendSpeedPoint(delta_t * i, s[i], ds[i], dds[i],
                               (dds[i] - dds[i - 1]) / delta_t);
}
FillEnoughSpeedPoints(speed_data);

void FillEnoughSpeedPoints(SpeedData* const speed_data) {
  const SpeedPoint last_point = speed_data->back();
  if (last_point.t() >= FLAGS_fallback_total_time) {
    return;
  }
  for (double t = last_point.t() + FLAGS_fallback_time_unit;
       t < FLAGS_fallback_total_time; t += FLAGS_fallback_time_unit) {
    speed_data->AppendSpeedPoint(t, last_point.s(), 0.0, 0.0, 0.0);
  }
}
```

## 4 接口补充

1.  增加`QP`求解接口，首先实现`OSQP`，之后实现`hpipm`。
    

## 5 问题讨论

1.  在`StGraphDecider、SpeedDecider、SpeedOptimizer`中都会用一个阈值的`buffer`，例如`KFollowBuffer、KOvertakeBuffer`，需要统一起来。
    
    1.  `StGraphDecider`计算的`StBoundary`不加这些`buffer`，表示障碍物真实情况，在`StBoundary`决策类型处，额外定义`buffer`大小；
        
    2.  `~~StGraphDecider~~`~~计算的~~`~~StBoundary~~`~~不加这些~~`~~buffer~~`~~，表示障碍物真实情况，使用~~`~~gflags~~`~~统一规定这些~~`~~buffer~~`~~。~~
        

![c949d1330f0df70dd8795d00970e4d2e.jpeg](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/93M0OzN0yvNMOzeE/img/9ba6ab5c-62ec-4bbd-a0d5-5e8ed774fbae.jpeg)