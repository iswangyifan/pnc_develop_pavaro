# task设计文档-StGraphDecider

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-StGraphDecider设计文档**

|  编制：  |  马朋涛  |  日期：  |   2023-04-12   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  马朋涛  |   2023-04-12   |  v1.0.0  |  初版设计文档  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

2.1 相关数据结构1

3 算法设计1

3.1 计算STBoundary1

3.1.1 计算单个Obstacle的STBoundary1

3.1.2 计算stop决策类型的STBoundary1

3.1.3 计算带有决策的Obstacle的STBoundary1

3.2 计算SpeedLimit1

4 接口补充1

5 问题讨论1

## 1 模块功能概述

`StGraphDecider`根据上游得到规划路径`PathData`和障碍物信息`Obstacles`，计算会出现在`ST`图上的障碍物以及其`STBoundary`，并同时计算`SV`限速信息。

1.  计算会出现在`ST`图上的障碍物，不会出现在`ST`图上的障碍物打上`Ignore`的标签；
    
2.  对于会出现在`ST`图上的障碍物，计算`STBoundary`;
    
3.  根据地图信息，曲率信息，障碍物nudge限速，计算`SV`限速；
    
4.  目前不考虑交通灯、`stop`指示牌、人行横道和禁停区等； 
    

## 2 接口说明

```text/x-c++src
class StGraphDecider : public Task {
 public:
  StGraphDecider(const pnc::TaskConfig& config, 
                 const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* frame) override;
};
```

`Process()`函数为计算主函数，

1.  输入：需要从`reference_line_info`获取规划的路径`PathData`，从`reference_line_info`中获取`Obstacles`。
    
2.  输出：将计算结果赋值给`reference_line_info`的`st_graph_data_`;
    

```text/x-c++src
// input
const auto& path_data = reference_line_info->path_data();
const auto& obstacles = reference_line_info->obstacls();

// output 
StGraphData* st_graph_data = reference_line_info->mutable_st_graph_data();
```

### 2.1 相关数据结构

相关数据结构和类有：

1.  `STPoint`;
    
2.  `SpeedLimit`: 每个$s$处的最大限速；
    
3.  `STBoundary`：每个障碍物在`ST`上的`Boundary`;
    
4.  `StGraphData`: 所有相关障碍物的`STBoundary`和`SpeedLimit`；
    

## 3 算法设计

### 3.1 目录结构

```shell
planning/tasks/deciders/st_graph_decider/
├── st_graph_decider.cc
├── st_graph_decider.h
├── st_graph_decider_test.cc
├── speed_limit_decider.cc
├── speed_limit_decider.h
├── speed_limit_decider_test.cc
├── st_boundary_mapper.cc
├── st_boundary_mapper.h
└── st_boundary_mapper_test.cc
```

### 3.2 计算STBoundary

```c++
  if (!boundary_mapper.MapobstaclesToSTBoundaries() {
    const std::string msg = "Mapping obstacle failed.";
    AERROR << msg;
    return false;
  }
```

1.  如果规划路径长度<0, `StGraphDecider`返回规划失败；
    
2.  如果规划路径的`PathPoint`数目$<2$，`StGraphDecider`返回规划失败；
    
3.  如果没有`Obstacles`,`STBoundary`计算直接结束；
    
4.  如果某个`Obstacle`没有纵向决策，则基于该 `Obstacle`的预测轨迹同
    
    1.  如果该`Obstacle`没有预测轨迹，则根据障碍物box同路径规划得到的`planned_path`做碰撞检测，生成对应ST图
        
    2.   如果该`Obstacle`有预测轨迹，则双重遍历`Obstacle`预测轨迹及`planned_path`轨迹做碰撞检测，生成对应ST图
        
5.  如果某个`obstacle`已经有了纵向决策：
    
    1.  `ignore`: 直接忽略；
        
    2.  `Stop`: 计算最近的`stop`决策类型的障碍物，并忽略其他的`stop`决策类型的障碍物(并将其决策类型设置为`ignore`)；（`stop`决策类型为规划路径上的静态障碍物，所以只考虑最近的就可以了）
        
    3.  `Follow、Overtake、yield`：生成已有决策类型的障碍物；（**以目前的**`**task**`**数据流来说，在此不会有此决策类型**）
        

```text/x-c++src
bool MapobstaclesToSTBoundaries() {
  if (path_data_.TotalLength() < kDoubleEpsilon) {
    return false;
  }
  if (path_data.planned_path().size() < 2) {
    return false;
  }
  double min_stop_s = std::numeric_limits<double>::max();
  // 存储所有stop类型的障碍物id
  std::vector<std::string> stop_obstacles;
  std::string nearest_stop_obstacle_id;
  // 遍历所有的障碍物
  for (const auto& obstacle : reference_line_info->obstacles()) {
    if (ignore) {
      continue;
    }
    if (!obstacle.HasLongitudinalDecision()) {
      st_boundary = ComputeSTBoundary(obstacle);
      continue;
    }
    // 
    const auto& decision = obstacle.longitudinal_decision();
    
    // 计算最近的stop决策类型的障碍物
    if (decision.has_stop()) {
      stop_obstacles.push_back(obstacle.id());
      // 基于规划得到的path
      auto stop_sl = reference_line.GetFrenetPoint(decision.stop().stop_point());
      double stop_s = stop_sl.s();
      if (stop_s < min_stop_s) {
        min_stop_s = stop_s;
        nearest_stop_obstacle_id = obstacle.id();
      }
    } else if (decision.has_follow() || decision.has_overtake() || decision.has_yield()){
      st_boundary = ComputeSTBoundaryWithDecision(obstacle, decision);
    }
  }
  // 计算最近的stop的障碍物，并将远处的stop的障碍物决策重新设置为ignore
  if (!stop_obstacles.empty()) {
    if (nearest_stop_obstacle_id.empty()) {
      return false;
    }
    for (const auto& id : stop_obstacles) {
      Obstacle* obs = frame->FindObstacle();
      if (obs->id() == nearest_stop_obstacle_id) {
        st_boundary = MapStopSTBoundary(*obs, min_stop_s);
      } else {
        obs->set_longitudinal_decision(ObjectIgnore);
      }
    }
  }
  // push back st_boundary到一个vector内
  return true;
}
```

#### 3.1.1 计算无纵向决策的Obstacle的STBoundary

通过计算Truck在规划路径上是否和障碍物碰撞来确定STBoundary。

1.  障碍物无预测轨迹
    

从规划路径的第一个点开始遍历，如果在某个`PathPoint`位置发生碰撞，则停止遍历循环，将此处的`s`作为`STBoundary`的上下边界值，在`ST`图上的时间范围是$\[0, kPlanningHorizon\]$。

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6GDrOAPEMS0XGlLn/10787c16f09049c9ba892cc28e7fa49f0706.png)

```text/x-c++src
double init_s = planned_path.front().s(); 
double end_s = planned_path.end().s();
double kMinSampleDistance = 3.0 // 最小采样距离
```
```text/x-c++src
// 遍历规划路径上的每一个pathpoint，使用变步长启发算法
for (double s = init_s; s <= end_s; s += distance) {
  auto& pt = planed_path.at(i);
  if (pt.s > kPlanningDistance) {
    break;
  }
  // 获取静态障碍物的OBB box
  const Box2d& obs_box = obstacle.bounding_box();
  // 判断Truck在此pathpoint和obstacle是否碰撞
  double distance = CalculateDistance(pt, obs_box, kLBuffer);
  if (distance < kMathEpsilon) {
    // STBoundary的下边界的STPoint
    double low_s = s ;
    double upper_s = s + obstacle_box.length();
    low_s = max(0.0, low_s);
    lower_points.emplace_back(low_s, 0.0);
    lower_points.emplace_back(low_s, kPlanningHorizon);
    // STBoundary的上边界的STPoint
    upper_s =low_s + obstacle_box.length();
    upper_points.emplace_back(upper_s, 0.0);
    upper_points.emplace_back(upper, kPlanningHorizon);
    break;
  }
  disatnce = std::fmax(distance, kMinSampleDistance);
}
STBoundary st_boundary = STBoundary::CreateInstance(lower_points, upper_points);
```

CalculateDistance函数用来计算两个凸多边形之间的距离，基于GJK算法进行计算

在计算`Truck`和`Obstacle`是否碰撞时，还会计算`Truck`形成的两个`box`和障碍物`box`的最近距离`distance`，那么，`Truck`可以沿路径安全前进`distance`，`distance`计算如下：

```text/x-c++src
double CalculateDistance(pt, obs_box, kLBuffer) {
  Box2d tractor_box = GenerateTratorBox(pt, l_buffer);
  Box2d trailer_box = GenerateTrailerBox(pt, l_buffer);
  double dis_tractor = Box2d::AccurateDistance(tractor_box, obs_box);
  double dis_trailer = Box2d::AccurateDistance(trailer_box, obs_box);
  return std::min(dis_tractor, dis_trailer);
}

// 需要在Box2d中实现,简化为AABB形式计算
// 有通过gjk算伐实现的精确解, 其中当距离 < 0时，表示两Box有碰撞风险
double Box2d::AccurateDistance(const Box2d& box1, const Box2d& box2) {
  Polygon2d polygon1 = Polygon2d(box1);
  Polygon2d polygon2 = Polygon2d(box2);
  return polygon1.DistanceTo(polygon2)
}

double Polygon2d::DistanceTo(const Polygon2d& polygon) {
  return GjkLevel2(polygon);
}

double Box2d::ApproximateDistance(const Box2d& box1, const Box2d& box2) {
  if (box1.IsOverlap(box2)) {
    return -kMathEpsilon;
  }
  
  const double dx = std::fabs(box1.center_x() - box2.center_x()) - 
      box1.half_length() - box2.half_length();
  const double dy = std::fabs(box1.center_y() - box2.center_y()) - 
      box1.half_width() - box2.half_width();
  if (dx <= 0.0) {
    return std::fmax(0.0, dy);
  }
  if (dy <= 0.0) {
    return std::fmax(0.0, dx);
  }
  return std::hypot(dx, dy);
}
```

配置参数：

```text/x-c++src
kPlanningDistance : 路径规划的最大距离
kPlanningHorizon ：速度规划的最大时域
kStopDistanceBuffer : 到静止障碍物的buffer
l_bu
```

2.  障碍物有预测轨迹
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6GDrOAPEMS0XGlLn/d21662805b8a495f976324f29ca61a0e0706.png)

动态障碍物会有预测轨迹，需要判断障碍物在每个预测时刻是否会出现在规划路径上，因此会有两层循环遍历，外层循环是障碍物预测轨迹上的点，内层循环是规划路径上的点。**为了提升计算效率，内层循环会使用启发式算法，进行变步长循环计算。**

```text/x-c++src
// trajectory是障碍物的预测轨迹
for (int i = 0; i < trajectory.trajectory_point_size(); ++i) {
  const auto& obs_pt = trajectory.trajectory_point(i);
  const auto& obs_box = obstacle.GetBoundingBox(obs_pt);
  double obs_time = obs_pt.relative_time();
  
  // 不在规划时域内
  if (obs_time < -1.0) {
    continue;
  }    
  // 判断当前预测轨迹点的BOX及其在路径规划上的投影点的BOX是否发生碰撞
  auto match_point = pnc::PathMatcher::MatchToPath(
      path_data_.planned_path(), obj_traj_x, obj_traj_y)
  if(!CheckOverlap(match_point, obs_box)) {
    continue;
  }
  // 启发式变步长循环
for (double s = init_s; s <= end_s; s += distance) {
    auto& pt = planed_path.at(i);
    double distance = CalculateDistance(pt, obs_box, kLBuffer);
  
    if (distance < kMathEpsilon) {
      // 计算ST图上下边界
      lower_points.emplace_back(low_s, obs_time);
      upper_points.emplace_back(upper, obs_time);
      break;
    }
    disatnce = std::fmax(distance, kMinSampleDistance);
  }
}
// check
lower_points.size() > 1;
upper_points.size() > 1;
STBoundary st_boundary = STBoundary::CreateInstance(lower_points, upper_points);
```

```text/x-c++src
bool CheckOverlap(PathPoint& pt, Box2d& obs_box, double l_buffer) {
  Box2d tractor_box = GenerateTratorBox(pt, l_buffer);
  Box2d trailer_box = GenerateTrailerBox(pt, l_buffer);
  return tractor_box.IsOverlap(obs_box) && trailer_box.IsOverlap(obs_box);
}

// 计算tractor的box
Box2d GenerateTractorBox(pt, l_buffer) {
  double l = tractor_config.back_edge_to_center() - 
      ractor_config.back_overhang_length();
  double center_x = pt.x + cos(pt.theta) * l;
  double center_y = pt.y + sin(pt.theta) * l;
  return Box2d(center_x, center_y, pt.theta, tractor_config.length(), 
               tractor_config.width() + l_buffer);
}

// 计算trailer的box
Box2d GenerateTrailerBox(pt, l_buffer) {
  double l = truck_config.tractor_rear_axle_to_hitch();
  double hitch_x = pt.x + cos(pt.theta) * l;
  double hitch_y = pt.y + sin(pt.theta) * l;
  
  l = trailer.front_edge_to_center() - trailer.front_overhang_length();
  double center_x = hitch_x - cos(pt.theta_sub) * l;
  double center_y = hitch_y - sin(pt.theta_sub) * l;
  return Box2d(center_x, center_y, pt.theta_sub, trailer_config.length(), 
               trailer_config.width() + l_buffer);
}
```

#### 3.1.2 计算stop决策类型的STBoundary

1.  遍历所有纵向决策为stop 的障碍物，并根据障碍物停止点的位置信息，找到距离自车最近的stop类型的障碍物及停止距离 `stop_s`
    
2.  将最近的stop类型障碍物生成对应的ST图
    

#### 3.1.3 计算带有决策的Obstacle的STBoundary

如果`Obstacle`已经有`FOLLOW、YIELD、OVERTAKE`的决策，其`STBoundary`的计算和动态障碍物的`STBoundary`相同。

### 3.1.4 后处理

在对障碍物进行STbounary 计算时， 自车所在车道的前方车辆大多都会生成对应的STBounary 并投影到st图上。为了减少前前车对自车的影响，根据st boundary的位置及时间进行后处理。

### 3.2 计算SpeedLimit

```c++
if (!speed_limit_decider.GetSpeedLimits(&speed_limit)) {
  const std::string msg = "Getting speed limits failed!";
  AERROR << msg;
  return false;
}
```

限速计算只考虑道路限速、曲率限速和`Nudge`类型障碍物的限速：

1.  不考虑车辆动力学限速：
    
    1.  因为在后续的`SpeedDecider`中，得到的候选轨迹，会评估其速度、加速度、加加速度是否超出限制；
        
    2.  因为在后续的`SpeedOptimizer`中，会对速度、加速度、加加速度进行约束；
        
2.  不考虑`STBoundary`边的斜率限速，也即障碍物的速度限制，因为`s`的约束可以保证主车的速度限制；
    
3.  不考虑交通指示牌限速：交通指示牌限速应该会包含在地图限速中；
    
4.  不考虑人行横道、禁停区等道路元素的限速：因为高速场景中不会出现此道路元素；
    
5.  不考虑交通灯限速：因为高速场景中不会出现交通灯；
    

```text/x-c++src
class SpeedLimit final {
 public:
  ...
 private:
  // use a vector to represent speed limit
  // the first number is s, the second number is v
  // It means at distance s from the start point, the speed limit is v.
  std::vector<std::pair<double, double>> speed_limit_points_;
};
```

```text/x-c++src
std::vector<std::pair<double, double>> speed_limit_points;

for (const auto& pt : path) {
  // （1）道路限速
  double speed_limit_from_lane = reference_line.GetSpeedLimitFromS(pt.s());
  // （2）向心加速度限速
  // 采用滑动窗口算法计算未来50最大曲率
  
  double speed_limit_from_centripetal_acc = std::sqrt(kMaxCentricAccLimit / max(abs(pt.kappa()), kMinKappa));
  
  double speed_limit = min(speed_limit_from_lane, speed_limit_from_centripetal_acc);
  if (!kIsSpeedLimitByNudge) {
    speed_limit_points.push_back(std::make_pair(pt.s(), speed_limit));
    continue;
  }
  // （3）通过nudge类型障碍物的限速
  double speed_limit_from_nudge_obstacel = speed_limit_from_lane;
  for (const auto& obstacle : frame->obstacles()) {
    if (obstacle.IsVirtual()) {
      continue;
    }
    if (!obstacle.lateral_decision().has_nudge()) {
      continue;
    }
    SLBoundary sl_obs = obstalce.CalculateSTBoundary(path);
    const double truck_front_s = pt.s() + truck_config_.tractor_config().wheel_base() + 
      truck_config_.tractor_config().front_overhang();
    const double truck_back_s = pt.s() - truck_config_.tractor_rear_axle_to_hitch()
      - truck_config_.trailer_config().wheel_base() - 
      truck_config_.trailer_config().rear_overhang();
    
    if (truck_front_s < sl_obs.start_s() - kLongitiduteRange ||
        truck_back_s > sl_obs.end_s() - kLongitiduteRange) {
      continue;
    }
    
    auto nudge_type = obstacle.lateral_decision().nudge().type();
    // 直接采用pathDecider的nudge结果，统一起来
    bool is_close_on_left = (nudge_type == LEFT);
    bool is_close_on_right = (nudge_type == RIGHT);
    if (is_close_on_left || is_close_on_right) {
      double ratio = 1.0;
      if (obstacle.IsStatic()) {
        ratio = kNudgeStaticObstaclSpeedLimitRatio;
      } else {
        ratio = kNudgeDynamicObstaclSpeedLimitRatio;
      }
      speed_limit_from_nudge_obstacel = ratio * speed_limit_from_lane;
      break;
    }
  }
  speed_limit = min(speed_limit, speed_limit_from_nudge_obstacel);
  speed_limit_points.push_back(std::make_pair(pt.s(), speed_limit));
}
```

```text/x-c++src
// 配置参数
kMaxCentricAccLimit : 最大向心加速度
kMinKappa ： 最小曲率半径
kIsSpeedLimitByNudge:
kLongitiduteRange:
kLateralRange
```

## 4 接口补充

1.  `~~Frame~~`~~增加~~`~~const std::vector<Obstacle>& obstacles()~~`~~;~~
    
2.  `~~Obstacle~~`~~增加~~`~~HasLongitudinalDecision()、HasLateralDecision()、set_longitudinal_decision()、set_lateral_decision()~~`~~接口~~；
    
3.   `~~++Obstacle++~~`~~++增加++~~`~~++Box2d GetBoundingBox(const pnc::TrajectoryPoint& pt)、Box2d GetBoundingBox(const pnc:PathPoint& pt)++~~`~~++接口；++~~
    
4.  ++PathData 增加XYToSL(const pnc::Point2D& xy\_point, pnc::SLPoint\* const sl\_point) 接口，++
    

## 5 问题讨论

~~**这里存在一个严重的问题，当**~~`~~**Obstacle**~~`~~**对第一条**~~`~~**ReferenceLineInfo**~~`~~**计算了决策类型后，当计算第二条**~~`~~**ReferenceLineInfo**~~`~~**时，会存在横纵向决策，因此**~~`~~**Obstacle**~~`~~**和横纵向决策类型要放在**~~`~~**ReferenceLineInfo**~~`~~**中。需要在每条**~~`~~**ReferenceLineInfo**~~`~~**中复制所有的**~~`~~**Obstacle**~~`~~**，然后从**~~`~~**ReferenceLineInfo**~~`~~**中取障碍物来计算。**~~