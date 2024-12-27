# task设计文档--LateralShiftDecider

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-LateralShiftDecider设计文档**

|  编制：  |   |  日期：  |   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  张卓  |   2023-04-10   |  v1.0.0  |   初版  |
|  张卓  |   2023-04-21   |  v1.0.1  |  1、将3.2.1中target\_obstacle置为NULL的判断条件改成半车宽+buff，不使用固定的配置参数。 2、3.2.3中，触发逻辑，考虑到感知给的id可能发生跳变，所以一旦出现影响shift的目标，就立即响应。  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

2.1 参数配置1

2.2 数据更新1

3 算法设计1

3.1 异常处理1

3.2 详细设计1

3.2.1 自车状态更新1

3.2.2 目标筛选1

3.2.3 更新状态1

4 接口补充1

5 问题讨论1

# 1 模块功能描述

`LateralShiftDecider`根据 `LaneDecider`的输出结果以及旁车道车流情况，进一步判断自车在本车道内行驶轨迹是否需要进行横向平移。

```text/x-c++src
class LateralShiftDecider : public Decider {
 public:
  LateralShiftDecider(const pnc::TaskConfig& config, 
                   const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* frame) override;
};
```

根据`LaneDecider`的结果，如果处在 `LaneChangePrepare` 或 `LaneFollow` 状态时，相邻车道一定范围内存在障碍物，且该障碍物边界与本车道的距离小于设定阈值`kLateralSafeBuff`，则自车在本车道行驶时，需要偏离车道中心线向一侧偏移，以保证与障碍物之间保持横向安全距离。决策结果存入`internal_/planning_status_/lateral_shift_status/`中。

```text/x-c++src
message LateralShiftStatus {
  enum Type {
    NONE = 1;
    LEFT = 2;
    RIGH = 3;
  }
  optional Type type = 1;
  optional double distance_m = 2;
}
```
```text/x-c++src
// 相关配置参数
kLateralSafeBuff：0.5
```

# 2 接口说明

## 2.1 参数配置

需要配置的参数通过构造函数的 `pnc::TaskConfig& config` 参数传入。

## 2.2 数据更新

1.  外部数据更新包括：
    

构造函数中 `std::shared_ptr<PlanningInternal>& internal`参数存储了历史数据和本周期部分数据。

Process函数 `ReferenceLineInfo* const reference_line_info`指向本周期的参考路径的相关信息，`Frame* frame`存储了计算过程中的中间数据。

2.  计算结果存储：
    

`LateralShiftDecider` 本周期决策结果存入`internal_/planning_status_/lateral_shift_status/`中。

`LateralShiftDecider`模块的状态通过 `Process` 函数的返回值体现。

# 3 算法设计

初始化过程在 `Init` 函数中，将造成自车 shift 的历史目标记为 `Obstacle* target_obstacle_`，初始化为`NULL`。

主要计算过程由 `Process` 函数完成。  

## 3.1 异常处理

出现以下情况之一，则将`lateral_shift_status`的`type`置为 `NONE`， 函数直接返回true。

*   `LaneDecider`结果是`LaneChange`;
    
*   当前参考线`current_reference_line`不在本车道；
    
*   障碍物列表 `obstacles`为空；
    

## 3.2 详细设计

### 3.2.1 状态更新

从 Frame 中获取规划起点`planning_start_point`，计算`planning_start_point`的 Frenet 坐标 `(, )`。

通过`reference_line_info->truck_state()`获取自车状态信息：

*   自车纵向速度：$v\_{ego}$
    
*   自车的航向：$heading\_{ego}$
    

如果处于`LateralShift`场景，检查`target_obstacle`满足  $s\_{start} - s\_{obj}$\> 挂车长度 +`kBackwardSafeBuff`，则将 `target_obstacle`置为 `NULL`，否则更新 target\_obstacle影响的偏移方向和偏移距离。

```text/x-c++src
// 相关配置参数
kBackwardSafeBuff// 默认10m
```

### 3.2.2 目标筛选

1.  通过 `frame->obstacles()` 获取目标列表。依次遍历每个`obstacle`，获取目标的 `sl_boundary`。
    

2.  剔除如下目标：
    

*   `sl_boundary.end_s() <  - kCheckDistanceBackward`
    
*   `sl_boundary.start_s() > + kCheckDistanceForward`
    
*   `sl_boundary.start_l() > LaneWidth / 2 + kCheckLatThreshold`
    
*   `sl_boundary.end_l() < - LaneWidth / 2 - kCheckLatThreshold`
    
*   `~~LaneWidth / 2 >~~ ~~sl_boundary.start_l() +~~ ~~sl_boundary.end_l()~~ ~~>  -LaneWidth / 2~~`
    
*   `(sl_boundary.start_l() > -LaneWidth/2 && sl_boundary.start_l() < LaneWidth/2) || (sl_boundary.end_l() > -LaneWidth/2 && sl_boundary.end_l() < LaneWidth/2)`
    
*   上一计算周期的 `target_obstacle_`
    

```text/x-c++src
// 相关配置参数
kCheckDistanceBackward//后向考察距离，默认0m
kCheckDistanceForward//前向考察距离,默认100m
kCheckLatThreshold//横向考察阈值，默认与kLateralSafeBuff相等
  
LaneWidth 通过 reference_line_info->reference_line().GetLaneWidth()接口获取，
其中输入参数 s = (sl_boundary.end_s() + sl_boundary.start_s()) / 2
```

3.  将剔除后剩余的障碍物进一步筛选，筛选满足以下条件之一的目标 :
    

*   `T`时间内 （T，可配置）和本车在纵向有重叠的目标。
    
*   `T`时间内不会有重叠，但在自车前后一定范围内。
    

筛选逻辑如下：

首先根据自车与目标的 heading 之差判断运动方向是否相同，然后对同向和反向两种情况分别考虑：

```text/x-c++src
if(same_direction){//目标与自车同向
  if(s_obj > s_start && s_obj - s_ego < (v_ego - v_obj) * kCheckTimeOnSameDirection){
    
  } else if(s_obj > s_start && s_obj - s_ego < kForwardMinDistance){
    
  }
} else {//目标与自车反向
  if(s_obj > s_ego && s_obj - s_ego < (v_ego + v_obj) * kCheckTimeOnOppoeiteDirection ){
    
  } else if(s_obj > s_ego && s_obj - s_ego < kForwardMinDistance){
    
  }
} 
```
```text/x-c++src
// 相关配置参数
kCheckTimeOnSameDirection //同向检查的时间, 默认为3s
kCheckTimeOnOppositeDirection //反向检查的时间，默认为5s
kForwardMineDistance //前方敏感区域的长度，默认15m
kBackwardMinDistance //后方敏感区域的长度，默认0m
```

4.  计算横向距离
    

计算每个筛选出的目标边界到本车道边界的最小距离 `dis_to_bound`（为非负值）

```text/x-c++src
if(sl_boundary.start_l() + sl_boundary.end_l() > 0){
    dis_to_bound = sl_boundary.start_l() - kLaneWidth / 2;
} else {
    dis_to_bound = - kLaneWidth / 2 - sl_boundary.end_l();
}
```

将结果存储到如下变量中：

```text/x-c++src
std::multimap<double, std::string> left_candidate_obstacles;
std::multimap<double, std::string> right_candidate_obstacles;
//key值为dis_to_bound,value值为对应的目标id。
```

从 `left_candidate_obstacles` 和 `right_candidate_obstacles`中选择第一个值，将其 key值 （即`dis_to_bound`值） 与`kLateralSafeBuff`进行对比。

如果`dis_to_bound`大于安全阈值`kLateralSafeBuff`则不予处理，如果小于 `kLateralSafeBuff`，则平移距离 `lateral_shift_distance` 可得：

`lateral_shift_distance = kLateralSafeBuff - dis_to_bound`

`lateral_shift_distance = min（lateral_shift_distance，kLateralShiftMax）`

将向左侧和向右侧得到的平移距离记为`lateral_shift_distance_left` 和`lateral_shift_distance_right`（均为正值），对应的目标记为`obj_left`和`obj_right`。

```text/x-c++src
// 相关配置参数
kLateralShiftMax//允许的最大横向偏移量，默认0.3m
```

5.  计算本周期的`target_obstacle_new`
    

`target_obstacle_`保存了上一计算周期的结果，用 `target_obstacle_`更新 `lateral_shift_distance_left` 和`lateral_shift_distance_right`：

```text/x-c++src
if(target_obstacle_ == NULL || internal_/planning_status_/lateral_shift_status/type == NONE) {
    return;
} else if (internal_/planning_status_/lateral_shift_status/type == LEFT) {
    if (lateral_shift_distance_left < internal_/planning_status_/lateral_shift_status/distacne_m) {
        lateral_shift_distance_left = internal_/planning_status_/lateral_shift_status/distacne_m;
        obj_left = target_obstacle_;
    }
} else if (internal_/planning_status_/lateral_shift_status/type == RIGHT) {
    if (lateral_shift_distance_right < internal_/planning_status_/lateral_shift_status/distacne_m) {
        lateral_shift_distance_right = internal_/planning_status_/lateral_shift_status/distacne_m;
        obj_right = target_obstacle_;
    }    
}
```

计算本周期的`target_obstacle_new`

```text/x-c++src
if(lateral_shift_distance_left > 0 && lateral_shift_distance_right > 0) {
  type = NONE;
  distance_m = 0.0;
  target_obstacle_new = NULL;
} else if (lateral_shift_distance_left > 0) {
  type = LEFT;
  distance_m = lateral_shift_distance_left; 
  target_obstacle_new = obj_left;
} else if (lateral_shift_distance_right > 0) {
  type = RIGHT;
  distance_m = lateral_shift_distance_right;  
  target_obstacle_new = obj_right;
} else {
  type = NONE;
  distance_m = 0.0
  target_obstacle_new = NULL;
}
```

### 3.2.3 更新状态

1.  退出逻辑：
    

如果处于`LateralShift`场景，检查连续`kSafeCount` 帧不存在影响当前道路行驶的目标，则退出`LateralShift`场景。

2.  触发逻辑：
    

如果当前不处在`LateralShift`场景，~~连续~~`~~kUnSafeCount~~`~~帧存在~~~~同一个~~~~影响当前道路行驶的目标~~，出现影响当前道路行驶的目标，则进入`LateralShift`，更新 `target_obstacle`。

3.  更新逻辑：
    

当前处在`LateralShift`场景，`target_obstacle_new`是本周期计算的shift目标，

```text/x-c++src
if (target_obstacle_new != target_obstacle_) {
    internal_/planning_status_/lateral_shift_status/type = type;
    internal_/planning_status_/lateral_shift_status/distacne_m = distacne_m;
    target_obstacle_ = target_obstacle_new;
  	count= 0；
} else {
    if (internal_/planning_status_/lateral_shift_status/type != type) {
        internal_/planning_status_/lateral_shift_status/type = type;
        internal_/planning_status_/lateral_shift_status/distacne_m = distacne_m;   
        count = 0;     
    } else if (distacne_m > internal_/planning_status_/lateral_shift_status/distacne_m) {
        internal_/planning_status_/lateral_shift_status/distacne_m = distacne_m;  
        count = 0;      
    } else {
        if (count >= kHoldOnCount) {
            count = 0;
            internal_/planning_status_/lateral_shift_status/distacne_m = distacne_m;
        } else {
            count++;
        }
    }
}
```

```text/x-c++src
// 相关配置参数
kSafeCount // 可配置，默认5
kUnSafeCount // 可配置，默认5
kHoldOnCount //可配置，默认5
```

# 4 接口补充

# 5 问题讨论