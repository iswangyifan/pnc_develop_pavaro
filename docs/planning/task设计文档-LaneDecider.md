# task设计文档-LaneDecider

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |  v1.0.0  |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-LaneDecider设计文档**

|  编制：  |  马朋涛  |  日期：  |   2023-04-10   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  马朋涛  |   2023-04-10   |  v1.0.0  |  初版设计文档  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

2.1 载参说明1

2.2 Process函数1

3 算法设计1

3.1 状态机设计1

3.2 关键目标识别1

3.3 换道空间计算1

3.3.1 相邻车道前方换道空间计算1

3.3.2 相邻车道后方换道空间计算1

3.4 LaneChange进入LaneFollow判断1

3.5 状态机更新1

4. 补充接口1

5. 问题讨论1

## 1 模块功能描述

Planning模块`LaneFollowScenario`的`LaneFollowStage`中，对参考线优先级进行排序，也即横向行为决策，根据routing、行车环境决定主车是否进行变道，如果变道，则`Frame`中`std::list<ReferenceLineInfo*> prioritized_reference_line_info_ptrs_`的数据以及排序为：目标车道、本车道，否则数据以及排序为本车道。

基于之前的场景设计，匝道会设计为一个单独的场景，因为匝道的变道策略是由导航驱动的，可能会设计为更加激进的策略。因此`LaneFollowScenario`场景中换道策略不考虑匝道。

## 2 接口说明

```text/x-c++src
class LaneDecider {
 public:
  LaneDecider(std::shared_ptr<PlanningInternal>& internal);
  LaneDecider(const LaneDeciderConfig& config, std::shared_ptr<PlanningInternal>& internal);
  ~LaneDecider() = default;

  // TODO(mpt): lane decider, prioritize reference line
  void Process(Frame* frame);
 private:
  bool load_default_config_ = false;
  LaneDeciderConfig config_;
  std::shared_ptr<PlanningInternal> internal_;
};
```

### 2.1 载参说明

在`LaneDecider`的构造函数中，会进行载参，首先会载入默认的配置参数，如果在多个的`stage`中应用`LaneDecider`时，可以为其载入不同的参数。

### 2.2 Process函数

`void Process(Frame* frame)`是`LaneDecider`的处理数据函数，其输入planning当前帧信息，根据当前routing和行车环境，进行判断是否进行变道，计算得到两个信息：

1.  主车状态：包括`LANE_FOLLOW`, `CHANGE_LANE_PREPARE`, `CHANGE_LANE`三个状态，将其保存在`std::shared_ptr<PlanningInternal> internal_`中的 `PlanningStatus`；
    

```text/x-protobuf
message LaneChangeStatus {
  enum Status {
    LANE_FOLLOW = 1;
    LANE_CHANGE_PREPARE = 2;
    LANE_CHANGE = 3;        // during change lane state
  }

  optional Status status = 1;
  optional string path_id = 2;  // reference line id
  optional double timestamp = 3; // timestamp when a new status start
}
```

2.  参考线排序：根据主车状态对参考线进行排序，如果是`LANE_CHANGE`将目标车道排序为第一个，第二个为主车当前所在车道参考线；其他状态时都将本车所在车道的参考线排序在第一个(只有此一条参考线)；通过
    

```text/x-c++src
void Frame::SetPrioritizedReferenceLineInfos(const std::List<ReferenceLineInfo*>& )
```

函数接口将排序后的`ReferenceLineInfo`放入`Frame`的`std::list<ReferenceLineInfo*> prioritized_reference_line_info_ptrs_`中。

注意：目前只考虑本车道和目标车道，因此`prioritized_reference_line_info_ptrs_`的`size() ≤2`.

## 3 算法设计

### 3.1 状态机设计

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/pkxw2ALvwTmrAlQx/0489299c1afd4678a3d8ad4f99836af90706.png)

|  Condition  |  Description  |
| --- | --- |
|  ①  |  限制车道/特殊车辆车道/消亡车道  |
|  ②  |  非最右侧第一/第二车道长时间行驶，则向右变道；若右侧静态障碍物同时影响，则取消变道  |
|  ③  |  前方低速车辆  |
|  ④。  |  前方静止车辆  |
|  ⑤  |  目标车道通行效率高于本车道，且有充裕换道空间  |
|  ⑥  |  LaneFollow维持时间>10s(参数配置)  |
|  ⑦  |  车道线类型允许换道(目标车道方向车道线为虚线)  |
|  ⑧  |  道路曲率满足要求(大弯道就不要换道了)  |
|  ⑨  |  Ego车速满足换道要求(车速太高就不要换道了)  |
|  (1)  |  LaneChangePrepare维持时间 > 5s(可配置参数)  |
|  Ⅰ  |  换道成功(到达目标车道)  |
|  Ⅱ  |  换道失败(task返回false)  |

**注：条件①②需要pnc\_map从地图数据中提取，目前pnc\_map生成的**`**ReferenceLine**`**已经有条件①的接口，需要补充条件②的接口；上次讨论删除了换道避让相邻车道车辆，大型车辆避让可以放在**`**LateralShiftDecider**`**中。**

### 3.2 关键目标识别

在`ADC`行驶环境中存在种类众多且数目众多的障碍物，而在**高速工况**中，多数方案认为只有在`ADC`附近的障碍物才会影响换道决策，`ANP`和matlab换道策略Demo算法中也采用了这样的方案。因此会在障碍物中识别**关键目标(Key Object，6个，EgoRear不考虑，不影响Ego的决策)**。如下图所示。

![key-objects-2.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/93M0OzK2W2LYlzeE/img/fbcbaa22-89e9-48ba-a96c-01e786004742.png)

通过遍历障碍物来计算。

```text/x-c++src
for i <- 0 to n
    do obstacle <- obstacles[i]
       obstacle_pt <- obstacle.center()
       sl = ego_lane.SLProject(obstacle_pt)
       if obstacle.lane_id() == ego_lane_id
           then UpdateNearestObjectIndex(i, ego_lane_front_obstacle_id_, ego_lane_back_obstacle_id_, sl)
           elseif obstacle.lane_id() == left_lane_id
               then UpdateNearestObjectIndex(i, left_lane_front_obstacle_id_, left_lane_back_obstacle_id_, sl)
               elseif obstacle.lane_id() == right_lane_id
                   then UpdateNearestObjectIndex(i, right_lane_front_obstacle_id_, right_lane_back_obstacle_id_, sl)
```

### 3.3 换道空间计算

当触发换道时，计算目标车道的前方换道空间和后方换道空间，并判断是否可以换道。

![safe-area.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/93M0OzK2W2LYlzeE/img/9cb5cfed-b8e2-4905-89db-9d474e97d6f8.png)

#### 3.3.1 相邻车道前方换道空间计算

安全区域的范围为：

$\begin{cases} d\_{max} = v\_{ego} \times t\_{max \\_ safe} + d\_{0} \\ d\_{min} = v\_{ego} \times t\_{min \\_ safe} + d\_{0} \end{cases} \tag{3-1}$

*   可换道安全区域：
    
    *   距离最近障碍物的距离大于$d\_{max}$，即$d\_{closest} > d\_{max}$
        
    *   距离最近障碍物的距离在安全区域内，即$d\_{min} < d\_{closest} < d\_{max}$，此时计算ADC和障碍物的速度关系是否满足下面的关系：
        

$\frac{v\_{ego} \times r\_{max \\_ safe} - v\_{ego} \times r\_{min \\_ safe}}{d\_{max} - d\_{min}} \times (d\_{max} - d\_{closest}) + v\_{ego} \times r\_{min \\_ safe} < v\_{obj} \tag{3-2}$

如果满足上述关系，则换道行为是安全的。

*   换道危险区域：
    
    *   距离最近障碍物的距离小于$d\_{min}$，即$d\_{closest} < d\_{min}$
        
    *   距离最近障碍物的距离在安全区域内，即$d\_{min} < d\_{closest} < d\_{max}$，此时计算ADC和障碍物的速度关系是否满足下面的关系：
        

$\frac{v\_{ego} \times r\_{max \\_ safe} - v\_{ego} \times r\_{min \\_ safe}}{d\_{max} - d\_{min}} \times (d\_{max} - d\_{closest}) + v\_{ego} \times r\_{min \\_ safe} < v\_{obj} \tag{3-3}$

如果不满足上述关系，则换道行为是危险的。

#### 3.3.2 相邻车道后方换道空间计算

安全区域的范围为：

$\begin{cases} d\_{max} = -(v\_{ego} \times t\_{max \\_ safe} + d\_{0}) \\ d\_{min} = -(v\_{ego} \times t\_{min \\_ safe} + d\_{0}) \end{cases} \tag{3-4}$

*   可换道安全区域：
    
    *   距离最近障碍物的距离小于$d\_{max}$​，即$d\_{closest} < d\_{max}$​
        
    *   距离最近障碍物的距离在安全区域内，即$d\_{min} < d\_{closest} < d\_{max}$​，此时计算ADC和障碍物的速度关系是否满足下面的关系：
        

$\frac{v\_{ego} \times r\_{max \\_ safe} - v\_{ego} \times r\_{min \\_ safe}}{d\_{max} - d\_{min}} \times (d\_{max} - d\_{closest}) + v\_{ego} \times r\_{min \\_ safe} > v\_{obj} \tag{3-5}$

如果满足上述关系，则换道行为是安全的。

*   换道危险区域：
    
    *   距离最近障碍物的距离大于$d\_{min}$​，即$d\_{closest} > d\_{min}$​
        
    *   距离最近障碍物的距离在安全区域内，即$d\_{min} < d\_{closest} < d\_{max}$​，此时计算ADC和障碍物的速度关系是否满足下面的关系：
        

$\frac{v\_{ego} \times r\_{max \\_ safe} - v\_{ego} \times r\_{min \\_ safe}}{d\_{max} - d\_{min}} \times (d\_{max} - d\_{closest}) + v\_{ego} \times r\_{min \\_ safe} > v\_{obj} \tag{3-6}$

如果不满足上述关系，则换道行为是危险的。

**注：**

1.  **ANP后续代码简化了黄色区域的判断条件，策略更加保守，也容易调试。**
    
2.  **设置**$r\_{min \\_ safe} < 1.0, r\_{max \\_ safe} > 1.0$
    

### 3.4 LaneChange进入LaneFollow判断

换道完成判断条件：

1.  上一个状态在`LANE_CHANGE`;
    
2.  计算`ADC`对目标车道的`SL`投影，判断$l ≤ l\_{thr}$;
    

### 3.5 状态机更新

在`LaneDecider`对参考线进行了排序，但是规划是否成功需要其下游的各个task都成功执行，因此状态机的更新不能只在`LaneDecider`内完成，同时在`LaneFollowStage`内进行状态机更新。

```text/x-c++src
StageStatus LaneFollowStage::Process(Frame* frame) {
  lane_decider_ptr_.Process(frame);
  std::List<ReferenceLineInfo>* reference_line_infos = frame->GetPrioritizedReferenceLineInfos();
  const double now_time = frame->planning_start_time();
  for (auto& reference_line_info : *reference_line_infos) {
    bool status = ProcessTaskOnReferenceLine(reference_line_info, frame);
    if (reference_line_info.is_change_lane() && !status) {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time, reference_line_info.path_id());
      continue;
    }
    if (status) {
      return StageStatus::PROCESSING;
    } else {
      UpdateStatus(LaneChangeStatus::LANE_FOLLOW, now_time, reference_line_info.path_id());
      return StageStatus::ERROR;
    }
  }
}
```

1.  `LaneDecider`更新状态在`LANE_CHANGE`，但是对目标参考线的`task`失败，则会更新状态到`LANE_FOLLOW`；
    
2.  `LaneDecider`更新状态在`LANE_FOLLOW`或者`LANE_CHANGE_PREPARE`，但是对目标参考线的`task`失败，则会更新状态到`LANE_FOLLOW`,这么做是为了更新`LANE_FOLLOW` 状态开始的时间戳；
    

## 4. 补充接口

1.  `~~planning_status.proto~~`
    

```text/x-protobuf
message LaneChangeStatus {
  enum Status {
    LANE_FOLLOW = 1;
    CHANGE_LANE_PREPARE = 2;
    CHANGE_LANE = 3;        // during change lane state
  }

  optional Status status = 1;
  optional string path_id = 2;  // 目标参考线id
  optional double timestamp = 3; // 进入status的时间
}
```

2.  ~~pnc\_map：从HDMap获取车道排序，从右向左排序，设置枚举类型，语义更明确些；~~
    

```text/x-protobuf
enum LaneOrder {
  FIRST_LANE = 1；
  SECOND_LANE = 2；
  THIRD_LANE = 3；
  FORTH_LANE = 4；
}
```

3.  `Frame`中计算`Obstacle`所在的参考线；
    
4.  `~~Frame~~`~~中增加~~`~~void Frame::SetPrioritizedReferenceLineInfos(const std::List<ReferenceLineInfo*>& )~~`~~函数接口；~~
    

## 5. 问题讨论

1.  系统功能定义换道功能；
    
2.  是否增加换道回退到原始车道？？