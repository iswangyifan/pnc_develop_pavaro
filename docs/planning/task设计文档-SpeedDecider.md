# task设计文档-SpeedDecider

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
|  孙磊  |   2023-04-19   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

3.1 自车可行驶区域生成1

3.2 生成速度曲线1

3.3 更新障碍物决策信息1

4 接口补充1

5 问题讨论1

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
    

*   将计算结果赋值到 `reference_line_info`中的`speed_data_`中；
    
*   设置 `STBoundary`中障碍物的决策 `BoundaryType`信息；
    

## 3 算法设计

## 3.1 纵向采样轨迹束生成

**相关数据定义**

```plaintext
using State = std::array<double, 3>;
using SampleState = std::pair<State, double>;
```

纵向轨迹束：`lon_trajectory1d_bundle`

1.  基于速度采样 纵向轨迹束生成：
    

定义终点采样点 `std::vector<SampleState> end_s_conditions;`

*   按照时间间隔为1s 对 时间轴 进行采样，得到`t_tmp`
    
    *   根据车辆的纵向动力学约束及道路限速，计算采样 `t`的速度采样的上边界 `v_upper`及下边界 `v_lower`
        

`v_upper = std:min(drivable_v_max , speed_limit)`;

`v_lower = drivable_v_min`;

*   速度采样： 起点车速:`init_s[1]`，道路限速`speed_limit`以及 `v_upper``v_lower`之间至少6个采样点,得到`v_tmp`；
    
    *   设置终点状态 `s = 0.0` , `v = v_tmp` , `a = 0.0`, `t=t_tmp`并将其添加到`end_s_conditions`中；
        
*   遍历所有的终点采样点
    
    *   通过四次多项式计算从起点各终点的速度曲线，并添加到`lon_trajectory1d_bundle` 中
        

2.  基于`st_graph_data`信息的纵向轨迹束生成：
    

定义采样点 `std::vector<SampleState> end_s_conditions;`

*   遍历`st_graph_data` 中的`st_boundary`信息
    
    *   对`st_boundary`进行的`follow`工况采样，则
        
        *   以`st_bounday`中的下沿的左右两角点`STPoint`信息作为 `s_0, t_0, s_1, t_1` 
            
        *   将`t_0`,`t_1`进行以间隔1 s进行采样，得到`t_tmp`
            
            *   调用GetBoundarySRange 函数获取`t_tmp`时刻的 `st_boundary`下沿的s 值
                

```plaintext
GetBoundarySRange(const double t, double& s_lower, double& s_upper)
```

*   结合车辆动力学约束，计算s 采样的上下边界：
    

```plaintext
s_upper = s - tractor_config.front_edge_to_center - kFollowLonDistBuffer;
s_upper = std::min(drviable_s_max, s);
s_lower = std::max(drivable_s_min, s_upper - kDefaultSampleLonBuffer)
```

*   从`s_lower` 到 `s_upper` 进行对s的采样（至少5个点），得到`s_tmp`
    
    *   计算目标速度`v_tmp = std::min(v_obs, speed_limit, drivable_v_max)`
        
        *   设置终点状态 ：`s = s_tmp` , `v = v_tmp` , `a = 0.0`,`t=t_tmp`并将其添加到`end_s_conditions`中
            

*   如果`st_boundary`生成超车工况下的采样点，基本逻辑同跟车工况，只不过选择`st_boundary`的上沿
    

*   如果`st_boundary`的障碍物决策信息是`stop`
    
    *   按照时间间隔为1s 对 时间轴 进行采样，得到`t_tmp`；
        
    *   设置终点状态 `s = s_stop - kStopLonDistBuffer`, `v = 0.0` , `a = 0.0`, `t=t_tmp`并将其添加到`end_s_conditions`中
        
*   遍历所有的终点采样点
    
    *   通过五次多项式计算从起点各终点的速度曲线，并添加到`lon_trajectory1d_bundle` 中
        

## 3.2 评价函数定义

轨迹的cost 函数设计主要从安全性，纵向边界约束，舒适性等角度进行设计

1.  计算速度参考曲线：
    

*   如果不存在stop决策类型的障碍物：
    

参考速度为道路限速，

*   如果存在stop决策类型的障碍物，通过建立一个恒减速度模型，来计算参考速度：
    
    *   计算自车距目标障碍物的距离 `dist = s_stop - init_s[0] - kStopLonDistBuffer`  
        
    *   计算减速度: `a = - init_s[1] * init_s[1] / (2 * dist)`
        

1.  对每一条速度曲线进行cost 计算
    

1.  安全性：
    

*   将别按照固定分辨率：0.1s 进行采样， $t\_i \in\[0, kPlanningHorizon\]$
    
    *   计算$t\_i$时刻速度曲线的 $s\_i$
        
    *   遍历所有的障碍物，计算$t\_i$时刻障碍物j 在ST图中的占位信息，结合自车配置参数，判断 $s\_i$是否在障碍物上下界内：
        

```plaintext
GetBoundarySRange(const double t, double& s_lower, double& s_upper)
```

*   如果$s\_i$不在可行域内，直接将 cost 设置为-1，并不再进行cost计算；
    

2.  纵向动力学约束：
    

*   将别按照固定分辨率：0.1s 进行采样， $t\_i \in\[0, kPlanningHorizon\]$，计算 $t\_i$时刻速度曲线的速度$v\_i$, $a\_i$,  $jerk\_i$： 
    
    *   如果$v\_i$, $a\_i$,  $jerk\_i$ 超出边界要求，直接将 cost 设置为-1，并不再进行cost计算；
        

1.  舒适性：
    

*   将别按照固定分辨率：0.1s 进行采样， $t\_i \in\[0, kPlanningHorizon\]$，计算$t\_i$时刻速度曲线的加速度$a\_i$
    

     $cost\\_a =\dfrac{\sum\_{i=0}^{n-1}(\dfrac{a\_i}{a\_{max}})^2}{\sum\_{i=0}^{n-1}(\dfrac{|a\_i|}{a\_{max}}）}$；

*   将别按照固定分辨率：0.1s 进行采样， $t\_i \in\[0, kPlanningHorizon\]$，计算$t\_i$时刻速 度曲线的加加速度$jerk\_i$
    

$cost\\_j =\dfrac{\sum\_{i=0}^n(\dfrac{jerk\_i}{jerk\_{max}})^2}{\sum\_{i=0}^n(\dfrac{|jerk\_i|}{jerk\_{max}}）}$

4.  速度跟随代价函数：
    

*   将别按照固定分辨率：0.1s 进行采样， $t\_i \in\[0, kPlanningHorizon\]$，计算$t\_i$时刻速度曲线的速度$v\_i$及参考速度`v_ref`
    

$cost\\_v =\dfrac{\sum\_{i=0}^{n-1} t\_i^2|v\_{ref}-v\_i|}{\sum\_{i=0}^{n-1}t\_i^2}$;

5.  同障碍物期望跟车距离：
    

$cost\\_follow =\dfrac{\sum\_{i=0}^{n-1} t\_i^2|d\_{der}-d\_i|}{\sum\_{i=0}^{n-1}t\_i^2}$;

6.  碰撞风险
    

$cost\\_{collision} = \dfrac{\sum\_{i=0}^{n-1} e^{-\frac{d\_i^2}{\sigma}}}{\sum\_{i=0}^{n-1} e^{-\frac{d\_i^2}{2\sigma}}}$

总体$cost =w\_a \* cost\\_a+ w\_j \* cost\\_j+ w\_{v}\* cost\_{v}$

## 3.3 最优速度曲线选择：

*   去除掉纵向轨迹束`lon_trajectory1d_bundle`中 `cost < 1e-3`的速度曲线
    

*   将剩余的速度曲线按照cost从小到大的顺序排序
    
*   选择cost 最小的速度曲线作为最终轨迹信息
    

## 3.4 更新障碍物决策信息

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
    

2.  更新障碍物决策
    

*   如果已经有`stop`的决策：`BoundaryType`为`stop` 跳过循环
    

*   如果障碍物`st_boundary`在速度曲线上方， 
    
    *    添加`follow`的纵向决策
        

*   如果障碍物`st_boundary`在 速度曲线下方
    
    *   添加`overtake`的纵向决策
        

## 4 接口补充

 `bool GetBoundarySRange(const double t, double& s_lower, double& s_upper) const;`

  `STPoint upper_left_point() const;`

  `STPoint upper_right_point() const;`

  `STPoint bottom_left_point() const;`

  `STPoint bottom_right_point() const;`

## 5 问题讨论