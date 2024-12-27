# 设计文档-LaneChangeSpeedDecider

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |  v1.0.0  |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-LaneChangeSpeedDecider设计文档**

|  编制：  |  魏守洋  |  日期：  |   2023-08-15   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  魏守洋  |   2023-08-15   |  v1.0.0  |  初版设计文档  |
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

3.1 计算采样点1

3.2 计算终状态1

3.3 终状态筛选1

3.4 终状态评价1

4 补充讨论的问题1

4.1 LaneDecider变更1

4.2 LaneChangeSpeedDecider决策结果的使用1

4.3 在Prepare状态下是否需要持续运行LaneChangeSpeedDecider计算建议加速度和速度？1

## 1 模块功能描述

当`LaneDecider`识别到当前具有换道意图，但是由于目标车道存在一个或多个障碍物干扰导致换道空间不满足时，通过`LaneChangeSpeedDecider`来判断自车是否可能在未来一段时间之内主动加速或减速来与目标车道的障碍物拉开距离，创造出安全的变道空间，并计算出建议的自车目标加速度、速度和调整时间。

核心思路采用基于采样的方法，即在自车允许的加速度范围、速度范围和调整时间范围内进行采样，计算每一个组合后的采样点下自车能够达到的终状态，并预测经过采样时间后障碍物的状态，筛选出可以满足安全变道空间的采样点；然后按照cost计算公式计算出每个可行的采样点的cost，并选出cost最小的一个采样点。

## 2 接口说明

```c++
using State = std::array<double, 3>; // (s, v，a)
using ObsState = std::pair<State, double>; // ((s, v, a), length)
using StateSample = std::array<double, 3>; // (a, v, time)

class LaneChangeSpeedDecider {
public:
 LaneChangeSpeedDecider(const LaneDeciderConfig& lane_decider_config);
 ~LaneChangeSpeedDecider() = default;
 bool Process(const double cruising speed,
   const std::vector<ObsState>& target_lane_obs_vec,
   const ObsStates& ego_lane_front_closest_obs,
   const State& init_state, StateSample* const feasible_state);

private:
 LaneDeciderConfig lane_decider_config_;
}
```

### 2.1 载参说明

在`LaneChangeSpeedDecider`构造函数中会进行载参，和`LaneDecider`共用`LaneDeciderConfig`中的参数，以实现相同的变道安全空间判定条件，并增加了对自车未来状态进行采样和评估相关的参数。

```c++
optional double prepare_speed_lower_factor = 31;
optional double prepare_speed_upper_factor = 32;
optional double prepare_speed_step = 33;
optional double prepare_accel_lower = 34;
optional double prepare_accel_upper = 35;
optional double prepare_accel_step = 36;
optional double adjust_time_lower = 37;
optional double adjust_time_upper = 38;
optional double adjust_time_step = 39;
optional double weight_accel = 40;
optional double weight_speed = 41;
optional double weight_time = 42;
```

### 2.2 Process函数

`Process()`函数为计算主函数，其输入为：

*   `cruising_speed`: 自车巡航车速
    
*   `target_lane_obs_vec`: 目标车道的障碍物状态，包括每个障碍物的纵向位置、速度、加速度和障碍物长度
    
*   `ego_lane_front_closest_obs`: 自车道前方最近障碍物状态
    
*   `init_state`: 自车初始状态，包括纵向位置、速度、加速度
    

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/4maOgd5Z4jvKlWNX/img/68a8ee07-8990-4dfc-a0ee-5b5d8ab5d7fe.png "障碍物位置示意图")

返回值类型为`bool`，表示能否通过加速/减速得到安全的变道空间，并输出`feasible_state`，即可行的目标加速度、目标速度和实现安全变道空间所需的调整时间。

在`LaneDecider`中调用该函数进行判断，若能够通过加速/减速得到安全的变道空间，将返回值中的加速度、速度和调整时间写入`LaneChangeStatus`。

```c++
message LaneChangeStatus {
  .....
  optional double prepare_acceleration = 5;
  optional double prepare_speed = 6;
  optional double prepare_time = 7;
}
```

## 3 算法设计

### 3.1 计算采样点

1.  对自车目标加速度进行采样：在\[`prepare_accel_lower`, `prepare_accel_upper`\]范围内，以`prepare_accel_step`为间隔进行采样，得到目标加速度采样点`accel_samples`。
    
2.  对自车目标速度进行采样：在\[$v\_{ego\\_init}\*$`prepare_speed_lower_factor`, min($v\_{ego\\_init}\*$`prepare_speed_upper_factor`, `ego_speed_limit_lane_change`)\]范围内，以`prepare_speed_step`为间隔进行采样，得到目标速度采样点`speed_samples`。
    
3.  对创造变道空间所需的调整时间进行采样：在\[`adjust_time_lower`, `adjust_time_upper`\]范围内，以`adjust_time_step`为间隔进行采样，得到调整时间采样点`time_samples`。
    

对加速度采样点、速度采样点、时间采样点进行组合，得到所有的采样组合：`vector<StateSample> state_samples`。每一个采样组合需要同时满足以下两个条件，对于不满足条件的组合予以剔除：

1.  若$a\_{sample} > 0$，需要$v\_{sample}>v\_{ego\\_init}$；若$a\_{sample} < 0$，需要$v\_{sample}<v\_{ego\\_init}$。
    
2.  $\left|\frac{v\_{sample}-v\_{ego\\_init}}{a\_{sample}}\right| <= t\_{sample}$
    

### 3.2 计算终状态

遍历所有的采样组合，计算经过采样时间后，障碍物和自车所达到的终状态：

1.  计算障碍物的终状态：采用匀速模型，$s\_1 = s\_0 + vt$
    
2.  计算自车终状态：采用匀加速模型，$v\_1 = v\_0 + at$，$s\_1 = s\_0 + v\_0t+at^2/2$。若采样加速度大于零，需要保证在采样时间$t$内，自车的终状态速度不大于采样目标速度；若采样加速度小于零，需要保证在采样时间$t$内，自车的终状态速度不小于采样目标速度。
    

### 3.3 终状态筛选

遍历所有采样组合对应的终状态，选出满足变道空间要求的采样终状态：

1.  目标车道的变道空间判断：和LaneDecider采用同样的判断逻辑和参数（后期需要调整参数，避免过于保守）
    
2.  自车道前方空间判断：判断终状态下自车和自车道前方最近障碍物的距离，$dis\_{front\\_obs} >  max((v\_{sample} - v\_{front\\_obst}) \* t\_1 + v\_{sample} \* t\_2 + dist\_{safe}, dist\_{safe})$，式中，$t\_1$、$t\_2$为配置的时间参数，$dis\_{front\\_obs}$为终状态下自车与前车的距离，$v\_{sample}$为终状态自车速度，$v\_{front\\_obst}$为前方障碍物速度，$dist\_{safe}$为配置的最小安全距离。
    

### 3.4 终状态评价

经过终状态筛选之后，若存在满足变道空间要求的采样组合，使用以下公式对每一个可行的终状态进行评价：

$cost\_{total} = \omega\_a\*|a\_{sample}| + \omega\_v\*|v\_{sample}-v\_{ego\\_init}|+\omega\_t\*t\_{sample}$

即在满足变道空间条件的情况下，希望自车加速度绝对值尽可能小，速度尽可能接近自车初始速度，调整时间尽可能短。

后期可能会加安全方面的cost，将终状态下自车与目标车道前后车及自车道前车的距离和相对速度考虑进来。

计算得到每个可行采样组合对应终状态的cost后，选择cost最小的一个，作为后续调整的目标输出。

## 4 补充讨论的问题

### 4.1 LaneDecider变更

1.  目前LaneDecider的判断和跳转逻辑
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6ZN7G0neku3G4Wqw/1d2b3fd2c78d456c8307b241196598cf0706.png)

2.  加入LaneChangeSpeedDecider之后
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6ZN7G0neku3G4Wqw/bd5cb27dd28d4726a9769964beb4b27b0706.png)

### 4.2 LaneChangeSpeedDecider决策结果的使用

LaneChangeSpeedDecider判断自车可以通过加速或减速找到变道空间的情况下，会输出建议的加速度、速度和需要的准备时间。

后续的task-SpeedDecider需要将建议的加速度和速度作为参考值，基于恒加速模型，用当前速度为起始速度，建议速度为上限或下限，以建议加速度和准备时间计算出参考速度曲线，进行s-t采样曲线的评价。

### 4.3 在Prepare状态下是否需要持续运行LaneChangeSpeedDecider计算建议加速度和速度？

需要持续运行。