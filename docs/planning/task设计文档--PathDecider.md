# task设计文档--PathDecider

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-PathDecider设计文档**

|  编制：  |   |  日期：  |   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  张卓  |   2023-04-14   |  v0.1  |  初版  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

3.1 为目标赋决策类型1

3.1.1 目标筛选1

3.1.2 blocking obstacleblocking obstacle的处理1

3.1.3 通过 l 和 s 区分目标的决策属性1

3.2 设置停车点1

4 接口补充1

5 问题讨论1

## 1 模块功能描述

`PathDecider` 有两个主要的功能：

1.  对于已有的目标列表，筛选出符合条件的目标，并为其赋上决策类型（`ObjectDecisionType`）属性，以供速度规划使用。
    
2.  根据相关规则设置停车点，即在停车点设置静止虚拟障碍物。
    

## 2 接口说明

输入数据通过 `Process`函数的参数传入。

```text/x-c++src
ReferenceLineInfo* const reference_line_info;
Frame* frame
```

待考察目标列表通过 `reference_line_info->obstacle_map()`获取。

通过 `frame->CreateStopObstacle()`函数，在停车点处创建 `stop_obstacle`。

`ObjectDecisionType`定义在 `proto` 中。

```text/x-c++src
message ObjectDecisionType {
  oneof object_decision {
    ObjectIgnore ignore = 1;
    ObjectStop stop = 2;
    ObjectFollow follow = 3;
    ObjectYield yield = 4;
    ObjectOvertake overtake = 5;
    ObjectNudge nudge = 6;
  }
}
```

通过 `Obstacle` 类中的`AddLongitudinalDecision`函数和`AddLateralDecision`函数为该对象赋决策类型。 

## 3 算法设计

## 3.1 为目标赋决策类型

### 3.1.1 目标筛选

忽略符合以下条件之一的障碍物：

*   非静态目标；
    
*   虚拟目标；
    
*   `LongitudinalDecision` 和 `LateralDecision` 已经被标记为 `ignore`的目标；
    
*   `LongitudinalDecision` 被标记为 `stop` 的目标；
    

### 3.1.2 `blocking obstacle`的处理

对于`blocking obstacle`（在 `PathBoundDecider`中赋值），将其`PathDecision`属性标记为 `Stop`， 并计算安全距离、停车原因，停车点的坐标。

### 3.1.3 通过 l 和 s 区分目标的决策属性

1.  **考察 s**
    

不在`s`考察范围（path的`start_s`到`end_s`之间）内的目标，`object_decision`赋为 `ignore`。

2.  **考察 l** 
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/RQ21gyyjxizq5aEx/9034357f8dbc4515b9f57173aa7e0f880706.png)

考察path 左右`lateral_radius`宽度以内的障碍物，如果不在该范围内，`object_decision`赋为 `ignore`

```text/x-c++src
lateral_radius = 半车宽 + 3m
```

如果在 `lateral_radius`范围内，但是不在 `min_nudge_l`范围内，则需要左或右 NUGE

```text/x-c++src
if (sl_boundary.end_l() < curr_l - min_nudge_l){
  LEFT_NUDGE;
}  else if (sl_boundary.start_l() > curr_l + min_nudge_l) {
 	RIGHT_NUDGE; 
}
```

如果在 path 左右`lateral_radius`宽度以内，则继续缩小考察范围，考察左右`min_nudge_l`范围内，如果目标的 SLBoundary 与该范围有重叠，则要将 `object_decision`赋为 `stop`，并计算安全距离、停车原因，停车点的坐标。

```text/x-c++src
min_nudge_l = 半车宽 + 0.3
```

## 3.2 设置停车点

如果 reference\_line 剩余距离小于 20m（设定值），则认为需要增加停止墙，停止墙的位置在 reference\_line 终点的前方 5m。

## 4 接口补充

## 5 问题讨论