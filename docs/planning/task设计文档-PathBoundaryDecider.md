# task设计文档-PathBoundaryDecider

|  task设计文档-PathBoundaryDecider项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-PathBoundaryDecider设计文档**

|  编制：  |   |  日期：  |   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  张卓  |   2023-04-10   |  v1.0.0  |  初版  |
|  张卓  |   2023-04-21   |  v1.0.1  |  1、修改两种场景的名称，分别为lateral\_shift和none\_lateral\_shift 2、3.2中障碍物约束，障碍物排序原则，增加s值相同时的排序原则。  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1、模块功能描述1

2、接口说明1

3、算法设计1

3.1初始化1

3.2 none\_lateral\_shift 场景1

3.3 lateral\_shift场景下的boundary1

4、接口补充1

5、问题讨论1

# 1、模块功能描述

进行 `path boundary`的计算。

```text/x-c++src
//边界的表示形式：
using PathBoundPoint = std::tuple<double, double, double>;//(s, l_min, l_max)
using PathBound = std::vector<PathBoundPoint>;

```

分两种情况：

~~side\_shift~~  lateral\_shift

~~regular~~     none\_lateral\_shift（lane\_follow、lane\_change\_prepare、lanechange）

boundary 分为两种：

lane\_boundary（车道线约束+自身状态约束）

obstacle\_boundary（障碍物约束）

# 2、接口说明

输入：

```text/x-c++src
ReferenceLineInfo* const reference_line_info；
Frame* frame
```

输出：

```text/x-c++src
// boundary 最终输出形式：
class PathBoundary {
  private:
  double start_s_ = 0.0;
  double delta_s_ = 0.0;
  std::vector<std::pair<double, double>> lane_boundary_;
  std::vector<std::pair<double, double>> obstacle_boundary_;
}
```

计算得到的`path boundary`的值通过 `ReferenceLineInfo` 类的接口存储在 `ReferenceLineInfo` 对象的成员变量`path_boundary_`中。

# 3、算法设计

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6Gj2wPoPbC0XGlLn/00f0014a7fe24206a1e802a3036c0bbd0706.png)

## 3.1初始化

1.  计算当前自车坐标
    

计算规划起点 A 基于参考线 reference\_line\_info 的 FrenetFrame 下的坐标 （s\_, l\_, $\.{s}$,$\.{l}$）。

2.  初始化
    

```text/x-c++src
PathBound lane_boundary;
PathBound obstacle_boundary;
```

*   确定 s 的范围：
    

```text/x-c++src
s_start = s_ - s_back_set; //关注后方一定范围内（s_back_set 可配置）的障碍物
s_end = max(s_min_set, reference_line_info.GetCruiseSpeed()*trajectory_time_lentgh);
//s_min_set为 s向前的考察范围下限（可配置）
```

*   s采样间隔为 0.5m（可配置）
    
*   将 lane\_boundary 和 obstacle\_boundary 每个采样点的 l\_min 和 l\_max 初始化如下：
    

```text/x-c++src
l_min = std::numeric_limits<double>::lowest();
l_max = std::numeric_limits<double>::max();
```

## 3.2 none\_lateral\_shift 场景

:::
lane\_boundary 考虑车道线约束、自身状态约束。

obstacles\_boundary 只考虑障碍物约束。
:::

1.  **车道线约束**
    

根据采样点 s 对应的 reference\_line\_info 上的点 B 可以查询 B 点对应的宽度 :

`（curr_lane_left_width, curr_lane_right_width）`

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6Gj2wPoPbC0XGlLn/31bc74fb754e4caa962c1456ac8305230706.png)

车道线约束为：

`l_lane_min = - curr_lane_right_width;`

`l_lane_max = curr_lane_left_width`

2.  **自身状态约束**
    

车辆自身约束包括**车辆几何约束**和**横向位移约束**。

车辆几何约束（`ADC_center_2_edge_buff`）先简化为半车宽（后续可优化）

横向位移约束（`ADC_speed_buff`），指的是如果 不等于零，则认为自车此时有一个`l`方向的速度，需要一段用于消除横向速度的横向空间：

`ADC_speed_buffer = / (2*kMaxLateralAccelerations)`

自身状态状态约束为：

 `> 0` 时：

`l_ego_boundary_left   = l_  + ADC_center_2_edge_buff +  ADC_speed_buff + ADC_buffer；`

`l_ego_boundary_right = l_  - ADC_center_2_edge_buff +  ADC_speed_buff - ADC_buffer；`

 `< 0` 时：

`l_ego_boundary_left   = l_  + ADC_center_2_edge_buff -  ADC_speed_buff + ADC_buffer；`

`l_ego_boundary_right = l_ - ADC_center_2_edge_buff -  ADC_speed_buff - ADC_buffer；`

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6Gj2wPoPbC0XGlLn/f35d65b35b974495a4b64f23cf3ea9f10706.png)

`lane_boundary：`

`l_min  = min(l_lane_min, l_ego_boundary_right)`

`l_max = max(l_lane_max, l_ego_boundary_left)`  

3.  **障碍物约束**
    

障碍物约束是计算一定范围内障碍物的边界。该范围 obstacle\_boundary 初始化为 

右边界：`l_min_set`（可配置，默认-8.0）

左边界：`l_max_set`（可配置，默认8.0）

a、筛选障碍物：

剔除虚拟障碍物

剔除标签为 `ignore` 的障碍物

剔除速度大于 0.5m/s （可配置）的障碍物

剔除自车后方的障碍物

b、障碍物的排序和存储

将筛选过的障碍物抽象为两条边，形式为ObstacleEdge。

```text/x-c++src
using ObstacleEdge = std::tuple<int, double, double, double, std::string>
// (is_start_s, s, l_obj_min, l_obj_max, obstacle_id)
```

将 `l_obj_min > l_max_set` 或者 `l_obj_max < l_min_set`的障碍物的标签置为 `ignore`，此类障碍物不进行后续的计算。

将非 `ignore` 障碍物按 `s` 值由小到大的顺序排列存储，如果`s`相等，则`is_start_s`为`true`者优先。

![whiteboard_exported_image (2).png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/WmeonaWeXDDzOXxj/img/036e7560-6466-4eb3-ac58-4ce020eed3b8.png)

c、计算障碍物边界

依次遍历`s`采样点，用相邻采样点之间障碍物边界修正考察点的边界。（例如，考察`s(k)`，用`s(k-1)`和`s(k)`之间的障碍物修正`s(k)`处的边界约束。定义`s(i-1)`和`s(i)`之间的范围为考察范围。）

```text/x-c++src
//每个考察范围内用于存储范围内障碍边界的容器
std::multiset<double, std::greater<double>> right_bounds;//降序排列
std::multiset<double> left_bounds;//升序排列
right_bounds.insert(std::numeric_limits<double>::lowest());  
left_bounds.insert(std::numeric_limits<double>::max());

//每个考察范围内用于存储范围内障碍物对避障方向影响的容器
std::unordered_map<std::string, bool> obs_id_to_direction;
```

![whiteboard_exported_image (1).png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/WmeonaWeXDDzOXxj/img/77fdf106-c55c-4942-9499-6f49ca0c4057.png)

**如果考察范围内新增或新减障碍物** _新增，如 s(k-1)~s(k)_

*   确定避障方向 障碍物中心 （`l_mid` ）与上一考察范围的边界中心（`l_bound_center_last` ）的相对关系确定避障方向：
    
    *   l\_mid = (l\_min + l\_max) / 2 l\_mid < l\_bound\_center\_last 左避障 l\_mid > l\_bound\_center\_last 右避障。
        
*   更新边界范围
    

     如果左避障，则将 l\_obj\_max 添加到 right\_bounds；如果右避障，则将 l\_obj\_min 添加到 left\_bounds。right\_bounds.begin()和left\_bounds.begin()即障碍物确定的边界，记为boundary\_obj。用boundary\_obj 更新考察范围的边界 obstacle\_boundary，如果存在 block，则不再考察后续边界。

_新减，如 s(k+1)~s(k+2)_

*   将 right\_bounds 或 left\_bounds （根据避障方向选择）中该障碍物的信息删除，表示该障碍物不再对边界约束产生影响。
    
*   将避障方向 obs\_id\_to\_direction中该障碍物的信息删除，表示该障碍物不再对避障方向产生影响。
    

以上两种可能得操作后，用更新的 right\_bounds.begin() 和 left\_bounds.begin() 对 obstacle\_boundary 进一步约束，同时更新 l\_bound\_center\_last 。并且检查是否block。

**如果考察范围内没有障碍物的变化** _如 s(k-2)~s(k-1) 和 s(k)~s(k+1)_ 用 right\_bounds.begin() 和 left\_bound.end() 对 obstacle\_boundary 进行更新，同时更新 l\_bound\_center\_last 。并且检查是否block。

## 3.3 lateral\_shift场景下的boundary

1.  车道线约束和shift\_distance约束
    

根据 LatOffsetInLaneDecider 输出的 shift 距离，更新车道线约束

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6Gj2wPoPbC0XGlLn/eb98e6eb49f24a0aa8688abfe2e29b820706.png)

车道线约束为：

`l_lane_min = - curr_lane_right_width;`

`l_lane_max = curr_lane_left_width`

2.  自身状态约束
    

与NonelateralShift场景相同

3.  障碍物约束
    

与NonelateralShift场景相同

例如 左右车道均不允许换道，且当前车道存在障碍车

# 4、接口补充

# 5、问题讨论