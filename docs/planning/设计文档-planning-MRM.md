# 设计文档-planning-MRM

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |  v1.0.0  |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-MRM设计文档**

|  编制：  |  魏守洋  |  日期：  |   2023-09-06   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  魏守洋  |   2023-09-06   |  v1.0.0  |  初版设计文档  |
|  魏守洋  |   2023-09-18   |  v1.0.1  |  1.  增加`PathPointToPassThrough`接口；      2.  增加`EMERGENCY_STOP_RECENTER`stage。       |
|  魏守洋  |   2023-09-25   |  v1.0.2  |  根据《FR\_AD\_102 HNP故障及MRM\_v0.8》修改文档。  |
|   |   |   |   |
|   |   |   |   |

**目录**

1 功能描述1

2 接口说明1

2.1 功能状态机接口1

2.2 PlanningStatus接口1

2.2.1 EMERGENCY\_STOP场景1

2.2.2 EMERGENCY\_PULL\_OVER场景1

2.3 参数配置1

2.3.1 EMERGENCY\_STOP场景1

2.3.2 EMERGENCY\_PULL\_OVER场景1

3 具体实现方案1

3.1 EMERGENCY\_STOP场景1

3.1.1 EMERGENCY\_STOP\_RECENTER1

3.1.2 EMERGENCY\_STOP\_APPROACH1

3.1.2.1 参考线选取1

3.1.2.2 停车决策1

3.1.2.3 task执行1

3.1.3 EMERGENCY\_STOP\_STANDBY1

3.2 EMERGENCY\_PULL\_OVER场景1

3.2.1 EMERGENCY\_PULL\_OVER\_LANE\_CHANGE1

3.2.2 EMERGENCY\_PULL\_OVER\_SLOW\_DOWN1

3.2.3 EMERGENCY\_PULL\_OVER\_APPROACH1

3.2.3.1 生成靠边停车的path\_bound1

3.2.3.2 路径规划1

3.2.3.3 增加停止决策1

3.2.4 EMERGENCY\_PULL\_OVER\_STANDBY1

4 补充讨论的问题1

## 1 功能描述

当自动驾驶车辆子系统出现故障时，系统功能状态机根据故障诊断模块反馈的故障类型和严重程度决定要触发的MRM功能ID，planning模块根据收到的MRM功能ID跳转到相应的Scenario，并执行特定的tasks来实现MRM。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/6c6d5513-82a4-4562-846e-28f5c8dd38a5.png)

上表中，系统层面共定义了3个不同的MRM功能，其中需要planning模块实现的是MRM\_1靠边停车和MRM\_2本车道停车，分别通过EMERGENCY\_PULL\_OVER和EMERGENCY\_STOP场景实现。场景之间的跳转如下图所示，在`ScenarioManger::ScenarioDispatch(const Frame& frame)`函数内实现场景的跳转和创建。

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/9cb11e60dc0f43ca8aa7cb6b6519e02d0706.png)

## 2 接口说明

### 2.1 功能状态机接口

planning需要读取功能状态机下发的MRM功能ID：MRM\_1和MRM\_2。

### 2.2 PlanningStatus接口

在`PlanningStatus`中，增加`EmergencyStopStatus`、`EmergencyPullOverStatus`和`PathPointToPassThrough`信号。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/b28c3918-fd29-4a90-ab46-254c18715006.png)

#### 2.2.1 EMERGENCY\_STOP场景

在EMERGENCY\_STOP场景下，将`EmergencyStopStatus`写入`PlanningStatus`，其中`local_stop_fence_point`为计算得到的局部坐标系下停止点坐标。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/fbf502dd-6534-4beb-87cf-75effcf776a1.png)

#### 2.2.2 EMERGENCY\_PULL\_OVER场景

在EMERGENCY\_PULL\_OVER场景下，将`EmergencyPullOverStatus`和`PathPointToPassThrough`写入`PlanningStatus`：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/077d794d-c1dd-4255-9662-52258bfc5481.png)

其中，`lane_change_right`为是否需要向右变道，`plan_pull_over_path`为是否需要规划靠边停车路径，`position`为局部坐标系下的停靠点坐标，`theta`为局部坐标系下停靠点航向角，`length_front`、`length_back`、`width_left`、`width_right`分别为车辆停止在停靠点时与停车区域四个边缘的距离。

`PathPointToPassThrough`为停靠点在车辆坐标系下的坐标和航向角，供PathOptimizer使用，以规划出通过停靠点的路径。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/9752cb9b-25de-439d-b5d9-c5be53d290cd.png)

### 2.3 参数配置

#### 2.3.1 EMERGENCY\_STOP场景

EMERGENCY\_STOP场景设置以下场景参数：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/ed0f5548-bda1-4b6c-b1b2-ba656145a90d.png)

其中，`max_stop_decelaration`为紧急停车过程中的期望减速度，`stop_distance`为车辆停稳后与虚拟停止墙的距离，`center_line_offset_threshold`为车辆居中的判断阈值。

#### 2.3.2 EMERGENCY\_PULL\_OVER场景

EMERGENCY\_PULL\_OVER场景设置以下场景参数：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/174aad69-6b93-491b-ba2a-485b1b486372.png)

其中，`target_slow_down_speed`为向右靠边之前车辆减速阶段执行的目标巡航速度，`stop_distance`为车辆停稳后与虚拟停止墙的距离。

## 3 具体实现方案

### 3.1 EMERGENCY\_STOP场景

EMERGENCY\_STOP场景下设置三个stage：EMERGENCY\_STOP\_RECENTER、EMERGENCY\_STOP\_APPROACH和EMERGENCY\_STOP\_STANDBY，进入该场景后默认进入EMERGENCY\_STOP\_RECENTER，stage描述和跳转条件如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/e0b1030d8177428782ea260afa11c49c0706.png)

#### 3.1.1 EMERGENCY\_STOP\_RECENTER

该阶段自车的任务是回到当前所在车道中心，因此选取自车所在车道的中心线作为参考线执行。当规划起始点的$|l|$<= `center_line_offset_threshold`时，跳转到下一阶段。执行以下tasks：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/93e61fb8-c982-4656-b5b5-42e94a04f11e.png)

#### 3.1.2 EMERGENCY\_STOP\_APPROACH

##### 3.1.2.1 参考线选取

该阶段选取当前所在车道的中心线作为参考线执行。

##### 3.1.2.2 停车决策

1.  根据配置参数中的`max_stop_decelaration`(用$dec\_{max}$表示)，计算停车距离$dist$：
    

如果当前自车加速度$acc\_{ego} <= -dec\_{max}$：

$dist =\frac{v\_{ego}^2 }{2 \* dec\_{max}}$

如果当前自车加速度$acc\_{ego} > -dec\_{max}$:

$t\_1 =\frac{ acc\_{ego} - (-dec\_{max}) }{-jerk\_{lower}}$

$v\_1 = v\_{ego}+acc\_{ego}t\_1+0.5\*jerk\_{lower}\*t\_1^2$

$s\_1=v\_{ego}\*t\_1+0.5\*acc\_{ego}\*t\_1^2+jerk\_{lower}\*t\_1^3/6$

$s\_2=v\_1^2/(2\*dec\_{max})$

$dist=s\_1+s\_2$

式中，$jerk\_{lower}$为`FLAGS_longitudinal_jerk_lower_bound`。

2.  建立虚拟停止墙
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/dac79fdab1434f87a3a87f3ced5efa0d0706.png)

1.  虚拟墙纵向沿参考线的位置：`stop_line_s` = $dist$ + `ego_front_edge_s` + `stop_distance`。
    
2.  建立停车决策：
    

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/b60df3d0-72b6-497e-be87-567693b405e8.png)

3. 将停止点位置存入emergency\_stop\_status

1.  获取参考线上`stop_line_s`处停止点的坐标；
    
2.  将停止点坐标从车辆坐标系转换到局部坐标系下；
    
3.  将局部坐标系下停止点坐标存入`local_stop_fence_point`
    

4. 后续每个周期将停止点坐标从`local_stop_fence_point`中取出并转换到车辆坐标系下，基于该位置建立停车决策。

##### 3.1.2.3 task执行

在选取的参考线上，依次执行配置的tasks，实现停车的轨迹规划。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/cefa8bd1-8504-4484-92dc-ee4ac3e77e92.png)

#### 3.1.3 EMERGENCY\_STOP\_STANDBY

当车速降为0后，进入EMERGENCY\_STOP\_STANDBY阶段。在该阶段下，继续以最初计算的停止点构建停车决策，并基于自车当前所在参考线执行各task，同时发出打开双闪和拉起EPB的信号。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/0c76510a-6d81-4719-bcae-72393a7a0ba4.png)

### 3.2 EMERGENCY\_PULL\_OVER场景

EMERGENCY\_PULL\_OVER场景下设置四个stage：EMERGENCY\_PULL\_OVER\_LANE\_CHANGE、EMERGENCY\_PULL\_OVER\_SLOW\_DOWN、EMERGENCY\_PULL\_OVER\_APPROACH和EMERGENCY\_PULL\_OVER\_STANDBY，进入该场景后默认进入EMERGENCY\_PULL\_OVER\_LANE\_CHANGE，stage描述和跳转条件如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/4b5448e7a9fa4779a2fc065e3a187cfc0706.png)

#### 3.2.1 EMERGENCY\_PULL\_OVER\_LANE\_CHANGE

该阶段下自车完成变道至最右侧车道的任务，参考线选取和执行的tasks同LANE\_FOLLOW\_DEFAULT\_STAGE一样。不同之处在于，在执行LaneDecider之前，需要将`EmergencyPullOverStatus`中的`lane_change_right`置为`true`，并在`LaneDecider::PreLaneChangeDecision()`函数中根据该标志位判断是否需要向右变道。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/fccf55e9-9619-4a6a-968e-1c6c2e73b9fe.png)

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/0bd7fc76-31af-4dab-82a2-ae4dd505f919.png)

#### 3.2.2 EMERGENCY\_PULL\_OVER\_SLOW\_DOWN

在该阶段下自车减速到靠边停车的目标车速，并基于自车当前所在参考线执行各task，执行的tasks同LANE\_FOLLOW\_DEFAULT\_STAGE一样。在执行各tasks之前，将巡航车速设置为`target_slow_down_speed`。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/e33782ce-c44b-4ba5-8f93-302a71d13595.png)

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/ec42b7e5-1b85-4798-8187-ca530e5b1ae6.png)

当满足该stage向下一stage跳转条件后，需要将`EmergencyPullOverStatus`中的`plan_pull_over_path`置为`true`。

#### 3.2.3 EMERGENCY\_PULL\_OVER\_APPROACH

在该阶段下，自车开启右转向灯，搜索可行的停靠点，并完成右侧靠边停车。选取的参考线为自车当前所在车道参考线，也就是最右侧车道的参考线，执行的tasks同LANE\_FOLLOW\_DEFAULT\_STAGE一样。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/b97f1b23-8580-4098-bb48-aa511ded4a00.png)

##### 3.2.3.1 生成靠边停车的path\_bound

在PATH\_BOUNDS\_DECIDER的任务中，需要判断`EmergencyPullOverStatus`中的`plan_pull_over_path`标志位，当该标志位为`true`时，搜索停靠点并生成靠边停车的path bound。生成靠边停车path bound的思路如下：

1.  初始化每一个路径点的左右边界为极大/极小值。
    
2.  基于车道和道路宽度调整左右边界：（粉色虚线：左边界；红色虚线：右边界）
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/2c22a1b4ca4049bca40e4c3a91ef28790706.png)

3.  考虑静态障碍物对边界进行调整：
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/3396e56c623741059f7a18386796eaf80706.png)

4.  搜索停靠点：
    

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/f7f6389c7abd45f38d9b7502e12cbc9f0706.png)

（1）计算停靠点的纵向位置：pull\_over\_s = min\_turn\_radius \* 2 \* adjust\_factor + ego\_front\_edge\_s。其中`min_turn_radius`为自车的最小转弯半径，`adjust_factor`为调整系数。  

（2）计算停靠区域的长和宽：

         pull\_over\_length = ego\_length \* pull\_over\_lon\_coeff + obst\_buffer，

         pull\_over\_width = ego\_width \* pull\_over\_lat\_coeff

（3）双重循环找到满足条件的停车区域：1）不能位于匝道入口/出口附近、匝道内、隧道内等，2）足够靠近路沿，3）长宽满足条件。

（4）在可行的停车区域内，计算停靠点的位置，使车停下后位于停车区域内合适的位置。

5.  将停靠点前方一定距离之外的path bound裁剪掉。
    
6.  在初次找到停靠点之后，将停靠点坐标从车辆坐标系转换到局部坐标系下，并将停靠点的信息存入`EmergencyPullOverStatus`。在后续的每个周期，从中取出停靠点信息，将坐标转换到车辆坐标系下，并判断停车空间是否满足条件。如果满足，继续使用该停靠点；否则，重新搜索停靠点。
    

##### 3.2.3.2 路径规划

在路径优化器中，需要判断`EmergencyPullOverStatus`中的`plan_pull_over_path`标志位，当该标志位为`true`时，从`PathPointToPassThrough`信号中获取车辆坐标系下的停靠点位置和航向角，并转换到sl坐标系下，将横向位置$l$作为路径优化的终状态约束进行求解。

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/b5ee98b1effa45838547b3c69e30c66a0706.png)

##### 3.2.3.3 增加停止决策

需要在停止点的前方设置停止墙，实现停车。

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/d0L214QEaUE9qgkO/0100897099054d8fa16a2424449abcb00706.png)

#### 3.2.4 EMERGENCY\_PULL\_OVER\_STANDBY

当车速降为0后，进入EMERGENCY\_PULL\_OVER\_STANDBY阶段。在该阶段下，继续以停靠点前方的的停止点构建停车决策，并基于自车当前所在参考线执行各task，同时发出打开双闪和拉起EPB的信号。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/KM7qeXp9XGBknpj8/img/e0257b06-2447-4988-bacc-2bf17e2f94c6.png)

## 4 补充讨论的问题