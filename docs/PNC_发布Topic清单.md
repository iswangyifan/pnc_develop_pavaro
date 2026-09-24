# PNC 模块发布 Topic 与消息定义清单

本文档整理 **planning（规划）**、**control（控制）**、**safety（安全/EAES）**、**safety_monitor（安全监控）** 四个模块对外发布（publish）的所有 ROS2 topic，以及每个 topic 对应的消息定义，并对**每个消息、每个字段补充中文解释**。

> 数据来源（节点 publisher 创建处）：
> - `planning/interface/ros/planning_node.cc`
> - `control/interface/ros/control_node.cc`
> - `safety/interface/ros/safety_node.cc`
> - `safety_monitor/interface/ros/safety_monitor_node.cc`
>
> 消息定义来源：`asw/interface/{planning,control,safety,common,chart}/msg/`

---

## 一、发布 Topic 总览

| 模块 | Topic | 消息类型 | 队列长度 | 说明 |
|------|-------|----------|:-------:|------|
| planning | `/pnc/planning` | `planning_msgs::msg::Planning` | 10 | 主输出：规划轨迹（Planning → Control） |
| planning | `/pnc/ref_lines` | `planning_msgs::msg::ReferenceLines` | 10 | 参考线（可视化/调试） |
| planning | `/pnc/occ_cluster` | `planning_msgs::msg::OccCluster` | 10 | OCC 聚类结果（可视化/调试） |
| control | `/pnc/control` | `control_msgs::msg::Control` | 10 | 主输出：控制指令（Control → Chassis） |
| control | `/pnc/control_debug` | `control_msgs::msg::ControlDebug` | 10 | 控制调试信息 |
| safety | `/pnc/safety_control` | `safety_msgs::msg::SafetyOutput` | 10 | 主输出：安全控制（EAES） |
| safety | `/pnc/safety_control_sim` | `safety_msgs::msg::SafetyOutput` | 10 | 安全控制仿真/调试输出 |
| safety_monitor | `/pnc/safety_monitor` | `safety_msgs::msg::SafetyOutput` | 10 | 主输出：安全监控 |

> 说明：
> - 注释掉/测试用的 publisher（如 `speed_optimizer_debug_test.cc` 中向 `/chart_display` 发布的调试 topic）不计入正式发布列表。
> - safety 与 safety_monitor 复用同一消息类型 `safety_msgs::msg::SafetyOutput`，但内部填充字段不同（前者侧重 `safety_control_debug`，后者侧重 `safety_monitor_debug`）。
> - 几乎所有消息开头都带 `std_msgs/Header header`（ROS 标准头：时间戳 + frame_id）与 `common_msgs/Header common_header`（自研通用头：模块名、序列号、各传感器时间戳、编队位序等），下文不再逐一展开，详见 [第六章公共类型附录](#六公共消息类型附录-common_msgs--chart_msgs)。

---

## 二、Planning 模块

规划节点 `PlanningNode::Run()` 每个规划周期执行一次：调用 `planning_.Process()` 生成 `ADCTrajectory` 内部 proto，再经 `PlanningConversion()` 转换为 `planning_msgs::msg::Planning` 发布；随后单独发布参考线与 OCC 聚类用于可视化。

### 2.1 `/pnc/planning` — `planning_msgs::msg::Planning`

**消息说明**：规划模块的核心输出，下游为控制模块。内容包含一条带时间参数化的轨迹（车体坐标系）、当前所处的驾驶模式/场景/阶段（FSM 状态）、目标车速、灯光与车身控制请求、以及供可视化使用的障碍物决策、变道/借道状态等。

```
# ===== 常量定义 =====
# PatternType（驾驶模式：自动驾驶 / 编队）
uint8 AUTONOMY = 0                       # 自动驾驶模式
uint8 PLATOONING = 1                     # 编队模式

# PlatooningMode（编队子模式）
uint8 FOLLOW_MODE = 0                    # 跟随头车
uint8 AUTONOMY_MODE = 1                  # 编队中自主驾驶
uint8 EMERGENCY_MODE = 2                 # 紧急模式
uint8 TAIL_JOINING = 3                   # 队尾加入
uint8 MID_JOINING = 4                    # 队中加入
uint8 EXTERNAL_JOINING = 5              # 外部车辆加入
uint8 TAIL_DEPARTURE = 6                 # 队尾驶离
uint8 MID_DEPARTURE = 7                  # 队中驶离

# ScenarioType（场景类型）
uint8 LANE_FOLLOW = 0                    # 车道保持/巡航
uint8 EMERGENCY_PULL_OVER = 1            # 紧急靠边停车
uint8 EMERGENCY_STOP = 2                 # 紧急停车
uint8 RAMP = 3                           # 匝道
uint8 PLATOON = 4                        # 编队
uint8 VEHICLE_FOLLOW = 5                 # 跟车
uint8 PLATOON_TOLL_GATE = 6             # 编队收费站

# StageType（阶段类型，场景内部 FSM 的子阶段）
uint8 NO_STAGE = 0                       # 无阶段
uint8 LANE_FOLLOW_DEFAULT_STAGE = 1      # 车道保持默认阶段
uint8 RAMP_DEFAULT_STAGE = 2             # 匝道默认阶段
uint8 PLATOON_FOLLOW_STAGE = 3           # 编队跟随阶段
uint8 PLATOON_AUTONOMOUS_FOLLOW_STAGE = 4 # 编队自主跟随阶段
uint8 VEHICLE_FOLLOW_STAGE = 5           # 跟车阶段
uint8 EMERGENCY_PULL_OVER_LANE_CHANGE = 20 # 靠边停车-变道
uint8 EMERGENCY_PULL_OVER_SLOW_DOWN = 21   # 靠边停车-减速
uint8 EMERGENCY_PULL_OVER_APPROACH = 22    # 靠边停车-接近
uint8 EMERGENCY_PULL_OVER_STANDBY = 23     # 靠边停车-待机
uint8 EMERGENCY_STOP_RECENTER = 30       # 紧急停车-回正
uint8 EMERGENCY_STOP_APPROACH = 31       # 紧急停车-接近
uint8 EMERGENCY_STOP_STANDBY = 32        # 紧急停车-待机
uint8 TOLL_GATE_CREEP_STAGE = 33         # 收费站-蠕行
uint8 TOLL_GATE_STOP_STAGE = 34          # 收费站-停车

# TrajectroyType（轨迹类型，标识是否为回退轨迹）
uint8 NORMAL = 0                         # 正常轨迹
uint8 PATH_FALLBACK = 1                  # 路径回退（路径求解失败的兜底）
uint8 SPEED_FALLBACK = 2                 # 速度回退
uint8 TRAJECTORY_FALLBACK = 3            # 整条轨迹回退

# IptsFunctionMode（IPTS 功能模式）
uint8 IPTS_NULL_MODE = 0                 # 空模式
uint8 IPTS_LANE_CRUISE_MODE = 1          # 车道巡航
uint8 IPTS_PLATOON_FOLLOW_MODE = 2       # 编队跟随
uint8 IPTS_VEHICLE_FOLLOW_MODE = 3       # 跟车
uint8 IPTS_MRC_MODE = 4                  # 最小风险机动(MRC)

# ===== 字段定义 =====
std_msgs/Header header                   # ROS 标准消息头（时间戳 + frame_id）
common_msgs/Header common_header         # 自研通用消息头（模块名/序列号/编队位序等）

float64 total_path_length                # 规划路径总长度, m
float64 total_path_time                  # 规划轨迹总时长, s

EStop estop                              # 紧急停车(E-Stop)标志及原因

bool is_replan                           # 是否触发重规划(true=本周期重规划)
string replan_reason                     # 重规划原因描述

# 规划结果轨迹点序列（车体坐标系：x 向前，y 向左，原点为后轴中心）
common_msgs/TrajectoryPoint[] trajectory_point

uint8 trajectory_type                    # 轨迹类型(正常/路径回退/速度回退/轨迹回退)

int32 lane_id                            # 当前所在参考线 lane id
int32 target_lane_id                     # 目标参考线 lane id(变道目标)

# 场景信息(均为上方枚举值)
uint8 pattern_type                       # 驾驶模式(自动驾驶/编队)
uint8 platooning_mode                    # 编队子模式
uint8 scenario_type                      # 当前场景
uint8 stage_type                         # 当前阶段
uint8 ipts_function_mode                 # IPTS 功能模式

ObstacleDecision[] obstalce_decision     # 障碍物决策列表(供可视化, 含虚拟墙)
LateralShiftObstacle lateral_shift_obstacle # 触发横向偏移避让的障碍物
LaneChangeStatus lane_change_status      # 变道状态机信息
LaneBorrowStatus lane_borrow_status      # 借道(绕障)状态信息

uint8 turn_signal                        # 转向灯请求(参考 common_msgs/VehicleSignal)

uint64 error_code                        # 规划错误码
float64 target_speed                     # 目标巡航车速, m/s

chart_msgs/Debug debug                   # 可视化调试图表数据
LatencyStats latency_stats               # 规划各任务耗时统计
common_msgs/LocalizeState localize_state # 本周期使用的定位状态

bool temporary_stop_request              # EBS 临时停车请求(true=请求)
uint8 epb_request                        # 电子驻车请求 0:无效 1:拉起 2:释放

bool emergency_light                     # 双闪灯请求
bool low_light                           # 近光灯请求
bool high_light                          # 远光灯请求
bool overtake_light                      # 超车灯请求
bool front_fog_light                     # 前雾灯请求
uint8 horn_request                       # 喇叭请求 0:off 1:电喇叭 2:气喇叭 3:both
uint8 wiper                              # 雨刮请求(取值参考 VehicleBodyInfo)

bool collision_risk                      # 碰撞风险标志

ParkingSpace parking_space               # 目标停车/泊车车位(用于靠边停车)

bool pull_over_hold_req                  # 靠边停车后保持驻车请求
bool hnp_exit_req                        # 高速领航(HNP)退出请求
bool reach_destination_stop              # 已到达终点并停车

RoutingRequest routing_request           # 规划向地图发起的 routing 请求
JoinPlatoonStatus join_platoon_status    # 加入编队的条件评估状态

float64 reserve_1                        # 预留字段 1
float64 reserve_2                        # 预留字段 2
float64 reserve_3                        # 预留字段 3

StitcherInfo stitcher_info               # 轨迹拼接(stitching)信息
common_msgs/PathPoint[] path_point       # 规划路径点序列(仅几何, 无时间)

string follow_vehicle_id                 # 跟随目标车辆 id(跟车/编队)
```

#### 嵌套类型

**`planning_msgs/EStop`** — 紧急停车标志，置位时控制/安全模块据此触发制动。
```
bool is_estop                            # 是否请求紧急停车
string reason                            # 触发原因描述
```

**`planning_msgs/ObstacleDecision`** — 单个障碍物的纵/横向决策结果，用于可视化（含虚拟墙）。
```
# DecisionType（决策类型）
uint8 IGNORE = 0                         # 忽略
uint8 STOP = 1                           # 停车让行
uint8 FOLLOW = 2                         # 跟随
uint8 YIELD = 3                          # 减速让行
uint8 OVERTAKE = 4                       # 超越
uint8 NUDGE = 5                          # 横向微避让(蹭行)

string id                                # 决策 id
int32 obstacle_id                        # 障碍物 id(为负表示虚拟障碍物)
uint8 decision_type                      # 决策类型(上方枚举)
common_msgs/Point3D fence_point          # 虚拟墙(停止/让行墙)位置
float64 fence_heading                    # 虚拟墙朝向, rad
```

**`planning_msgs/LateralShiftObstacle`** — 引发横向偏移避让的障碍物及偏移方向/距离。
```
string id                                # 障碍物 id

# direction（偏移方向）
uint8 NONE = 0                           # 不偏移
uint8 LEFT = 1                           # 向左偏移
uint8 RIGHT = 2                          # 向右偏移

uint8 direction 0                        # 偏移方向(默认 0=NONE)
float64 distance 0                       # 横向偏移距离, m(默认 0)
```

**`planning_msgs/LaneChangeStatus`** — 变道状态机：当前状态、意图来源、不可变道原因等。
```
# Status（变道状态）
uint8 LANE_FOLLOW = 0                    # 车道保持
uint8 LANE_CHANGE_PREPARE = 2            # 变道准备
uint8 LANE_CHANGE = 3                    # 变道执行中

# LaneChangeIntentSource（变道意图来源）
uint8 NO_INTENT = 0                      # 无意图
uint8 PULL_OVER = 1                      # 靠边停车
uint8 REF_LINE_SHORT = 2                 # 参考线过短
uint8 LANE_DEATH = 3                     # 车道消失(断头)
uint8 OFF_EMERGENCY_LANE = 4             # 驶离应急车道
uint8 AVOID_STATIC_OBSTAVLE = 5          # 避让静态障碍物
uint8 OVERTAKE = 6                       # 超车
uint8 TO_RECOMMENDED_LANE = 7            # 驶向推荐车道
uint8 TO_DEFAULT_LANE = 8                # 驶回默认车道
uint8 LEAD_VEHICEL_COMMAND = 9           # 头车指令(编队)

# CannotLaneChangeReason（不可变道原因）
uint8 NO_REASON = 0                      # 无(可变道)
uint8 LANE_MARK = 1                      # 车道线不允许(实线等)
uint8 LANE_TYPE = 2                      # 车道类型不允许
uint8 LANE_CURVATURE = 3                 # 曲率过大
uint8 TARGET_LANE_SPACE = 4              # 目标车道空间不足
uint8 EGO_LANE_SPACE = 5                 # 本车道空间不足

uint8 status                             # 当前变道状态
int32 path_id                            # 关联路径/参考线 id
float64 timestamp                        # 状态时间戳
uint8 turn_signal                        # 变道转向灯
uint8 intent_source                      # 变道意图来源
uint8 cannot_change_reason               # 不可变道原因
```

**`planning_msgs/LaneBorrowStatus`** — 借道（绕静态障碍物）状态。
```
# Status（借道方向）
uint8 NONE = 0                           # 不借道
uint8 LEFT_BORROW = 2                    # 向左借道
uint8 RIGHT_BORROW = 3                   # 向右借道

bool is_in_lane_borrow_scenario          # 是否处于借道场景
int32 front_static_obstacle_id           # 前方触发借道的静态障碍物 id
uint8 side_pass_direction                # 绕行方向(上方枚举)
int32 path_id                            # 关联路径/参考线 id
```

**`planning_msgs/LatencyStats`** — 规划耗时统计，含总耗时与各任务耗时（性能监控）。
```
float64 total_time_ms                    # 规划总耗时, ms
TaskStats[] task_stats                   # 各任务(名称+耗时)列表
float64 pnc_map                          # PNC 地图模块耗时, ms
float64 lateral_shift_decider            # 横向偏移决策器耗时, ms
float64 path_bound_decider               # 路径边界决策器耗时, ms
float64 path_optimizer                   # 路径优化器耗时, ms
float64 path_decider                     # 路径决策器耗时, ms
float64 st_graph_decider                 # ST 图决策器耗时, ms
float64 speed_decider                    # 速度决策器耗时, ms
float64 speed_optimizer                  # 速度优化器耗时, ms
float64 refline_info_build               # 参考线信息构建耗时, ms
```

**`planning_msgs/TaskStats`** — 单个任务的耗时记录。
```
string name                              # 任务名称
float64 time_ms                          # 该任务耗时, ms
```

**`planning_msgs/ParkingSpace`** — 目标停车/泊车车位多边形。
```
int32 id                                 # 车位 id(为负或 polygon 为空表示无车位)
common_msgs/Point3D[] polygon            # 车位边界多边形顶点
```

**`planning_msgs/RoutingRequest`** — 规划向地图模块发起的重新路由请求。
```
bool is_valid                            # 请求是否有效
common_msgs/Point3D[] way_points         # 途经点
common_msgs/Point3D destination          # 终点
```

**`planning_msgs/JoinPlatoonStatus`** — 自车加入编队前对前车相对状态的评估指标。
```
float64 time_headway                     # 与前车时距, s
float64 speed_difference                 # 与前车速度差(v_lead - v_ego), km/h
float64 heading_difference               # 与前车航向差(heading_lead - heading_ego), degree
float64 front_bumper_distance            # 与前车前保险杠间距, m
bool is_in_same_lane                     # 与前车是否同车道
bool has_blocking_obstacles              # 与前车之间是否有阻挡障碍物
float64 distance_to_leader               # 到编队头车的距离, m
float64 leading_vehicle_x                # 前车在自车体坐标系下的 x, m
float64 leading_vehicle_y                # 前车在自车体坐标系下的 y, m
bool find_valid_leading_vehicle          # 是否根据位置/id 找到有效前车
```

**`planning_msgs/StitcherInfo`** — 轨迹拼接点信息（用上一周期轨迹与当前状态拼接，保证轨迹连续）。
```
common_msgs/TrajectoryPoint stitcher_point # 拼接起点(轨迹缝合点)
int32 index                              # 拼接点在上一周期轨迹中的索引
common_msgs/Point2D velocity             # 速度(x,y 分量)
common_msgs/Point2D acceleration         # 加速度(x,y 分量)
common_msgs/Point2D angular_velocity     # 角速度(x,y 分量)
common_msgs/Point2D angular_acceleration # 角加速度(x,y 分量)
float64 throttle                         # 油门
float64 brake                            # 刹车
```

---

### 2.2 `/pnc/ref_lines` — `planning_msgs::msg::ReferenceLines`

**消息说明**：当前周期生成的所有参考线集合，来源于 `DataPool` 的 `reference_lines()`，主要用于 rviz 可视化与调试。每条参考线区分车道线、头车轨迹、社会车辆轨迹三类。

```
std_msgs/Header header                   # ROS 标准消息头
common_msgs/Header common_header         # 自研通用消息头

ReferenceLine[] reference_lines          # 参考线列表
```

#### 嵌套类型

**`planning_msgs/ReferenceLine`** — 单条参考线（采样点序列 + 类型/转向信息）。
```
# ReferenceLine Type（参考线类型）
uint8 LANE = 0                           # 普通车道参考线
uint8 LEAD_VEHICLE = 1                   # 头车(编队)生成的参考线
uint8 SOCIAL_VEHICLE = 2                 # 社会车辆生成的参考线

int32 id                                 # 参考线 id
common_msgs/Point2D[] reference_points   # 参考线采样点(车体坐标系)
float64 length                           # 参考线长度, m(末点 s - 首点 s)
common_msgs/Point2D[] overlape_points    # 与其他参考线的重叠/交汇点
uint8 type                               # 参考线类型(上方枚举)
uint8 turn_signal                        # 转向灯(头车变道时)
common_msgs/Point2D turn_point           # 头车变道起点
float64 turn_theta                       # 头车变道起点航向
```

---

### 2.3 `/pnc/occ_cluster` — `planning_msgs::msg::OccCluster`

**消息说明**：OCC（Occupancy，占据栅格）聚类结果，来源于 `DataPool` 的 `occ_boxes()`，将占据栅格聚类成线段/包围盒，主要用于可视化与调试。当前代码仅填充 `boxes`。

```
std_msgs/Header header                   # ROS 标准消息头
common_msgs/Header common_header         # 自研通用消息头

Line[] lines                             # 聚类得到的线段(预留, 当前未填充)
Box[] boxes                              # 聚类得到的障碍包围盒
```

#### 嵌套类型

**`planning_msgs/Line`** — 一条折线（点序列）。
```
int32 id                                 # 线段 id
common_msgs/Point2D[] points             # 线段顶点序列
```

**`planning_msgs/Box`** — 一个有朝向的矩形包围盒（OBB）。
```
int32 id                                 # 包围盒 id
float64 x                                # 中心 x, m
float64 y                                # 中心 y, m
float64 theta                            # 朝向角, rad
float64 length                           # 长度, m(= 2*half_u)
float64 width                            # 宽度, m(= 2*half_v)
```

---

## 三、Control 模块

控制节点 `ControlNode` 接收规划轨迹与底盘/定位反馈，按控制周期计算下发指令；主输出 `/pnc/control` 给底盘，同时发布 `/pnc/control_debug` 用于轨迹匹配可视化。

### 3.1 `/pnc/control` — `control_msgs::msg::Control`

**消息说明**：控制模块核心输出，直接下发给底盘执行。包含纵向（轮端扭矩/减速度/加速度/速度）、横向（转向角及角速率）控制量、各控制量的有效位（与控制 FSM 状态相关）、驻车/挡位/灯光/喇叭/雨刮等车身请求，以及辨识出的整车质量与丰富的调试信息。

```
std_msgs/Header header                   # ROS 标准消息头
common_msgs/Header common_header         # 自研通用消息头

float64 wheel_torque                     # 轮端扭矩, Nm(车辆驱动扭矩, 非电机直接输出扭矩)
float64 decelerate                       # 目标减速度, m/s^2
float64 steering                         # 目标转向角, deg(左正右负)
float64 steering_rate                    # 转向角速率, deg/s

float64 acceleration                     # 目标加速度, m/s^2
float64 speed                            # 目标车速, m/s

uint8 parking_brake                      # 电子驻车 EPB 0:无效 1:拉起 2:释放
uint8 turn_signal                        # 转向灯(参考 common_msgs/VehicleSignal)
uint8 gear_position                      # 挡位(参考 canbus_chassis_msgs/GearBoxInfo)
bool emergency_light                     # 双闪灯请求
uint16 error_code                        # 控制错误码

float64 vehicle_mass                     # 在线辨识的整车质量, kg

Debug debug                              # 控制内部详细调试信息
chart_msgs/Debug visualization_debug     # 可视化调试图表数据

bool wheel_torque_isvalid                # 轮端扭矩是否有效(控制 FSM 处于 control 时为 true)
bool decelerate_isvalid                  # 减速度是否有效
bool steering_isvalid                    # 转向是否有效

bool standstill_brake                    # 临停保压(驻车后保持制动)

bool low_light                           # 近光灯请求
bool high_light                          # 远光灯请求
bool overtake_light                      # 超车灯请求
bool front_fog_light                     # 前雾灯请求
bool horn_request                        # 喇叭请求 0:off 1:电喇叭 2:气喇叭 3:both
uint8 wiper                              # 雨刮请求(取值参考 VehicleBodyInfo)

bool brake_overtake_available            # 接管可用: 控制减速度请求 < 驾驶员踩踏板减速度时为 true
bool emergency_brake_flag                # 紧急制动标志
```

#### 嵌套类型

**`control_msgs/Debug`** — 控制内部调试信息汇总，聚合各子模块（MPC、前/后处理、纵横向、质量辨识等）的调试量与耗时。
```
MpcDebug mpc_debug                       # MPC(横向/位置)调试
PostDebug post_debug                     # 后处理调试
PreDebug pre_debug                       # 前处理调试
LongitudinalDebug longitudinal_debug     # 纵向控制调试
LateralDebug lateral_debug               # 横向控制调试
MassIdentificationDebug mass_identification_debug # 质量辨识调试
MpcSlDebug mpc_sl_debug                   # 纵横向一体(S-L)MPC 调试

float64 relative_record_time             # 相对记录时间, s
float64 control_cycle_time               # 控制周期时间, s
float64 control_node_cost_time           # 控制节点单帧耗时, s
```

<details>
<summary><b>control_msgs/Debug 子调试类型展开（点击展开，均为调试/标定用，非控制必需）</b></summary>

**`control_msgs/MpcDebug`** — 基础 MPC 求解调试（预测/重采样轨迹、各项代价、求解状态）。
```
common_msgs/TrajectoryPoint[] mpc_predicted_trajectory  # MPC 预测轨迹
common_msgs/TrajectoryPoint[] mpc_resample_trajectory   # MPC 重采样参考轨迹
common_msgs/TrajectoryPoint matched_point               # 匹配点
float64 mpc_cost_time                    # MPC 求解耗时
float64 acceleration                     # 输出加速度
float64 steering                         # 输出转向
float64 iteration_number                 # 迭代次数
float64 solve_status                     # 求解状态码
float64 cost_time                        # 总耗时
float64 state_cost_precept               # 状态代价占比
float64 control_cost_precept             # 控制量代价占比
float64 control_rate_cost_precept        # 控制量变化率代价占比
float64 cost_of_state_x                  # x 方向状态代价
float64 cost_of_state_y                  # y 方向状态代价
float64 cost_of_state_v                  # 速度状态代价
float64 cost_of_state_phi                # 航向状态代价
float64 mpc_s_error                      # 纵向(s)误差
float64 mpc_l_error                      # 横向(l)误差
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

**`control_msgs/MpcSlDebug`** — S-L（纵横向一体）MPC 调试，含各类跟踪误差与代价分解。
```
common_msgs/TrajectoryPoint matched_point            # 时间匹配点
common_msgs/TrajectoryPoint matched_position_point   # 位置匹配点
common_msgs/TrajectoryPoint[] resample_trajectory    # 重采样参考轨迹
common_msgs/TrajectoryPoint[] predicted_trajectory   # 预测轨迹
float64 mpc_s_error                      # 纵向误差
float64 mpc_l_error                      # 横向误差
float64 s_matched                        # 匹配点纵向位置 s
float64 s_dot_matched                    # 匹配点纵向速度
float64 speed_error                      # 速度误差
float64 matched_point_acc_after_low_pass # 匹配点加速度(低通滤波后)
float64 matched_point_acc_after_mean     # 匹配点加速度(均值滤波后)
float64 matched_point_acc_after_limit    # 匹配点加速度(限幅后)
float64 acceleration_feedback            # 加速度反馈量
float64 acceleration_error               # 加速度误差
float64 heading_error                    # 航向误差
float64 jerk_reference                   # 参考 jerk
float64 lon_jerk                         # 纵向 jerk
float64 jerk_error                       # jerk 误差
float64 lateral_error_rate               # 横向误差变化率
float64 lateral_acceleration             # 横向加速度
float64 lateral_jerk                     # 横向 jerk
float64 acceleration                     # 输出加速度
float64 steering                         # 输出转向
float64 iteration_number                 # 迭代次数
float64 solve_status                     # 求解状态码
float64 slmpc_cost_time                  # S-L MPC 求解耗时
float64 cost_time                        # 总耗时
float64 lateral_error_average            # 横向误差均值
float64 heading_error_average            # 航向误差均值
float64 station_error_average            # 纵向位置误差均值
float64 speed_error_average              # 速度误差均值
float64 state_cost_precept               # 状态代价占比
float64 control_cost_precept             # 控制量代价占比
float64 control_rate_cost_precept        # 控制量变化率代价占比
float64 cost_of_lateral                  # 横向代价
float64 cost_of_heading                  # 航向代价
float64 cost_of_station                  # 纵向位置代价
float64 cost_of_speed                    # 速度代价
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

**`control_msgs/LongitudinalDebug`** — 纵向控制调试，记录加速度在各处理阶段的中间值（含坡度补偿）。
```
common_msgs/TrajectoryPoint preview_point  # 预瞄点
bool is_full_stop                        # 是否完全停车
float64 path_remain                      # 剩余路径距离, m
float64 acc_after_path_remain            # 考虑剩余距离后的加速度
float64 acc_after_clamp                  # 限幅后加速度
float64 acc_kinematic                    # 运动学加速度
float64 acc_kinematic_after_clamp        # 运动学加速度限幅后
float64 acc_after_phase_one              # 第一阶段后加速度
float64 acc_after_phase_two              # 第二阶段后加速度
float64 acc_after_phase_three            # 第三阶段后加速度
float64 acc_after_min_fixed_value        # 最小固定值处理后加速度
float64 acc_after_limited_rate           # 变化率限制后加速度
float64 acc_after_low_pass_filter        # 低通滤波后加速度
float64 acc_after_mean_filter            # 均值滤波后加速度
float64 vehicle_mass                     # 整车质量, kg
float64 vehicle_pitch_angle              # 车辆俯仰角, rad
float64 force_grade_resistance           # 坡度阻力, N
float64 acc_after_slope_compensation     # 坡度补偿后加速度
float64 cost_time                        # 耗时
```

**`control_msgs/LateralDebug`** — 横向控制调试，记录转角偏置与真实方向盘转角。
```
float64 real_steer_wheel_angle           # 真实方向盘转角, deg
float64 cost_time                        # 耗时
float64 steering_offset                  # 转角偏置(标定零位)
float64 steer_angle_after_offset         # 偏置补偿后转角
float64 real_steer_wheel_angle_after_offset # 偏置补偿后真实方向盘转角
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

**`control_msgs/MassIdentificationDebug`** — 整车质量在线辨识调试。
```
float64 weight_mean_divide               # 加权均值(质量估计)
float64 cost_time                        # 耗时
float64 weight_mean_divide_fast          # 快速加权均值
float64 weight_mean_divide_raw           # 原始加权均值
float64 deque_size                       # 滑窗队列长度
float64 whole_force_mean_filter          # 整车合力均值滤波
float64 acceleration_x_mean_filter       # 纵向加速度均值滤波
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

**`control_msgs/PreDebug`** — 控制前处理调试（输入定位）。
```
float64 localization_x                   # 定位 x, m
float64 localization_y                   # 定位 y, m
float64 localization_heading             # 定位航向, rad
float64 cost_time                        # 耗时
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

**`control_msgs/PostDebug`** — 控制后处理调试。
```
bool is_estop                            # 是否紧急停车
float64 cost_time                        # 耗时
float64 reserve_1                        # 预留 1
float64 reserve_2                        # 预留 2
float64 reserve_3                        # 预留 3
```

</details>

---

### 3.2 `/pnc/control_debug` — `control_msgs::msg::ControlDebug`

**消息说明**：控制调试信息，主要发布规划轨迹、重采样轨迹、预测轨迹及时间/位置匹配点，便于在 rviz 中对比"规划给的轨迹"与"控制实际跟踪/预测的轨迹"。

```
std_msgs/Header header                   # ROS 标准消息头
common_msgs/Header common_header         # 自研通用消息头

common_msgs/Point2D time_match_point     # 时间匹配点(按时间在规划轨迹上匹配)
common_msgs/Point2D position_match_point # 位置匹配点(按位置在规划轨迹上匹配)

common_msgs/Point2D[] planning_trajectory  # 规划下发的轨迹
common_msgs/Point2D[] resample_trajectory  # 控制重采样后的轨迹
common_msgs/Point2D[] predicted_trajectory # 控制预测(MPC)的轨迹
```

---

## 四、Safety 模块（EAES）

安全节点 `SafetyNode` 作为 EAES（Emergency Avoidance / Active Emergency System）安全兜底，独立于规划/控制运行，对碰撞、侧倾、侧滑等风险做检测并在必要时输出紧急制动/转向。

### 4.1 `/pnc/safety_control` — `safety_msgs::msg::SafetyOutput`

**消息说明**：安全控制模块的核心输出。给出当前识别的风险类型与风险等级，是否需要紧急制动/转向，以及对应的减速度、转向角等安全控制量（带有效位）和车身灯光请求，并携带安全控制/监控两路调试信息。

> 同一消息类型 `SafetyOutput` 也用于 `/pnc/safety_control_sim`（仿真/调试）与 safety_monitor 模块的 `/pnc/safety_monitor`，区别在于不同模块填充的子字段不同。

```
std_msgs/Header header                   # ROS 标准消息头
common_msgs/Header common_header         # 自研通用消息头

# ===== 风险类型 risk_type =====
uint8 NO_RISK_TYPE=0                       # 无风险
uint8 LON_LEAD_VEHICLE_RISK=1              # 纵向-前车风险
uint8 LON_SOCIAL_VEHICLE_RISK=2            # 纵向-社会车辆风险
uint8 LON_NOT_VEHICLE_RISK=3               # 纵向-非车辆障碍风险
uint8 LAT_VEHICLE_RISK=4                   # 横向-车辆风险
uint8 LAT_NOT_VEHICLE_RISK=5               # 横向-非车辆障碍风险
uint8 TRAJECTORY_OVERLAP_RISK=6            # 轨迹重叠风险
uint8 LON_OCC_RISK=7                       # 纵向-OCC(占据栅格)风险
uint8 INSUFFICIENT_BRAKING_CAPACITY=8      # 制动能力不足
uint8 SLIPPERY_ROAD_RISK=9                 # 湿滑路面风险
uint8 VEHICLE_ROLLOVER_RISK=10             # 车辆侧倾风险
uint8 LON_LAT_RISK=11                      # 纵横向耦合风险
uint8 OCC_TRAJECTORY_OVERLAP_RISK=12       # OCC 轨迹重叠风险
uint8 VEHICLE_DRIFTING_RISK=13             # 车辆侧滑(漂移)风险
uint8 PLANNING_PLANNER_SWAY_ERROR = 14;    # 车辆轨迹画龙风险(一级 WARNING / 二级 IMMINENT_BRAKE)
uint8 PLANNING_PLANNER_CROSSLANE_ERROR=15; # 车辆轨迹压线风险
uint8 TRAJECTORY_DEVIATE_RISK = 16;        # 轨迹偏离风险
uint8 AES_LON_RISK = 17;                   # AES-纵向风险
uint8 RESERVE_1 = 18;
uint8 RESERVE_2 = 19;
uint8 RESERVE_3 = 20;

uint8 risk_type                          # 当前风险类型(上方枚举)

# ===== 风险等级 risk_level =====
uint8 NO_RISK=0                           # 无风险
uint8 WARNING=1                           # 预警
uint8 IMMINENT_BRAKE=2                    # 即将制动
uint8 CRITICAL=3                          # 危急
uint8 risk_level                          # 当前风险等级(上方枚举)

bool emergency_brake_required             # 是否需要紧急制动
bool emergency_steering_required          # 是否需要紧急转向

float64 decelerate                        # 目标减速度, m/s^2
bool decelerate_isvalid                   # 减速度是否有效

float64 steering                          # 目标转向角, deg(左正右负)
float64 steering_rate                     # 无方向转向角速率, deg/s
bool steering_isvalid                     # 转向是否有效

uint8 parking_brake                       # 电子驻车 EPB 0:无效 1:拉起 2:释放
uint8 gear_position                       # 挡位(参考 canbus_chassis_msgs/GearBoxInfo)
uint8 turn_signal                         # 转向灯(参考 common_msgs/VehicleSignal)

bool emergency_light                      # 双闪灯请求
bool low_light                            # 近光灯请求
bool high_light                           # 远光灯请求
bool overtake_light                       # 超车灯请求
bool horn_request                         # 喇叭请求

# ===== 错误码 error_code =====
uint8 NO_ERROR_CODE=0                     # 无错误
uint8 CHECK_INPUT_ERROR=1                 # 输入检查错误
uint8 UPDATE_VEHICLE_STATE_ERROR = 2      # 更新车辆状态错误
uint8 CAL_SAFETY_CONTROL_ERROR = 3        # 安全控制计算错误
uint8 CAL_SAFETY_MONITOR_ERROR = 4        # 安全监控计算错误
uint8 NOT_RECEIVE_CONTROL_CMD_ERROR = 5   # 未收到控制指令
uint8 NOT_RECEIVE_OCC_POINTS_ERROR = 6    # 未收到 OCC 点
uint8 PLANNED_TRAJECTORY_EMPTY_ERROR = 7  # 规划轨迹为空
uint8 NOT_RECEIVE_VEHICLE_BODY_ERROR = 8  # 未收到车身信息
uint8 NOT_RECEIVE_LOCALIZATION_ERROR = 9  # 未收到定位
uint8 NOT_RECEIVE_SAFETY_OBS_ERROR = 17   # 未收到安全相关障碍物
uint8 CHECK_PLANNING_TRAJECTORY_ERROR = 10        # 规划轨迹检查失败
uint8 CHECK_OCC_PLANNING_TRAJECTORY_ERROR = 11    # OCC 与规划轨迹检查失败
uint8 CHECK_VEHICLE_ROLLOVER_ERROR = 12           # 侧倾检查失败
uint8 CHECK_INSUFFICIENT_BRAKING_ERROR = 13       # 制动能力检查失败
uint8 CHECK_SLIPPERY_ROAD_ERROR = 14              # 湿滑路面检查失败
uint8 CHECK_LON_OBS_SAFETY_FAILED = 15            # 纵向障碍物安全检查失败
uint8 CHECK_LON_OCC_SAFETY_FAILED = 16            # 纵向 OCC 安全检查失败
uint8 CHECK_PLANNING_PLANNER_SWAY_ERROR = 18;     # 车辆轨迹画龙报警
uint8 CHECK_PLANNING_PLANNER_CROSSLANE_ERROR=19;  # 车辆轨迹压线报警
uint8 CHECK_PLANNING_DEVIATE_ERROR = 20;          # 轨迹偏离报警

uint8 error_code                          # 当前错误码(上方枚举)

SafetyMonitorDebug safety_monitor_debug   # 安全监控调试信息(主要由 safety_monitor 填充)
SafetyControlDebug safety_control_debug   # 安全控制调试信息(主要由 safety 填充)

# 调试信息(预留)
float64 reserved_1                        # 预留 1
float64 reserved_2                        # 预留 2
float64 reserved_3                        # 预留 3
float64 reserved_4                        # 预留 4
float64 reserved_5                        # 预留 5
```

#### 嵌套类型

**`safety_msgs/SafetyControlDebug`** — 安全控制（碰撞/纵向风险）调试：目标障碍物、距离、TTC、OCC 风险点等。
```
uint64 target_obstacle_id                # 目标(最危险)障碍物 id
float64 current_distance                 # 当前与目标障碍物距离, m
float64 warning_distance                 # 预警距离, m
float64 d_min                            # 安全最小距离, m
float64 ttc                              # 碰撞时间(Time To Collision), s
float64 occ_x                            # OCC 风险点 x, m
float64 occ_y                            # OCC 风险点 y, m
float64 occ_warning_distance             # OCC 预警距离, m
float64 occ_d_min                        # OCC 安全最小距离, m
float64 reserved_1                       # 预留 1
float64 reserved_2                       # 预留 2
float64 reserved_3                       # 预留 3
float64 reserved_4                       # 预留 4
float64 reserved_5                       # 预留 5
float64 reserved_6                       # 预留 6
float64 reserved_7                       # 预留 7
float64 reserved_8                       # 预留 8
float64 reserved_9                       # 预留 9
float64 reserved_10                      # 预留 10
```

**`safety_msgs/SafetyMonitorDebug`** — 安全监控调试：质量辨识/制动能力/侧倾(LTR)/各轮侧滑率及其计时器、轨迹重叠标志、画龙状态等。
```
uint64 vehicle_mass_estimated_timer      # 质量辨识计时器
uint64 insufficient_braking_timer        # 制动能力不足计时器
uint64 high_speed_wiper_timer            # 高速雨刮(降雨)计时器
float64 vehicle_slip_rate                # 整车侧滑率
float64 cal_vehicle_lat_acceleration     # 计算的车辆横向加速度, m/s^2
float64 ltr                              # 侧倾指标 LTR(Lateral load Transfer Ratio)
uint64 vehicle_rollover_timer            # 侧倾计时器

bool is_overlap                          # 轨迹是否重叠(与障碍)
bool is_overlap_occ                      # 与 OCC 是否重叠
uint64 is_overlap_occ_timer              # OCC 重叠计时器

float64 front_left_slip_rate             # 左前轮侧滑率
float64 front_right_slip_rate            # 右前轮侧滑率
float64 rear_left_slip_rate              # 左后轮侧滑率
float64 rear_right_slip_rate             # 右后轮侧滑率

uint64 front_left_slip_rate_timer        # 左前轮侧滑计时器
uint64 front_right_slip_rate_timer       # 右前轮侧滑计时器
uint64 rear_left_slip_rate_timer         # 左后轮侧滑计时器
uint64 rear_right_slip_rate_timer        # 右后轮侧滑计时器

float64 reserved_1                       # 预留 1
float64 reserved_2                       # 预留 2
float64 reserved_3                       # 预留 3
float64 reserved_4                       # 预留 4
float64 reserved_5                       # 预留 5
float64 reserved_6                       # 预留 6
float64 reserved_7                       # 预留 7
float64 reserved_8                       # 预留 8
float64 reserved_9                       # 预留 9
float64 reserved_10                      # 预留 10

bool is_sway                             # 画龙（一级或二级，兼容旧字段）
bool is_sway_warn                        # 画龙一级(WARNING)
bool is_sway_brake                       # 画龙二级(IMMINENT_BRAKE)
uint32 sway_count                        # 总窗口内摆动次数
int32 sway_state                         # 0无方向 1左转超阈 2右转超阈
float64 sway_steer_angle_deg             # 当前方向盘转角, deg
```

---

### 4.2 `/pnc/safety_control_sim` — `safety_msgs::msg::SafetyOutput`

**消息说明**：与 `/pnc/safety_control` 消息类型完全相同（见 [4.1](#41-pncsafety_control--safety_msgsmsgsafetyoutput)），用于仿真/调试场景下输出安全控制结果，便于离线回放与对比，不直接参与实车控制链路。

---

## 五、Safety Monitor 模块

### 5.1 `/pnc/safety_monitor` — `safety_msgs::msg::SafetyOutput`

**消息说明**：安全监控模块的核心输出，消息类型与 safety 模块相同（见 [4.1](#41-pncsafety_control--safety_msgsmsgsafetyoutput) 的 `safety_msgs::msg::SafetyOutput`）。该模块侧重车辆动力学层面的状态监控，主要填充 `safety_monitor_debug` 字段（整车质量辨识、制动能力、侧倾 LTR、四轮侧滑率、轨迹重叠等指标），并据此给出风险类型/等级与必要的安全请求。

---

## 六、公共消息类型附录（common_msgs / chart_msgs）

上述消息中引用的共享类型定义如下，来源 `asw/interface/common/msg/` 与 `asw/interface/chart/msg/`。

**`common_msgs/Header`** — 自研通用消息头，几乎所有 PNC 消息都携带，用于时序对齐、来源标识与编队信息。
```
int8 platoon_pos_order -1                # 编队位序(-1=非编队/未知, 0 为头车)
uint8[20] vehicle_id                     # 车辆唯一标识(20 字节)
float64 timestamp_sec                    # 消息发布时间, s
string module_name                       # 发布模块名
uint64 sequence_num                      # 序列号(每模块自增, 开机从 1 开始)
uint64 lidar_timestamp                   # 激光雷达时间戳, ns
uint64 camera_timestamp                  # 相机时间戳, ns
uint64 radar_timestamp                   # 毫米波雷达时间戳, ns
string version                           # 数据版本
StatusPb status                          # 模块状态(错误码 + 描述)
string common_frame_id                   # 坐标系标识
```

**`common_msgs/StatusPb`** — 模块运行状态。
```
uint64 error_code 0                      # 错误码(0=正常)
string msg                               # 状态/错误描述
```

**`common_msgs/TrajectoryPoint`** — 带时间参数化的轨迹点（路径几何 + 速度/加速度/时间）。
```
PathPoint path_point                     # 路径点几何数据
float64 v                                # 线速度, m/s
float64 a                                # 线加速度, m/s^2
float64 da                               # 线加加速度(jerk), m/s^3
float64 relative_time                    # 相对轨迹起点的时间, s
```

**`common_msgs/PathPoint`** — 路径几何点（位置、航向、曲率、累计里程）。
```
float64 x                                # 坐标 x, m
float64 y                                # 坐标 y, m
float64 z                                # 坐标 z, m
float64 theta                            # x-y 平面航向角, [0 ~ 2π]
float64 kappa                            # 曲率, 1/m
float64 dkappa                           # 曲率对弧长的一阶导
float64 ddkappa                          # 曲率对弧长的二阶导
float64 s                                # 累计弧长(距路径起点), m
float64 theta_sub                        # 挂车航向角(仅挂车使用)
```

**`common_msgs/Point2D`** — 二维点。
```
float64 x                                # x, m
float64 y                                # y, m
```

**`common_msgs/Point3D`** — 三维点。
```
float64 x                                # x, m
float64 y                                # y, m
float64 z                                # z, m
```

**`common_msgs/LocalizeState`** — 定位状态（局部坐标 + 经纬高 + 定位质量）。
```
float64 x                                # 局部坐标 x, m
float64 y                                # 局部坐标 y, m
float64 theta                            # 航向角, rad
float64 longitude 0                      # 经度, rad
float64 latitude 0                       # 纬度, rad
float64 altitude 0                       # 海拔高度, m
uint8 localize_state                     # 定位状态码
```

**`chart_msgs/Debug`** — 通用可视化调试图表容器（被 planning `debug` 与 control `visualization_debug` 引用）。
```
chart_msgs/Chart[] charts                # 图表列表(曲线/多边形)
DoubleVariablePari[] double_variables    # 浮点型调试变量(名-值)
StringVariablePari[] string_variables    # 字符串型调试变量(名-值)
string msg                               # 附加调试文本
```

**`chart_msgs/Chart`** — 单个图表。
```
string title                             # 图表标题
Options options                          # 坐标轴/图例等选项
Line[] lines                             # 曲线列表
Polygon[] polygons                       # 多边形列表
```

**`chart_msgs/DoubleVariablePari`** — 浮点调试变量键值对。
```
string name                              # 变量名
float64 value                            # 变量值
```

**`chart_msgs/StringVariablePari`** — 字符串调试变量键值对。
```
string name                              # 变量名
string value                             # 变量值
```
