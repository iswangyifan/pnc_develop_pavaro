# PNC 模块订阅 Topic 与消息定义清单

本文档整理 **planning（规划）**、**control（控制）**、**safety（安全/EAES）**、**safety_monitor（安全监控）** 四个模块订阅（subscribe）的所有 ROS2 topic，以及每个 topic 对应的消息定义（原样列出 `.msg` 内容，不额外添加中文注释）。

> 数据来源（节点 subscription 创建处）：
> - `planning/interface/ros/planning_node.cc`
> - `control/interface/ros/control_node.cc`
> - `safety/interface/ros/safety_node.cc`
> - `safety_monitor/interface/ros/safety_monitor_node.cc`
>
> 消息定义来源：`asw/interface/*/msg/`。包名映射：`perception → perception_em_msgs`、`nn → perception_nn_msgs`、`canbus_chassis → chassis_msgs`、`localization → localization_msgs`、`routing → routing_msgs`、`platoon_control → platoon_control_msgs`、`map_info → map_info_msgs`。
>
> 队列长度（QoS depth）均为 10。`std_msgs/Header`、`geometry_msgs/PoseStamped` 为 ROS 标准消息；`common_msgs/*`、`chart_msgs/*`、`planning_msgs/*`、`control_msgs/*` 等已在 [《PNC 发布 Topic 清单》](PNC_发布Topic清单.md) 中给出，本文不再重复展开。

---

## 一、订阅总览

### 1.1 各模块订阅的 Topic

| 模块 | Topic | 消息类型 | 来源 |
|------|-------|----------|------|
| **planning** | `/perception/em/prediction` | `perception_em_msgs::msg::PredictionObstacles` | EM 预测 |
| planning | `/perception/em/inner/lidar_trailer_detection` | `perception_em_msgs::msg::TrailerDetection` | EM 挂车检测 |
| planning | `/perception/em/lanes` | `perception_em_msgs::msg::EmLanes` | EM 车道线 |
| planning | `/localization/output` | `localization_msgs::msg::LocalizeOutput` | 定位 |
| planning | `/v2v/localization/output` | `localization_msgs::msg::LocalizeOutput` | V2V 定位 |
| planning | `data_interface/chassis/chassis_info` | `chassis_msgs::msg::ChassisInfo` | 底盘 |
| planning | `/data_interface/chassis/vehicle_body` | `chassis_msgs::msg::VehicleBodyInfo` | 车身 |
| planning | `/pnc/panel_cmd` | `geometry_msgs::msg::PoseStamped` | 面板指令 |
| planning | `/map/routing` | `routing_msgs::msg::RoutingInfo` | 地图路由 |
| planning | `/perception/nn/tlr` | `perception_nn_msgs::msg::Objects` | 红绿灯 |
| planning | `/perception/em/predictionleadervehicle` | `perception_em_msgs::msg::PredictionLeadVehicles` | 头车 |
| planning | `/psc/state_output` | `platoon_control_msgs::msg::PlatoonState` | 编队状态 |
| planning | `/pnc/control` | `control_msgs::msg::Control` | 控制(取车质量) |
| planning | `/perception/em/occ_polygons` | `perception_em_msgs::msg::OccObstacles` | OCC 障碍物 |
| planning | `/perception/nn/tan` | `perception_nn_msgs::msg::TollAccess` | 收费站栏杆 |
| **control** | `/pnc/planning` | `planning_msgs::msg::Planning` | 规划轨迹 |
| control | `/localization/output` | `localization_msgs::msg::LocalizeOutput` | 定位 |
| control | `/data_interface/chassis/chassis_info` | `chassis_msgs::msg::ChassisInfo` | 底盘 |
| control | `/data_interface/chassis/vehicle_body` | `chassis_msgs::msg::VehicleBodyInfo` | 车身 |
| **safety** | `/perception/em/prediction` | `perception_em_msgs::msg::PredictionObstacles` | EM 预测 |
| safety | `/perception/em/safety_related_obstacles` | `perception_em_msgs::msg::EmObstacles` | 安全相关障碍物 |
| safety | `/perception/em/inner/lidar_trailer_detection` | `perception_em_msgs::msg::TrailerDetection` | EM 挂车检测 |
| safety | `/perception/em/inner/occ_polygons` | `perception_em_msgs::msg::OccPolygons` | OCC 多边形 |
| safety | `/perception/em/occ_polygons` | `perception_em_msgs::msg::OccObstacles` | OCC 障碍物 |
| safety | `/perception/em/occ_polygons_target` | `perception_em_msgs::msg::OccObstacles` | OCC 目标障碍物 |
| safety | `/perception/em/lanes` | `perception_em_msgs::msg::EmLanes` | EM 车道线 |
| safety | `/perception/nn/vld` | `perception_nn_msgs::msg::LaneLines` | NN 车道线 |
| safety | `/localization/output` | `localization_msgs::msg::LocalizeOutput` | 定位 |
| safety | `data_interface/chassis/chassis_info` | `chassis_msgs::msg::ChassisInfo` | 底盘 |
| safety | `/data_interface/chassis/vehicle_body` | `chassis_msgs::msg::VehicleBodyInfo` | 车身 |
| safety | `/perception/em/predictionleadervehicle` | `perception_em_msgs::msg::PredictionLeadVehicles` | 头车 |
| safety | `/psc/state_output` | `platoon_control_msgs::msg::PlatoonState` | 编队状态 |
| safety | `/pnc/control` | `control_msgs::msg::Control` | 控制指令 |
| safety | `/pnc/planning` | `planning_msgs::msg::Planning` | 规划轨迹 |
| safety | `/pnc/ref_lines` | `planning_msgs::msg::ReferenceLines` | 参考线 |
| **safety_monitor** | `/perception/em/prediction` | `perception_em_msgs::msg::PredictionObstacles` | EM 预测 |
| safety_monitor | `/perception/em/inner/lidar_trailer_detection` | `perception_em_msgs::msg::TrailerDetection` | EM 挂车检测 |
| safety_monitor | `/perception/em/lanes` | `perception_em_msgs::msg::EmLanes` | EM 车道线 |
| safety_monitor | `/localization/output` | `localization_msgs::msg::LocalizeOutput` | 定位 |
| safety_monitor | `data_interface/chassis/chassis_info` | `chassis_msgs::msg::ChassisInfo` | 底盘 |
| safety_monitor | `/data_interface/chassis/vehicle_body` | `chassis_msgs::msg::VehicleBodyInfo` | 车身 |
| safety_monitor | `/perception/em/predictionleadervehicle` | `perception_em_msgs::msg::PredictionLeadVehicles` | 头车 |
| safety_monitor | `/psc/state_output` | `platoon_control_msgs::msg::PlatoonState` | 编队状态 |
| safety_monitor | `/pnc/control` | `control_msgs::msg::Control` | 控制指令 |
| safety_monitor | `/pnc/planning` | `planning_msgs::msg::Planning` | 规划轨迹 |
| safety_monitor | `/pnc/ref_lines` | `planning_msgs::msg::ReferenceLines` | 参考线 |
| safety_monitor | `/perception/em/inner/occ_polygons` | `perception_em_msgs::msg::OccPolygons` | OCC 多边形 |
| safety_monitor | `/map_mark_info` | `map_info_msgs::msg::MapMarkInfo` | 地图标记 |

> 备注：
> - `control` 节点中 `trailer_angle`（`/perception/em/inner/lidar_trailer_detection`）订阅在源码中已被注释，未计入。
> - 四个模块大量复用同一批输入（预测、车道线、定位、底盘、车身、头车、编队状态等）。
> - PNC 内部消息 `/pnc/planning`、`/pnc/ref_lines`、`/pnc/control` 既是上游模块的输出，也被下游/旁路模块（control / safety / safety_monitor）订阅，定义见发布文档。

### 1.2 按消息类型去重的订阅输入

| 消息类型 | 被哪些模块订阅 | 定义位置 |
|----------|----------------|----------|
| `perception_em_msgs::PredictionObstacles` | planning / safety / safety_monitor | [2.1](#21-perception_em_msgspredictionobstacles) |
| `perception_em_msgs::EmObstacles` | safety | [2.2](#22-perception_em_msgsemobstacles) |
| `perception_em_msgs::TrailerDetection` | planning / safety / safety_monitor | [2.3](#23-perception_em_msgstrailerdetection) |
| `perception_em_msgs::EmLanes` | planning / safety / safety_monitor | [2.4](#24-perception_em_msgsemlanes) |
| `perception_em_msgs::PredictionLeadVehicles` | planning / safety / safety_monitor | [2.5](#25-perception_em_msgspredictionleadvehicles) |
| `perception_em_msgs::OccObstacles` | planning / safety | [2.6](#26-perception_em_msgsoccobstacles) |
| `perception_em_msgs::OccPolygons` | safety / safety_monitor | [2.7](#27-perception_em_msgsoccpolygons) |
| `localization_msgs::LocalizeOutput` | planning / control / safety / safety_monitor | [3.1](#31-localization_msgslocalizeoutput) |
| `chassis_msgs::ChassisInfo` | planning / control / safety / safety_monitor | [4.1](#41-chassis_msgschassisinfo) |
| `chassis_msgs::VehicleBodyInfo` | planning / control / safety / safety_monitor | [4.2](#42-chassis_msgsvehiclebodyinfo) |
| `routing_msgs::RoutingInfo` | planning | [5.1](#51-routing_msgsroutinginfo) |
| `perception_nn_msgs::Objects` | planning | [6.1](#61-perception_nn_msgsobjects) |
| `perception_nn_msgs::TollAccess` | planning | [6.2](#62-perception_nn_msgstollaccess) |
| `perception_nn_msgs::LaneLines` | safety | [6.3](#63-perception_nn_msgslanelines) |
| `platoon_control_msgs::PlatoonState` | planning / safety / safety_monitor | [7.1](#71-platoon_control_msgsplatoonstate) |
| `map_info_msgs::MapMarkInfo` | safety_monitor | [8.1](#81-map_info_msgsmapmarkinfo) |
| `geometry_msgs::PoseStamped` | planning | [9.1](#91-geometry_msgsposestamped) |
| `planning_msgs::Planning` | control / safety / safety_monitor | 见发布文档 |
| `planning_msgs::ReferenceLines` | safety / safety_monitor | 见发布文档 |
| `control_msgs::Control` | planning / safety / safety_monitor | 见发布文档 |

---

## 二、感知 EM 消息（perception_em_msgs）

### 2.1 `perception_em_msgs::PredictionObstacles`

订阅者：planning / safety / safety_monitor（topic `/perception/em/prediction`）。

```
std_msgs/Header header
common_msgs/Header common_header

#自车的定位, global
common_msgs/LocalizeState global_localize_state
#自车的定位, local
common_msgs/LocalizeState local_localize_state

PredictionObstacle[] prediction_obstacle

uint16 error_code
```

**`perception_em_msgs/PredictionObstacle`**
```
EmObstacle perception_obstacle

PredictionTrajectory[] prediction_trajectory

bool is_static
bool is_caution
```

**`perception_em_msgs/PredictionTrajectory`**
```
uint8 UNKNOWN = 0
# for pedestrain
uint8 STATIONARY = 1
uint8 MOVING = 2
# for vehicle
uint8 LEFT_CHANGE = 3
uint8 STRAIGHT = 4
uint8 RIGHT_CHANGE = 5

uint8 maneuver_type 0
float64 probability
common_msgs/TrajectoryPoint[] trajectory
float32 approximate_length
```

> `EmObstacle` 定义见 [2.2 的嵌套类型](#perception_em_msgsemobstacle)。

---

### 2.2 `perception_em_msgs::EmObstacles`

订阅者：safety（topic `/perception/em/safety_related_obstacles`）。

```
std_msgs/Header header
common_msgs/Header common_header

common_msgs/LocalizeState localize_state

EmObstacle[] em_obstacle

uint16 error_code
```

<a id="perception_em_msgsemobstacle"></a>
**`perception_em_msgs/EmObstacle`**
```
# sensor timestamp in seconds(main sensor timestamp)
float64 timestamp

uint32 id                      # obstacle ID.

# obstacle position in the body coordinate system. 2024.1014 change to UTM for pnc
common_msgs/Point3D position

# obstacle velocity in the body coordinate system. 2024.1014 keep body for pnc
common_msgs/Point3D velocity

# obstacle acceleration
common_msgs/Point3D acceleration

# position covariance which is a row-majored 3x3 matrix
float64[] position_covariance

# velocity covariance which is a row-majored 3x3 matrix
float64[] velocity_covariance

# acceleration covariance which is a row-majored 3x3 matrix
float64[] acceleration_covariance

# heading in the body coordinate system. 2024.1014 change to UTM for pnc
float64 theta

# Size of obstacle bounding box.
float64 length   # obstacle length.
float64 width    # obstacle width.
float64 height   # obstacle height.

# Obstacle Type
uint8 UNKNOWN = 0
uint8 VEHICLE = 1
uint8 BICYCLE = 2
uint8 BARRIER = 3
uint8 SIGN = 4
uint8 PEDESTRIAN = 5
uint8 ANIMAL = 6
# occ
uint8 GROUND = 7
uint8 CURB = 8
uint8 VEGETATION = 9
uint8 TERRAIN = 10
uint8 GATE = 11
uint8 GENERAL_STATIC_OBSTACLE = 12
uint8 BUILDING = 13
uint8 POTHOLE = 14
uint8 SPEED_BUMP = 15
uint8 POLE = 16
# reserve
uint8 UNKNOWN_MOVABLE = 17
uint8 UNKNOWN_UNMOVABLE = 18
uint8 RESERVE1 = 19
uint8 RESERVE2 = 20
uint8 RESERVE3 = 21
uint8 RESERVE4 = 22
uint8 MAX_OBJECT_TYPE = 23

uint8 type   # obstacle type

# SubType
uint8 ST_UNKNOWN = 0
uint8 ST_CAR = 1                    # 小汽车  VEHICLE
uint8 ST_LIGHT_TRUCK = 2            # 轻卡 VEHICLE
uint8 ST_TOW_TRUCK = 3              # 拖车 VEHICLE
uint8 ST_TRAILER = 4                # 挂车头 VEHICLE
uint8 ST_FREIGHT_HAULER = 5         # 货运挂车 VEHICLE
uint8 ST_ENGINEERING_TRUCK = 6      # 工程车 VEHICLE
uint8 ST_BUS = 7                    # 大巴车 VEHICLE
uint8 ST_FIRE_ENGINE = 8            # 消防车 VEHICLE
uint8 ST_MOTORCYCLE = 9             # 摩托车 BICYCLE
uint8 ST_TRICYCLE = 10              # 三轮车 BICYCLE
uint8 ST_TRAFFIC_CONE = 11          # 雪糕桶 BARRIER
uint8 ST_WATER_BARRIER = 12         # 水马 BARRIER
uint8 ST_CRASH_BARREL = 13          # 防撞桶 BARRIER
uint8 ST_STONE_BOLLARD = 14         # 石墩 BARRIER
uint8 ST_LANE_DIVIDER_POST = 15     # 变道杆 BARRIER
uint8 ST_OTHER_CONE = 16            # 其他锥桶 BARRIER
uint8 ST_SIGN = 17                  # 泛指-指示牌 SIGN
uint8 ST_WARNING_TRIANGLE = 18      # 三角指示牌 SIGN
uint8 ST_PEDESTRIAN = 19            # 行人 PEDESTRIAN
uint8 ST_CART = 20                  # 手推车 PEDESTRIAN
uint8 ST_LARGE_ANIMAL = 21          # 大型动物 ANIMAL
uint8 ST_SMALL_ANIMAL = 22          # 小型动物 ANIMAL
uint8 ST_NONSTANDARD_VEHICLE = 23   # 非标准车辆/异形车具 VEHICLE
# occ
uint8 ST_GROUND = 24                # 可行驶道路，统一为地面 GROUND
uint8 ST_CURB = 25                  # 路沿区域，比地面高 10~30cm CURB
uint8 ST_VEGETATION = 26            # 植被（树木、灌木、草地） VEGETATION
uint8 ST_TERRAIN = 27               # 土地、草地 TERRAIN
uint8 ST_BARRIER = 28               # 高速护栏、路中间栏杆 BARRIER
uint8 ST_GATE = 29                  # 收费站抬杆 GATE
uint8 ST_GENERAL_STATIC_OBSTACLE = 30  # 静态通用障碍物 GENERAL_STATIC_OBSTACLE
uint8 ST_BUILDING = 31              # 墙及柱子 BUILDING
uint8 ST_POTHOLE = 32               # 凹坑、水坑 POTHOLE
uint8 ST_SPEED_BUMP = 33            # 减速带 SPEED_BUMP
uint8 ST_POLE = 34                  # 杆子 POLE
# reserve
uint8 ST_RESERVE1 = 35
uint8 ST_RESERVE2 = 36
uint8 ST_RESERVE3 = 37
uint8 ST_RESERVE4 = 38
uint8 ST_RESERVE5 = 39
uint8 ST_RESERVE6 = 40
uint8 ST_RESERVE7 = 41
uint8 ST_RESERVE8 = 42
uint8 ST_RESERVE9 = 43
uint8 ST_RESERVE10 = 44
uint8 ST_MAX_OBJECT_TYPE = 45

uint8 sub_type   # obstacle sub_measurementstype

# size = 0:ignore, 1:in one lane, 2:in two lane, all id: can not sure but need use
uint32[] lane_ids

# obstacle 3d corner points.
common_msgs/Point3D[] polygon_point

# duration of an obstacle since detection in s.
float64 tracking_time

int32 fusion_state   # 关联传感器

#obs source 0 = HOST_VEHILE 1 = V2X 2 = both V2X and HOST_VEHILE
uint8 message_source

uint8 follow_platoon_front  # 1:following platoon car; 0:not following platoon
int8 platoon_veh_order      # for check weather

SensorMeasurement[] measurements
ObsTrajectory trajectory

float64 v2v_chassis_acceleration  # leading acceleration from v2v_chassis for pnc
float64 v2v_yawrate               # leading yawrate from v2v localization for pnc
```

**`perception_em_msgs/SensorMeasurement`**
```
float64 timestamp
string sensor_id
uint32 measurement_id
common_msgs/Point3D position
common_msgs/Point3D velocity
float64 theta
float64 state_theta
float64 chi_val
float64 existence_prob_score
bool is_truncated
bool radar_converged
bool radar_exception
```

**`perception_em_msgs/ObsTrajectory`**
```
common_msgs/Point3D trajectory_points
CubicCurve trajectory_curve
```

**`perception_em_msgs/CubicCurve`**
```
float64 c0     # Lane_Position. Positive to the left.
float64 c1     # Heading Angle can be calculated from
float64 c2     # Lane Curvature can be calculated from. Positive if curved to left.
float64 c3     # Lane Curvature Derivative
float64 start  # 纵向起始点, 靠近 host vehicle
float64 end    # 纵向终止点, 远离 host vehicle
```

---

### 2.3 `perception_em_msgs::TrailerDetection`

订阅者：planning / safety / safety_monitor（topic `/perception/em/inner/lidar_trailer_detection`）。

```
std_msgs/Header header
common_msgs/Header common_header    # 只填充部分信息
                                    # timestamp_sec， 当前帧时间戳， 单位为秒
                                    # module_name lidar_trailer_detection
                                    # lidar_timestamp 对应的点云时间戳， 单位为纳秒

bool valid       # true检测到 false未检测到
float64 angle    # 弧度, 范围是 [-pi, pi] 车身坐标系
common_msgs/LocalizeState localize_state
Vector3D[] head_pts
Vector3D[] body_pts
```

**`perception_em_msgs/Vector3D`**
```
float64 x
float64 y
float64 z
```

---

### 2.4 `perception_em_msgs::EmLanes`

订阅者：planning / safety / safety_monitor（topic `/perception/em/lanes`）。

```
std_msgs/Header header
common_msgs/Header common_header

common_msgs/LocalizeState localize_state

# 存储所有车道线
LaneMark[] lane_mark

# 车道信息，包含左右车道线的索引信息
LaneInfo[] lane_info

# 道路边界信息
RoadBoundaryPoint[] left_road_boudary
RoadBoundaryPoint[] right_road_boudary

uint16 error_code 0
```

**`perception_em_msgs/LaneMark`**
```
int32 type 0   # LaneMarkingType, 车道线类型

# LaneMarkingColor, 车道线颜色
uint8 COLOR_NONE = 0
uint8 COLOR_YELLOW = 1
uint8 COLOR_WHITE = 2
uint8 COLOR_BLUE = 3
uint8 COLOR_ORANGE = 4
uint8 color 0

uint8 quality 2   # LaneMarkingQuality, 车道线质量

# y = c3*x^3 + c2*x^2 + c1*x + c0
CubicCurve curve_vehicle_coord             # 车身坐标系下的车道线
common_msgs/Point3D[] pts_vehicle_coord    # 车身/utm 坐标系下的车道线点集

int32 id   # 车道线id

# LaneMarkingQualityStatus
uint8 NORMAL = 0
uint8 ERROR_POSE = 1
uint8 ERROR_LENGTH = 2
uint8 ERROR_POINT_NUM = 3
uint8 ERROR_JUMP = 4
uint8 ERROR_CURVATURE = 5
uint8 ERROR_POSITION = 6
uint8 ERROR_CONFIDENCE = 7
uint8 ERROR_OUTLIER_RATIO = 8
uint8 ERROR_OTHER = 9
uint8 quality_status

# LaneMarkingSourceType
uint8 PERCEPTION = 0
uint8 HDMAP = 1
uint8 FUSION = 2
uint8 OTHER = 3
uint8 source_type

# LaneMarkingPosition
int8 POSITION_UNKNOWN = 0
int8 CURB_LEFT = 5
int8 FOURTH_LEFT = 4
int8 THIRD_LEFT = 3
int8 ADJACENT_LEFT = 2
int8 EGO_LEFT = 1
int8 EGO_RIGHT = -1
int8 ADJACENT_RIGHT = -2
int8 THIRD_RIGHT = -3
int8 FOURTH_RIGHT = -4
int8 CURB_RIGHT = -5
int8 position

# 分段给的车道线类型
LaneMarkingTypeSection[] linetype_sections
```

**`perception_em_msgs/LaneMarkingTypeSection`**
```
int32 type           # 一个分段的车道线类型
float64 start_point  # 分段起点（相对自车里程）
float64 end_point    # 分段终点（相对自车里程）
```

**`perception_em_msgs/LaneInfo`**
```
int32 lane_id         # EM 融合车道 lane_id
int32 leftline_id     # 左车道线id
int32 rightline_id    # 右车道线id

CubicCurve curve_center             # 车身坐标系下的车道中心线
common_msgs/Point3D[] pts_center    # 中心线点集

int32 lane_type            # 前方15m处 HdmapLaneUnit 的 lane_type
float64 max_speed_limit    # 最高限速
float64 min_speed_limit    # 最低限速
float64 width              # 车道宽

HdmapLaneUnit[] hdmap_lane_data  # 对应高精车道数据
int32[] incoming_lane_ids        # 汇入该车道的车道id集
uint8 restricted_lane_type

bool is_lane_ending        # 车道是否消亡
float64 lane_end_length    # 车道消亡距离 m

# LaneOrder, 车道顺序（从右向左）
uint8 UNKOWN_ORDER = 0
uint8 FIRST_LANE = 1
uint8 SECOND_LANE = 2
uint8 THIRD_LANE = 3
uint8 FORTH_LANE = 4
uint8 FIFTH_LANE = 5
uint8 SIXTH_LANE = 6
uint8 SEVENTH_LANE = 7
uint8 EIGHTH_LANE = 8
uint8 NINTH_LANE = 9
uint8 TENTH_LANE = 10
uint8 ELEVENTH_LANE = 11
uint8 TWELFTH_LANE = 12
uint8 THIRTEENTH_LANE = 13
uint8 FOURTEENTH_LANE = 14
uint8 FIFTEENTH_LANE = 15
uint8 lane_order

int32 roadmark_id
int32 roadmark_type
common_msgs/Point2D mark_center

int32 road_link_type   # 当前道路 Link_type
```

**`perception_em_msgs/HdmapLaneUnit`**
```
int32 lane_id            # 高精车道小段id
int32 link_id            # 高精车道 link_i
HdmapLineMark left_linemarking    # 左车道线
HdmapLineMark right_linemarking   # 右车道线
float64 max_speed_limit
float64 min_speed_limit
int32[] curvature_set    # 曲率点
int32 lane_type
int32 road_link_type
uint8 restricted_lane_type
float64[] curvature_set_offset   # 曲率点偏移量（车身系, m）
int32 lane_status                # 道路连接类型
uint8 travel_direction           # 车道行驶方向
uint8 turn_type                  # 车道左转/右转类型
```

**`perception_em_msgs/HdmapLineMark`**
```
int32 lane_marking_id               # 高精车道线id
common_msgs/Point3D[] pts_vehicle_coord   # 高精车道线点集（车身/utm）
int32 line_type                     # 高精车道线类型 LaneMarkingType
```

**`perception_em_msgs/RoadBoundaryPoint`**
```
float64 x
float64 y

# RoadBoundaryType
uint8 ROAD_BOUNDARY_TYPE_NONE     = 0 # 无
uint8 ROAD_BOUNDARY_TYPE_CURB     = 1 # 路沿
uint8 ROAD_BOUNDARY_TYPE_BARRIER  = 2 # 护栏
uint8 ROAD_BOUNDARY_TYPE_NATURAL  = 3 # 自然边界
uint8 ROAD_BOUNDARY_TYPE_VIRTUAL  = 4 # 虚拟边界
uint8 ROAD_BOUNDARY_TYPE_DITCH    = 5 # 沟
uint8 road_boundary_type 0
```

---

### 2.5 `perception_em_msgs::PredictionLeadVehicles`

订阅者：planning / safety / safety_monitor（topic `/perception/em/predictionleadervehicle`）。

```
std_msgs/Header header
common_msgs/Header common_header

#自车的定位, global
common_msgs/LocalizeState global_localize_state
#自车的定位, local
common_msgs/LocalizeState local_localize_state

PredictionLeadVehicle[] prediction_lead_vehicle
hmi_msgs/HmiVehicleConfig pred_hmi_veh_conf

uint16 error_code
```

**`perception_em_msgs/PredictionLeadVehicle`**
```
uint32 id   # 领航车作为障碍物时的id

#领航车的定位, global
common_msgs/LocalizeState global_localize_state
#领航车的定位, local
common_msgs/LocalizeState local_localize_state

control_msgs/Control control_command        # 领航车的控制命令
chassis_msgs/ChassisInfo chassis_info       # 领航车的底盘信息
chassis_msgs/VehicleBodyInfo veh_body_info
PredictionObstacle prediction_obstacle      # 预测得到的领航车轨迹

hmi_msgs/HmiVehicleConfig pred_v2v_hmi_veh_conf

bool tralier_valid       # true检测到 false未检测到
float64 tralier_angle    # 弧度, 范围是 [-pi, pi]
```

**`hmi_msgs/HmiVehicleConfig`**
```
std_msgs/Header header
common_msgs/Header common_header
uint8 towing 0   # 0 invalid 1 true 2 false
float64 weight 0
float64 vehicle_length 0
int8 platoon_order 0
string vehicle_id
int32 delay_ms_max 0
```

> `PredictionObstacle` 见 [2.1](#21-perception_em_msgspredictionobstacles)；`control_msgs/Control` 见发布文档；`chassis_msgs/ChassisInfo`、`VehicleBodyInfo` 见 [4 章](#四底盘车身消息chassis_msgs)。

---

### 2.6 `perception_em_msgs::OccObstacles`

订阅者：planning（`/perception/em/occ_polygons`）、safety（`/perception/em/occ_polygons` 与 `/perception/em/occ_polygons_target`）。

```
std_msgs/Header header
common_msgs/Header common_header

common_msgs/LocalizeState localize_state
OccObstacle[] occ_obstacles

uint16 error_code
```

**`perception_em_msgs/OccObstacle`**
```
float64 timestamp
uint32 id

common_msgs/Point2D[] occ_points      # polygon 点
common_msgs/Point3D velocity          # 速度
common_msgs/Point3D acceleration      # reserve

uint8 type        # 类型
uint8 sub_type    # 子类型

float64 tracking_time   # 跟踪时间
uint32[] lane_ids       # reserve 所在车道
int32 fusion_state      # 融合状态
int8 platoon_veh_order  # 与领航车 veh_order 一致, 默认 -1
```

---

### 2.7 `perception_em_msgs::OccPolygons`

订阅者：safety / safety_monitor（topic `/perception/em/inner/occ_polygons`）。

```
std_msgs/Header header
common_msgs/Header common_header

common_msgs/LocalizeState localize_state
Polygon2D[] occ_polygons
```

**`perception_em_msgs/Polygon2D`**
```
Point2D[] points
```

**`perception_em_msgs/Point2D`**
```
float64 x
float64 y
```

---

## 三、定位消息（localization_msgs）

### 3.1 `localization_msgs::LocalizeOutput`

订阅者：planning（`/localization/output`、`/v2v/localization/output`）/ control / safety / safety_monitor。

```
# GlobalLocalizeState
uint8 AHRS_NOT_READY_FOR_INIT           = 0
uint8 AHRS_INITIALIZING                 = 1
uint8 AHRS_WAIT_IMU                     = 2
uint8 AHRS_WAIT_VEHICLE_SPEED           = 3
uint8 AHRS_WAIT_GPS                     = 4
uint8 AHRS_WAIT_GPS_FIX                 = 5
uint8 AHRS_SENSOR_READY                 = 6
uint8 AHRS_FUSE_GPS_POS_CONVERGED       = 7
uint8 AHRS_FUSE_MATCH_POS_CONVERGED     = 8
uint8 AHRS_FUSE_MATCH_HEADING_CONVERGED = 9
uint8 AHRS_FUSE_ALL_GOOD                = 10

# LocalLocalizeState
uint8 UNKNOWN_L                 = 0  # 默认
uint8 WAIT_L                    = 1  # 等待
uint8 INITIALIZING_L            = 2  # 初始化
uint8 TRACKING_L                = 6  # 定位正常输出
uint8 ERROR_L                   = 4  # 故障

std_msgs/Header header
common_msgs/Header common_header

uint64 sequence       # 序列号
uint64 sys_time_us    # 系统时间 (单位 us)
float64 utc_time_sec  # UTC时间 (单位 sec)

# 全局定位信息
uint8 global_localize_state                   # 全局定位状态, in vehicle
GlobalLocalizeResult global_localize_result   # 全局定位结果, in vehicle

# 局部定位信息
uint8 local_localize_state                    # 局部定位状态, in vehicle
LocalLocalizeResult local_localize_result     # 局部定位结果, in vehicle

# 局部到全局转换信息
Transformd global_to_local                    # Global to Local transform
```

**`localization_msgs/GlobalLocalizeResult`**
```
uint64 sequence
int64 sys_time_us
float64 utc_time_sec
GlobalLocInfo global_level   # 全局定位结果
RoadLocInfo road_level       # 道路定位结果
LaneLevelLocInfo lane_level  # 车道定位结果
LaneInLocInfo lane_in_level  # 车道内定位结果
```

**`localization_msgs/GlobalLocInfo`**
```
float64 longitude 0    # 经度，rad
float64 latitude 0     # 纬度，rad
float64 altitude 0     # 海拔高度，m
float64 roll 0         # 横滚角，rad，ENU
float64 pitch 0        # 俯仰角
float64 yaw   0        # 偏航角
float64 vel_x 0        # ENU 速度分量
float64 vel_y 0
float64 vel_z 0
float64 mercator_x 0   # utm m
float64 mercator_y 0   # utm m
float64 mercator_z 0   # utm m
```

**`localization_msgs/RoadLocInfo`**
```
uint8 LT_NO_SPECIAL = 0   # normal link
uint8 LT_RAMP = 1         # ramp connect highway
int64 link_id 0           # 道路定位id
uint8 link_type 0         # 道路类型
```

**`localization_msgs/LaneLevelLocInfo`**
```
uint8 LAT_NORMAL = 0
uint8 LAT_ENTRY = 1
uint8 LAT_EXIT = 2
uint8 LAT_EMERGENCY = 3
uint8 LAT_ON_RAMP = 4
uint8 LAT_OFF_RAMP = 5
uint8 LAT_CONNECT_RAMP = 6
uint8 LAT_ACCELERATE = 7
uint8 LAT_DECELERATE = 8
uint8 LAT_DIVERSION = 9

int32 left_sequence 0        # 车道定位序号
int32 right_sequence 0
int64 lane_id 0              # 车道定位id
uint8 lane_type 0            # 车道类型
int32 lane_change_status 0   # 是否在变道过程中
int32 quality 0              # 车道级定位状态
bool is_virtual_line false
```

**`localization_msgs/LaneInLocInfo`**
```
float64 left_intercept  0  # 车辆原点到左车道线截距
float64 left_angle      0  # 左车道线在车辆坐标系下夹角 rad
float64 right_intercept 0  # 车辆原点到右车道线截距
float64 right_angle     0  # 右车道线在车辆坐标系下夹角 rad
bool valid_left  false
bool valid_right false
```

**`localization_msgs/LocalLocalizeResult`**
```
uint64 sequence
uint64 sys_time_us
string[] localize_error_info                           # 定位故障描述
common_msgs/Quaternion rotation                        # 四元数
common_msgs/Vector3D euler_ypr                         # 欧拉角 yaw,pitch,roll (rad)
common_msgs/Vector3D position                          # 位置 x,y,z (m)
common_msgs/Vector3D velocity                          # 局部坐标系速度 (m/s)
common_msgs/Vector3D velocity_in_vehicle               # 车身坐标系速度 (m/s)
common_msgs/Vector3D angular_velocity_in_vehicle       # 角速度 (rad/s)
common_msgs/Vector3D linear_acceleration_in_vehicle    # 加速度 (m/s2)
uint64 veh_fuse_vel_scale
```

**`localization_msgs/Transformd`**
```
common_msgs/Quaternion rotation     # 旋转
common_msgs/Vector3D translation    # 平移
```

> `common_msgs/Quaternion` = {qx, qy, qz, qw}；`common_msgs/Vector3D` = {x, y, z}。

---

## 四、底盘/车身消息（chassis_msgs）

### 4.1 `chassis_msgs::ChassisInfo`

订阅者：planning / control / safety / safety_monitor（topic `data_interface/chassis/chassis_info`）。

```
std_msgs/Header header
common_msgs/Header common_header

# throttle pedal percentage 0 ~ 100.0
float64 pedal_output
float64 pedal_command

bool motor_torque_vaild
# unit Nm， 轮端扭矩，即车辆驱动扭矩，非电机直接输出扭矩
float64 motor_torque_command
float64 motor_torque_actual

bool throttle_override
bool throttle_fault

float64 motor_speed     # unit rpm
float64 veh_max_drv_tq
float64 veh_max_rgn_tq

bool steer_angle_isvalid
float64 steer_angle_command   # unit rad
float64 steer_angle_actual

bool steer_angle_speed_isvalid
float64 steer_angle_speed     # unit rad/s
float64 steer_torque          # unit Nm

bool steer_override
bool steer_fault

uint8 EPB_UNKNOWN = 0
uint8 RELEASE = 1
uint8 APPLY = 2
uint8 APPLYING = 3
uint8 RELEASING = 4

float64 deceleration_command   # 减速命令
float64 deceleration_actual    # 实际减速
float64 brake_pedal_command    # 踏板命令
float64 pedal_actual           # 实际踏板

bool ebs_override
bool epb_override
bool ebs_fault
bool epb_fault
uint8 epb_status               # epb 状态

uint8 GEAR_UNKNOWN = 0
uint8 GEAR_P = 1
uint8 GEAR_R = 2
uint8 GEAR_N = 3
uint8 GEAR_D = 4

# GearBoxPosition
uint8 gearbox_command   # 挡位命令
uint8 gearbox_actual    # 实际挡位
bool gearbox_override
bool gearbox_fault
bool front_gearbox_shift_state
bool rear_gearbox_shift_state

uint8 FORWARD = 0
uint8 BACKWARD = 1
uint8 STANDSTILL = 2
uint8 INVALID = 3

bool front_left_valid
float64 front_left
uint8 front_left_direction
int32 front_left_counter

bool front_right_valid
float64 front_right
uint8 front_right_direction
int32 front_right_counter

bool rear_left_valid
float64 rear_left
uint8 rear_left_direction
int32 rear_left_counter

bool rear_right_valid
float64 rear_right
uint8 rear_right_direction
int32 rear_right_counter

float64 front_left_speed
float64 front_right_speed
float64 rear_right_speed
float64 rear_left_speed

float32 front_left_pressure    # 左前轮气压
float32 front_right_pressure   # 右前轮气压
float32 rear_left_pressure     # 左后轮气压
float32 rear_back_pressure     # 右后轮气压

uint8 REVERSE = 1

bool isvalid
float64 speed         # unit m/s
float64 hmi_speed     # unit km/h
float64 acceleration  # from ebs
uint8 direction

uint8 l2pro_func_mode_st 0

bool  fbcm_load_st_avl
uint8 fbcm_load_st
float32 epb_pitch_angle   # 坡道
```

---

### 4.2 `chassis_msgs::VehicleBodyInfo`

订阅者：planning / control / safety / safety_monitor（topic `/data_interface/chassis/vehicle_body`）。

```
# OpenStatus
uint8 OPEN = 0
uint8 CLOSE = 1
uint8 UNKNOWN = 2

# ActiveStatus
uint8 INACTIVE = 0
uint8 ACTIVE = 1
uint8 ACTIVE_UNKNOWN = 2

# WiperStatus
uint8 WIPER_OFF = 0
uint8 WIPER_LOW = 1       # 低速
uint8 WIPER_HIGH = 2      # 高速
uint8 WIPER_MIST = 3      # 擦雾
uint8 WIPER_INTERVAL = 4  # 间歇
uint8 WIPER_AUTO = 5      # 自动(打开)
uint8 WIPER_UNKNOMN = 6

# HNP work state
uint8 HNP_OFF = 0
uint8 HNP_REJECT = 1
uint8 HNP_READY = 2
uint8 HNP_CONTROL = 3
uint8 HNP_MRM_1  = 4
uint8 HNP_MRM_2  = 5
uint8 HNP_MRM_3  = 6
uint8 HNP_FAILURE = 7

std_msgs/Header header
common_msgs/Header common_header

# OpenStatus
uint8 left_front_door
uint8 right_front_door
uint8 left_rearview_mirror
uint8 right_rearview_mirror

# ActiveStatus
uint8 driver_seat
uint8 passenger_seat
uint8 driver_belt
uint8 passenger_belt

uint8 wiper 0      # 雨刮状态（0x0~0xF, 详见源文件注释）
bool wiper_vld 0

LightInfo light_info

float64 vehicle_mass
bool is_trailer_jointed

uint8 hnp_work_status 0
bool  sim_traffic_light 0

bool driver_dtcn_st 0
bool passg_dtcn_st 0
uint8 obu_collision_risk 0
float64 obu_brake_pos

uint8 vdcu_soc_disp
float64 bms_batt_soc

uint8 leader_vehicle_mode_req 0   # ipts func mode req
uint8 acc_key 0

uint32 vehicle_total_distance_km 0

uint8 cbcm_horn_work_st 0   # 喇叭工作状态 0:OFF 1:电喇叭 2:气喇叭 3:both
bool manual_emergency_brake 0   # 人工紧急制动 0:OFF 1:ON
uint16 vehicle_mass_kg 0        # 底盘上报整车质量

float64 bms_pack_curr            # BMS总电流
float64 bms_pack_ins_volt        # BMS总电压
float64 mcuf_fr_mot_dc_bus_curr  # 前电机电流
float64 mcuf_fr_mot_dc_bus_volt  # 前电机电压
float64 mcuf_rr_mot_dc_bus_curr  # 后电机电流
float64 mcuf_rr_mot_dc_bus_volt  # 后电机电压
bool bms_dc_chrg_gun_cncst 0     # 直流充电枪连接状态
float64 vdcu_avg_pwr_cns 0.0     # 平均电耗
bool black_trst_vld              # false 科密   true 博世(弃用)
bool kemi_or_bosch_ebs_config    # false 科密   true 博世
```

**`chassis_msgs/LightInfo`**
```
common_msgs/Header common_header

bool left_turnlight_status    # 左转向灯状态
bool right_turnlight_status   # 右转向灯状态
bool parklight_onwarning      # 停车灯状态
bool reverse_gearswitch       # 倒车档开关
bool front_foglight_status    # 前雾灯状态
bool parktail_light_status    # 驻车灯状态
bool high_beam_status         # 远光灯状态
bool emergency_light          # 紧急灯状态
bool low_beam_status          # 近光灯光开关信号
```

---

## 五、路由消息（routing_msgs）

### 5.1 `routing_msgs::RoutingInfo`

订阅者：planning（topic `/map/routing`）。

```
common_msgs/Header common_header
float64 mercator_x 0        # 换道点 utm x
float64 mercator_y 0        # 换道点 utm y
uint8 direction 0           # 0 不换道 1 向左 2 向右 3 不可用
float64 e_mercator_x 0      # 终点 utm x
float64 e_mercator_y 0      # 终点 utm y
uint64[] link_ids           # 导航 link id 序列
uint8 switch_type 0         # 换道类型 0 无 1 道路消亡 2 前方进入jct 4 前方驶出jct 6 Y型路 10 前方进入IC 12 前方驶出IC
uint64[] lane_ids           # 导航 lane id 序列
float64 total_distance 0    # 总里程（km）
float64 remain_distance 0   # 剩余里程（km）
bool vaild false            # 里程有效标志位
common_msgs/Header header
```

---

## 六、NN 感知消息（perception_nn_msgs）

### 6.1 `perception_nn_msgs::Objects`

订阅者：planning（topic `/perception/nn/tlr`，红绿灯）。

```
Object[] objects
std_msgs/Header header
common_msgs/Header common_header
```

**`perception_nn_msgs/Object`**
```
Type    type
Box3D box3d
Box2D box2d
float32 score
```

**`perception_nn_msgs/Type`**
```
uint8 OBJECT_TYPE_UNKNOWN           = 0
uint8 OBJECT_TYPE_UNKNOWN_MOVABLE   = 1
uint8 OBJECT_TYPE_UNKNOWN_UNMOVABLE = 2
uint8 PEDESTRIAN                    = 3
uint8 BICYCLE                       = 4
uint8 VEHICLE                       = 5
uint8 BARRIER                       = 6
uint8 type
```

**`perception_nn_msgs/Box3D`**
```
float32[3] center
float32[3] dimensions
float32    yaw
string     version
uint8      id
float32    score
```

**`perception_nn_msgs/Box2D`**
```
float32[2] top_left
float32[2] bottom_right
string     version
string     score
```

---

### 6.2 `perception_nn_msgs::TollAccess`

订阅者：planning（topic `/perception/nn/tan`，收费站栏杆）。

```
TollGate toll_gate
std_msgs/Header header
common_msgs/Header common_header
```

**`perception_nn_msgs/TollGate`**
```
std_msgs/Header nn_header
common_msgs/Header header

int32 in_plaza            # 1: 自车在收费广场内; 0: 外; 其他无效
int32 in_lane             # 1: 自车在收费车道; 0: 不在; 其他无效
int32 barrier_arm_visible # 1: 栏杆可见; 0: 不可见; 其他无效
int32 barrier_arm_raised  # 1: 栏杆抬起; 0: 落下或不适用; 其他无效
```

---

### 6.3 `perception_nn_msgs::LaneLines`

订阅者：safety（topic `/perception/nn/vld`，NN 车道线）。

```
LaneLine[] lanelines
std_msgs/Header header
common_msgs/Header common_header
```

**`perception_nn_msgs/LaneLine`**
```
SplitLine3F[] line3d
SplitLine2F[] line2d
int32 id
LaneLineSceneType scene_type
LaneLinePosition position
```

**`perception_nn_msgs/SplitLine3F`**
```
PointXYZ[] points
LineCurve line_curve
LaneLineColor color
LaneLineType type
PointXYZ cross_point
```

**`perception_nn_msgs/SplitLine2F`**
```
PointXY[] points
LineCurve line_curve
LaneLineColor color
LaneLineType type
PointXYZI cross_point
```

**`perception_nn_msgs/PointXYZ`** = `{float32 x, y, z}`
**`perception_nn_msgs/PointXY`** = `{float32 x, y}`
**`perception_nn_msgs/PointXYZI`** = `{float32 x, y, z, intensity}`

**`perception_nn_msgs/LineCurve`**
```
float32 xmin
float32 xmax
float32[4] curve
```

**`perception_nn_msgs/LaneLineColor`**
```
uint8 COLOR_UNKNOWN = 0
uint8 WHITE         = 1
uint8 YELLOW        = 2
uint8 color
```

**`perception_nn_msgs/LaneLineType`**
```
uint8 LANELINETYPE_UNKNOWN                           = 0
uint8 LANELINETYPE_SINGLE_SOLID_LINE                 = 1   # 单实线
uint8 LANELINETYPE_SINGLE_DASHED_LINE                = 2   # 单虚线
uint8 LANELINETYPE_DOUBLE_SOLID_LINE                 = 3   # 双实线
uint8 LANELINETYPE_DOUBLE_DASHED_LINE                = 4   # 双虚线
uint8 LANELINETYPE_LEFT_DASHED_LINE_RIGHT_SOLID_LINE = 5   # 左虚右实
uint8 LANELINETYPE_LEFT_SOLID_LINE_RIGHT_DASHED_LINE = 6   # 左实右虚
uint8 LANELINETYPE_DOUBLE_WHITE_DOUBLE_YELLOW_SOLID  = 7   # 双黄双白实线
uint8 LANELINETYPE_DOUBLE_WHITE_DOUBLE_YELLOW_DASHED = 8   # 双黄双白虚线
uint8 LANELINETYPE_CURB_LINE                         = 9   # 路沿
uint8 laneline_type
```

**`perception_nn_msgs/LaneLineSceneType`**
```
uint8 SCENE_UNKNOWN  = 0
uint8 SCENE_COMMON   = 1
uint8 SCENE_FORK     = 2   # 分流线
uint8 SCENE_CONVERGE = 3
uint8 laneline_scene_type
```

**`perception_nn_msgs/LaneLinePosition`**
```
int8 POSITION_UNKNOWN = 0
int8 EGO_LEFT         = -1
int8 EGO_RIGHT        = 1
int8 ADJACENT_LEFT    = -2
int8 ADJACENT_RIGHT   = 2
int8 THIRD_LEFT       = -3
int8 THIRD_RIGHT      = 3
int8 FOURTH_LEFT      = -4
int8 FOURTH_RIGHT     = 4
int8 CURB_LEFT        = -5
int8 CURB_RIGHT       = 5
int8 laneline_position
```

---

## 七、编队控制消息（platoon_control_msgs）

### 7.1 `platoon_control_msgs::PlatoonState`

订阅者：planning / safety / safety_monitor（topic `/psc/state_output`）。

```
# for toll station control request
uint8 TOLL_STATION_NULL=0
uint8 TOLL_STATION_STOP=1
uint8 TOLL_STATION_CREEP=2

std_msgs/Header header
common_msgs/Header common_header

PsmState self_state              # self vehicle's psm state
PsmState[] platoon_state         # 其他车 psm state（头车:所有跟随车; 跟随车:头车）
PlatoonDetect[] discovered_platoons   # 附近可加入的编队列表

uint8 platoon_size               # hmi config platoon size
float64 target_speed             # 目标车速 (km/h), 来自头车 hmi
float64 target_time_headway      # 目标跟车时距 (s), 来自头车 hmi

uint8 platoon_toll_station_control_req 0   # 0:null 1:stop 2:creep

uint8 MODE_NULL=0
uint8 MODE_MANUAL=1
uint8 MODE_CARD=2
uint8 MODE_ETC=3
uint8 MODE_NO=4
uint8 MODE_UNKNOWN=5
uint8 platoon_toll_station_mode_set

uint8 WEATHER_NULL=0
uint8 WEATHER_LIGHT_RAIN=1
uint8 WEATHER_MIDDLE_RAIN=2
uint8 WEATHER_HEAVY_RAIN=3
uint8 WEATHER_LIGHT_SNOW=4
uint8 WEATHER_MIDDLE_SNOW=5
uint8 WEATHER_HEAVY_SNOW=6
uint8 WEATHER_LIGHT_FOG=7
uint8 WEATHER_MIDDLE_FOG=8
uint8 WEATHER_HEAVY_FOG=9
uint8 WEATHER_NORMAL=10
uint8 WEATHER_RESERVED=11
uint8 platoon_weather_mode_req 0

uint8 EPB_NULL=0
uint8 EPB_PARKING=1
uint8 EPB_RELEASE_PARKING=2
uint8 EPB_RESERVED=3
uint8 platoon_epb_mode_req
```

**`platoon_control_msgs/PsmState`**
```
# platoon state enum (摘要)
uint8 OFF=0
uint8 REJECT=1
uint8 READY=2
uint8 LEADER_JOIN_INVITATION=3
uint8 LEADER_JOIN_COMMAND=4
uint8 LEADER_JOIN_COMPLETE=5
uint8 LEADER_PLATOONING=6
uint8 LEADER_JOIN_FAILURE=7
uint8 LEADER_LEAVE_MANOEUVRE=8
uint8 LEADER_LEAVE_OPERATION=9
uint8 LEADER_LEAVE_FAILURE=10
uint8 FOLLOW_JOIN_OPERATION=11
uint8 FOLLOW_JOIN_MANOEUVRE=12
uint8 FOLLOW_PLATOONING=13
uint8 FOLLOW_JOIN_FAILURE=14
uint8 FOLLOW_LEAVE_MANOEUVRE=15
uint8 FOLLOW_LEAVE_OPERATION=16
uint8 FOLLOW_LEAVE_FAILURE=17
uint8 FAILURE=18
uint8 DISCONNECTION=19
uint8 OFFLINE=20
uint8 FOLLOW_REQ_JOIN=21

uint8 psm_state          # platoon fsm state
int8 vehicle_pos         # 0:leader -1:free 1:1st follower...
string vehicle_id
float64 vehicle_speed    # km/h
float64 follow_distance  # m
float64 time_headway     # s
uint8 is_towing 0        # 1:true 2:false
float64 vehicle_weight 0 # T
float64 vehicle_length 0 # m
```

**`platoon_control_msgs/PlatoonDetect`**
```
string leader_id
string platoon_id
uint8 platoon_size
```

---

## 八、地图标记消息（map_info_msgs）

### 8.1 `map_info_msgs::MapMarkInfo`

订阅者：safety_monitor（topic `/map_mark_info`）。

```
std_msgs/Header header
common_msgs/Header common_header

uint8 INVALID=0
uint8 APPROACH=1
uint8 ON=2
uint8 EXIT=3

uint8 toll_warning_state 0           # 收费站
int32 toll_distance
uint8 intersection_warning_state 0   # 路口
int32 intersection_distance
uint8 ramp_warning_state 0           # 匝道
int32 ramp_distance
uint8 tunnel_warning_state 0         # 隧道
int32 tunnel_distance

uint8 AHEAD_NO = 0
uint8 AHEAD_EXIST = 1

uint8 traffic_light_state 0          # 红绿灯
int32 traffic_light_dis 0
uint8 speed_bumps_state 0            # 减速带
int32 speed_bumps_dis 0
uint8 damaged_road_start_state 0     # 破损路面
int32 damaged_road_start_dis 0
uint8 damaged_road_end_state 0
int32 damaged_road_end_dis 0
uint8 construction_area_state 0      # 施工区域
int32 construction_area_dis 0
```

---

## 九、标准 ROS 消息

### 9.1 `geometry_msgs::PoseStamped`

订阅者：planning（topic `/pnc/panel_cmd`，面板/调试指令）。ROS2 标准消息：

```
std_msgs/Header header
geometry_msgs/Pose pose
  # geometry_msgs/Point position    -> float64 x, y, z
  # geometry_msgs/Quaternion orientation -> float64 x, y, z, w
```

---

## 十、公共类型引用

下列被反复引用的 `common_msgs` 类型，完整定义见 [《PNC 发布 Topic 清单》第六章附录](PNC_发布Topic清单.md#六公共消息类型附录-common_msgs--chart_msgs)：

| 类型 | 字段摘要 |
|------|----------|
| `common_msgs/Header` | 模块名、序列号、各传感器时间戳、编队位序、版本、状态等 |
| `common_msgs/LocalizeState` | x, y, theta, longitude, latitude, altitude, localize_state |
| `common_msgs/TrajectoryPoint` | path_point + v, a, da, relative_time |
| `common_msgs/PathPoint` | x, y, z, theta, kappa, dkappa, ddkappa, s, theta_sub |
| `common_msgs/Point2D` | x, y |
| `common_msgs/Point3D` | x, y, z |
| `common_msgs/Vector3D` | x, y, z |
| `common_msgs/Quaternion` | qx, qy, qz, qw |
| `std_msgs/Header` | stamp(sec, nanosec) + frame_id（ROS 标准） |
