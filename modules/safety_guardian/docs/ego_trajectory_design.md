# SafetyGuardian 自车轨迹诊断输出（三条轨迹）软件设计文档

> 本文档描述 SafetyGuardian **诊断用三条自车轨迹**（Planning / 横摆预测 / 车道中心线）的软件设计：
> **系统架构、数据流、详细算法实现、优缺点**。对照日期 2026-10-14。
>
> 修改说明（面向使用者的操作/验证说明）见同目录 `ego_trajectory_outputs.md`；
> 自车主预测与避让路径见 `ego_predicted_trajectory_briefing.md`。

---

## 1. 背景与目标

### 1.1 问题

SafetyGuardian 每帧只对外输出一条自车轨迹（`ego_predicted_trajectory`），且该轨迹的语义随驾驶状态变化：

| 驾驶状态 | `ego_predicted_trajectory` 的几何来源 |
| --- | --- |
| 自动驾驶（`HNP_CONTROL`）且 Planning 轨迹可用 | Planning 轨迹几何（时间采样仍用自车定位运动） |
| 其余情况（人工驾驶 / Planning 缺失或过期 / 规划点不足） | SafetyGuardian 自身的车辆运动预测（vehicle motion） |

对调试与事故复现而言，这带来两个痛点：

1. **无法区分"谁画的轨迹"**。把定位规划与自身运动预测混在一条轨迹里，无法回答
   "如果按当前横摆角速度继续走，车会到哪"这类反事实问题。
2. **人工驾驶/Planning 缺失时缺少几何参照**。Planning 消失后，可视化只剩自车模型，
   缺少"本车当前所在车道的中心线"这一最基本的参照物，无法判断 SafetyGuardian 的
   车道/横向逃逸判定是否与 Perception 的车道认知一致。

### 1.2 目标

在不新增 DDS topic、尽量隔离主预测选型的前提下：

1. 每个 debug frame **独立**输出三条轨迹，各自可单独开关显示：
   - `planning_trajectory`：Planning 原始轨迹（已有，保留）；
   - `yaw_rate_predicted_trajectory`：按当前自车运动状态 + 滤波横摆角速度外推的轨迹
     （**新增**），语义为"只依赖自车运动学、不依赖 Planning"；**同时写入 `EgoModel`，供碰撞短时窗（conf `collision.yaw_rate_collision_horizon_sec`，当前 **2.5 s**）与主预测合并取更早 TTC**；
   - `ego_lane_centerline_trajectory`：当前自车所在车道的中心线，从自车投影点起按约 8 s 运动距离裁剪（硬上限 150 m），并逐点补充 `v/a/relative_time`（**展示/对照为主**）。
2. 三条轨迹统一坐标系（`EGO_VEHICLE`），统一 JSON 结构，统一前端换算路径。
3. `diagnostic_ego` 宽松拷贝**不得**写回主 `ego_model` 的安全门控字段；诊断分支失败只能 `valid=false`。
4. JSONL/可视化构造可设 `build_collision_geometry=false` 跳过车身多边形与扫掠包络；**安全碰撞 Task 仍可读 `yaw_rate_predicted_trajectory` 上的占用几何**（若该帧已构建）。

### 1.3 非目标

- 不新增/修改任何 DDS topic 或 proto。
- 不改变 `ego_predicted_trajectory` 的**主路径选型规则**（Planning / 避让路径 / 车辆运动）。
- 车道中心线不进入主碰撞检测；横摆预测的短时碰撞合并见 [ego_predicted_trajectory_briefing.md](./ego_predicted_trajectory_briefing.md) §7。
- 不引入地图/导航级车道搜索；车道选择完全基于当帧 EM lane 快照。

---

## 2. 系统架构

### 2.1 分层视图

```mermaid
flowchart TB
  subgraph input["输入层（LocalView / InputSnapshot）"]
    LOC["localization<br/>位姿 + angular_velocity.z"]
    CHA["chassis<br/>转角 / 挂车铰接 / 轴距"]
    BODY["body<br/>hnp_work_status"]
    PLN["planning<br/>path_point 序列"]
    EM["em_lanes<br/>LaneInfo.pts_center / curve_center"]
  end

  subgraph decide["决策层（tasks/builders）"]
    PDT["PrimaryDriverModelTask::Execute"]
    YRE["YawRateEstimator<br/>滤波横摆角速度"]
    LME["EgoLongitudinalMotionEstimator<br/>v / a 估计"]
  end

  subgraph model["模型层（common/ego）"]
    EMODEL["EgoModel<br/>state / chassis / 三条轨迹"]
    BUILDER["EgoPredictedTrajectoryBuilder<br/>交通运动学积分 + 可选碰撞几何"]
  end

  subgraph diag["诊断层（common/debug）"]
    DFRAME["SafetyGuardianDebugFrame<br/>DebugTrajectorySeries"]
    JSONL["debug_frame_jsonl_writer<br/>safety_guardian.debug_frame.v2"]
  end

  subgraph web["可视化层（tools/visualizer/web）"]
    TYPES["data/debugFrame.ts<br/>类型定义"]
    ADAPT["data/displayFrame.ts<br/>EGO_VEHICLE → WORLD"]
    VIEW["scene/PixiWorldView.tsx<br/>图层绘制 / 图例"]
    APP["App.tsx<br/>图层开关"]
  end

  LOC --> PDT
  CHA --> PDT
  BODY --> PDT
  PLN --> PDT
  EM --> PDT
  PDT --> YRE
  PDT --> LME
  PDT --> EMODEL
  LME --> BUILDER
  YRE --> BUILDER
  EMODEL --> BUILDER
  BUILDER --> EMODEL
  EMODEL --> DFRAME
  DFRAME --> JSONL
  JSONL --> TYPES
  TYPES --> ADAPT
  ADAPT --> VIEW
  APP --> VIEW
```

### 2.2 关键设计决策

#### 决策 1：诊断轨迹与安全轨迹在 `EgoModel` 中并列存放

`EgoModel` 新增：

```cpp
// Diagnostic yaw-rate prediction remains independent of the active safety
// trajectory, which may use planning geometry while autonomous.
EgoPredictedTrajectory yaw_rate_predicted_trajectory;
YawRatePredictionInput yaw_rate_prediction_input =
    YawRatePredictionInput::FILTERED_YAW_RATE;

// Current ego-lane centerline in the EM vehicle frame. Longitudinal motion
// fields are associated with yaw_rate_predicted_trajectory by path distance.
bool ego_lane_centerline_trajectory_valid = false;
bool has_ego_lane_id = false;
int32_t ego_lane_id = 0;
std::vector<WorldModelTrajectoryPoint> ego_lane_centerline_trajectory;
```

- 复用已有的 `EgoPredictedTrajectory` 容器（而不是新建结构体）意味着诊断轨迹可以**免费
  复用**采样/插值/`HasTimeTrajectory()` 等工具，也让"复用安全轨迹"这一优化变得平凡：
  `can_reuse_motion_prediction` 为真时直接整体拷贝。
- 明确注释了"诊断横摆预测与当前安全轨迹相互独立"，防止后续维护者误把两者合并。
- 中心线用 `std::vector<WorldModelTrajectoryPoint>`（EM lane 原生几何类型），而不是
  `EgoPredictedTrajectory`：中心线**不是**一条时域轨迹（它是几何曲线 + 逐点附加的纵向
  属性），用扁平点列更诚实。

#### 决策 2：`YawRatePredictionInput` 显式记录输入来源

```cpp
enum class YawRatePredictionInput {
  FILTERED_YAW_RATE,
  STEERING_ANGLE,
  ZERO_YAW_RATE,
};
```

横摆角速度有三个可能来源，三者的可信度与物理含义差别很大。用一个枚举在**模型层**记录
"本帧实际用了哪个"，再由 debug frame 映射成字符串 `source`，使回放分析可以按来源聚合
统计（例如"本次 bag 是否触发过转角回退"），无需反推日志。

映射关系（定义在 `debug_frame_builder.cc`）：

| 枚举 | `source` 字符串 |
| --- | --- |
| `FILTERED_YAW_RATE` | `VEHICLE_MOTION_YAW_RATE` |
| `STEERING_ANGLE` | `VEHICLE_MOTION_STEERING_ANGLE` |
| `ZERO_YAW_RATE` | `VEHICLE_MOTION_ZERO_YAW_RATE` |

#### 决策 3：`build_collision_geometry` 把"安全计算"与"诊断采样"解耦

`BuildEgoPredictedTrajectoryFromVehicleMotion` 在此之前只有一个 8 参数版本，职责同时包含：

- 运动学积分（`x/y/theta/path_s/v/a/relative_time`）——诊断需要；
- 车身多边形 `tractor_polygon` / `trailer_polygon`——诊断不需要；
- `path_points`（碰撞用的折线）——诊断不需要；
- 粗扫掠包络 `coarse_envelope` / 视界包围盒 `horizon_bounds`——
  `ConvexHull` 级别的开销，诊断不需要。

设计上采用**重载 + 委托**而非修改原签名：

```cpp
// 8 参数版本：保持既有调用方行为完全不变，转发到 9 参数版本并传 true
void BuildEgoPredictedTrajectoryFromVehicleMotion(..., predicted_path) {
  BuildEgoPredictedTrajectoryFromVehicleMotion(
      ..., /*build_collision_geometry=*/true, predicted_path);
}

// 9 参数版本：真正的实现
void BuildEgoPredictedTrajectoryFromVehicleMotion(
    ..., bool build_collision_geometry, EgoPredictedTrajectory* predicted_path);
```

优点：所有既有调用点（含其它 Task 与单测）零改动、语义零变化；只有明确需要"轻量诊断"
的调用点才传 `false`。这是本改动中"行为中性"的核心机制。

#### 决策 4：统一的 debug frame 抽象 `DebugTrajectorySeries`

原先 `planning_trajectory` 是一个裸的 `std::vector<DebugTrajectoryPoint>`，没有元信息。
新增两条轨迹都需要 `valid / source / coordinate_frame / lane_id / sample_dt_sec /
horizon_sec`，因此抽出：

```cpp
struct DebugTrajectorySeries {
  bool valid = false;
  std::string source;
  std::string coordinate_frame;
  bool has_lane_id = false;
  int32_t lane_id = 0;
  double sample_dt_sec = 0.0;
  double horizon_sec = 0.0;
  std::vector<DebugTrajectoryPoint> points;
};
```

`lane_id` 用 `has_lane_id` 布尔量显式表示"可空"（而不是用 `0` 或 `-1` 语义重载），
JSON 序列化时映射为 `null`，前端类型为 `lane_id?: number | null`。
同时 `DebugTrajectoryPoint` 增加 `double a`（默认 `quiet_NaN()`），使加速度可以表达
"未知"，与 `v` 的默认 `0.0` 区分开。

### 2.3 三条轨迹的语义分层

| 轨迹 | 数据来源 | 时间语义 | 用途 |
| --- | --- | --- | --- |
| `planning_trajectory` | Planning 每帧下发的 `path_point` | Planning 自带 | 参照"规划想怎么走" |
| `yaw_rate_predicted_trajectory` | 自车定位 + 滤波横摆角速度（或转角回退） | 时域（`sample_dt_sec` × N） | 参照"按当前运动学会到哪" |
| `ego_lane_centerline_trajectory` | EM lane 中心线（`pts_center` / `curve_center`） | 几何弧长 `s` 为主，时域字段为副 | 参照"本车在哪条车道、车道长什么样" |

三者互不依赖对方的**构建成功**（`ego_lane_centerline_trajectory` 的纵向属性扩展**依赖**
`yaw_rate_predicted_trajectory`，但只依赖"它的点数/`path_s` 范围"，不依赖其 `valid`
标志——见 §4.7）。Planning 完全缺失时后两条仍可输出。

---

## 3. 数据流

### 3.1 单帧时序

```mermaid
sequenceDiagram
  participant F as Frame / InputSnapshot
  participant T as PrimaryDriverModelTask::Execute
  participant Y as YawRateEstimator
  participant M as EgoLongitudinalMotionEstimator
  participant B as TrajectoryBuilder
  participant E as EgoModel
  participant D as DebugFrameBuilder
  participant J as JSONL Writer

  T->>F: 读 localization / chassis / body / planning / em_lanes
  T->>T: 新鲜度判定 localization_fresh / chassis_fresh
  T->>Y: Update(t, angular_velocity.z)
  Y-->>T: filtered_yaw_rate_radps (可能 NaN)
  alt 定位角速度缺失或非有限
    T->>Y: Reset()
  end
  T->>M: 估计纵向 v / a
  M-->>T: motion
  T->>T: 构造 diagnostic_ego（放宽 yaw 有效性）
  T->>T: 判定 yaw_rate_prediction_input（三选一）
  T->>T: 判定 is_autonomous (HNP_CONTROL) 与 has_planning_path
  alt 自动驾驶 且 Planning 可用
    T->>B: BuildEgoPredictedTrajectory(planning 几何 + 运动时域)
  else 人工驾驶 / Planning 不可用
    T->>B: BuildEgoPredictedTrajectoryFromVehicleMotion(..., true)
  end
  B-->>E: ego_predicted_trajectory（安全轨迹）
  alt can_reuse_motion_prediction
    T->>E: yaw_rate_predicted_trajectory = ego_predicted_trajectory
  else
    T->>B: FromVehicleMotion(diagnostic_ego, ..., build_collision_geometry=false)
    B-->>E: yaw_rate_predicted_trajectory
  end
  T->>T: SelectEgoLaneCenterline(em_lane_snapshot)
  T->>T: AddMotionToLaneCenterline(yaw 轨迹 → 中心线 v/a/relative_time)
  E-->>D: 读取 ego_model
  D->>D: 装配 yaw_rate_predicted_trajectory / ego_lane_centerline_trajectory
  D-->>J: SafetyGuardianDebugFrame
  J->>J: WriteTrajectorySeries（含可空 lane_id 与 a 字段）
```

### 3.2 输入依赖与新鲜度

| 输入 | 新鲜度/有效性判定 | 影响 |
| --- | --- | --- |
| `input.localization` | `localization_fresh` | 决定 `diagnostic_ego.has_state` |
| `localization_snapshot.angular_velocity().z()` | `has_angular_velocity() && has_z() && IsFinite(z)` | 决定 `filtered_yaw_rate_radps` 是否可用；否则 `yaw_rate_estimator_.Reset()` |
| `input.chassis` | `chassis_fresh` 且 `steer_angle_valid` 且 `IsFinite(steer_angle_rad)` | 决定转角回退是否可用 |
| `input.body.hnp_work_status()` | `== 3`（`HNP_CONTROL`） | 决定安全轨迹用 Planning 几何还是车辆运动 |
| `input.planning` | `IsFresh(...)` + 有效点 `>= 2` | 同上 |
| `input.em_lanes` | `IsFresh(input.em_lanes, ts, world_model.topic_timeout_sec)` | 中心线构建的**唯一**外部依赖 |

**关键改进点**：滤波横摆角速度的输入从 `ego_model->State().yaw_rate` 改为
`localization_snapshot.angular_velocity().z()`。理由是后者是"本帧原始测量"，
前者是 `EgoState` 中的派生字段，其有效性由另一套规则决定（且可能与 SafetyGuardian 的
自车状态有效性强耦合）。改为直接读原始测量后，横摆估计与 SafetyGuardian 决策框架的
状态有效性解耦，同时**避免使用可能陈旧的缓存横摆值**。

### 3.3 `diagnostic_ego`：诊断专用的宽松自车模型

```cpp
// Keep diagnostics available when the yaw-rate field alone makes the full
// safety ego state invalid. This copy never enters safety decision tasks.
EgoModel diagnostic_ego;
diagnostic_ego.state = ego_model->state;
diagnostic_ego.has_state =
    localization_fresh && IsFinite(loc_x) && IsFinite(loc_y) &&
    IsFinite(loc_heading) && IsFinite(speed_mps);      // 刻意不检查 yaw_rate
diagnostic_ego.state.valid = diagnostic_ego.has_state;
diagnostic_ego.chassis = ego_model->chassis;
diagnostic_ego.has_chassis =
    chassis_fresh && chassis.steer_angle_valid && IsFinite(steer_angle_rad);
diagnostic_ego.chassis.valid = diagnostic_ego.has_chassis;
```

设计要点：

- **宽松一项**：`has_state` 不再要求 `IsFinite(state.yaw_rate)`。因此在"定位横摆字段
  非有限、但位置/航向/速度正常"的帧里，诊断轨迹仍可生成（并用转角回退标注来源）。
- **严格隔离**：`diagnostic_ego` 是 `Execute` 内的**值拷贝局部变量**，从不写回
  `ego_model`，也从不传给任何安全决策 Task。这一点在注释中显式声明。
- 中心线的构建条件同样只要求 `diagnostic_ego.HasState()`，把"位置可用"与"横摆可用"
  解耦。

### 3.4 安全轨迹与诊断轨迹的分离路径

```
ego_predicted_trajectory（安全轨迹，选择规则不变）
  ├─ is_autonomous && has_planning_path → BuildEgoPredictedTrajectory(planning, motion, ...)
  └─ else                              → FromVehicleMotion(..., build_collision_geometry = true)

yaw_rate_predicted_trajectory（诊断轨迹，永远来自车辆运动）
  ├─ can_reuse_motion_prediction → 直接拷贝 ego_predicted_trajectory
  └─ else                        → FromVehicleMotion(diagnostic_ego, ..., false, yaw_options)
```

`yaw_rate_kappa_blend_enable` 关闭时恒定 ω₀；开启时
`yaw_rate_rollout_mode_effective`：1 = 先 hold 恒 ω₀，再 smoothstep 到
`w_max·(v·κ)`（κ 来自编队 `lead_history` 或 EM 自车中心线）；否则 0。无 δ̇
自行车回退。`yaw_rate_kappa_blend_source` 标明本帧 κ 源。Caller 先选道投影中心线，
再构 yaw，再给中心线标注 v/a/t。

复用条件（等价于"安全轨迹本来就是恒定-ω 车辆运动轨迹，且输入完全一致"）：

```cpp
const bool can_reuse_motion_prediction =
    !yaw_options.kappa_blend_enable &&
    IsFinite(filtered_yaw_rate_radps) && motion.valid &&
    IsFinite(motion.speed_mps) && IsFinite(motion.acceleration_mps2) &&
    ego_model->ego_predicted_trajectory.source ==
        EgoPredictedTrajectorySource::SAFETY_GUARDIAN;
```

只有当 κ 外形使能关闭、横摆滤波值可用、纵向估计完整、且安全轨迹源就是
`SAFETY_GUARDIAN`（即走的是 `else` 分支的车辆运动预测）时才复用。**注意**：复用时的
`build_collision_geometry` 是 `true`，因此复用的副本会带着多边形与包络——这对诊断是
冗余但无害，换来的是零重复计算，是刻意的取舍（见 §6.2）。

`yaw_rate_motion` 的回退规则：

```cpp
if (!yaw_rate_motion.valid || !IsFinite(yaw_rate_motion.speed_mps))
  yaw_rate_motion.speed_mps = diagnostic_ego.HasState() ? state.speed_mps : 0.0;
if (!yaw_rate_motion.valid || !IsFinite(yaw_rate_motion.acceleration_mps2))
  yaw_rate_motion.acceleration_mps2 =
      (HasState() && IsFinite(state.acceleration_mps2)) ? state.acceleration_mps2 : 0.0;
```

即"运动估计器尚未初始化（例如冷启动首帧）时用自车当前速度、加速度置零"，保证诊断轨迹
在整段回放的第一帧就可显示，而不是等到估计器收敛。

### 3.5 坐标系处理

| 阶段 | 坐标系 | 说明 |
| --- | --- | --- |
| Planning `path_point` 原始值 | `EGO_VEHICLE` | SafetyGuardian 直接使用，无世界变换 |
| `ego_model.state.loc_x/y/heading` | WORLD | 用于前端换算的位姿基准 |
| `ego_model.ego.x/y/heading/polygon` | WORLD | 自车实际世界位姿 |
| `yaw_rate_predicted_trajectory` 采样 | `EGO_VEHICLE` | 构造函数使用 `ego.loc_x/loc_y/loc_heading` 作为积分起点 |
| `ego_lane_centerline_trajectory` | `EGO_VEHICLE` | EM lane `pts_center` / `curve_center` 原生坐标系 |
| JSONL 序列化 | 原样 `EGO_VEHICLE` | 标注 `coordinate_frame` |
| 前端 `displayFrame` 之后 | WORLD | `trajectorySeriesToDisplayWorld` 统一换算 |

**本次顺带修正**：`yaw_rate_predicted_trajectory` 的
`coordinate_frame` 之前被标为 `WORLD`，但其构造函数实际使用
`ego.loc_x/loc_y/loc_heading`——标注与点值不符。本改动统一标为 `EGO_VEHICLE`，
与中心线一致，也让前端可以走同一条"看到 `EGO_VEHICLE` 就做换算"的路径。

前端换算（`displayFrame.ts`）：

```ts
function trajectorySeriesToDisplayWorld(
  trajectory: TrajectorySeriesDebug | undefined, pose: EgoPose,
): TrajectorySeriesDebug | undefined {
  if (trajectory == null || trajectory.coordinate_frame !== "EGO_VEHICLE" ||
      trajectory.points == null) {
    return trajectory;               // 已经是 WORLD（或为空）→ 原样返回
  }
  return {
    ...trajectory,
    coordinate_frame: "WORLD",
    points: planningTrajectoryToWorldUnwrapped(trajectory.points, pose),
  };
}
```

**幂等性保证**：函数以 `coordinate_frame === "EGO_VEHICLE"` 为唯一判据，且输出把标注改为
`WORLD`，因此重复调用不会二次变换。`displayFrame.ts` 中原本就有"是否需要换算"的短路
优化（`planningConverted`），本次把两条新轨迹也纳入该判定，避免逐帧多点重复换算。

### 3.6 为什么不会新增 Topic

三条轨迹全部只写入 SafetyGuardian 本地 debug JSONL（`safety_guardian.debug_frame.v2`）
与本地 Web 可视化。`SafetyGuardianDebugFrame` 是进程内的诊断聚合结构，不进任何 DDS
发布路径。因此本改动对下游消费者（其它模块、录包、在线监控）零影响。

### 3.7 状态与帧级约束

- 回放中非 `HNP_CONTROL` 帧会抑制 SafetyGuardian 的控制输出，但**不影响** debug frame
  与轨迹构建。因此本功能验证的是"轨迹构建 + 逐帧 JSONL 输出"，不代表碰撞处置/控制动作
  已通过验证——这一点在 `ego_trajectory_outputs.md` 中已显式声明，设计上也如此：三条
  轨迹都是"只读观测"，不参与任何 `GuardianOutput` 决策字段的写入。

---

## 4. 详细算法实现

### 4.1 滤波横摆角速度估计与输入源判定

```cpp
double filtered_yaw_rate_radps = NaN;
const bool yaw_measurement_valid =
    localization_fresh &&
    input.localization_snapshot.has_angular_velocity() &&
    input.localization_snapshot.angular_velocity().has_z() &&
    geom::IsFinite(input.localization_snapshot.angular_velocity().z());
if (yaw_measurement_valid) {
  filtered_yaw_rate_radps = yaw_rate_estimator_.Update(
      input.localization_snapshot.header().timestamp_sec(),
      input.localization_snapshot.angular_velocity().z(),
      guardian_config.ego_predicted_trajectory);
} else {
  yaw_rate_estimator_.Reset();
}
```

- **`Reset()` 是必需的**：否则估计器内部状态会跨"测量缺失段"继续老化，恢复时给出
  被污染的滤波值。重置保证下一段有效测量从初值重新起步。
- 时间戳用 `localization_snapshot` 自己的 `header().timestamp_sec()`，而不是 `frame` 的
  时间戳，保证采样间隔计算与测量本身对齐。

输入源三选一：

```cpp
if (IsFinite(filtered_yaw_rate_radps)) {
  ego_model->yaw_rate_prediction_input = YawRatePredictionInput::FILTERED_YAW_RATE;
} else if (diagnostic_ego.HasChassis() &&
           guardian_config.lateral_escape.tractor_wheel_base_m > geom::kEpsilon &&
           guardian_config.lateral_escape.steering_ratio > geom::kEpsilon) {
  ego_model->yaw_rate_prediction_input = YawRatePredictionInput::STEERING_ANGLE;
} else {
  ego_model->yaw_rate_prediction_input = YawRatePredictionInput::ZERO_YAW_RATE;
}
```

注意判断顺序与耦合：**轴距/传动比在配置层的合法性**也参与决定是否声明
`STEERING_ANGLE` 来源。这样 `source` 字符串不会声称"用了转角"，而构造器实际因为
`wheel_base <= eps` 而退化成零横摆。两个判断必须保持一致（构造器里有同样的守卫，
见 §4.2）。这是"来源标注"与"实际计算分支"必须成对维护的耦合点，见 §6.2。

### 4.2 车辆运动轨迹构造与 `build_collision_geometry` 门控

#### （a）横摆值选择（行为变更点）

```cpp
if (geom::IsFinite(filtered_yaw_rate_radps)) {
  yaw_rate = filtered_yaw_rate_radps;
} else if (ego_model.HasChassis() &&
           ego_model.Chassis().steer_angle_valid &&          // ← 新增守卫
           geom::IsFinite(ego_model.Chassis().steer_angle_rad) &&
           wheel_base_m > geom::kEpsilon && steering_ratio > geom::kEpsilon) {
  yaw_rate = speed_mps * std::tan(steer_angle_rad / steering_ratio) / wheel_base_m;
}
```

两处变更：

1. **删除** `else if (geom::IsFinite(ego.yaw_rate)) { yaw_rate = ego.yaw_rate; }`。
   动机：`ego.yaw_rate` 在部分车辆/部分时段来自不同源且可能明显陈旧；在一个"滤波测量已
   被判无效"的帧里再回退到另一个可能陈旧的缓存值，会给出看似合理但时序错位的预测，
   对安全部件是隐患。删除后语义变得**明确且保守**：无有效测量 → 用转角（物理可解释）
   → 再不行 → 零横摆（直线预测）。
2. **新增** `steer_angle_valid` 守卫。此前只检查 `IsFinite(steer_angle_rad)`，
   但"数值有限"不等于"测量有效"（例如驱动把 `steer_angle_rad` 置 0 并标
   `steer_angle_valid = false` 表示未初始化）。不加守卫会把未初始化的 0 当作
   "方向盘回正"从而错误地预测直线行驶。

单元测试 `TestYawRatePredictionFallsBackToValidSteering` 显式覆盖了两点：

```cpp
ego.state.yaw_rate = 0.4;  // Must not override an invalid filtered value.
...
ego.chassis.steer_angle_valid = false;
// 断言末点 theta == 0（不使用无效转角）
```

#### （b）碰撞几何门控

```cpp
const bool trailer_enabled = build_collision_geometry &&   // ← 新增门控
                             ego_model.HasChassis() &&
                             ego_model.Chassis().trailer_jointed &&
                             trailer_config.enabled;
...
if (build_collision_geometry) {
  sample.tractor_polygon = geom::BuildVehicleBoxFromReference(
      {sample.x, sample.y}, sample.theta, tractor_front, tractor_rear, tractor_half);
}
...
if (build_collision_geometry) {
  for (const auto& sample : predicted_trajectory->trajectory_samples) {
    EgoPredictedPathPoint path_point; ... predicted_trajectory->path_points.emplace_back(path_point);
  }
}
predicted_trajectory->path_valid = !predicted_trajectory->path_points.empty();

if (build_collision_geometry) {
  FillSampleCoarseEnvelopes(...);   // ConvexHull 级开销
  FillHorizonBounds(...);
}
predicted_trajectory->trajectory_valid = !predicted_trajectory->trajectory_samples.empty();
```

细节：`path_valid` 与 `trajectory_valid` 的赋值**留在门控之外**。因此
`build_collision_geometry = false` 时，`path_points` 为空 → `path_valid = false`，而
`trajectory_samples` 非空 → `trajectory_valid = true` → `HasTimeTrajectory()` 为真。
这正是诊断路径所需：**有采样、无碰撞几何**，且下游 `HasPathGeometry()` 会正确返回
`false`，不会有人误把空 `path_points` 当成"退化路径"。

### 4.3 车道几何构造 `BuildLaneCenterlineGeometry`

```cpp
template <typename LaneInfo>
std::vector<WorldModelTrajectoryPoint> BuildLaneCenterlineGeometry(const LaneInfo& lane_info);
```

算法：

1. 遍历 `lane_info.pts_center()`：
   - 跳过 `!IsFinite(x) || !IsFinite(y)` 的点；
   - **去重**：与前一个点距离平方 `> kEpsilon²` 才保留
     （EM 车道点列在曲线段常有毫米级重复点，重复点会让后续投影除零/产生零长段）。
2. 若有效点 `< 2` **且** `lane_info.has_curve_center()`：丢弃离散点，改用三次多项式采样：

```cpp
constexpr double kSampleStepM = 1.0;
const std::size_t sample_count =
    static_cast<std::size_t>(std::ceil((curve.end() - curve.start()) / kSampleStepM)) + 1U;
for (std::size_t i = 0; i < sample_count; ++i) {
  const double x = std::min(double(curve.end()), double(curve.start()) + i * kSampleStepM);
  const double y = curve.c0() + curve.c1() * x + curve.c2() * x * x + curve.c3() * x * x * x;
  if (IsFinite(x) && IsFinite(y)) { ... }
}
```

前置条件 `IsFinite(start) && IsFinite(end) && end > start`。`x` 轴沿车道纵向，
`x = start + i·1m`，末点被钳到 `end`（因此末段步长可能小于 1 m，避免越界外推）。
复杂度 `O(L)`，`L ≈ (end - start)` 米。

**为什么先试 `pts_center` 再退 `curve_center`**：`pts_center` 是上游已离散化的中心点，
最贴近 Perception 的意图；只有当它点数不足（缺失/退化）时才用多项式重建，避免改变
正常帧的几何。

### 4.4 自车车道选择 `SelectEgoLaneCenterline`

```cpp
template <typename EmLanes>
bool SelectEgoLaneCenterline(const EmLanes& em_lanes, int32_t* lane_id,
                             std::vector<WorldModelTrajectoryPoint>* centerline);
```

常量：

```cpp
constexpr double kDefaultLaneWidthM = 3.75;
constexpr double kMaxLongitudinalOffsetM = 2.0;
constexpr double kMaxHeadingDifferenceRad = 1.3;
```

流程（对所有 `lane_info()`）：

1. 跳过 `!has_lane_id()` 的车道。
2. `geometry = BuildLaneCenterlineGeometry(lane_info)`（§4.3）。
3. `ProjectLaneCenterlineFromEgo(geometry, &candidate)`（§4.5）；失败则跳过。
4. 取投影首点 `projected = candidate.front()`（`projected.x` 为纵向偏差，
   `projected.y` 为横向偏差，`projected.theta` 为该段中心线航向）：
   ```cpp
   const double width = (lane_info.has_width() && IsFinite(width) && width > 0.0)
                            ? lane_info.width() : kDefaultLaneWidthM;
   const double distance_sq = projected.x * projected.x + projected.y * projected.y;
   if (std::fabs(projected.x) > kMaxLongitudinalOffsetM ||      // 纵向偏差 ≤ 2 m
       std::fabs(projected.theta) > kMaxHeadingDifferenceRad || // 航向差 ≤ 1.3 rad
       distance_sq > 0.25 * width * width ||                    // 横向 ≤ 半车道宽
       distance_sq >= best_distance_sq) {                       // 取最近
     continue;
   }
   best_distance_sq = distance_sq;
   *lane_id = lane_info.lane_id();
   *centerline = std::move(candidate);
   found = true;
   ```
5. 返回 `found`，成功时同时给出 `lane_id` 与投影后的中心线。

设计要点：

- **独立性**：不读取 Planning 的 `lane_id`，因此人工驾驶、Planning 缺失时同样可用。
  这一点在 `Execute` 的调用条件里再次体现——只要求 `diagnostic_ego.HasState()` 与
  `em_lanes` 新鲜。
- **保守接受准则**：三个条件必须同时满足，任一不满足就当该车道不可用。宁可输出
  `valid=false`（可视化上没有中心线），也不画一条错误的中心线误导调参。
- **最近优先**：`distance_sq >= best_distance_sq` 使同距离时先出现的车道胜出（稳定的
  平局规则），同时保证选出的是横向偏差最小的车道。
- **半宽判据**：用 `0.25·width²` 而不是绝对米数，使宽车道（匝道/汇入区）判定更宽松、
  窄车道更严格，与"车应该在自己车道内"的物理直觉一致。
- **航向判据 1.3 rad ≈ 74.5°**：足够宽松以容忍低速大转角（路口转弯）时的瞬时偏差，
  又能排除"横向相邻车道"（横向车道航向差通常 ≈ 90°）。

复杂度：`O(Σ_i P_i)`（每条车道一次投影），实际 `P_i` 由 `s ≤ 150 m` 与 1 m 采样界定。

### 4.5 投影与裁剪 `ProjectLaneCenterlineFromEgo`

签名带默认参数 `bool allow_reverse = true`（内部递归用）。

**Step 1 — 最近线段搜索**（对自车原点 `(0,0)` 投影）：

```cpp
for (i = 0; i + 1 < geometry.size(); ++i) {
  const double dx = end.x - start.x, dy = end.y - start.y;
  const double length_sq = dx * dx + dy * dy;
  if (length_sq <= kEpsilon * kEpsilon) continue;               // 退化段
  const double ratio = Clamp(-(start.x * dx + start.y * dy) / length_sq, 0.0, 1.0);
  const double x = start.x + ratio * dx, y = start.y + ratio * dy;
  const double dist_sq = x * x + y * y;
  if (dist_sq < best_dist_sq) { best_dist_sq = dist_sq; best_segment = i; best_ratio = ratio; }
}
if (!IsFinite(best_dist_sq)) return false;                       // 无有效段
```

`ratio = -(start·d)/|d|²` 是原点在直线上的投影参数（因为要求 `(start + t·d) · d = 0`），
再 `Clamp` 到 `[0,1]` 得到线段内投影。保留全段最小距离。

**Step 2 — 方向纠正**：

```cpp
// EM center points are ordered along the lane. Ensure the emitted trajectory
// follows the ego vehicle's forward x direction when input order is reversed.
if (allow_reverse && geometry[best_segment + 1U].x < geometry[best_segment].x) {
  std::vector<WorldModelTrajectoryPoint> reversed(geometry.rbegin(), geometry.rend());
  return ProjectLaneCenterlineFromEgo(reversed, projected, /*allow_reverse=*/false);
}
```

判据用 `best_segment` 这一段的 `x` 单调性（`end.x < start.x` 说明该段沿 -x 方向），
若为反序则整体反转后递归一次（`allow_reverse = false` 保证最多反转一次，不存在无限
递归）。这一步保证输出点列的 `s` 单调递增、且沿自车前向延伸。

**Step 3 — 输出点列与 `s` 累积**：

```cpp
origin.x = start.x + best_ratio * dx;
origin.y = start.y + best_ratio * dy;
origin.theta = std::atan2(dy, dx);        // 首点：投影点，航向取所在段航向
projected->emplace_back(origin);

auto append_point = [&](const WorldModelTrajectoryPoint& source, double theta) {
  WorldModelTrajectoryPoint point = source;
  point.theta = theta;
  const auto& previous = projected->back();
  const double distance = std::hypot(point.x - previous.x, point.y - previous.y);
  if (distance <= kEpsilon) return;                       // 去重
  point.s = previous.s + distance;                        // 弧长累积
  projected->emplace_back(point);
};

if (best_ratio < 1.0 - kEpsilon) append_point(end, std::atan2(dy, dx));  // 段末点
for (i = best_segment + 2; i < geometry.size(); ++i) {
  append_point(current, std::atan2(current.y - previous.y, current.x - previous.x));
}
```

注意 `origin.s` 保持默认 `0.0`——`s` 以**自车投影点**为原点定义，这使下游"用 `s` 在
横摆预测采样里查表"（§4.6）与"末端 150 m 裁剪"（Step 4）都自洽。

**Step 4 — 150 m 裁剪（含末端插值补点）**：

```cpp
constexpr double kMaxCenterlineDistanceM = 150.0;
for (i = 1; i < projected->size(); ++i) {
  if ((*projected)[i].s <= kMaxCenterlineDistanceM) continue;
  const auto& previous = (*projected)[i - 1U];
  if (previous.s >= kMaxCenterlineDistanceM - kEpsilon) {
    projected->resize(i);                 // 前一点已经到极限 → 直接截断
    break;
  }
  auto& last = (*projected)[i];
  const double ratio = (kMaxCenterlineDistanceM - previous.s) / (last.s - previous.s);
  last.x = previous.x + ratio * (last.x - previous.x);     // 线性插值落在 s=150 处
  last.y = previous.y + ratio * (last.y - previous.y);
  last.s = kMaxCenterlineDistanceM;
  projected->resize(i + 1U);               // 保留插值点，丢弃其后
  break;
}
return projected->size() >= 2U;
```

与"简单截断"相比，插值补点保证**每条有效中心线都以 `s = 150.0 m` 结束**（回放验证
中 `max s = 150.0 m` 就是这个不变量），末端不会因采样步长而缺一截，前端的线段长度
在不同帧之间也可比。`theta` 沿用被裁剪点的原航向（插值幅度 ≤ 1 m，误差可忽略）。

### 4.6 纵向属性插值 `InterpolateMotionAtPathS`

```cpp
bool InterpolateMotionAtPathS(const EgoPredictedTrajectory& trajectory, double path_s,
                              double* relative_time, double* speed_mps, double* acceleration_mps2);
```

1. 前置：`HasTimeTrajectory()`、`IsFinite(path_s)`、输出指针非空。
2. 范围判定（含 `kEpsilon` 容差）：`path_s` 必须落在
   `[samples.front().path_s - eps, samples.back().path_s + eps]`，否则返回 `false`
   （交给 §4.7 延拓）。
3. 精确命中：`|path_s - samples[i].path_s| <= kEpsilon` → 直接取该采样三字段。
4. 否则找到包围区间 `[samples[i-1], samples[i]]`，对 `relative_time / v / a`
   三字段做**同一 `ratio`** 的线性插值：

```cpp
const double ratio = Clamp((path_s - start.path_s) / span, 0.0, 1.0);
*relative_time     = start.relative_time + ratio * (end.relative_time - start.relative_time);
*speed_mps         = start.v + ratio * (end.v - start.v);
*acceleration_mps2 = start.a + ratio * (end.a - start.a);
```

一致性要点：三个字段共用同一 `ratio`，避免"时间来自一段、速度来自另一段"的错配。
`span <= kEpsilon` 的退化区间被跳过而非除零。

### 4.7 纵向属性延拓 `ExtrapolateMotionAtPathS`

当中心线点超出横摆预测的 `path_s` 范围时必须外推，方法为**恒加速度运动学**，以预测末端
`last` 为初值（`v0 = max(0, last.v)`，`a = last.a`）：

1. 前置与近距离：`extra_distance = path_s - last.path_s`；
   `extra_distance <= kEpsilon` → 沿用末端值（速度钳非负），直接返回。
2. **停车距离守卫**（`a < -kEpsilon`）：

```cpp
const double stopping_distance = v0 * v0 / (-2.0 * a);
if (extra_distance > stopping_distance + kEpsilon) {
  // The constant-acceleration profile stops before reaching this point.
  // Preserve the lane geometry and zero speed, but do not invent an arrival
  // time for a point that is unreachable under this motion estimate.
  *speed_mps = 0.0; *acceleration_mps2 = 0.0;
  return true;                       // ← 刻意不写 *relative_time
}
```

形式上即动能定理 `v² = v0² + 2a·Δs` 在 `v = 0` 时的解。语义选择：远端点的**速度/加速度
置 0**（"按当前减速模型，车会在到达该点前停下"），而 **`relative_time` 保持 NaN**
（不臆造一个物理上不存在的到达时间）。这正是 `DebugTrajectoryPoint.a` 与
`v` 需要区分 NaN / 0 的原因之一。

3. **正常外推**：

```cpp
const double final_speed = std::sqrt(std::max(0.0, v0*v0 + 2.0*a*extra_distance));  // v² = v0² + 2aΔs
if (std::fabs(a) <= kEpsilon) {                     // 匀速
  constexpr double kMinimumSpeedForTimeMps = 0.1;
  if (v0 <= kMinimumSpeedForTimeMps) {
    *speed_mps = v0; *acceleration_mps2 = 0.0; return true;   // 近乎静止 → 不给时间
  }
  extra_time = extra_distance / v0;                 // t = Δs / v
  *acceleration_mps2 = 0.0;
} else {                                            // 匀变速
  const double speed_sum = v0 + final_speed;
  if (speed_sum <= kEpsilon) { *speed_mps = 0.0; *acceleration_mps2 = 0.0; return true; }
  extra_time = 2.0 * extra_distance / speed_sum;    // t = 2Δs / (v0 + vf)
  *acceleration_mps2 = a;
}
```

4. **时间标注域限制**：

```cpp
const double extended_relative_time = last.relative_time + extra_time;
const double annotation_horizon = std::max(trajectory.horizon_sec, last.relative_time);
if (extended_relative_time <= annotation_horizon + kEpsilon) {
  *relative_time = extended_relative_time;
}
// 否则保持 NaN：时域外的点不标注相对时间
```

5. 返回前三字段的有效性：`IsFinite(v) && IsFinite(a) && (isnan(t) || IsFinite(t))`。

**静止保护（`kMinimumSpeedForTimeMps = 0.1`）**：车速接近 0 时 `Δs / v0` 会发散
（`Δs = 100 m, v0 = 0.01` → `t = 10000 s`），给出荒谬的时间标注。保护逻辑退化为
"速度原样返回、时间为空"。

**为什么"时域外不给时间"**：`relative_time` 的语义是"在此预测时域内的第几秒"。对超出
预测时域的点标一个数值，会让消费方（前端时间轴、日志分析脚本）误以为它是被验证过的
预测时间。因此 `relative_time` 用 NaN 表达"未知"，而 `v/a` 仍按当前运动估计给出——
这是"运动学外推可接受、时间外推不可接受"的明确分层。

**回退链**：`AddMotionToLaneCenterline` 每点先清空为 NaN，再尝试
`InterpolateMotionAtPathS`，失败才 `ExtrapolateMotionAtPathS`：

```cpp
void AddMotionToLaneCenterline(const EgoPredictedTrajectory& motion_trajectory,
                               std::vector<WorldModelTrajectoryPoint>* centerline) {
  if (centerline == nullptr) return;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (auto& point : *centerline) {
    point.v = nan; point.a = nan; point.relative_time = nan;
    if (!InterpolateMotionAtPathS(motion_trajectory, point.s, &point.relative_time, &point.v, &point.a)) {
      ExtrapolateMotionAtPathS(motion_trajectory, point.s, &point.relative_time, &point.v, &point.a);
    }
  }
}
```

注意 `ExtrapolateMotionAtPathS` 的返回值被有意忽略：即使延拓失败（例如运动轨迹退化），
中心线几何仍然完整输出，只是纵向属性为 NaN——**几何不可因运动估计失败而丢失**。

### 4.8 debug frame 装配（`debug_frame_builder.cc`）

#### 横摆轨迹

```cpp
frame.yaw_rate_predicted_trajectory.valid = yaw_rate_path.HasTimeTrajectory();
switch (ego_model.yaw_rate_prediction_input) {
  case YawRatePredictionInput::STEERING_ANGLE:
    frame.yaw_rate_predicted_trajectory.source = "VEHICLE_MOTION_STEERING_ANGLE"; break;
  case YawRatePredictionInput::ZERO_YAW_RATE:
    frame.yaw_rate_predicted_trajectory.source = "VEHICLE_MOTION_ZERO_YAW_RATE"; break;
  case YawRatePredictionInput::FILTERED_YAW_RATE:
  default:
    frame.yaw_rate_predicted_trajectory.source = "VEHICLE_MOTION_YAW_RATE"; break;
}
frame.yaw_rate_predicted_trajectory.coordinate_frame = "EGO_VEHICLE";
frame.yaw_rate_predicted_trajectory.sample_dt_sec = yaw_rate_path.sample_dt_sec;
frame.yaw_rate_predicted_trajectory.horizon_sec = yaw_rate_path.horizon_sec;
```

字段映射：`sample.path_s → point.s`（轨迹的内部 `path_s` 在 JSON 中统一叫 `s`），
`v/a/relative_time` 直传。使用 `trajectory_samples`（时域采样）而非 `path_points`。

#### 中心线轨迹

```cpp
frame.ego_lane_centerline_trajectory.valid = ego_model.ego_lane_centerline_trajectory_valid;
frame.ego_lane_centerline_trajectory.source = "EM_LANES_CURRENT_EGO_LANE";
frame.ego_lane_centerline_trajectory.coordinate_frame = "EGO_VEHICLE";
frame.ego_lane_centerline_trajectory.has_lane_id = ego_model.has_ego_lane_id;
frame.ego_lane_centerline_trajectory.lane_id = ego_model.ego_lane_id;
frame.ego_lane_centerline_trajectory.sample_dt_sec = yaw_rate_path.sample_dt_sec;   // 复用横摆的 dt
frame.ego_lane_centerline_trajectory.horizon_sec = yaw_rate_path.horizon_sec;
for (const auto& point : centerline) {
  if (std::isfinite(point.relative_time)) {          // 取实际有效时间的最大值
    frame.ego_lane_centerline_trajectory.horizon_sec =
        std::max(frame.ego_lane_centerline_trajectory.horizon_sec, point.relative_time);
  }
}
```

`horizon_sec` 的语义是"该系列时间字段的有效上界"，用实际点上的最大有限
`relative_time` 兜底（因为中心线的纵向属性来自横摆预测采样，其末端时间可能与
`yaw_rate_path.horizon_sec` 有细微差别），保证"标注的时域 ≥ 实际标注了时间的点"。

#### 点转换

`BuildDebugTrajectoryPoint` 增加 `debug_point.a = point.a;`，使中心线点（
`WorldModelTrajectoryPoint`）的加速度也进入 JSON。

### 4.9 JSONL 序列化（`debug_frame_jsonl_writer.cc`）

新增通用序列化器：

```cpp
void WriteTrajectorySeries(const DebugTrajectorySeries& trajectory, std::ostream* output) {
  *output << "{\"valid\":" << (trajectory.valid ? "true" : "false")
          << ",\"source\":\"" << JsonEscape(trajectory.source)
          << "\",\"coordinate_frame\":\"" << JsonEscape(trajectory.coordinate_frame)
          << "\",\"lane_id\":";
  if (trajectory.has_lane_id) { *output << trajectory.lane_id; } else { *output << "null"; }
  *output << ",\"sample_dt_sec\":"; WriteNumber(trajectory.sample_dt_sec, output);
  *output << ",\"horizon_sec\":";   WriteNumber(trajectory.horizon_sec, output);
  *output << ",\"points\":";        WritePlanningTrajectory(trajectory.points, output);
  *output << "}";
}
```

并在 `DebugFrameToJson` 中注册（紧跟 `control_adjusted_planning_trajectory` 之后）：

```cpp
stream << ",\"yaw_rate_predicted_trajectory\":";
WriteTrajectorySeries(frame.yaw_rate_predicted_trajectory, &stream);
stream << ",\"ego_lane_centerline_trajectory\":";
WriteTrajectorySeries(frame.ego_lane_centerline_trajectory, &stream);
```

同时 `WritePlanningTrajectory` 内的点序列化新增 `,"a":` 字段（在 `v` 与
`relative_time` 之间），因此**所有**使用该函数输出的轨迹点都带 `a`
（含 Planning 轨迹）。

JSON 形态示例（字段顺序即实际输出顺序）：

```json
{
  "valid": true,
  "source": "VEHICLE_MOTION_YAW_RATE",
  "coordinate_frame": "EGO_VEHICLE",
  "lane_id": null,
  "sample_dt_sec": 0.2,
  "horizon_sec": 4.0,
  "points": [
    { "x": 0.0, "y": 0.0, "theta": 0.0, "s": 0.0, "v": 10.0, "a": 0.0, "relative_time": 0.0 }
  ]
}
```

**向后兼容**：新增字段是**追加**的顶层 key，旧字段名称与结构未变；旧版 JSONL 仍然可被
新版前端读取（`debugLogLoader.ts` 为缺字段的日志提供默认值，见 §4.10）。`a` 字段对旧
日志缺失时前端类型为可选（`a?: number | null`）。

### 4.10 前端渲染链路

#### 类型层（`data/debugFrame.ts`）

```ts
export interface TrajectoryPointDebug {
  s: number | null;
  v: number | null;
  a?: number | null;                // 新增（可选，兼容旧日志）
  relative_time: number | null;
}

export interface TrajectorySeriesDebug {   // 新增
  valid?: boolean | null;
  source?: string | null;
  coordinate_frame?: string | null;
  lane_id?: number | null;
  sample_dt_sec?: number | null;
  horizon_sec?: number | null;
  points?: TrajectoryPointDebug[];
}

export interface SafetyGuardianDebugFrame {
  planning_trajectory: TrajectoryPointDebug[];
  control_adjusted_planning_trajectory?: TrajectoryPointDebug[];
  yaw_rate_predicted_trajectory?: TrajectorySeriesDebug;      // 新增
  ego_lane_centerline_trajectory?: TrajectorySeriesDebug;     // 新增
  ...
}

export interface LayerVisibility {
  planning: boolean;
  yawRatePredictedTrajectory: boolean;      // 新增
  egoLaneCenterlineTrajectory: boolean;     // 新增
  ...
}
```

全部新增字段可选（`?`），保证旧 JSONL 解析时不产生类型错误。

#### 旧日志默认值（`data/debugLogLoader.ts`）

```ts
planning_trajectory: [],
yaw_rate_predicted_trajectory: { valid: false, points: [] },
ego_lane_centerline_trajectory: { valid: false, points: [] },
```

非 debug-frame 来源的日志（例如只解析 SG 控制日志的行）也给出空轨迹，避免渲染层做
二次空值判断。

#### 坐标换算与帧类型探测（`data/displayFrame.ts`）

除 §3.5 的 `trajectorySeriesToDisplayWorld` 外，`hasVehicleFrameGeometry` 增加：

```ts
frame.ego_lane_centerline_trajectory?.coordinate_frame === "EGO_VEHICLE" ||
```

作用：该函数的语义是"本帧是否含自车坐标系几何"。中心线以 `EGO_VEHICLE` 标注时，
帧判定为"混合坐标系"，前端会走"整体换算到 WORLD"的分支。反之若不加这一项，一个
只有中心线（Planning 缺失、无 OCC、无预测障碍物）的帧会被误判为纯 WORLD 帧，
中心线将不被换算而画错位置。这是一处容易被忽略但**必需**的联动修改。

同时 `planningConverted` 短路判据扩展为包含两条新轨迹，保证任一轨迹发生了换算时
不会误用缓存的未换算帧。

#### 绘制（`scene/PixiWorldView.tsx`）

颜色常量：

```ts
const yawRateTrajectoryColor = 0xbe123c;              // 深红（rose-700）
const egoLaneCenterlineTrajectoryColor = 0xb45309;    // 深橙（amber-700）
```

绘制（先画宽的白/深色描边，再画细的彩色主线，形成"高对比度双描边"效果）：

```ts
if (visibility.yawRatePredictedTrajectory && frame.yaw_rate_predicted_trajectory?.valid === true) {
  const yawPoints = (frame.yaw_rate_predicted_trajectory.points ?? [])
    .map((p) => ({ x: finiteOr(p.x, 0), y: finiteOr(p.y, 0) }));
  drawDashedPolyline(layers.yawRatePredictedTrajectory, yawPoints, transform, 0xffffff, 8, 1, 18, 10);
  drawDashedPolyline(layers.yawRatePredictedTrajectory, yawPoints, transform, yawRateTrajectoryColor, 4.5, 1, 18, 10);
}
if (visibility.egoLaneCenterlineTrajectory && frame.ego_lane_centerline_trajectory?.valid === true) {
  const centerlinePoints = (frame.ego_lane_centerline_trajectory.points ?? [])
    .map((p) => ({ x: finiteOr(p.x, 0), y: finiteOr(p.y, 0) }));
  drawPolyline(layers.egoLaneCenterlineTrajectory, centerlinePoints, transform, 0x111827, 8, 1);
  drawPolyline(layers.egoLaneCenterlineTrajectory, centerlinePoints, transform, egoLaneCenterlineTrajectoryColor, 4.5, 1);
}
```

视觉编码的设计理由：

| 轨迹 | 线型 | 主色 | 描边 | 语义暗示 |
| --- | --- | --- | --- | --- |
| 安全预测轨迹（已有） | 实线 | 绿色 | — | "系统认定的安全轨迹" |
| yaw rate + speed prediction | **虚线** | 深红 `#be123c` | 白 `8px` | "反事实/推断"，与实线安全轨迹区分 |
| ego lane centerline | **实线** | 深橙 `#b45309` | 深灰 `0x111827` | "几何参照（车道本身）" |

`0xffffff` 白描边与 `0x111827` 深灰描边分别针对深色底图与浅色底图，保证两条轨迹在
Planning/安全轨迹重合时仍可辨认（说明文档中"路径重合时两条线仍可区分"即由此实现）。

图层 z-order（`layers` 对象的添加顺序决定渲染顺序）：两条新图层插入在
`predictionStep` 之后、`platoon` 之前，即位于预测障碍物/占用栅格之上、编队与横向逃逸
之下——确保诊断轨迹不会被 OCC 填充遮挡，同时不覆盖安全相关的判定可视化。

每帧开头 `clearLayer` 两个新图层；`PixiLayers` 接口、`new Graphics()` 初始化、
`app.stage.addChild` 顺序三处同步新增，保证生命周期完整。

图例新增 `"dashed-line"` 样式（`strokeDasharray="12 6"`，`strokeWidth={4.5}`，
`x1=4 x2=52 y=7`），与 `thick-line` 并存，并在图例区按开启状态 push：

```ts
if (layers.egoLaneCenterlineTrajectory) {
  items.push({ color: colorNumberToCss(egoLaneCenterlineTrajectoryColor),
               label: "自车道中心线轨迹", style: "thick-line" });
}
if (layers.yawRatePredictedTrajectory) {
  items.push({ color: colorNumberToCss(yawRateTrajectoryColor),
               label: "横摆角速度预测轨迹", style: "dashed-line" });
}
```

#### 图层开关（`App.tsx`）

```ts
const defaultLayers: LayerVisibility = {
  ...
  yawRatePredictedTrajectory: true,          // 默认开启
  egoLaneCenterlineTrajectory: true,         // 默认开启
  ...
};

const derivedLayers: Array<FlatLayerKey> = [
  ...
  "yawRatePredictedTrajectory",
  "egoLaneCenterlineTrajectory",
  ...
];

const layerLabels: Record<FlatLayerKey, string> = {
  ...
  yawRatePredictedTrajectory: "yaw rate + speed prediction",
  egoLaneCenterlineTrajectory: "ego lane centerline trajectory",
  ...
};
```

两层加入 `derivedLayers`（Derived Analysis 分组）并与 `layerLabels` 成对注册；
`FlatLayerKey` 的类型 `Exclude` 列表保持只排除有嵌套子开关的键，因此两个新布尔键自动
成为合法扁平键。默认开启的理由：它们是调试参照物，缺失时更容易被误认为"功能坏了"
而不是"开关没开"。

### 4.11 关键常量汇总

| 常量 | 值 | 位置 | 含义 |
| --- | --- | --- | --- |
| `kDefaultLaneWidthM` | `3.75` | `SelectEgoLaneCenterline` | EM 未给宽度时的车道宽 |
| `kMaxLongitudinalOffsetM` | `2.0` | 同上 | 投影点纵向偏差上限 (m) |
| `kMaxHeadingDifferenceRad` | `1.3` | 同上 | 中心线航向与车头夹角上限 (rad ≈ 74.5°) |
| `0.25 * width²` | — | 同上 | 横向偏差上限（半车道宽的平方） |
| `kMaxCenterlineDistanceM` | `150.0` | `ProjectLaneCenterlineFromEgo` | 中心线输出长度上限 (m) |
| `kSampleStepM` | `1.0` | `BuildLaneCenterlineGeometry` | `curve_center` 采样步长 (m) |
| `kMinimumSpeedForTimeMps` | `0.1` | `ExtrapolateMotionAtPathS` | 低速不推算到达时间的阈值 (m/s) |
| `geom::kEpsilon` | 见 `geom` | 多处 | 数值容差 |
| `hnp_work_status() == 3` | `HNP_CONTROL` | `Execute` | 自动驾驶判定 |

### 4.12 复杂度与性能

| 环节 | 复杂度 | 说明 |
| --- | --- | --- |
| 横摆轨迹积分 | `O(N_t)`，`N_t = horizon / sample_dt`（默认 `4 s / 0.2 s = 20`） | 与旧路径相同 |
| 碰撞几何（门控跳过） | 从 `O(N_t · V)` 降到 `0` | `V` 为车身多边形顶点数；`ConvexHull` 是主要省下的开销 |
| 车道几何构造 | `O(Σ P_i)` | `pts_center` 直接转换；否则 `O(长度/1m)` 采样 |
| 车道投影 | `O(Σ P_i)` | 单遍最近线段搜索 |
| 车道选择 | `O(Σ P_i)` | 逐车道调用上面两步，取最小距离 |
| 纵向属性插值 | `O(N_c · N_t)` | 中心线逐点线性扫描采样表（未做二分，`N_t ≈ 20` 时线性更优） |
| **单帧总量** | `O(Σ P_i + N_c · N_t)` | 相比于跳过的碰撞几何，诊断开销可控 |

中心线点数 `N_c` 由 `s ≤ 150 m` 与上游点间距界定（回放中 4 个 lane 共 91299 点，
平均每帧约 76 点）。

---

## 5. 验证

### 5.1 单元测试（`tools/tests/safety_guardian_unit_test.cc`）

新增 2 个用例并注册进 `main()`：

| 用例 | 覆盖内容 |
| --- | --- |
| `TestYawRatePredictionFallsBackToValidSteering` | ① `filtered_yaw_rate_radps = NaN` 时按 `v·tan(δ/i)/L` 计算横摆，断言末点 `theta` 等于解析值（`1e-6` 容差）；② `ego.state.yaw_rate = 0.4` 但滤波值无效时**不得**回退到 `state.yaw_rate`；③ `steer_angle_valid = false` 时断言 `theta == 0`（不使用无效转角） |
| `TestYawRateDiagnosticSurvivesInvalidLocalizationYaw` | 构造 `angular_velocity.z = NaN`、`state.yaw_rate = NaN`、转角有效的整帧，断言 `Execute` 返回 true、`trajectory.HasTimeTrajectory()` 为真、`yaw_rate_prediction_input == STEERING_ANGLE`、末点 `theta == 10·tan(0.5/20)/5` |

第一个用例直接验证 §4.2(a) 的两个行为变更；第二个用例验证 §3.3 的
`diagnostic_ego` 宽松有效性 + §4.1 的来源标注，是"定位横摆失效不该导致诊断轨迹消失"
这一设计意图的可执行规约。

基线：`safety_guardian_unit_test` 全套仍有 **10 项与本轮无关的既有失败**，新增用例均
未出现在失败列表中。

### 5.2 回放验证

环境：x86 容器编译 `safety_guardian_component` + `safety_guardian_unit_test`；
`./logsim.sh -b <ebag> -guardian --clean-extra`，临时 `looping : false`，播放器报告
`Playback is complete` 后正常退出。

**第一轮：停用 Planning 模块 + 过滤 `/pnc/planning`**（验证人工驾驶 / Planning 缺失）

| 指标 | 结果 |
| --- | --- |
| debug frame 总数 | 1201 |
| `planning_trajectory` 有效帧 | 0（全为空） |
| `yaw_rate_predicted_trajectory` 有效帧 | 1200 |
| `ego_lane_centerline_trajectory` 有效帧 | 1200 |
| `HNP_REJECT` 帧的中心线 | 292 帧**均**有效 |
| `HNP_READY` 帧的中心线 | 170 帧**均**有效 |
| 覆盖 EM `lane_id` | 17、23、24、25 |
| 中心线点总数 | 91299 |
| 末端最大 `s` | `150.0 m`（= `kMaxCenterlineDistanceM`，验证插值补点不变量） |
| 首点到自车原点最大距离 | `1.789 m`（远小于 2.0 m 纵向阈值，见 §6.2 说明） |
| `x/y/theta/s/v/a` 有限性 | 全部有限 |
| `relative_time` 最大值 | `3.999111 s`（≈ 预测时域上界） |
| `coordinate_frame` | 两者均为 `EGO_VEHICLE` |
| SafetyGuardian `_ERROR` 日志 | 空 |

**第二轮：允许回放 bag 内 `/pnc/planning`**（验证三条轨迹同帧共存与坐标系自洽）

| 指标 | 结果 |
| --- | --- |
| debug frame 总数 | 1201 |
| 三条轨迹同帧有效 | 1200 帧 |
| `HNP_REJECT` 状态下中心线有效 | 291 帧 |
| Planning 点到自车原点最近距离最大值 | `0.391 m` |
| 横摆轨迹首点 | 位于原点（`s = 0`） |
| 中心线首点到原点最大距离 | `1.789 m` |
| 中心线末端最大 `s` / 有限性 / `_ERROR` | `150.0 m` / 全部有限 / 空 |

**第三轮（最终版本）**：1201 帧中三条轨迹同帧有效 1200 帧，中心线末端最大
`s = 150.0 m`，`_ERROR` 为空；有效帧的横摆来源**全部**为
`VEHICLE_MOTION_YAW_RATE`——即该 bag 从未触发转角回退分支，转角分支由
§5.1 的合成无效横摆值用例覆盖。这是本设计的诚实边界：**真实回放覆盖了主路径，
回退路径由单测覆盖**。

最终 JSONL：
`output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl`

**验证范围的限制（重要）**：回放中非 `HNP_CONTROL` 状态会抑制 SafetyGuardian 控制
输出，因此以上验证的是**轨迹构建 + 逐帧 JSONL 输出**，不代表碰撞风险处置或控制动作
已通过验证。

### 5.3 前端构建

- Vite 生产资源构建成功。
- `tsc -b` 仍有 **8 条位于其他分析页面/工具文件的既有类型错误**；本轮修改的
  `PixiWorldView.tsx` **不在**错误列表中。

---

## 6. 优缺点

### 6.1 优点

1. **行为中性优先（核心设计优点）**
   `build_collision_geometry` 通过"重载 + 委托"实现，已有调用点零改动、语义零变化；
   诊断开关只被新调用点显式使用。诊断路径的失败模式被严格限定为
   `path_valid=false` / 空点列，不可能反向影响安全计算。

2. **诊断与安全彻底隔离**
   `diagnostic_ego` 是局部值拷贝，注释显式声明"never enters safety decision tasks"；
   它只在"定位横摆字段失效"这一维度放宽，其余维度与安全模型同源。实现上不存在把诊断
   数据写回 `ego_model` 安全字段的路径。

3. **无新增 Topic / 无 schema 破坏**
   三条轨迹只进本地 debug JSONL 与本地可视化，对 DDS 消费者零影响；JSONL 只做字段
   追加，旧日志仍可读，前端新增字段全部可选并给旧日志默认值。

4. **可观测性显著提升（可回答反事实问题）**
   新增 `source` 字段把"本帧横摆值来自滤波测量/转角回退/零横摆"变成可聚合的数据维度；
   `relative_time = NaN` 明确区分"时域内预测"与"时域外运动学延拓"，避免误读。
   回放分析可以直接统计"转角回退触发率"这类指标，无需读代码反推。

5. **人工驾驶 / Planning 缺失下的几何参照**
   车道选择完全基于当帧 EM lane 快照，不依赖 Planning、不依赖驾驶状态（回放中
   `HNP_REJECT`/`HNP_READY` 各 292/170 帧均输出有效中心线予以证实）。这正是原方案最
   薄弱场景的补强。

6. **保守而可解释的横摆回退语义**
   删除可能陈旧的 `ego.yaw_rate` 回退 + 增加 `steer_angle_valid` 守卫，使"无有效测量"
   的语义从"用一个来路不明的缓存值"变成"用物理可解释的转角，再不行用直线"。这是安全
   部件应有的方向（宁可预测成直线，不要预测成错误的曲线）。

7. **数值鲁棒性细节完整**
   去重 `kEpsilon`、退化段跳过、`Clamp` 投影参数、`max(0, v)` 非负钳制、
   `v²/(2|a|)` 停车守卫、低速不推算时间、除零保护（`speed_sum <= eps`、
   `span <= eps`）、`IsFinite` 逐字段检查——每一处都有明确的物理或数值动机。

8. **视觉编码有意图**
   "虚线=反事实推断 / 实线=几何参照 / 绿色=安全轨迹"，配合双描边，使三条轨迹重合时
   仍可区分；z-order 放在 OCC 之上、编队之下。

9. **文档与验证自洽且带边界声明**
   `ego_trajectory_outputs.md` 给出可复现的回放命令与逐项指标，并**主动声明**"非
   `HNP_CONTROL` 帧抑制控制输出，本验证不代表碰撞处置已验证"，以及"转角分支未在真实
   bag 中触发，由单测覆盖"。这是很有价值的诚实披露。

### 6.2 缺点与风险

1. **行为变更与诊断新增混在同一个提交（最重要的风险）**
   本提交同时包含：① **纯诊断**（debug frame / JSONL / Web）；② **行为变更**
   （删除 `ego.yaw_rate` 回退、增加 `steer_angle_valid` 守卫）。②会影响**共享**的
   安全轨迹构造器（人工驾驶时 `ego_predicted_trajectory` 也走这条路径），
   理论上会改变碰撞判定结果。混在一起会：难以二分（bisect）定位回归；无法独立回滚；
   Code Review 时诊断代码的体量会淹没小小的行为变更；不符合"安全相关变更最小化"的
   工程惯例与方法论。

   **建议**：拆成 `fix(safety_guardian): use localization yaw measurement with steering
   fallback` 与 `feat(safety_guardian): add diagnostic trajectory outputs` 两个提交。

2. **删除 `ego.yaw_rate` 回退改变了退化帧的预测几何**
   当滤波横摆无效且转角也无效时，预测从"（可能陈旧的）曲线"变为**直线**
   （`yaw_rate = 0`）。这会让横摆预测轨迹在部分退化帧里与之前的可视/数值表现明显
   不同（回放第一轮 1201 帧中 1 帧无效即属此列）。虽然方向正确且已文档化，但影响面
   覆盖安全性部件，应有意识地被评估与验收。

3. **"来源标注"与"实际计算分支"是双份逻辑，存在漂移风险**
   `Execute` 里判定 `STEERING_ANGLE` 需要
   `diagnostic_ego.HasChassis() && wheel_base > eps && steering_ratio > eps`；
   构造器里的分支条件几乎相同但**不完全同源**（构造器要求
   `HasChassis() && steer_angle_valid && IsFinite(...) && wheel_base > eps &&
   steering_ratio > eps`；`HasChassis()` 的实现已包含 `steer_angle_valid`，两者当前
   一致，但这是隐式依赖）。任何一侧被单独修改都会产生"source 说是转角、实际用了零
   横摆"的静默不一致。

   **建议**：把判定逻辑抽成一个纯函数（例如
   `ClassifyYawRatePredictionInput(ego, chassis, config, filtered_yaw)`）供 `Execute`
   与构造器共用，或在 `EgoPredictedTrajectory` 上回写实际使用的来源。

4. **`sample_dt_sec` 在两个系列之间被耦合**
   中心线的 `sample_dt_sec` 直接复用 `yaw_rate_path.sample_dt_sec`，但中心线的点间距
   实际上由 EM lane 的几何分辨率决定（回放中平均约 1–2 m，且 `curve_center` 分支是
   固定 1 m）。当前 `sample_dt_sec` 对中心线只是"元信息"（消费方按点的 `s` 而非 `dt`
   使用它），但语义上不精确，容易误导。

   **建议**：中心线要么不输出 `sample_dt_sec`，要么输出 `0.0/null` 并让
   `horizon_sec` 独立表达时域上界；或者输出真实平均点距。

5. **`can_reuse_motion_prediction` 的复用副本携带冗余碰撞几何**
   复用路径整体拷贝安全轨迹，因此诊断轨迹带上了 `tractor_polygon` / `coarse_envelope`
   等 `build_collision_geometry = true` 的产物，与"诊断不需要碰撞几何"的意图矛盾，
   也让 JSON 之外的内部结构在两种来源下不一致（有的有几何、有的没有）。这带来了
   内存与语义上的不一致，虽然对诊断无功能影响。

   **建议**：复用后显式清空几何字段，或在
   `EgoPredictedTrajectory` 中记录它是否携带几何（便于断言）。

6. **硬编码常量分散且不可配置**
   `150.0 m`、`1.0 m`、`3.75 m`、`2.0 m`、`1.3 rad`、`0.1 m/s` 全部为函数内
   `constexpr`，无法通过配置调整，也难以在不同车型/不同标定下适配。`150 m` 与
   `kMaxCenterlineDistanceM` 只出现一次（好），但 `3.75` 与阈值组合出现于
   `SelectEgoLaneCenterline` 内部，未来若需按车型调整需改代码。

   **建议**：至少把中心线长度上限、默认车道宽挪进 `GuardianConfig`。

7. **`relative_time = NaN` 可能让消费方措手不及**
   超出预测时域的中心线点 `relative_time` 为空，而 `v/a` 有值。JSON 中为 `null`，
   前端为 `number | null`。任何假设"每个点都有 `relative_time`"的分析脚本会拿到
   `null` 并可能在算术中变成 `NaN`。文档已声明，但接口上仍是一处"非均匀点"。

   **建议**：在 JSONL 层为"时域外"点补充一个显式标志（例如
   `time_annotated: false`），把"可空"变成"显式布尔"，对消费方更友好。

8. **`int32_t` / `std::size_t` 混用**
   `EgoModel::ego_lane_id` 与 `DebugTrajectorySeries::lane_id` 为 `int32_t`，
   而 `pts_center_size()`、`sample_count`、循环下标为 `std::size_t`；`lane_id` 还承担
   "可能不存在"的语义（由 `has_lane_id` 标志辅助）。虽然当前实现无隐式转换风险
   （比较与赋值处均有显式转换），但这种混用在编译告警更严格的平台上容易引发
   `-Wsign-compare`。

9. **`ego_lane_centerline_trajectory.horizon_sec` 的双重语义**
   它初值是横摆预测时域，随后被实际最大 `relative_time` 提升。若某个点的
   `relative_time` 因数值原因略大于配置时域，输出值会略大于"配置时域"。语义上可辩护
   （"时间字段的有效上界"），但与 `yaw_rate_predicted_trajectory.horizon_sec`（严格
   等于配置时域）并列时容易让读者误以为两者应相等。

10. **测试覆盖的结构性缺口**
    - **无 JSONL 金标准/往返测试**：新增的 `WriteTrajectorySeries`（含可空 `lane_id`、
      `a` 字段、`NaN → null` 序列化）没有任何单元测试直接覆盖。新增的两个用例都在
      C++ 模型层，不触及序列化与前端。因此 `a` 字段的位置/格式、`lane_id: null` 的
      正确性只能靠肉眼。
    - **无前端测试**：`trajectorySeriesToDisplayWorld` 的幂等性、
      `hasVehicleFrameGeometry` 新增分支都没有测试。
    - **既有失败噪声**：`safety_guardian_unit_test` 有 10 项既有失败，`tsc -b` 有 8 项
      既有错误。这削弱了"新增用例通过"的信息量——需要人工确认失败列表未增长（文档中
      已这样做，但这是流程上的脆弱点）。

    **建议**：补一个 JSONL 序列化的最小用例（构造 frame → `DebugFrameToJson` →
    断言子串/解析回读），并在 CI 中把既有失败基线显式化（已知失败名单），使"数量不变"
    变成可自动判定的条件。

11. **回放验证的覆盖边界**
    真实 bag 从未触发转角回退分支（有效帧来源全为 `VEHICLE_MOTION_YAW_RATE`），
    也从未触发"停车距离守卫"与"低速不给时间"两个延拓分支。这些分支仅有代码审查与
    合成单测覆盖。同时非 `HNP_CONTROL` 帧抑制控制输出，端到端影响未被验证。

    **建议**：构造合成 bag 或在回放配置中直接注入非有限 `angular_velocity.z`，
    以覆盖转角回退的端到端路径。

12. **`.gitignore` 未暂存**
    工作区仍有未暂存的 `.gitignore` 改动（新增 `check_deps.sh`）。它与本功能无关，
    不应混入本提交。

    **建议**：单独 `chore: ignore check_deps.sh` 提交。

### 6.3 风险等级小结

| 风险项 | 等级 | 建议动作 |
| --- | --- | --- |
| 行为变更与诊断混在同一提交 | **高** | 拆提交（必须） |
| 横摆回退语义变更影响安全轨迹 | **中** | 明确验收 + 拆提交后单独评审 |
| 来源标注与实际分支双份逻辑漂移 | **中** | 抽取共用判定函数 |
| 无 JSONL 序列化测试 | **中** | 补最小往返用例 |
| `sample_dt_sec` 语义耦合 | 低 | 中心线不输出或置空 |
| 复用副本携带冗余几何 | 低 | 复用后清空几何 |
| 常量硬编码 | 低 | 挪进配置 |
| `relative_time` 可空 | 低 | 增加显式 `time_annotated` 标志 |
| `int32_t`/`size_t` 混用 | 低 | 统一类型或补显式转换 |

---

## 7. 涉及文件

### 构建/安全模型层

| 文件 | 变更 |
| --- | --- |
| `common/ego/ego_model.h` | `YawRatePredictionInput` 枚举；`yaw_rate_predicted_trajectory`、`yaw_rate_prediction_input`、`ego_lane_centerline_trajectory(_valid)`、`has_ego_lane_id`、`ego_lane_id` |
| `common/ego/ego_predicted_trajectory_builder.h` | 9 参数重载声明 + `build_collision_geometry` 语义注释 |
| `common/ego/ego_predicted_trajectory_builder.cc` | 8→9 转发；删除 `ego.yaw_rate` 回退；`steer_angle_valid` 守卫；`trailer_enabled` / `tractor_polygon` / `path_points` / `FillSampleCoarseEnvelopes`+`FillHorizonBounds` 四处门控 |

### 任务/编排层

| 文件 | 变更 |
| --- | --- |
| `tasks/builders/primary_driver_model_task.cc` | 滤波横摆改读 `angular_velocity().z()` + `Reset()`；`diagnostic_ego`；来源三选一；`yaw_rate_motion` 回退；`can_reuse_motion_prediction`；`build_collision_geometry=false` 调用；车道选择与投影（`BuildLaneCenterlineGeometry`、`ProjectLaneCenterlineFromEgo`、`SelectEgoLaneCenterline`）；`InterpolateMotionAtPathS`、`ExtrapolateMotionAtPathS`、`AddMotionToLaneCenterline` |

### 诊断输出层

| 文件 | 变更 |
| --- | --- |
| `common/debug/debug_frame.h` | `DebugTrajectoryPoint::a`；`DebugTrajectorySeries`；两个新 frame 字段 |
| `common/debug/debug_frame_builder.cc` | `BuildDebugTrajectoryPoint` 传 `a`；两个系列的装配与 `source` 映射、`horizon_sec` 兜底 |
| `common/debug/debug_frame_jsonl_writer.cc` | 点序列化新增 `a`；`WriteTrajectorySeries`；两个顶层字段注册 |

### 可视化层

| 文件 | 变更 |
| --- | --- |
| `tools/visualizer/web/src/data/debugFrame.ts` | `a?`、`TrajectorySeriesDebug`、两个 frame 字段、两个 `LayerVisibility` 键 |
| `tools/visualizer/web/src/data/debugLogLoader.ts` | 旧日志默认空轨迹 |
| `tools/visualizer/web/src/data/displayFrame.ts` | `trajectorySeriesToDisplayWorld`；`hasVehicleFrameGeometry` 新分支；短路判据扩展 |
| `tools/visualizer/web/src/scene/PixiWorldView.tsx` | 图层/颜色常量、绘制、清层、z-order、图例（含 `dashed-line` 样式） |
| `tools/visualizer/web/src/App.tsx` | 默认开启、`derivedLayers`、`layerLabels` |

### 文档与测试

| 文件 | 变更 |
| --- | --- |
| `docs/ego_trajectory_outputs.md`（新增） | 面向使用者的修改说明与回放验证报告 |
| `tools/tests/safety_guardian_unit_test.cc` | `TestYawRatePredictionFallsBackToValidSteering`、`TestYawRateDiagnosticSurvivesInvalidLocalizationYaw` + `main()` 注册 |

### 未暂存（不应混入本提交）

| 文件 | 说明 |
| --- | --- |
| `.gitignore` | 新增 `check_deps.sh` 忽略项，建议单独 `chore` 提交 |

---

## 附录 A：数据流一图速览

```
localization ──┐
               ├─► YawRateEstimator ──► filtered_yaw_rate ──┐
chassis ───────┘                          (NaN 时 Reset)     │
                                                             │
localization ──► EgoLongitudinalMotionEstimator ──► motion ──┤
                                                             │
body.hnp_work_status == 3 ──┐                                 │
planning.path_point ────────┴─► is_autonomous && has_planning │
                                                             │
                          ┌──────────────────────────────────┴───────┐
                          │ EgoPredictedTrajectoryFromVehicleMotion  │
                          │  yaw_rate 三选一 + 运动学积分             │
                          │  build_collision_geometry = true|false   │
                          └───────────────┬──────────────────────────┘
                                          │
              ┌───────────────────────────┼────────────────────────────┐
              ▼                           ▼                            ▼
  ego_predicted_trajectory   yaw_rate_predicted_trajectory   ego_lane_centerline_trajectory
     (安全计算使用)              (诊断；复用或轻量构造)          (EM lane 投影 + 纵向属性)
              │                           │                            │
              └───────────────┬───────────┴────────────────────────────┘
                              ▼
                   SafetyGuardianDebugFrame
                              ▼
        JSONL: safety_guardian.debug_frame.v2
                              ▼
        debugFrame.ts → displayFrame.ts (EGO_VEHICLE→WORLD) → PixiWorldView.tsx
```

## 附录 B：关键设计约束清单（供 Code Review 核对）

1. 诊断数据不得写入 `ego_model` 的任何安全字段（仅 `yaw_rate_predicted_trajectory`
   / `ego_lane_centerline_trajectory` / `yaw_rate_prediction_input` /
   `has_ego_lane_id` / `ego_lane_id`）。
2. `build_collision_geometry = false` 时必须满足：`trajectory_valid == true`（若有采样）、
   `path_valid == false`、`coarse_envelope_valid == false`、`horizon_*_bounds.valid == false`。
3. `path_valid` / `trajectory_valid` 的赋值不得被门控包裹。
4. 有向量的新增字段必须在 `Execute` 每帧开头重置（`clear()` / `false` / `0`），
   避免上一帧残留。
5. `yaw_rate_prediction_input` 的判断条件必须与构造器实际的 `yaw_rate` 分支一一对应。
6. 任何新增 `coordinate_frame = "EGO_VEHICLE"` 的轨迹，必须同步在
   `hasVehicleFrameGeometry` 中登记。
7. 新增 `LayerVisibility` 键必须同时出现在 `defaultLayers`、`derivedLayers`、
   `layerLabels`、`PixiLayers`、`new Graphics()`、`clearLayer`、`drawFrame`、
   `addChild` 顺序八处。