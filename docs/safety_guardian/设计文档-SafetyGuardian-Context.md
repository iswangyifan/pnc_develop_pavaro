# 设计文档 · SafetyGuardian Context

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | Context 构建：把本帧订阅输入收成 Risk / Active 能用的世界、自车、规划与可通行空间 |
| 入口 | `ContextBuildTask`（整机三阶段的第一段） |
| 配置 | `world_model.*`、`scene_recognition.*`、`ego_region_map.*`、`prediction_obstacle_processing.*`、`free_space.*`、`ego_predicted_trajectory.*`、`ego_capability_limits.*` |
| 代码 | `modules/safety_guardian/tasks/builders/`、`tasks/stages/context_build_task.cc` |
| 下游 | [Risk](./设计文档-SafetyGuardian-Risk.md) → [Action](../../modules/safety_guardian/tasks/action/README.md) |
| 事实基线 | 2026-10-14 |
| 最近修订 | 2026-11-27：Frenet 衰减增加当前车身纵向位置门 |

代码里没有名为 contest 的模块。整机顺序是 **Context → Risk → Active**；本文写 Context。

---

## 1. 结论先行

Context **只建模型，不判风险、不选动作**。任务失败才短路；输入缺失时多数子步骤仍返回 `true`，留下「无效/空」结构给下游自己跳过。

整机：

```text
订阅 InputSnapshot
  → ContextBuildTask     建 EgoModel / WorldModel / PrimaryDriver / Freespace …
  → RiskAssessmentTask   写 Ledger / alarms / issues
  → ResponseActionTask   开盒、搜轨迹、跟踪
```

本阶段固定 8 步（短路与）：

```text
WorldModelTask
SceneRecognitionTask
PrimaryDriverModelTask
EgoRegionMapTask
PredictionObstacleProcessTask
OccProcessTask
FreeSpaceTask
EgoSafetyEnvelopeTask      // 内部只跑 EgoCapabilityLimitsTask
```

`control_permission` **不在 Context 里算**，由 `SafetyGuardian` 主循环在阶段前后更新。

下游读什么：

| 下游 | 主要读 Context 的 |
|---|---|
| 分类预警 / 预测碰撞 | `processed_prediction_obstacles`（区域、TTC、SL、是否静态） |
| OCC 碰撞 | `processed_occ_polygons` |
| 编队 | `PrimaryDriverModel.platoon` + 输入里的 LeadVehicles |
| SearchSpace 横向 | `lane_lines`、`freespace`、自车预测轨迹、能力上限 |
| 横向逃逸 AES | 同上 + 车身几何 |

---

## 2. 各步产出

### 2.1 `WorldModelTask` — 生数据进框

每帧先清空 `WorldModel`、`EgoModel`，再按 topic 超时拷贝：

| 输入 | 写入 |
|---|---|
| 定位（新鲜） | `EgoModel.state`。定位系原点在自车：`loc_x/y/heading = 0`，世界系位姿另存 |
| 底盘（新鲜） | `EgoModel.chassis`（车速、转角、EBS/EPB、挡位、是否挂挂车、质量） |
| 挂车检测 | 铰接角；挂车航向 = `loc_heading + theta`。检测缺失且已挂车时，航向跟牵引车（直行回退） |
| Prediction | `prediction_obstacles` 原始列表（含预测轨迹） |
| OCC polygons | `occ_polygons` 原始多边形 |
| em_lanes | `lane_lines`（类型字符串如 `LANE_MARK_DASHED` / `SOLID` / `CURB`） |
| 历史 | 自车历史路径、指定前车历史路径 |

结束时 `world_model.valid = true`（即使定位没来）。**不做**尺寸过滤、区域打标、静态分类。

### 2.2 `SceneRecognitionTask` — 场景上下文

读 `/map_mark_info`，填 `WorldModel.scene_context`：收费站 / 路口 / 匝道 / 隧道，各有 `UNKNOWN/APPROACH/ON/EXIT` 和距离。

主场景：状态优先级 `ON > APPROACH > EXIT > UNKNOWN`；同档时有有效距离的更近者优先；距离都无效则按类型顺序 toll → intersection → ramp → tunnel。

topic 超时、未使能、距离为负或状态越界 → `valid=false`，任务仍成功。

下游：当前分类告警不消费 `scene_context.ramp`；Active 开盒本身仍不直接读场景类型。

### 2.3 `PrimaryDriverModelTask` — 规划 / 控制 / 自车预测轨迹

清空 `PrimaryDriverModel` 后填：

- 规划行为（轨迹、跟车 id、功能模式等）
- 控制行为（新鲜才填）
- 编队行为（规划 + 新鲜的 `LeadVehicles`）
- **控制修正后的规划轨迹**（用当前位姿把规划路径拉到车上）

自车时间轨迹 `EgoModel.ego_predicted_trajectory`（主安全预测）：

| 条件 | 怎么建 |
|---|---|
| 正在跟踪避让路径 | 优先沿 followed escape + 制动约束 |
| 底盘 `hnp_work_status==3`（HNP_CONTROL）且规划路径可用 | 沿控制修正后的规划路径 + 纵向运动估计滚出时间轨迹 |
| 否则 | 按当前车速 / 滤波横摆 / 转角从车辆运动外推 |

另建 `yaw_rate_predicted_trajectory`（短时碰撞合并，conf 默认 **2.5 s**）与 `planning_ego_predicted_trajectory`（避让退出确认）。细节见 [ego_predicted_trajectory_briefing.md](../../modules/safety_guardian/docs/ego_predicted_trajectory_briefing.md)。

SearchSpace / 预测碰撞主扫掠吃 `ego_predicted_trajectory`；碰撞 Task 还会合并 yaw-rate 更早 TTC。

### 2.4 `EgoRegionMapTask` — 自车周围区域多边形

在牵引车后轴原点、+x 朝前、+y 朝左，画出前方行驶区、盲区、左右侧带/高危、横穿、切入、后方等 polygon，写入 `WorldModel.ego_region_map`。区域允许重叠。几何与默认尺寸见 EgoRegionMap 专文。

本步 **只画区域**，不给障碍物打标。

### 2.5 `PredictionObstacleProcessTask` — 障碍物可被 Risk 使用

从原始 Prediction 生成 `processed_prediction_obstacles`：

1. 长、宽必须有限且在 `(0.1, 40] m` 内；不合法的目标不进 processed，保留原始观测并写 `WorldModel.issues`。超大尺寸另写 WARNING（目标 ID、原值、允许范围），不钳成一个虚假的正常车框
2. 默认丢掉 `fusion_state==2`（仅雷达）或 `0`（未置位）且 `is_debug_obstacle!=1` 的目标；主功能目标（`is_debug==1`）即使仅雷达 / 未置位也保留。`drop_radar_only` 可配
3. **不**按 `is_debug_obstacle==2`（感知已过滤目标）单独丢弃；这类目标仍进 processed，除非被尺寸或仅雷达/未置位门挡掉
4. 富化：native 速率、历史方向拟合、`obstacle_direction_source` 写 `vx/vy`、native 速率两状态 Kalman（切向加速度）、Frenet SL、软 TTC/THW、Region Map 相交 → `obstacle.region.*`
5. History Fit / lon-CA 选型写入 `collision_prediction_*`（见碰撞轨迹来源策略）
6. 按速度 / 预测位移 + 历史静动态状态标 `is_static`

分类预警遍历的是 **processed**，不是原始列表。

**轮廓采样计算量保护（2026-11-26，L4-47342）**：富化中的
`ComputeFrontGap()` 仍按 0.5 m 采样，每条矩形边最多 80 次（四条边至多
320 次）。先用浮点数检查请求采样数有限且不超预算，再转 `int`；超限返回
`evaluated=true, valid=false`，不能把部分轮廓的结果作为有效正净距。
`FrontHardBrakeGapM()` 对此返回 NaN，不回退成中心点近似。此保护独立于入口尺寸
过滤，直接调用富化（如编队）也不会因超大边长进入巨量循环；正常尺寸和保险杠
交叠的原有采样逻辑不变。

L4-47342 原始 EM 目标 6017 的长度为 `2616123981824 m`，需要约
`5.23e12` 个采样点。原来的越界浮点转 `int` 属于 C++ 未定义行为：最小验证中
x86 得到负数而跳过循环，ARM64 编译指令则可饱和到最大正整数并进入巨量计算。
这与实车 15:23:27.638 开始的一帧未返回、后续持续调度失败高度吻合；实际实车
停留函数仍需匹配版本 ARM 复现或现场调用栈确认。上游异常尺寸来源由 EM 排查。


**航向数值防护**：公共几何函数 `geometry::NormalizeAngle` 对有限角度使用
`fmod` 归约到 `[-π, π]`，保留正负 π 边界；NaN 和正负无穷大返回 NaN。
不再循环加减 `2π`，避免巨大但有限的角度因循环次数过多或浮点减法不再改变原值而
持续占用线程。规划曲率检查与分类预警的角度转换统一复用该函数；曲率检查先分别
归一化两端角度再求差，避免有限数相减溢出。此项为异常输入数值防护，不代表
归一化后的原始航向可信，也未确认是 L4-47223 的实际触发原因。预测障碍物原始 heading 在坐标对齐、归一化之前检查：
必须有限且在 `[-2π-1e-6, 2π+1e-6] rad` 内，兼容有符号/无符号单圈表示及
浮点边界误差。这是接口未明确范围时的兼容性保护门限，不是通用角度函数的限制。
无效目标保留原始观测，不进入 processed，并写 WARNING 与
`PREDICTION_OBSTACLE_HEADING_INVALID`（ID、原值、单位 rad）。不能在通用
归一化函数中直接拒绝所有超出 `[-π, π]` 的输入（合法角度差也会超出此范围）。

**同向近并行外推衰减（L4-47189，实验）**：`history_frenet` 已成立后，
先要求当前目标前保位于自车尾部到前保之间（含边界，非扩展拟合 ROI）；
挂车几何启用且已挂车时取挂车尾部，否则取牵引车尾部。前保取朝向旋转后的
前边缘最大 x 端点。不满足时保持原预测和碰撞检测。满足后仅按拟合运动夹角
决定权重：≤5°完整、5°～10°平滑降为零、≥10°不衰减。
保持前1 s后减弱远期横向趋势；不额外检查点数、三段趋势或横向速度。
关闭开关恢复原分支，仍按原始速率沿 XY 弧长推进，不修改风险门限和
制动力度。权重、跳过原因进调试日志；真实切入/横穿整包回归待完成。
完整配置与限制见 [frenet_fit_shadow.md](../../modules/safety_guardian/docs/frenet_fit_shadow.md)。

### 2.6 `OccProcessTask` — OCC 可被碰撞与 freespace 使用

有效多边形（≥3 点、坐标有限、面积非退化）进入 `processed_occ_polygons`，记下 `occ_source_index`。速度模大于阈值（默认与 freespace 静态门槛 0.2 m/s）→ 动态，`is_static=false`。非法多边形写 issues，不进 processed。

### 2.7 `FreeSpaceTask` — 路径系静态可通行空间

沿自车预测轨迹按 s 采样。每个 s：道路左右边界（缺边界可用默认宽），再扣掉 **静态** processed 障碍物和 **静态** processed OCC。动态目标不在这里扣，留给碰撞 Task 按时间处理。

写入 `WorldModel.freespace`。SearchSpace：没数据则横向 **放行**；有数据则要有一段 interval 从中心盖到半车宽。关闭配置或没有预测轨迹 → `valid=false` 并写 issue，任务仍成功。

### 2.8 `EgoSafetyEnvelopeTask` — 能力上限

目前只转调 `EgoCapabilityLimitsTask`：按配置填最大减速度（默认 5 m/s²）、横向加速度、转角/转速、反应时间、硬刹距离。`limits.valid` 供 SearchSpace 取 `deceleration_max_mps2`。

---

## 3. 数据依赖（必须按这个顺序）

```text
WorldModel（ego + 原始障碍 + 车道）
  → Scene（可贴在 world 上，不挡后续）
  → PrimaryDriver（要 ego 位姿才能修轨迹、滚预测）
  → EgoRegionMap（要 ego + 可选规划路径画前方区）
  → PredictionProcess（要 ego、预测轨迹、region map）
  → OccProcess
  → FreeSpace（要预测轨迹 + processed 静态占用）
  → CapabilityLimits（要 ego 速度算硬刹距离）
```

不能把 Process / FreeSpace 提前到 Region Map 或自车轨迹之前。

---

## 4. 给下游的合同

Context 保证「结构在、语义干净」，不保证「有碰撞」。

| 约定 | 含义 |
|---|---|
| 原始 vs processed | Risk 碰撞/分类走 processed；debug 仍可看原始 |
| 静态标记 | freespace 只扣 `is_static`；动态 OCC/障碍留给碰撞扫掠 |
| 自车轨迹 | 有时间采样才开 AES / 预测路径碰撞；非自动驾驶时用运动外推，仍可能有轨迹 |
| 车道类型字符串 | 与 SearchSpace `LANE_MARK_DASHED` 精确匹配同源（`WorldModelTask` 的 enum 映射） |
| issues | 尺寸/OCC/freespace 问题进 `WorldModel.issues`，**不进 Ledger** |

---

## 5. 明确不做

- 不写 `RiskEvidence` / `alarms.*`。
- 不决定刹 / 让。
- 不在 Context 里做控制权限状态机。
- 不做 `InputHealthTask`（该类存在，但未挂进 `CreateDefaultTasks`）。
- 默认不把仅雷达 / reserve fusion 且非主功能目标送给分类预警；`is_debug==1` 可进 processed，但后方快速来车仍丢 `fusion_state` 2/0。
- 不把动态障碍挖出 freespace。
- 场景 `ramp` 仍写入 `scene_context`，但当前分类告警不消费；不直接驱动开盒 / 搜轨迹。

---

## 6. 代码索引

| 内容 | 路径 |
|---|---|
| 阶段入口 | `tasks/stages/context_build_task.cc` |
| 整机挂载 | `tasks/task_factory.cc`（Context → Risk → Active） |
| 世界 / 自车生数据 | `tasks/builders/world_model_task.cc` |
| 场景 | `tasks/builders/scene/scene_recognition_task.cc` |
| 规划与自车预测 | `tasks/builders/primary_driver_model_task.cc` |
| 区域图 | `tasks/builders/ego_region_map_task.cc` |
| Prediction 处理 | `tasks/builders/processing/prediction_obstacle_process_task.cc` |
| 富化 | `tasks/builders/prediction_obstacle_enrichment.cc` |
| OCC 处理 | `tasks/builders/processing/occ_process_task.cc` |
| Freespace | `tasks/builders/freespace/free_space_task.cc` |
| 能力包络 | `tasks/builders/ego_safety_envelope_task.cc` |
| 结构 | `common/world/world_model.h`、`common/ego/`、`common/scene/scene_context.h`、`common/freespace/` |
