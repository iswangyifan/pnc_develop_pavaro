# SafetyGuardian 设计文档

> **行为细节以拆分为准（本文为总览；§8 等响应细节可能滞后，以 Risk 与 Action 算法文档为准）：**  
> - Context：[设计文档-SafetyGuardian-Context.md](./设计文档-SafetyGuardian-Context.md)  
> - Risk：[设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md)  
> - Action：[tasks/action/README.md](../../modules/safety_guardian/tasks/action/README.md)、[SearchSpaceTask算法.md](../../modules/safety_guardian/docs/SearchSpaceTask算法.md)、[TrajectorySearchTask状态机.md](../../modules/safety_guardian/docs/TrajectorySearchTask状态机.md)、[TrajectorySearchTask算法.md](../../modules/safety_guardian/docs/TrajectorySearchTask算法.md)

> 文档状态：总览（细节以拆分文档为准）  
> 版本：V1.3  
> 更新日期：2026-10-14  
> 适用代码：`modules/safety_guardian/` 当前实现  
>  
> **近期口径（总览摘要，细读拆分文档）：**  
> - `GradeTtcAndDecelProximity`：升档入口 + gap/req/TTC OR；`lon_brake` τ=**0.5**、gain=**1.2**、d_s=**3/3/3/3/4/4.5**  
> - FCW `overlap_hit` 排除 \|Δh\|≥**150°**（交给逆行）；编队用 `QueryPlanningTrajectory`  
> - 后方快近 `deviation_source_mask=7`；分类 `consecutive=2`  
> - 流水线后 `SuppressSameIdClassifiedHmiAlarms`；观察员紧急确认当前 conf **关**  

> - `require_hnp_ready_to_run`：仍跑流水线，只抑制控车输出；`configured_level=ALERT_ONLY`  
> - 障碍方向 `obstacle_direction_source=fitted` + native `speed_accel` + lon-CA

## 1. 文档目的

本文说明 SafetyGuardian 的产品定位、系统边界、总体架构、核心数据模型、风险识别与响应策略、控制权限、接口、配置、诊断和验证方案，作为架构评审、功能开发、参数标定、测试验收和问题追溯的共同依据。

本文以当前代码为准。尚未完全落地的能力统一放在“限制与演进计划”中，不与当前能力混写。

## 2. 背景与目标

### 2.1 背景

主规划与主控制负责正常驾驶目标下的轨迹规划和车辆控制，但以下风险需要一个相对独立的安全副驾持续监控：

- 感知、定位、底盘、规划或控制输入缺失、超时、异常；
- 主规划轨迹不合法、画龙、持续压线；
- 自车打滑、侧翻、漂移等动力学风险；
- 规划轨迹与 Prediction 障碍物或 OCC 多边形存在碰撞风险；
- 编队跟驰距离、THW、TTC 或前车状态异常；
- 主功能无法及时消除危险，需要安全系统告警、制动或规划紧急横向逃逸轨迹。

SafetyGuardian 作为独立于主规划/主控制的安全副驾，在每个周期内构建安全上下文、识别风险、生成最小必要响应，并通过最后一道权限与能力保护后发布安全控制请求。

### 2.2 设计目标

- 独立监控：不依赖主功能主动上报风险结论，基于原始输入独立复核。
- 证据驱动：任何响应均可追溯到明确的 `RiskEvidence`。
- 最小干预：优先选择满足约束的最小动作，避免不必要的强制接管。
- 失效安全：输入、模型、轨迹或跟踪异常时，立即收紧控制权限。
- 能力约束：所有控制请求必须落在自车制动、转向和动力学能力范围内。
- 可解释：记录风险、搜索空间、轨迹、控制意图、权限拦截和 Task 耗时。
- 可回放：同一套核心算法支持在线运行、离线 CSV 回放、ebag 回放和闭环仿真。

### 2.3 非目标

SafetyGuardian 当前不负责：

- 替代主规划生成日常行驶轨迹；
- 替代主控制完成常规轨迹跟踪；
- 修复感知、定位、规划或控制模块内部故障；
- 在缺少可靠环境和车辆状态时盲目释放控制；
- 绕过配置上限、输入健康、轨迹校验或能力限幅直接释放控制权。

## 3. 系统定位与边界

SafetyGuardian 采用“自动驾驶车—主驾—安全副驾”三层建模：

| 角色 | 对应模型 | 主要职责 |
|---|---|---|
| 自动驾驶车 | `EgoModel` | 描述自车状态、底盘状态及可用控制能力 |
| 主驾 | `PrimaryDriverModel` | 描述主规划、主控制和编队行为 |
| 安全副驾 | `SafetyCoDriverModel` | 汇总风险、响应意图、权限和最终输出 |

安全副驾不直接修改主规划结果，而是以主规划轨迹为主要查询基准，结合障碍物、OCC、道路边界、freespace 和车辆能力做独立复核。最终控制能力取配置上限与输入健康上限的较低值：配置和横向前置条件均满足时可释放横向逃逸控制，否则只释放纵向制动或告警。

## 4. 总体架构

### 4.1 组件关系

```text
Localization / Chassis / VehicleBody
Planning / Control
Prediction / OCC / Lanes / ReferenceLines
LeadVehicles / TrailerDetection / MapMarkInfo
                    |
                    v
          SafetyGuardianNode（10 Hz）
                    |
             InputSnapshot
                    |
                    v
             SafetyGuardian
  +-----------------------------------------+
  | BuildFrame                              |
  | ContextBuildTask                        |
  | RiskAssessmentTask                      |
  | ResponseActionTask                      |
  | Guard 前快照                           |
  | ApplyOutputGuards                       |
  | Diagnosis / Debug                       |
  +-----------------------------------------+
                    |
                    v
      /pnc/safety_control（SafetyGuardian）
```

### 4.2 单帧生命周期

```text
BuildFrame
  -> ContextBuildTask
  -> UpdateControlPermission
  -> RiskAssessmentTask
  -> ResponseActionTask
       -> TrajectoryTrackingTask
            -> 候选 GuardianOutput
            -> EgoCapabilityLimits
  -> UpdateSafetyCoDriverActionSnapshot
  -> ApplyOutputGuards
  -> UpdateGuardianState
  -> UpdateSafetyCoDriverFinalOutput
  -> SafetyDiagnosis
  -> DebugFrame / JSONL / Web
```

核心原则是“事实、风险、动作、发布”分层：

- ContextBuild 只构建事实，不做风险仲裁；
- RiskAssessment 只生成风险证据或模型诊断，不直接发布控制；
- ResponseAction 从风险证据生成搜索空间、轨迹和控制意图；
- SafetyGuardian 顶层统一执行权限判断、来源校验、能力限幅和最终输出保护。

## 5. 核心数据模型

### 5.1 Frame

`Frame` 是 `SafetyGuardian::RunOnce` 在一次处理周期内使用的可变聚合上下文。它没有将所有业务对象平铺为直接成员，而是按“输入—事实模型—主系统模型—安全副驾模型—调试证据”组织：

| `Frame` 直接成员 | 当前职责与实际内容 |
|---|---|
| `sequence_num` / `timestamp_sec` | 本帧序号和处理时间戳 |
| `InputSnapshot` | 传入本周期的输入快照，保留各输入的接收状态和时间 |
| `InputHealth` | 观测、纵向和横向就绪状态，控制释放总开关，各方向阻塞项、原因及模型问题 |
| `WorldModel` | 原始/加工/静态/动态预测障碍物，原始/静态/动态 OCC，多车道线，自车/前车历史轨迹，`EgoRegionMap`、`FreeSpace` 和 `SceneContext` |
| `EgoModel` | 自车定位运动状态、底盘、能力边界、挂车航向/铰接角、`EgoPredictedTrajectory`（路径几何与时间采样）及模型问题 |
| `PrimaryDriverModel` | 主规划、主控制和编队行为，控制校正后的规划轨迹，自计算跟踪误差及输入可用性 |
| `SafetyCoDriverModel` | `GuardianState`、控制权限、`RiskLedger`、`ActionWorkspace`、`TrajectoryTrackingControl`、横向逃逸调试、告警，以及 guard 前动作快照和最终输出快照 |
| 调试容器 | `OccCollisionDebug`、`CollisionEventDebugList`、`TaskTraceDebugList` |

所有权关系上，`SceneContext` 是 `WorldModel` 的子对象；`RiskLedger`、`ActionWorkspace` 和 `TrajectoryTrackingControl` 都是 `SafetyCoDriverModel` 的子对象，不是 `Frame` 的并列直接成员。`ActionWorkspace` 本身只保存一个搜索空间和一个最终选中轨迹。

每次 `RunOnce` 都在栈上创建新的 `Frame`。`Frame::Init` 注入序号、时间戳和输入快照，并清空其余事实、模型、风险、动作和调试数据。一次处理成功后，完整结果会复制到 `SafetyGuardian::last_frame_`，供在线 JSONL 调试和离线回放读取。

跨帧算法状态不通过复用当前 `Frame` 维持，而是保存在长生命周期的 Task、检查器、历史轨迹跟踪器、运动估计器、障碍物滤波器、横向跟踪器和 `ControlPermissionStateMachine` 中；`SafetyInternal` 当前只保存序号计数、Guardian 状态和配置。

### 5.2 RiskEvidence 与 RiskLedger

> 字段与合票以 [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) §3 为准。

风险统一表示为 `RiskEvidence`，关键字段包括：

- 身份：`evidence_id`、`evidence_key`；
- 分类：`type`、`severity`；细节在 `details` variant（碰撞 / 近距 / 规划 / 动力学）；
- 约束：`suggested_action`（禁轴合票）；可选 `upgraded_by_observer_emergency`；
- 解释：`reason`。

风险等级定义：

| 等级 | 语义 | 当前响应 |
|---|---|---|
| `NONE` | 未识别到需要记录的风险 | 观察 |
| `WARNING` | 需要提示或持续监控，但未达到控制介入条件 | 告警，不启动轨迹搜索 |
| `IMMINENT` | 风险迫近，需要立即搜索安全响应 | 制动/横向搜索（当帧 ACTIVE） |
| `CRITICAL` | 同一条链上更紧 | 同 IMMINENT，排序优先 |

主风险 / primary 选择以 Risk.md §8 与 Search FSM 为准（障碍 IMM+ 可开盒；`FRONT_BLIND_ZONE` 不当 primary）。

### 5.3 ActionWorkspace

`ActionWorkspace` 只维护两个对象：

- `TrajectorySearchSpace`：是否搜索、仅刹车/小刹、本车道左右、旁车道左右、两套横移范围、减速度范围、时域、清距和搜索预算；
- `SelectedTrajectory`：第一条满足当前检查条件的最小动作轨迹，或最大制动兜底轨迹。

不引入额外的候选动作、评估结果和仲裁对象，避免多套身份体系并存。

### 5.4 身份与追溯关系

```text
RiskEvidence.evidence_id
  -> TrajectorySearchSpace.primary_evidence_id
  -> SelectedTrajectory.evidence_ids[]
  -> GuardianOutput.primary_risk_evidence_id

SelectedTrajectory.trajectory_id
  -> GuardianOutput.selected_trajectory_id
  -> SafetyCoDriverModel.selected_trajectory_id
```

轨迹 ID 和证据 ID 用于 Debug、诊断和问题追溯，不再作为控制能力释放的额外闸门。最终是否释放由配置上限、输入健康判断和当前控制权限决定。

## 6. ContextBuild：安全上下文构建

ContextBuildTask 只负责把输入事实整理成统一上下文和能力模型，不直接产生风险动作。Pipeline 固定串行执行，前一步产物可被后一步读取；任一步返回失败时，当前 Stage 立即终止，由上层进入本周期的安全降级流程。

![ContextBuildTask Pipeline](./images/context_build_pipeline.png)

### 6.1 Pipeline 总览

| 顺序 | Task | 产物 |
|---|---|---|
| 1 | `WorldModelTask` | 自车、底盘、规划轨迹、障碍物、OCC 和车道线基础模型 |
| 2 | `SceneRecognitionTask` | 收费站、路口、匝道、隧道场景上下文 |
| 3 | `PredictionObstacleProcessTask` | Prediction 障碍物清洗及静/动态分类 |
| 4 | `OccProcessTask` | OCC 多边形清洗及静/动态分类 |
| 5 | `FreeSpaceTask` | 沿规划轨迹的可行横向区间 |
| 6 | `PrimaryDriverModelTask` | 主规划、主控制和编队行为摘要 |
| 7 | `EgoSafetyEnvelopeTask` | 自车制动、横向加速度、转角和转角速度能力边界 |

### 6.2 WorldModelTask：输入事实统一建模

**输入**：Localization、Chassis、Planning、Control、Prediction、OCC、EM Lanes、Trailer 和 Platoon 等快照。

**算法**：

1. 按各 topic 的超时阈值判断输入是否存在、时间戳是否有效以及是否新鲜；
2. 将定位和底盘信号转换成 `EgoModel`，统一车速、姿态、加速度、转角及车辆故障状态；
3. 保存原始规划轨迹，并根据当前控制横向/航向误差生成控制误差修正轨迹；后续风险查询优先使用修正轨迹；
4. Prediction 与 OCC 分开建模，保留各自 source ID、几何和运动信息，避免来源语义混淆；
5. 车道线优先使用有效输入，可由 EM lanes 或 planning reference lines 构建；
6. 挂车连接时保存挂车姿态，并保留规划轨迹中的 `theta_sub`，供牵引车+挂车联合碰撞查询使用；
7. 缺失、过期或非法输入记录为基础 issue/有效位，不在本步骤直接推导风险等级。

**输出**：`WorldModel`、`EgoModel` 基础事实、原始/修正规划轨迹和各输入健康状态。

### 6.3 SceneRecognitionTask：道路场景识别

**输入**：MapMark 及自车位置。

**算法**：

1. 校验 MapMark 新鲜度、场景类型、状态和距离是否合法；
2. 分别构建收费站、路口、匝道和隧道候选场景；
3. 场景状态优先级为 `ON > APPROACH > EXIT > UNKNOWN`；
4. 同优先级选择距离自车最近的有效场景，距离相同再按稳定类型顺序决策，避免输出抖动。

**输出**：统一 `SceneContext`。输入不可用时保留无效状态，后续横向能力判断不会把未知场景当作安全场景。

### 6.4 PredictionObstacleProcessTask：Prediction 障碍物清洗

**输入**：WorldModel 中的 Prediction 障碍物及其预测轨迹。

**算法**：

1. 过滤长度、宽度非法的目标，并记录对应 issue；
2. 当 `drop_radar_only` 开启时，丢掉 `fusion_state==2`（仅雷达）或 `0`（未置位）且 `is_debug_obstacle!=1` 的目标；raw 列表保留。主功能目标（`==1`）即使仅雷达 / 未置位也进入 processed；`is_debug_obstacle==2` 不单独作为丢弃条件；
3. 保留有效目标的 ID、轮廓、速度和预测轨迹；
4. 同时参考当前速度和预测时间段内的位移，将目标分类为静态或动态。

**输出**：清洗并分类后的 Prediction 障碍物集合。

### 6.5 OccProcessTask：OCC 多边形清洗

**输入**：OCC 多边形、速度和加速度信息。

**算法**：

1. 要求多边形至少包含 3 个点，所有坐标有限，且面积未退化；
2. 保留原始 OCC source index，保证风险证据能够追溯到输入对象；
3. 根据速度模长与配置阈值区分动态 OCC 和静态 OCC；
4. 动态目标保留速度/加速度，供 RiskAssessment 按时间外推占用区域。

**输出**：静态和动态 OCC 多边形集合。

### 6.6 FreeSpaceTask：沿规划轨迹构建自由空间

**输入**：规划轨迹、左右道路边界和静态 Prediction/OCC 障碍物。

**算法**：

1. 沿规划轨迹按纵向距离 `s` 采样；
2. 将左右道路边界投影到每个采样点的 SL 横向坐标，形成道路可用区间；
3. 将静态障碍物投影成一个或多个 blocked interval；
4. 对道路区间减去 blocked intervals，得到有序 free intervals；
5. 计算最宽自由区间、中心线是否被阻塞以及最近阻塞距离，供横向逃逸搜索快速查询。

缺少可靠道路边界时不凭空构造可行空间；当前配置 `use_default_boundary_when_missing=false`，对应采样点保持无效，后续关闭依赖该区域的横向能力。

**输出**：按 `s` 索引的 `FreeSpace` samples。

### 6.7 PrimaryDriverModelTask：主系统行为摘要

该任务把分散事实汇总为后续诊断使用的 `PrimaryDriverModel`：

- Planning：当前场景、轨迹、是否重规划、estop 和规划行为状态；
- Control：在控制消息新鲜时保存指令、跟踪误差和求解状态；
- Platoon：编队模式、目标/前车、THW、距离和同车道关系；
- 只记录主系统“做了什么”，不在此处决定 SafetyGuardian “应该做什么”。

### 6.8 EgoSafetyEnvelopeTask：自车能力包络

该任务内部由 `EgoCapabilityLimitsTask` 计算当前周期真实可用的物理能力：

1. 从有效底盘/定位状态选择自车速度；
2. 结合车辆配置和当前状态得到最大制动减速度、最大横向加速度、最大转角和最大转角速度；
3. 计算硬停止距离：

```text
hard_stop_distance = d_min + v × t_reaction + v² / (2 × a_max_brake)
```

4. 将能力值回填 `EgoModel` 和 `EgoCapabilityLimits`。ResponseAction 只能在该包络内搜索，不能因为风险等级高而突破车辆能力上限。

**输出**：`EgoCapabilityLimits`。能力输入不可用时标记为无效，后续权限判断关闭对应控制能力。

## 7. RiskAssessment：风险识别

RiskAssessmentTask 串行跑规划/动力学/碰撞/编队；碰撞内含 **Prediction + OCC + ClassifiedRiskTask（7 路 HMI）**。随后可选 **观察员紧急确认**，再 `FillSuggestedAction` 与 `alarm_hold_`。issue 用于诊断；只有进入 `RiskLedger` 且被响应阶段选择的 Evidence 才可能触发控制。

![RiskAssessmentTask Pipeline](./images/risk_assessment_pipeline.png)

### 7.1 Pipeline 总览

| 顺序 | Pipeline step | 内部算法 | 主要输出 |
|---|---|---|---|
| 1 | `PlanningRiskTask` | 轨迹合法性 + 规划监控（画龙/压线/偏离等） | issues + `EGO_*` 账本 / HMI |
| 2 | `DynamicsMonitorTask` | 湿滑、侧翻、漂移、制动力 | issues + `EGO_*` 账本 |
| 3 | `CollisionRiskTask` | Prediction/`collision_info` → OCC → **ClassifiedRiskTask（7 路）** → 同 ID HMI 后处理 | `collision_info` + 分类账本/灯；Pred/OCC **不直接**写分类账本 |
| 4 | `PlatoonSafetyTask` | lead 路径重叠 FCW | `front_veh_collision_warn` + `PLATOON_LEAD_FCW` |
| 后 | `ObserverEmergencyConfirm`（可选） | 双闪上升沿 WARNING→IMMINENT | `upgraded_by_observer_emergency` |
| 后 | `FillSuggestedAction` / `alarm_hold_` | 禁轴 / HMI 最短保持 1.5 s | — |

任一步失败 Pipeline 立即停止。

### 7.2 PlanningRiskTask：主规划诊断

#### 7.2.1 PlanningTrajectorySanityTask

出口：`alarms.trajectory_sanity_warn`（**A ∨ C ∨ D**）；账本 `EGO_TRAJECTORY_SANITY`。对外仍受整机 `require_hnp_ready_to_run`。专属走查见 `modules/safety_guardian/tasks/risk/planning/规划轨迹合理性预警_代码走查.md`。jsonl 顶层键 `trajectory_sanity`（channel：`input` / `geometry` / `lead_follow`）。

- **A 输入层**：仅 `HNP_CONTROL(=3)` 且进控满 **3 s** 后判定；超时 / 无 message / 无 behavior 需连续 **N** 帧（默认 2）才亮灯。非 HNP 或宽限期内不判 A。
- **B 规划自报**：已删除（不再镜像 `estop` / `collision_risk`）。
- **C 轨迹质量（最小集）**：空/点数过少；点含非有限值；相邻 `relative_time` / `s` 非单调。已去掉 `|a|`/`|κ|` 超阈、`v` 越界、gap、horizon 亮灯。
- **D 编队跟随/领航不一致**：仅 `ipts_function_mode==2`（编队跟随，不含 mode 3）且有效 `follow_vehicle_id` 且有 `lead_reference_line`；规划点投影到领航参考线，采样窗内 `max_|l|` 超阈连续帧 → 亮灯。抑制：① `ResolveDeviationSide`（`lead_follow_deviation_source_mask` 默认 **3**=signal|lead，**不含 path/lane**）及释放后 `lead_follow_deviation_suppress_hold_sec`（默认 **2 s**）；② `HardSteeringSuppressed`（安全横向 `steering_isvalid` 刷新，释放后 `safety_steering_suppress_hold_sec`，默认 **2 s**）。

#### 7.2.2 PlanningMonitorTask

- 规划画龙：三路径 OR — **A** 振荡（航向 / 横向 / 角点，不含横摆）/ **B** corner_mag∧yaw_mag（\|yaw\| mag，同号≤1.5s）/ **C** 单次大摆；单独 mag 不报；急弯/调头（峰\|κ\|>`sway_type_b_curve_kappa_on`**0.03** 或保持 `sway_curve_suppress_hold_sec`**2 s**）禁 B+C；成对窗 **6 s**（半周期≥**0.4 s**）/ 总窗 **14 s**；变道/转向灯/path 残差只抑 B/C（A 持续；原始 planning 路径；**不含领航**）；须 `v_ego > min_ego_speed_mps`（**1 m/s**）；二级升级现网 **`sway_upgrade_enabled=false`**；不开盒。
- 急打转向：手轮残差/转速 OR；意图全抑制 + 同上 κ 门；另受 `HardSteeringSuppressed`（安全横向 latch）与画龙报警期抑灯。
- 持续压线：检查规划轨迹与车道边界关系，通过时序累计确认异常。底盘 `ipts_function_mode_req == TRAJ_FOLLOW(2)` 时跳过（`planning_monitor.skip_crosslane_in_follow_mode`，对齐 safety_monitor 跟车模式不判断）。

当前这些检查写入 `PrimaryDriverModel.issues` 与 Risk Ledger，并点对应 HMI 通道（画龙一级 `ego_sway_warn`、二级 `ego_sway_brake`）。不直接开盒控车。

### 7.3 DynamicsMonitorTask：自车动力学诊断

四路仅 WARNING、不禁轴。详细走查见 `modules/safety_guardian/tasks/risk/dynamics/*_代码走查.md`。

| 子算法 | 输入与计算 | 时序判定 | 输出 |
|---|---|---|---|
| `SlipperyRoadCheck` | `|slip|`（含驱动空转）；四轮 OR；高速雨刮仅降门限 | 默认 10%/>3 帧；雨刮 30 s 后 7%/>2 帧 | `SLIPPERY_ROAD`；外发 OR→`ego_rollover_warn` |
| `VehicleRolloverCheck` | LTR=`2·ay·h/(T·g)`；h 随质量 1.878～2.08 插值 | \|LTR\|>0.4 且 v/ω 门，连续 ≥2 帧 | `VEHICLE_ROLLOVER` + `ego_rollover_warn` |
| `VehicleDriftingCheck` | 自行车 yaw_ref（rad/`steer_ratio`）；排除不足转向 | v>15 kph、\|ay\|>4、舵速≤2 rad/s、\|yaw_err\|>0.6，>1.5 s | `VEHICLE_DRIFTING`；外发 OR→`ego_rollover_warn` |
| `InsufficientBrakingCheck` | A：a_cmd vs **定位纵向 ax**；C：仅 `(control_clamped−ebs)/control_clamped>ratio`（默认 **0.30**；任一侧质量≤0 skip；超阈后 `mass_diff_alarm_interval_sec`**30 s** 再报一次）；D：ebs_fault | A∨C∨D（A 持续窗；C 持续+冷却；D 当帧） | `INSUFFICIENT_BRAKING_CAPACITY` + `ego_inssufficient_braking_warn` |

这些算法使用“门限 + 连续计数/持续时间”，避免单点毛刺触发。结果写入 `EgoModel.issues` 与 Risk Ledger，不直接产生控制动作。

### 7.4 CollisionRiskTask：Prediction 与 OCC 碰撞风险

CollisionRiskTask 内部先执行 `PredictionObstacleCollisionTask`，再执行 `OccCollisionTask`。两类来源分别保留证据，避免 OCC 区域与可识别目标被错误合并。

#### 7.4.1 PredictionObstacleCollisionTask

Prediction 检查同时覆盖静态目标和动态目标：

- 静态目标：沿自车规划轨迹生成车辆扫掠体，计算与目标轮廓的重叠和最小清距；
- 动态目标：在统一时间轴上插值自车轨迹和目标预测轨迹，逐时刻进行同步几何查询；
- 车体模型同时包含本体和安全 buffer；挂车连接且 `theta_sub` 有效时，牵引车与挂车分别参与查询；
- 根据本体重叠、buffer 命中、轮廓距离和 TTC，按配置阈值评定 `WARNING/IMMINENT/CRITICAL`；
- 证据记录目标 ID、方向、TTC、最小距离、命中时间和判定原因。

#### 7.4.2 OccCollisionTask

OCC 检查基于多边形占用与规划轨迹扫掠区域：

- 静态 OCC 查询规划轨迹扫掠占用；
- 动态 OCC 根据速度、加速度外推多边形，并在统一时间步长上同步检查；
- 区分 `BODY_OVERLAP`、`BUFFER` 和 `STOP_CORRIDOR` 三类命中；
- 风险等级由实际重叠、距离阈值和时序信息共同确定。

#### 7.4.3 证据归一化

- 每个来源选择最紧急、最确定的证据写入 `RiskLedger`；
- 已经发生的本体重叠除 RiskEvidence 外还写入 `CollisionEvent`，用于区分“预测风险”和“已碰撞事实”；
- `evidence_id` 贯穿搜索空间、选中轨迹和最终输出，仅用于追溯，不作为额外能力释放闸门。

### 7.5 PlatoonSafetyTask：编队 lead → 前车 FCW

与 OD 前车告警 **同 HMI 通道**，目标来自 lead topic；命中为 **`QueryPlanningTrajectory()`（控制修正规划轨迹）× lead 车身重叠**（**不用** coasting `ego_predicted_trajectory`）。同向门控对 WARNING / IMMINENT / CRITICAL 都生效，且排在路径碰撞之前。WARNING = 路径命中或 bumper 近距。IMM/CRIT 与前车 / 前 VRU / 逆行共用 `GradeTtcAndDecelProximity`：须过升档入口后，gap / `req` / TTC 三者 OR。

**选车与门控**

- 自车车速须 **> `platoon.min_ego_speed_mps`**（**0.2 m/s**），停车 / 蠕行不报；
- lead topic 超时则退出；
- 同向航向差 ≤ `platoon.same_direction_heading_deg`（**60°**），对向不报；
- 有位置：`x>0` 且 `|y|≤2.5m` 才评估；
- 无位置：用 `planning.front_bumper_distance_m`；
- `require_follow_ipts_mode`：当前 conf **false**（放宽）；`true` 时 IPTS∈{2,3} 且 follow id 匹配。

**命中与外发（conf 默认）**

```text
same_dir = |heading_diff| ≤ 60°
raw_hit = same_dir AND (
            QueryPlanningTrajectory 在 warning_ttc_sec=3.5s 内与 lead body-overlap
            OR bumper gap ∈ [0, warning_longitudinal_distance_m=2.0) )
连续 consecutive_frames=2 帧 → latch
WARNING  = raw_hit 但未达 IMM/CRIT
IMMINENT = 过 Grade 入口后：gap < 1.0×d_s OR req ≥ 3.0 OR TTC ≤ 2.5
CRITICAL = 过 Grade 入口后：gap < 0.5×d_s OR req ≥ 5.0 OR TTC ≤ 1.5
（hard_brake_distance_m=40；lon_brake.response_time=0.5 / gain=1.2）
```

- HMI：`front_veh_collision_warn` + `front_warn`（OR 置位，不清本帧 OD-FCW）；
- 账本：`PLATOON_LEAD_FCW`；
- 规划已横向绕开 lead → 无重叠 → 不告警；无规划时域轨迹 → 不评估；
- 日志：激活 `AINFO platoon lead FCW: ...`，空闲 DEBUG。

`source=PLATOON` 产出已下线。FCW / 前 VRU / 逆行 / 编队共用同一把 `GradeTtcAndDecelProximity` 尺子（入口 + OR）。

## 8. ResponseAction：风险响应

ResponseActionTask 将“风险证据”转换为“能力受限的控制候选”。Pipeline 内先选证据和搜索空间，再寻找最小可行动作，最后直接生成可执行的候选 `GuardianOutput`；Pipeline 完成后仍须经过顶层 `ApplyOutputGuards` 权限闸门。

![ResponseActionTask Pipeline](./images/response_action_pipeline.png)

### 8.1 Pipeline 总览

| 顺序 | Task | 核心职责 | 输出 |
|---|---|---|---|
| 1 | `SearchSpaceTask` | 选择主风险证据，确定允许搜索的动作维度和能力边界 | `TrajectorySearchSpace` |
| 2 | `TrajectorySearchTask` | 按最小动作优先搜索制动或横向逃逸轨迹 | `SelectedTrajectory` |
| 3 | `TrajectoryTrackingTask` | 将选中轨迹直接转换为受能力限制的控制候选 | 候选 `GuardianOutput` |

### 8.2 SearchSpaceTask

**步骤一：证据选择。** 从 `RiskLedger` 选择 IMMINENT/CRITICAL 的障碍类主证据（排除后向、前盲区）。没有可用证据时搜索空间保持 invalid。

**步骤二：一个统一动作盒。** 本车道左/右、旁车道左/右、仅刹车、以及横向叠小刹。账本打开档位，账本+world 抑制：

- 本车道：标线剩余宽度（不要求虚线/邻道），对标 LOCP
- 旁车道：虚线、邻道、占用，对标 eAES
- 仅刹车：纵向权限；后向 WARNING 在前方 IMM+ 时不否决
- 挤压/侧向 VRU 禁命中侧的本车道和旁车道

### 8.3 TrajectorySearchTask

在同一个盒子里按固定顺序取第一条可行：

1. 本车道躲
2. 本车道躲 + 小刹
3. 刹得住才仅刹车
4. 刹不住才旁车道（可叠小刹）
5. 旁车道也没有再紧急刹

所需减速度只用于第 3 档。横向几何仍做清距/动力学/挂车校验。无解时若 `allow_brake` 则输出 `EMERGENCY_BRAKE`。

### 8.4 TrajectoryTrackingTask

#### 8.4.1 候选控制生成

`TrajectoryTrackingTask` 根据 `SelectedTrajectory.type` 直接填充候选 `GuardianOutput`：

| 选中轨迹类型 | 候选控制输出 |
|---|---|
| `WARNING` | 不生成制动或转向请求，仅保留风险和告警状态 |
| `BRAKE` | `decelerate_isvalid=true`，输出选中的制动减速度 |
| `EMERGENCY_BRAKE` | `decelerate_isvalid=true`，输出最大允许制动 |
| `LATERAL_LEFT/RIGHT` 且跟踪成功 | 同时输出必要制动、方向盘转角和转角速度 |
| `LATERAL_LEFT/RIGHT` 但跟踪失败 | 撤销转向请求，退化为最大允许制动 |

#### 8.4.2 横向执行条件检查

Prediction/OCC 碰撞、道路空间、轨迹动力学和挂车扫掠已由 `TrajectorySearchTask` 在搜索阶段完成，`TrajectoryTrackingTask` 不再使用同一帧数据重复执行完整复核。跟踪阶段只检查生成当前方向盘请求所必需的条件：

- `SelectedTrajectory` 有效且至少包含两个轨迹点；
- 当前自车定位有效；
- 转向系统无故障；
- 横向误差 CTE 和航向误差未超过跟踪上限。

任一执行条件不满足，立即撤销横向请求并退化为最大允许制动。当前轨迹每帧重新搜索并立即跟踪，因此不再设置跨帧轨迹新鲜度和过期时间门槛。

#### 8.4.3 LateralTracker

横向跟踪使用速度相关的前视距离和 Pure Pursuit（纯追踪）几何控制。其核心思想是：在待跟踪轨迹上选取一个车辆前方的预瞄点，并假设车辆以当前姿态为切线，沿一段圆弧驶向该点。通过求解这段圆弧的曲率，可得到前轮转角和方向盘请求。

##### 8.4.3.1 符号与预瞄点选取

| 符号 | 含义 |
|---|---|
| `B = (x, y)` | 当前自车跟踪参考点；几何模型中视为后轴中心 |
| `theta` | 当前自车航向角 |
| `G = (gx, gy)` | 轨迹上的预瞄点 |
| `Ld_cmd` | 根据车速计算的目标前视距离 |
| `ld` | `B` 到实际预瞄点 `G` 的直线距离 |
| `alpha` | 车身纵轴与 `B -> G` 连线的夹角 |
| `e_ld` | 预瞄点在车辆局部坐标系中的横向偏差 |
| `R` / `kappa_pp` | 追踪圆弧的有符号转弯半径 / 曲率，`kappa_pp = 1 / R` |
| `L` | 牵引车轴距 |
| `delta_f` / `delta_sw` | 前轮转角 / 方向盘转角 |
| `i_s` | 转向系统传动比（steering ratio） |

首先将非负车速 `v` 映射为前视距离：

$$
L_d^{\mathrm{cmd}}
= \operatorname{clamp}\!\left(
L_{\min}+\max(0,v)\max(0,T_{\mathrm{lookahead}}),
L_{\min},L_{\max}
\right)
$$

实现先找出距自车最近的轨迹点，再从该点沿轨迹向前累加弧长，选取累计弧长第一次不小于 `Ld_cmd` 的离散点作为 `G`。由于轨迹存在曲率且未对离散点插值，曲率计算使用的实际直线距离为：

$$
l_d=\sqrt{(g_x-x)^2+(g_y-y)^2}
$$

因此 `ld` 通常与 `Ld_cmd` 接近，但两者不一定严格相等。

##### 8.4.3.2 Pure Pursuit 几何原理

预瞄点在世界坐标系中的方位角与自车航向角之差为：

$$
\begin{aligned}
\beta &= \operatorname{atan2}(g_y-y,\,g_x-x),\\
\alpha &= \operatorname{NormalizeAngle}(\beta-\theta).
\end{aligned}
$$

在车辆局部坐标系中，预瞄点可写为：

$$
{}^{B}\mathbf{p}_G=
\begin{bmatrix}
l_d\cos\alpha\\
l_d\sin\alpha
\end{bmatrix}
$$

设追踪圆弧在 `B` 点与车身纵轴相切，圆心在车辆横向轴上，且该圆经过 `G`。将 `G_local` 代入圆方程，可得：

$$
\begin{aligned}
(l_d\cos\alpha)^2+(l_d\sin\alpha-R)^2 &= R^2,\\
l_d^2-2Rl_d\sin\alpha &= 0,\\
\frac{1}{R} &= \frac{2\sin\alpha}{l_d}.
\end{aligned}
$$

因此 Pure Pursuit 目标曲率为：

$$
\boxed{\kappa_{\mathrm{pp}}=\frac{1}{R}
=\frac{2\sin\alpha}{l_d}}
$$

又因为预瞄点的局部横向偏差满足：

$$
e_{l_d}=l_d\sin\alpha
$$

所以曲率和前轮转角也可直接写成横向偏差的函数：

$$
\boxed{
\kappa_{\mathrm{pp}}=\frac{2e_{l_d}}{l_d^2},\qquad
\delta_{f,\mathrm{pp}}
=\arctan\!\left(\frac{2Le_{l_d}}{l_d^2}\right)
}
$$

对给定的 `ld` 而言，Pure Pursuit 可以看作对预瞄点横向偏差 `e_ld` 的比例控制，其曲率增益为 `2 / ld²`。前视距离越小，跟踪响应越灵敏；前视距离越大，转向越平滑，但横向收敛会更慢。

在本工程坐标约定下，预瞄点在车辆左侧时 `alpha > 0` 且 `kappa_pp > 0`，产生左转请求；在右侧时符号相反。当 `alpha = 0` 时曲率为零，车辆保持直行。

##### 8.4.3.3 由曲率计算转向请求

根据运动学自行车模型，前轮转角与车辆曲率的关系为：

$$
\kappa=\frac{\tan\delta_f}{L}
$$

代入 Pure Pursuit 曲率后得到：

$$
\begin{aligned}
\delta_{f,\mathrm{pp}}
&=\arctan(L\kappa_{\mathrm{pp}})\\
&=\arctan\!\left(\frac{2L\sin\alpha}{l_d}\right),\\[4pt]
\delta_{\mathrm{sw,pp}}^{\circ}
&=\delta_{f,\mathrm{pp}}\,i_s\frac{180}{\pi}.
\end{aligned}
$$

轨迹生成阶段已为每个轨迹点给出方向盘前馈角 `delta_ff`。跟踪器用配置增益 `g` 将前馈角和 Pure Pursuit 角加权合成：

$$
\begin{aligned}
\delta_{\mathrm{fb}}
&=g\left(\delta_{\mathrm{sw,pp}}^{\circ}-\delta_{\mathrm{ff}}\right),
\qquad 0\le g\le 1,\\
\delta_{\mathrm{req}}
&=\delta_{\mathrm{ff}}+\delta_{\mathrm{fb}}\\
&=(1-g)\delta_{\mathrm{ff}}
+g\delta_{\mathrm{sw,pp}}^{\circ}.
\end{aligned}
$$

`g = 0` 时完全采用轨迹前馈，`g = 1` 时完全采用 Pure Pursuit 计算值。当前配置默认 `g = 0.7`。

##### 8.4.3.4 跟踪误差门控与转向限幅

跟踪器以最近轨迹点 `(xn, yn, theta_n)` 计算有符号横向误差和航向误差：

$$
\begin{aligned}
e_{\mathrm{cte}}
&=-\sin\theta_n(x-x_n)+\cos\theta_n(y-y_n),\\
e_{\theta}
&=\operatorname{NormalizeAngle}(\theta_n-\theta).
\end{aligned}
$$

需要注意，当前实现中 `e_cte` 和 `e_theta` 不直接进入转角公式，而是作为执行安全门控。任一误差绝对值超过配置上限时，本次横向跟踪失效并退化为制动。

合成后的方向盘请求依次经过绝对转角和转角速度限幅：

$$
\delta_{\mathrm{abs}}
=\operatorname{clamp}
(\delta_{\mathrm{req}},-\delta_{\max},\delta_{\max})
$$

$$
\begin{aligned}
\Delta_{\max}&=\omega_{\max}\Delta t,\\
\delta_{\mathrm{cmd}}
&=\operatorname{clamp}\!\left(
\delta_{\mathrm{abs}},
\delta_{\mathrm{prev}}-\Delta_{\max},
\delta_{\mathrm{prev}}+\Delta_{\max}
\right).
\end{aligned}
$$

其中 `delta_max` 和 `omega_max` 均来自 `EgoCapabilityLimits`。经过上述几何跟踪、误差门控和能力限幅后，即使搜索轨迹满足几何约束，实际执行命令仍不会越过当前车辆能力。

### 8.5 与 ApplyOutputGuards 的职责边界

TrajectoryTrackingTask 输出的是能力受限的候选结果，`ApplyOutputGuards` 只负责最终权限裁剪：

- 根据 `released_level` 撤销未释放的纵向或横向字段；
- `ALERT_ONLY` 只保留告警，`LONGITUDINAL_BRAKE` 撤销横向请求；
- 不重新做轨迹搜索，不要求再做一套证据—轨迹—输出一致性判定；
- ID 链保留用于 Debug 和追溯，但不作为控制放行条件。

## 9. 控制权限与最终输出保护

### 9.1 权限等级

| 权限 | 含义 |
|---|---|
| `ALERT_ONLY` | 只允许告警，不允许制动或转向 |
| `LONGITUDINAL_BRAKE` | 允许纵向制动，不允许横向控制 |
| `LONGITUDINAL_LATERAL` | 允许纵向制动和横向控制 |

当前工程 conf 默认 `control_permission.configured_level = ALERT_ONLY`；`stage.response_action.enabled = false`。HNP 未就绪时流水线仍跑，只抑制控车输出（`hnp_output_suppressed`）。

### 9.2 权限前置条件

纵向制动至少要求：

- 定位和底盘有效且新鲜；
- Planning 和 Control 有效且新鲜；
- EBS 无故障；
- 自车制动能力模型有效。

横向能力在纵向条件基础上还要求：

- 转角与转角速度反馈有效；
- 转向系统无故障；
- 车道或参考线几何有效；
- 挂车连接时，挂车姿态输入有效。

### 9.3 状态机策略

- 权限降级立即生效；
- 权限恢复必须满足连续稳定时间，默认 1.0 s；
- 恢复逐级进行：`ALERT_ONLY -> LONGITUDINAL_BRAKE -> LONGITUDINAL_LATERAL`；
- 仿真时间回退时重置为 `ALERT_ONLY`；
- `released_level` 等于状态机当前 `effective_level`，不再额外压低横向能力。

### 9.4 最终发布闸门

`TrajectoryTrackingTask` 和 `ApplyOutputGuards()` 的责任固定为：

1. `TrajectoryTrackingTask` 先清空候选控制字段；
2. 根据当前选中轨迹直接生成候选控制输出；
3. 按自车能力执行制动、转角和转角速度限幅；
4. `SafetyGuardian` 保存 guard 前输出快照；
5. `ApplyOutputGuards()` 根据最终释放权限撤销未获许可的制动或转向；
6. 记录 guard 原因和 guard 后最终输出快照。

该设计保证任何 Task 都不能绕过顶层保护直接向外释放控制。

## 10. Guardian 状态

当前最终状态按输出结果归纳：

| 状态 | 当前进入条件 |
|---|---|
| `OBSERVE` | 无风险、无控制请求 |
| `WARN` | 存在风险但最终无控制请求 |
| `OVERRIDE` | 最终存在制动或转向控制请求 |

`REQUEST_MAIN_FUNCTION`、`CONSTRAIN`、`RECOVER`、`FAILSAFE` 已在枚举中预留，但当前顶层状态归纳逻辑尚未完整使用这些状态。`TrajectoryTrackingTask` 写入的临时 `FAILSAFE` 可能在顶层状态归纳时被覆盖，需要在后续状态机设计中统一。

## 11. 输入输出接口

### 11.1 调度

- Pavaro 组件：`SafetyGuardianNode`；
- module：`module/safety_guardian.module`；
- 动态库：`libsafety_guardian_component.so`；
- executor group：`safety_guardian`；
- 运行频率：10 Hz（100 ms timer）；
- 仿真回放使用 sim time，避免 wall time 与 bag 时间戳混用导致输入误判超时。

### 11.2 输入 Topic

| Topic | 用途 |
|---|---|
| `/localization/output` | 自车位置、姿态、速度、加速度和横摆角速度 |
| `/data_interface/chassis/chassis_info` | 车速、转角、轮速、故障、挡位和挂车连接状态 |
| `/data_interface/chassis/vehicle_body` | 车身状态 |
| `/pnc/planning` | 主规划轨迹、行为、编队和 estop 信息 |
| `/pnc/control` | 主控制请求及有效位 |
| `/perception/em/prediction` | Prediction 障碍物及预测轨迹 |
| `/perception/em/occ_polygons` | OCC 障碍物多边形 |
| `/perception/em/lanes` | 感知车道线和道路边界 |
| `/pnc/ref_lines` | Planning 参考线 |
| `/perception/em/predictionleadervehicle` | 编队前车信息 |
| `/perception/em/inner/lidar_trailer_detection` | 本车挂车姿态 |
| `/v2v/perception/em/inner/lidar_trailer_detection` | V2V 挂车姿态 |
| `/map_mark_info` | 收费站、路口、匝道和隧道场景标记 |

### 11.3 输出 Topic

SafetyGuardian 后续不再使用旧的 `safety_msgs::msg::SafetyOutput`。输出 Topic 继续使用 `/pnc/safety_control`，消息类型迁移为：

```text
safety_guardian_msgs::msg::SafetyGuardian
```

接口定义位于：

```text
~/deepway_platoon/asw/interface/modules/interface_msgs/
  safety_guardian_msgs/proto/SafetyGuardian.proto
  safety_guardian_msgs/proto/SafetyGuardianDebug.proto
```

#### 11.3.1 顶层消息结构

| 字段 | 类型 | SafetyGuardian 映射语义 |
|---|---|---|
| `common_header` | `common_msgs::msg::Header` | 消息时间戳、序列及模块信息；时间应与本周期计算快照一致 |
| `ego_predicted_trajectory` | `EgoPredictedTrajectory` | Planning 路径几何与 SafetyGuardian 生成的自车时序预测样本 |
| `safety_trajectory` | `common_msgs::msg::Trajectory` | ResponseAction 最终选中的安全轨迹；无有效轨迹时不填充 |
| `control` | `ControlOutput` | 经过能力限幅和 `ApplyOutputGuards` 后允许发布的最终控制请求 |
| `alarms` | `AlarmOutput` | 面向整车功能的分类安全告警 |
| `debug` | `SafetyGuardianDebug` | 面向在线诊断的紧凑风险、搜索、保护和耗时摘要 |

`SafetyGuardian` 发布的是最终结果，不发布 Guard 前候选控制。`control` 中未获得权限的字段必须清空对应有效位，不能只把数值置零。

#### 11.3.2 EgoPredictedTrajectory 与 SafetyTrajectory

`ego_predicted_trajectory` 将路径几何和时序运动预测明确分层：

| 域 | 含义 |
|---|---|
| `source` | 路径几何来源；当前自车预测使用 Planning `path_point` |
| `path_points` | 自车正交投影点开始的完整前向路径几何，投影点 `s=0`；不含 `v/a/relative_time` |
| `samples` | 由有效且未超时的 localization 纵向速度，经车速/加速度双层 EMA 后按 0.2 s 生成的时序样本 |

Planning `trajectory_point` 中的速度、加速度和相对时间不参与自车预测，也不作为 `path_point` 缺失时的回退。路径范围内按弧长插值，超过末端后按末端曲率作恒曲率外推；减速到零后保持当前位置。静态空间、障碍物 SL 等模块使用 `path_points`，动态 Prediction/OCC 碰撞与 ResponseAction 使用 `samples`。

`safety_trajectory` 仍保存 ResponseAction 最终选中的可执行安全轨迹，不能与自车状态预测 `ego_predicted_trajectory.trajectory_samples` 混用。

#### 11.3.3 ControlOutput

`control` 由最终 `GuardianOutput` 映射，字段分为三组：

| 分组 | 字段 | 映射规则 |
|---|---|---|
| 紧急控制状态 | `emergency_brake_required`、`emergency_steering_required` | 仅在对应控制能力已释放且最终请求有效时置位 |
| 纵向控制 | `decelerate`、`decelerate_isvalid` | 发布最终限幅后的减速度；无纵向权限时 `decelerate_isvalid=false` |
| 横向控制 | `steering`、`steering_rate`、`steering_isvalid` | 发布最终限幅后的转角和转角速度；无横向权限时 `steering_isvalid=false` |
| 车身控制 | `parking_brake`、`gear_position`、`turn_signal`、`emergency_light`、`low_light`、`high_light`、`overtake_light`、`horn_request`、`front_fog_light`、`wiper` | 当前算法未产生相应请求时保持未设置；后续应由选中动作显式填充，禁止填充猜测值 |

`ApplyOutputGuards` 必须在 proto 映射之前执行。因此消息中的有效位代表最终可下发权限，而不是 ResponseAction 曾经生成过候选请求。

#### 11.3.4 AlarmOutput

`alarms` 不再用单一 `risk_level/risk_type/error_code` 表达全部风险，而是输出面向功能的分类告警。内部 C++ `AlarmOutput` 字段与 proto 同名：

- 前向：`front_veh_collision_warn`、`front_vru_collision_warn`、`front_blind_zone_warn`（盲区只置 HMI，不写 RiskLedger；processed `region.front_blind_area` 后 `debug==1/2` 三帧 / `debug==1` 消失边沿）；
- 侧向：`side_squeeze_warn`、`side_vru_warn`；
- 后向：`rear_fast_approach_veh_warn`；
- 复杂目标行为：`wrong_way_veh_warn`；
- 车辆/道路：`road_departure_warn`、`ego_rollover_warn`（侧翻 / 漂移 / 湿滑共用外发位；内部 `ego_drifting_warn`、`road_slippery_warn` 仍写，conversion 不 set）；
- 方向灯：`front_warn` / `left_warn` / `right_warn` / `rear_warn`，由分类告警同时点亮，供 HMI 做方位提示。后向快速接近点目标左右灯（目标侧必须与偏离侧相同，正后方或对侧不报；车辆和骑行人都算）；`fusion_state==2`（仅雷达）或 `0`（未置位）不报、不写禁行/制动证据（无 `is_debug` 豁免）。`reserved_1`～`reserved_5` 为预留，算法不写。

告警映射应由 `RiskType + RiskDirection + target type + severity` 共同决定。未能可靠区分目标类型或风险方向时，不应误置具体业务告警，可仅在 `debug.risk_assessment` 中保留风险证据。

#### 11.3.5 SafetyGuardianDebug

新接口允许将关键诊断摘要随主消息发布：

| Debug 域 | 内容 |
|---|---|
| `latency_stats` | 总耗时以及 ContextBuild、RiskAssessment、ResponseAction 分阶段耗时 |
| `risk_assessment` | RiskEvidence 总数和主 RiskEvidence；包含 evidence ID/key、来源、等级、方向、目标、TTC、距离、停止裕量、置信度和原因 |
| `response_action.search` | 是否需要搜索、允许的制动/左右横向能力、候选数量、是否使用兜底、选中横移量和原因 |
| `response_action.validation` | 选中轨迹的碰撞、道路边界、动力学和挂车校验结果 |
| `output_guard` | 最终释放权限、控制限幅情况、Guard 是否生效及原因 |

本设计不再使用 shadow 模式。`OutputGuardDebug` 中如仍保留 `lateral_shadow_only` 兼容字段，接口接入前应删除；SafetyGuardian 代码和文档均不得依赖该字段恢复 shadow 语义。

#### 11.3.6 Proto 与完整调试帧的边界

新 proto 已能够承载主 RiskEvidence 和关键决策摘要，但仍不是完整 DebugFrame。以下内容继续通过 x86 JSONL 和 Web 可视化查看：

- 完整 RiskLedger，而不只是主 RiskEvidence；
- 全部候选轨迹、轨迹 ID 链及逐候选拒绝原因；
- GuardianState 的完整状态变化；
- configured/effective/released 权限、全部 blocker 和恢复进度；
- 各 Task trace、输入快照、障碍物几何、扫掠区域和详细阈值比较。

ARM 量产编译版本不生成 JSONL，因此量产在线诊断必须至少依赖 `SafetyGuardian.debug` 中的紧凑摘要。需要进入量产协议的新增字段，应优先扩展 `safety_guardian_msgs`，不能依赖 JSONL 作为跨模块接口。

#### 11.3.7 接口迁移要求

1. `SafetyGuardianNode` 的 writer 类型由旧 `SafetyOutput` 切换为 `safety_guardian_msgs::msg::SafetyGuardian`；
2. 保持 `/pnc/safety_control` Topic 名不变，降低订阅侧迁移范围；
3. 先构建内部 `GuardianOutput`，执行 `ApplyOutputGuards`，再统一映射 `control/alarms/debug`；
4. 将风险判断实际使用的路径写入 `ego_predicted_trajectory`，将选中执行轨迹写入 `safety_trajectory`；
5. 订阅方完成新接口适配后再删除旧消息依赖，迁移期间禁止同一 Topic 混发两种消息类型；
6. 接口验收至少覆盖字段有效位、枚举映射、无风险空输出、告警、制动、横向逃逸、权限拦截和最大制动兜底场景。

## 12. 配置设计

主配置位于 `modules/configs/safety_guardian/safety_guardian.conf`，分为以下配置域：

| 配置域 | 主要内容 |
|---|---|
| `input` / `world_model` | Topic 超时 |
| `control_permission` | 最大权限和恢复稳定时间 |
| `ego_capability_limits` | 最大制动、横向加速度、转角、转角速度 |
| `freespace` | 路径范围、采样、边界与障碍物膨胀 |
| `planning_monitor` / `planning` | 画龙、压线和轨迹合法性阈值 |
| `trailer` | 牵引点、挂车轴距和外廓参数 |
| `collision` | Prediction 距离、TTC、时域和制动阈值 |
| `dynamics_monitor` | 打滑、侧翻和漂移阈值 |
| `occ` | OCC 时域、几何、距离和制动阈值 |
| `platoon` | THW、TTC、距离和制动阈值 |
| `lateral_escape` | 横移、清距、动力学、挂车和跟踪参数 |

参数管理原则：

- 车辆几何和执行器能力按车型标定，不与场景阈值混用；
- 距离、TTC 和减速度配置必须明确单位；
- 风险阈值满足 `warning > imminent > critical` 的语义约束；
- 默认参数只作为初始值，量产值必须经过场景回放和闭环仿真标定；
- 配置文件打不开、格式错误、字段未知或数值无法解析时，初始化失败，不带病运行；参数范围和跨字段关系仍需通过评审与测试约束。

## 13. 诊断与可观测性

### 13.1 Task Trace

每个阶段和子 Task 记录：

- 执行成功与否；
- 耗时；
- 执行前后 evidence 数量；
- 执行前后选中轨迹数量；
- 风险等级、制动和转向变化；
- 摘要说明。

### 13.2 Debug JSONL

**原则：车上不能写 JSONL。** `SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL` 仅在 x86_64 定义；ARM 量产编译不生成 JSONL 文件。控制中间量 ARM/x86 都用 `AINFO SG_CONTROL` 写相同内容；x86 额外写入完整 debug frame JSONL。量产在线诊断依赖 glog 与 `SafetyGuardian.debug` proto，不能把 JSONL 当车端落盘或跨模块接口。详见 `modules/safety_guardian/PRINCIPLES.md`。

x86 在线 logsim 和离线 replay 可输出逐帧 JSONL，包含：

- 输入健康和控制权限；
- WorldModel、场景和自车模型摘要；
- RiskEvidence；
- Prediction/OCC 碰撞事件；
- 搜索空间、候选横向逃逸结果和选中轨迹；
- 跟踪控制；
- guard 前后输出；
- Task trace。

### 13.3 Web 可视化与分析工具

- `script/safety_guardian_visualizer.sh`：启动 Web 可视化；
- `script/safety_guardian_analyze.sh`：统计 JSONL 并可导出 CSV；
- `modules/safety_guardian/tools/analyze_occ_collision_perf.py`：OCC 性能分析；
- `modules/safety_guardian/tools/analyze_lateral_escape_perf.py`：横向逃逸性能分析。

## 14. 运行与验证

### 14.1 编译

编译和仿真必须在 `x86_dev_pnc_container` 内执行。日常增量编译：

```bash
./build.sh -q -a -t Debug
```

只构建 SafetyGuardian 相关目标时，应在既有全量 CMake 缓存中执行：

```bash
cd /workspace/build/pavaro_alog/build
cmake --build . --target safety_guardian_component safety_guardian_tests -- -j5
```

不要使用 `./build.sh -qm safety_guardian`，其失败路径可能清空 `output/`。

### 14.2 单元测试

当前测试覆盖：

- SafetyGuardian 单帧主流程；
- 控制权限配置和状态机；
- WorldModel；
- Prediction/OCC 输入处理；
- freespace；
- 场景识别；
- 规划监控；
- 动力学监控；
- 横向逃逸模块；
- owner/身份边界。

验收要求应至少包含：正常输入、输入超时、时间回退、EBS/转向故障、无车道线、挂车姿态缺失、WARNING/IMMINENT/CRITICAL、多风险并存、搜索超时、无可行轨迹、能力限幅和权限撤销。

### 14.3 离线回放

```bash
bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh \
  --input <case.csv> \
  --output <result.csv> \
  --debug-jsonl <debug.jsonl>
```

适用于算法确定性验证、单元场景构造和参数回归。

### 14.4 ebag 回放

```bash
bash script/safety_guardian_logsim.sh -b <case.ebag>
```

适用于验证真实 Topic、时间戳、Pavaro 调度、消息转换和发布链路。

### 14.5 闭环仿真

仓库提供 guardian-only 和 full 两套 DAG：

- `dag/safety_guardian_close_guardian.dag`；
- `dag/safety_guardian_close_full.dag`。

闭环验证重点不是单帧是否输出制动，而是介入后车辆运动、风险变化、持续控制和退出行为是否构成稳定闭环。

## 15. 安全策略与降级矩阵

| 场景 | 风险识别 | 响应策略 | 最终发布 |
|---|---|---|---|
| 无风险、输入健康 | NONE | 不生成动作 | 无控制 |
| Collision/OCC WARNING | WARNING | 仅 WARN | 无控制 |
| Collision/OCC IMMINENT，制动可行 | IMMINENT | 最小可行制动 | 权限允许时发布制动 |
| Collision/OCC IMMINENT，制动不足且横向可行 | IMMINENT | 横向轨迹 + 制动 | 横向权限满足时发布制动与转向 |
| Collision/OCC 无可行规避轨迹 | IMMINENT/CRITICAL | 最大制动兜底 | 权限允许时发布制动 |
| Planning/Dynamics 异常 | 诊断 issue | 记录与告警 | 当前不主动控制 |
| Platoon 风险 | RiskEvidence | 记录风险 | 当前不主动控制 |
| Planning/Control 超时 | 权限 blocker | 权限降为 ALERT_ONLY | 撤销控制输出 |
| EBS 故障 | 权限 blocker | 禁止纵向释放 | 撤销制动 |
| 转向反馈/车道/挂车姿态异常 | 权限 blocker | 禁止横向释放 | 撤销转向并退化为制动搜索 |
| 轨迹/证据 ID 异常 | Debug 追溯信息异常 | 保留诊断信息 | 不额外改变权限结果 |

## 16. 当前限制与演进计划

### 16.1 当前限制

1. 响应选择仅消费 Collision/OCC 证据；Planning、Dynamics、Platoon 风险尚未接入动作策略。
2. 纯制动轨迹尚未经过统一的完整碰撞、道路、挂车和控制可达性复核。
3. 风险分级仍以固定距离/TTC 阈值为主，停车裕量和所需减速度尚未统一前置到所有风险分类器。
4. `GuardianState` 的预留状态尚未形成完整、带迟滞的顶层状态机。
5. `SafetyGuardianNode` 尚需从旧 `SafetyOutput` 迁移到 `safety_guardian_msgs::msg::SafetyGuardian`；新 proto 只承载紧凑 Debug，完整证据链和权限细节仍需 JSONL/Web 观察。
6. InputHealthTask 目前是空实现；实际输入健康与权限判定集中在 SafetyGuardian 顶层。
7. 节点头文件中的“11 topics”注释已落后于当前 13 个订阅，后续应清理文档性代码债。

### 16.2 建议演进优先级

| 优先级 | 工作项 | 完成标准 |
|---|---|---|
| P0 | 纯制动轨迹统一碰撞复核 | 制动、横向候选共用一致的轨迹检查结果 |
| P0 | GuardianState 顶层状态机 | 明确定义进入、保持、降级、恢复和退出条件 |
| P0 | 场景回放验收基线 | 核心风险场景具备固定输入、期望输出和指标阈值 |
| P1 | 风险分级语义统一 | clearance、TTC、stop margin、required decel 字段和阈值一致 |
| P1 | Planning/Dynamics/Platoon 响应映射 | 明确告警、请求主功能、限制和接管边界 |
| P0 | SafetyGuardian 新接口迁移 | `/pnc/safety_control` 完成新消息适配，控制有效位、轨迹、告警和 Debug 映射通过场景验收 |
| P1 | 输出协议增强 | 按量产诊断需求补充 GuardianState、完整权限与 blocker，或提供独立 debug topic |
| P2 | 角点采样扫掠包络 | 统一大曲率及牵引车/挂车的扫掠占用计算 |

## 17. 评审关注点

本次设计评审建议重点确认：

1. SafetyGuardian 与现有 Safety、SafetyMonitor、Planning、Control 的功能边界是否清晰；
2. `WARNING/IMMINENT/CRITICAL` 的产品语义和控制介入边界是否一致；
3. Planning/Control 输入缺失时禁止制动释放是否符合整车安全策略；
4. 纯制动不足后再搜索横向的优先级是否满足目标场景；
5. 横向控制的配置、输入健康、轨迹跟踪和闭环验收门槛是否充分；
6. 最大制动兜底在 EBS 故障、能力模型无效时的整车级处理责任；
7. 证据链、控制权限和最终输出是否需要进入量产协议；
8. 性能预算、误触发率、漏检率和闭环安全指标如何量化。

## 18. 验收指标建议

| 类别 | 指标建议 |
|---|---|
| 实时性 | 10 Hz 稳定运行；单帧 P99 小于周期预算；轨迹搜索不超过配置时间预算 |
| 功能 | 核心场景风险等级、目标 ID、响应类型和最终权限符合期望 |
| 安全 | 候选控制值均满足自车能力边界；无权限控制发布率为 0 |
| 稳定性 | 输入抖动不造成权限频繁振荡；恢复严格满足稳定时间 |
| 碰撞 | 可避免场景的碰撞率、最小清距和停止裕量达到项目门槛 |
| 误触发 | 按场景统计 WARNING、制动和未来横向介入的误触发率 |
| 可解释 | 每次非 NONE 风险均可定位 evidence、目标、度量、轨迹和最终 guard 结果 |
| 回归 | 固定场景集在代码和配置变更后自动输出差异报告 |

## 19. 代码与文档索引

| 内容 | 路径 |
|---|---|
| 核心入口 | `modules/safety_guardian/safety_guardian.{h,cc}` |
| Pavaro Node | `modules/safety_guardian/interface/pavaro/` |
| 三阶段 Task | `modules/safety_guardian/tasks/stages/` |
| 上下文构建 | `modules/safety_guardian/tasks/builders/` |
| 风险识别 | `modules/safety_guardian/tasks/risk/` |
| 响应规划 | `modules/safety_guardian/tasks/action/` |
| 核心数据模型 | `modules/safety_guardian/common/` |
| 默认配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 新输出接口 | `~/deepway_platoon/asw/interface/modules/interface_msgs/safety_guardian_msgs/` |
| 风险识别专题 | `docs/safety_guardian/风险识别设计方案.md` |
| 扫掠包络专题 | `docs/safety_guardian/基于角点采样的扫掠包络设计说明.md` |
| 三阶段 Pipeline 图片 | `docs/safety_guardian/images/` |
| Pipeline 可编辑图源与生成说明 | `docs/safety_guardian/diagrams/` |
| 驾驶员角色模型 | `modules/safety_guardian/docs/driver_role_model.md` |
| 闭环工具链 | `modules/safety_guardian/docs/closed_loop_toolchain_plan.md` |

## 20. 结论

SafetyGuardian 当前已经形成“上下文构建—风险识别—响应规划—权限保护—诊断回放”的完整骨架，并具备 Prediction/OCC 碰撞识别、编队风险、自车/规划诊断、最小制动、横向逃逸、权限状态机和可视化工具链。

当前能力边界应明确为：Collision/OCC 风险驱动的纵向制动与横向逃逸；实际释放能力由 `control_permission.configured_level`、输入健康状态机和最终输出保护共同决定。下一阶段应优先补齐纯制动轨迹统一复核、顶层状态机和场景验收基线，再扩展其他风险来源的响应映射。
