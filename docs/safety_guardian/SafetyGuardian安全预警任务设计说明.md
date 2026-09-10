# SafetyGuardian 安全预警任务设计说明

> **账本与动作合同**以 [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) 为准；  
> **开盒 / 搜轨迹**以 [设计文档-SafetyGuardian-Active.md](./设计文档-SafetyGuardian-Active.md) 为准。  
> 本文写 Prediction / OCC 几何，以及 **11 路 HMI 分类** 的判据、顺序与闩锁。

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 代码范围 | `tasks/risk/collision/`（Prediction、OCC、`ClassifiedRiskTask` 及子任务） |
| 执行入口 | `RiskAssessmentTask → CollisionRiskTask` |
| 配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 事实基线 | 以当前分支代码为准 |

---

## 1. 结论先行

这批文件包含两类能力：几何碰撞证据，以及分类告警（HMI + 账本）。

| 类别 | Task | 当前输出 | 能否进入 Action |
|---|---|---|---|
| 轨迹碰撞风险 | `PredictionObstacleCollisionTask` | `RiskLedger`（`COLLISION`）+ 碰撞 debug | 是（≥ IMMINENT 可当 primary） |
| OCC 碰撞风险 | `OccCollisionTask` | `RiskLedger`（`OCC_COLLISION`）+ OCC/碰撞 debug | 是 |
| 11 路 HMI 分类告警 | 各 `*AlarmTask`（§6） | `alarms.*.active` **且** 闩锁后写 `CLASSIFIED` | 是（经账本；Action **不读** `alarms.active`） |

要点：

- Prediction **只写 body 重叠**；severity 按碰撞时刻 TTC 分档（CRITICAL / IMMINENT / WARNING），不是一律 CRITICAL。  
- OCC：body → CRITICAL；buffer 重叠 → IMMINENT 也会写账本；近路径 WARNING 关闭。  
- HMI 经 `SafetyOutputConversion` 进 `SafetyOutput`（`MONITOR_ONLY` / 未达告警权限时不发）。  
- 帧末 `alarm_hold_`（默认 2 s）与 Task 内 `consecutive_frames` 是两层。

---

## 2. 执行位置与数据流

```mermaid
flowchart LR
  RA[RiskAssessmentTask]
  CR[CollisionRiskTask]
  PC[PredictionObstacleCollisionTask]
  OC[OccCollisionTask]
  CA[ClassifiedRiskTask<br/>11 HMI]
  RL[RiskLedger]
  AO[AlarmOutput.active]
  ACT[ResponseActionTask]
  PUB[GuardianOutput / SafetyOutput]

  RA --> CR
  CR --> PC --> RL
  CR --> OC --> RL
  CR --> CA
  CA --> RL
  CA --> AO
  RL --> ACT --> PUB
  AO --> PUB
```

`CollisionRiskTask` 内部固定顺序：

1. `PredictionObstacleCollisionTask`
2. `OccCollisionTask`
3. `ClassifiedRiskTask`

`ClassifiedRiskTask` 内部顺序（抑制逻辑依赖先后）：

```text
FrontVehicle → FrontVru → FrontBlind → SideSqueeze → SideMerging → SideVru
→ RearFastApproaching → MultipleVru → VruAbnormal → PotentialCutIn → WrongWay
```

| 顺序意图 | 说明 |
|---|---|
| FrontBlind 在前碰之后 | 同目标 FCW 可抑制盲区 |
| PotentialCutIn 在 SideMerging 之后 | 同侧汇入可抑制加塞 |

管线短路：某 Task 返回 `false` 时后续不再执行。  
日志：分类 `LogClassifiedStatus`（仅 active → INFO）；阶段末 `LogRiskAssessmentSummary`。

---

## 3. 共享输入与上游前提

### 3.1 目标数据

所有分类预警都遍历：

```cpp
frame->world_model().QueryProcessedPredictionObstacles()
```

其中直接使用以下派生字段：

- 类型：`VEHICLE`、`PEDESTRIAN`、`BICYCLE`；
- 位置区域：`obstacle.region.*`；
- 轨迹坐标：`SL_s`、`SL_l`；
- 相对运动：`vel_x_rel`、`vel_y_rel`；
- 风险时间：`ttc_sec`、`thw_sec`；
- 目标姿态与运动：`heading`、`vx/vy`、`ax/ay`。

这些字段不是预警 Task 现场重建的，而是由 `PredictionObstacleProcessTask` 内的
`prediction_obstacle_enrichment` 预先计算。进入 processed 之前还会丢掉长宽非法
以及（默认）`fusion_state==2` 仅雷达目标；`is_debug_obstacle==2` 仍会进入 processed。

### 3.2 自车区域标记

`obstacle.region` 由目标轮廓和 `EgoRegionMap` 各多边形的重叠关系生成。区域允许重叠，因此同一目标可以同时激活多个预警原始条件。

| 区域字段 | 主要用途 |
|---|---|
| `front_driving_area` | 前方规划行驶廊道 |
| `front_blind_area` | 车头近距离盲区 |
| `ego_left/right_area` | 左右侧广域观察带；**侧向汇入** ROI 之一 |
| `ego_left/right_high_risk_area` | 贴身高危带；**侧向挤压 / 侧向 VRU** ROI |
| `ego_rear_area` | 自车后方区域 |
| `left/right_crossing_area` | 车头左右横穿区，已在上游叠加横向运动门控 |
| `left/right_front_cut_in_area` | 前方左右切入区，已在上游叠加向本车道收敛和前向运动门控 |

### 3.3 自车未来轨迹与挂车

Prediction 和 OCC 碰撞检查使用 `EgoModel.PredictedTrajectory()`。当底盘报告 `trailer_jointed=true` 且挂车碰撞配置启用时，牵引车和挂车会分别建模、分别查询，最后共同参与候选排序。

---

## 4. `PredictionObstacleCollisionTask`

### 4.1 作用

检查自车未来轨迹车身是否会与可识别的 Prediction 目标实体重叠。静态目标和动态目标使用不同的时空查询方式。

### 4.2 静态目标

1. 将目标中心、长宽和航向构造成方向包围盒；
2. 将自车规划路径转成扫掠查询轨迹；
3. 分别查询牵引车实体、牵引车 buffer，以及可选的挂车实体和挂车 buffer；
4. 只有实体多边形重叠，且碰撞点时间不超过 `future_trajectory_horizon_sec`，才进入风险候选。

无有效路径几何时，代码会计算目标是否在简化直行廊道内，但因无法得到实体几何重叠，当前不会由此产生证据。

### 4.3 动态目标

1. 使用目标的多条 `prediction_trajectories`；
2. 忽略概率低于 `min_future_trajectory_probability` 的轨迹；
3. 如果目标无预测轨迹，按当前 `vx/vy` 构造一条匀速外推轨迹；
4. 在自车时间采样点上插值目标位置，进行同时刻多边形距离查询；
5. 仅未来实体多边形重叠会进入最终证据候选。

### 4.4 候选选择与输出

对每个命中障碍物各写一条 `COLLISION` 证据（**可多条**），不是每帧只留一条。内部可按严重度等排序用于 debug，但账本全量保留。

Severity 按重叠时刻 `t`（默认 `critical_ttc_sec=1.0`，`imminent_ttc_sec=2.0`）：

| 条件 | Severity |
|---|---|
| `t ≤ critical` 或当前已重叠 | CRITICAL |
| `t ≤ imminent` | IMMINENT |
| 更晚但仍在 horizon 内 | WARNING |

证据字段：`source=COLLISION`，目标 ID、接触方向、轮廓距离、碰撞时间、概率、原因；有效接触细节时写 `CollisionEventDebug`。约束位默认。

### 4.5 当前实际生效的核心配置

| 配置 | 当前值 | 实际作用 |
|---|---:|---|
| `collision.max_consider_distance_m` | **50 m** | 前向目标粗筛和路径查询范围 |
| `collision.future_trajectory_horizon_sec` | **2.5 s** | 未来碰撞证据时域 |
| `collision.min_future_trajectory_probability` | 0.05 | 动态目标轨迹概率下限 |
| `collision.lateral_buffer_m` | 0.5 m | buffer 几何距离，**不单独**产生证据 |
| `collision.critical_ttc_sec` / `imminent_ttc_sec` | 1.0 / 2.0 s | body 重叠分级 |

多级距离 / 近路径 WARNING 配置仍在，但当前不因近失单独写账本。

---

## 5. `OccCollisionTask`

### 5.1 作用与前提

检查自车未来轨迹车身与经过预处理的 OCC 多边形是否重叠。只有在以下条件满足时才执行实际查询：

- `WorldModel.valid=true`；
- 存在自车未来路径点；
- 存在静态或动态 OCC 多边形。

### 5.2 静态 OCC

- 将 OCC 有效点组装为多边形；
- 沿自车轨迹构建连续扫掠车身，不仅检查离散轨迹点；
- 牵引车和已连接挂车分别查询 body 与 buffered body；
- 路径查询上限由 `occ.max_consider_path_s_m` 限制。

### 5.3 动态 OCC

- 需要自车轨迹带时间采样；
- OCC 有有效速度且速度大于代码内固定阈值 `0.2 m/s` 时，按 `vx * t` 和 `vy * t` 平移多边形；
- 在同一时刻分别比较牵引车/挂车实体和 buffer 多边形；
- 同一 OCC 一旦找到实体重叠，即停止继续扫描它的后续时间点。

### 5.4 候选分类与当前输出收口

内部候选会区分：

| `trigger_type` | 内部语义 | 内部等级 | 是否写账本 |
|---|---|---|---|
| `BODY_OVERLAP` | 车身实体与 OCC 重叠 | `CRITICAL` | **是** |
| `BUFFER_OVERLAP` | 安全 buffer 与 OCC 重叠 | `IMMINENT` | **是** |
| `STOP_CORRIDOR_OVERLAP` | 刹停廊道与 OCC 重叠 | `IMMINENT` | 理论可写；见下 |
| `NEAR_PATH` | buffer/刹停廊道清距小于配置门限 | `WARNING` | **关闭**（`ClassifyRisk` → NONE） |

当前查询传入的 `stop_corridor_distance_m` 一直为无穷大，尚未构造实际刹停廊道，所以 `STOP_CORRIDOR_OVERLAP` 不会命中。

### 5.5 候选与调试

对每个有效多边形索引各写一条 `OCC_COLLISION`（`target_id` 形如 `occ_polygon:<index>`），不是每帧只留一条。同索引多候选时按严重度 / 重叠 / 时间等择优。

`OccCollisionDebug` 统计多边形数、轨迹点数、粗筛/精确查询次数和各阶段耗时。

---

## 6. 分类安全预警

### 6.1 共同执行模式（11 路 HMI）

11 个 HMI Task 都遵循：

1. 每帧先将对应 `alarm.active` 置为 `false`；
2. 读取 `classified_risk.<name>`；关闭则清零连续计数；
3. 遍历 processed 目标得本帧 `raw_hit`；
4. `raw_hit` 连续达门限（默认 3）→ `active=true`；未命中立即清零（无解除滞回）；
5. **闩锁成功时**写 `CLASSIFIED` 证据（及方向灯）；
6. 日志：`LogClassifiedStatus`（仅 `active` → INFO）。

连续计数是 Task 级全局计数，不按目标 ID 分桶。

### 6.2 各预警的当前判据

| Task / 告警通道 | 目标与区域 | 单帧原始命中条件 | 默认参数 / 账本要点 |
|---|---|---|---|
| `FrontVehicleCollisionAlarmTask`<br/>`front_veh_collision_warn` | 车辆；前方行驶区或左右横穿区 | 行驶区：`0 < TTC < 3s`，或同向急减速 `< -3m/s²` 且 `THW<=3s` / `0<SL_s<=40m` 任一；横穿区：仅 TTC | 同向航向差 `<=60°`，3 帧；`front_warn`；severity=`FrontCollisionSeverity` |
| `FrontVruCollisionAlarmTask`<br/>`front_vru_collision_warn` | VRU；行驶区或横穿区 | 行驶区：`0 < TTC < 3s`，或同向急减速 `< -2m/s²` 且 `THW<=2.5s` / `0<SL_s<=25m` 任一；横穿区：仅 TTC | 同向 `<=90°`，3 帧；`front_warn`；同上 |
| `FrontBlindZoneAlarmTask`<br/>`front_blind_zone_warn` | VRU（可选 UNKNOWN）；`v_ego∈[0,15) km/h` | `front_blind_area`；同目标已有 FRONT_VEHICLE/FRONT_VRU 则抑制 | 3 帧；`front_warn`；**永远 WARNING**；`allow_brake=true` |
| `SideSqueezeAlarmTask`<br/>`side_squeeze_warn` | 车辆；**高危侧区**或侧碰 | 间隙/横向 TTC/碰 TTC 自分级 | 3 帧；左/右灯；禁被挤侧；可刹 |
| `SideMergingAlarmTask`<br/>`side_merging_warn` | 切入区∪左右侧带内车辆 | 同向 `>=1m/s` + 横向收敛 `>=0.3m/s` + 分级；**须** `scene_context.ramp` APPROACH/ON | 同向 `<=60°`，3 帧；左/右灯；禁汇入侧；可刹 |
| `SideVruAlarmTask`<br/>`side_vru_warn` | VRU；**高危侧区**（非广域带） | 类型 + 高危侧区 | 3 帧；左/右灯；禁侧；可刹 |
| `RearFastApproachingAlarmTask`<br/>`rear_fast_approach_veh_warn` | 后方同向车（`ego_rear_area` 或后碰） | 后碰且碰 TTC 过门；或 `vel_x_rel>0` 且 `>=5m/s`；或 `vel_x_rel>=0.5` 且 `gap/vel_x_rel < 3s` | 同向 `<=60°`，3 帧；**暂不点 `rear_warn`**（TODO 恢复）；**禁刹+禁左右**；永远 WARNING |
| `MultipleVruAlarmTask`<br/>`multiple_vru_warn` | VRU 邻域（行驶/盲区/侧向/高危/横穿/切入） | 邻域 VRU 数 ≥ min_count（默认 3） | 3 帧；方向灯按区域三选一 |
| `VruAbnormalBehaviorAlarmTask`<br/>`vru_abnormal_behavior_warn` | 同上 VRU 邻域 | `abs(vel_y_rel)>=1.5`；或行驶区对向 `>=120°` | 3 帧；方向灯按区域三选一 |
| `PotentialCutInAlarmTask`<br/>`potential_cut_in_warn` | 切入区∪前方行驶区车辆 | 与汇入同类运动学；**汇入已报则仅抑制同侧** | 3 帧；**只点 `front_warn`** |
| `WrongWayVehicleAlarmTask`<br/>`wrong_way_veh_warn` | 前方行驶区车辆 | 速度 `>=1m/s` 且航向差 `>=150°` | 3 帧 |

账本约束汇总见 Risk §5.4 / §7。

### 6.3 分类预警的当前输出边界

- Action **只读** `RiskLedger`，不读 `alarms.active`，也不直接改 `GuardianOutput`。  
- HMI：`alarms.*` → `SafetyOutputConversion` → `SafetyOutput`（权限门控；`MONITOR_ONLY` 不发）。  
- `AlarmOutput` 通道本身只有 `active`；目标 ID / 门控细节在日志与账本 `target_id` / `reason`。

```text
RiskLedger  → ResponseActionTask → GuardianOutput → SafetyOutput（控制）
alarms.*    → SafetyOutputConversion → SafetyOutput（告警灯）
```

---

## 7. 配置与状态生命周期

### 7.1 配置来源

- C++ 默认值：`common/config/safety_guardian_config.h`；
- 运行配置：`modules/configs/safety_guardian/safety_guardian.conf`；
- 配置解析：`common/config/safety_guardian_config_loader.cc`。

当前 `safety_guardian.conf` 中 11 路分类默认 `enabled=true`，`consecutive_frames=3`。

### 7.2 帧内与跨帧状态

- `AlarmOutput.active` 是帧内结果，每帧重置后重新计算；
- `consecutive_hit_frames_` 是 Task 成员，在 Task 实例生命周期内跨帧保留；
- `ClassifiedRiskTask::Reset()` 会通过管线清零所有分类预警计数；
- Prediction 和 OCC Task 本身不保留跨帧碰撞状态，其 `Reset()` 为空。

---

## 8. 当前实现边界与风险点

1. **HMI 通道是布尔**；账本另有 severity / 约束（见 Risk）。  
2. **HMI 已对外发布**（权限门控）；Action 仍不读 `alarms.active`。  
3. **连续帧不按目标 ID**：不同目标交替命中也会累计。  
4. **无解除滞回**：一帧不命中即清零；帧末 hold 可缓解对外观感抖动。  
5. **多区域重叠可并发多告警**；账本全量保留，无分类互斥仲裁。  
6. **Prediction 只写 body 重叠**；OCC buffer IMMINENT 会写，近路径 WARNING 关闭。  
7. **OCC 刹停廊道未实质接入**。  
8. **侧向汇入强依赖 `scene_context.ramp`**，非匝道语境会漏报。  
9. **wrong-way 产品映射仍待确认**（配置注释）。  
10. **后向快速接近暂不点 `rear_warn`**：仅 `rear_fast_approach_veh_warn` + 账本；恢复见代码 TODO。

---

## 9. 文件职责对照

| 文件 | 职责 |
|---|---|
| `prediction_obstacle_collision_task.*` | Prediction 静/动目标的时空多边形碰撞证据 |
| `occ_collision_task.*` | 静/动 OCC 多边形与自车扫掠体的碰撞证据和性能调试 |
| `front_vehicle_collision_alarm_task.*` | 前向车辆 TTC / 急减速预警 |
| `front_vru_collision_alarm_task.*` | 前向 VRU TTC / 急减速预警 |
| `front_blind_zone_alarm_task.*` | 车头盲区目标预警 |
| `side_squeeze_alarm_task.*` | 侧向贴身高危目标预警 |
| `side_merging_alarm_task.*` | 侧向同向车辆收敛并线预警 |
| `side_vru_alarm_task.*` | 侧向行人/自行车预警 |
| `rear_fast_approaching_alarm_task.*` | 后方同向快速接近车辆预警 |
| `multiple_vru_alarm_task.*` | 周边多 VRU 聚集预警 |
| `vru_abnormal_behavior_alarm_task.*` | VRU 横向突进或对向行为预警 |
| `potential_cut_in_alarm_task.*` | 前侧车辆潜在切入预警 |
| `wrong_way_vehicle_alarm_task.*` | 前方车辆逆行预警 |
| `classified_risk_task.*` | 组装 11 路 HMI 顺序 |
| `classified_alarm_utils.h` | 共用门控、severity、写账本、`LogClassifiedStatus` |
| `collision_risk_task.*` | Prediction → OCC → Classified |
| `stage_info_log.h` | Risk / Active 阶段 INFO 摘要 |

配套管线见上表；几何区域见 EgoRegionMap 专文。
