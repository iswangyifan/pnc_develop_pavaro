# 设计文档 · SafetyGuardian Risk

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | Risk 识别与语义：流水线、三条出口、`RiskEvidence` / `RiskLedger`、各检测器产出、动作约束 |
| 入口 | `RiskAssessmentTask` |
| 上游 | [设计文档-SafetyGuardian-Context.md](./设计文档-SafetyGuardian-Context.md) |
| 配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 代码 | `modules/safety_guardian/tasks/risk/`、`common/risk/` |
| 事实基线 | 以当前分支代码为准 |
| 不在本文 | SearchSpace / 轨迹搜索的完整算法（只写 Risk 必须兑现的下游合同；Active 见 [设计文档-SafetyGuardian-Active.md](./设计文档-SafetyGuardian-Active.md)） |

分类预警的 HMI 几何门槛、连续帧闩锁与 ROI 细节见
[SafetyGuardian安全预警任务设计说明.md](./SafetyGuardian安全预警任务设计说明.md)。
本文管账本合同、severity 尺子与约束票；Action 算法见 Active。

---

## 1. 结论先行

Risk **只识别、记账、告警**，不选轨迹、不发控制。

每帧所有检测器把结论写入最多三条出口；Action 只读账本，不读 `alarms.active`，也不读 `ModelIssue`。

| 出口 | 类型 | 谁读 | 谁写 |
|---|---|---|---|
| `RiskLedger` / `RiskEvidence` | 动作合同 | `SearchSpaceTask` → 搜轨迹 | 编队、**分类 HMI（前盲区除外）** |
| `alarms.*` | HMI | 对外 `SafetyOutput`（帧末 hold + 权限门控） | 11 路分类 + 道路偏离 + 侧翻 |
| `ModelIssue` | 诊断 / debug | 日志与可视化 | 规划监控、轨迹合法性、动力学监控 |

Severity 三档对 Action 的含义：

| Severity | 含义 | 会不会开动作盒 |
|---|---|---|
| WARNING | 记下，可带约束 | 否 |
| IMMINENT | 该动手了 | 是（后向快速接近永远 WARNING，除外） |
| CRITICAL | 同一条链上更紧，排序优先 | 是 |

约束三位（`allow_brake` / `forbid_left` / `forbid_right`）与「开不开盒」独立：WARNING 当不成 primary，但仍可关轴。

---

## 2. 在整机中的位置

```text
Builders（世界模型 / 自车 / 规划）
    → RiskAssessmentTask
        → PlanningRiskTask
        → DynamicsMonitorTask
        → CollisionRiskTask
            → PredictionObstacleCollisionTask
            → OccCollisionTask
            → ClassifiedRiskTask（11 路 HMI；顺序见预警文档 §2）
        → PlatoonSafetyTask
        → 帧末 alarm_hold_
        → stage_info::LogRiskAssessmentSummary（有告警/账本才 INFO）
    → ResponseActionTask（SearchSpace → TrajectorySearch → Tracking）
```

`InputHealthTask` 在 `tasks/risk/health/` 里，**没有挂进** `RiskAssessmentTask`，当前空实现。

管线短路：某个 Task 返回 `false` 时，后续不再跑。

---

## 3. RiskEvidence 与 RiskLedger

**`RiskEvidence` = 一条风险事实。**  
**`RiskLedger` = 本帧装这些事实的账本。**

检测 Task 只 `AddEvidence`；Action 只读 Ledger。

### 3.1 Evidence 字段

身份与分类：

| 字段 | 含义 |
|---|---|
| `evidence_key` | `risk/{source}/{hazard}/{target}/{direction}`，稳定语义键 |
| `evidence_id` | `f{frame}/{key}/{occurrence}`，帧内唯一；同 key 可多条 |
| `source` | `COLLISION` / `OCC_COLLISION` / `PLATOON` / `CLASSIFIED` … |
| `hazard_class` | 分类用；预测/OCC/编队为 `NONE` |
| `severity` | `NONE` / `WARNING` / `IMMINENT` / `CRITICAL` |
| `direction` | `FRONT` / `REAR` / `LEFT` / `RIGHT` / `NONE` |
| `target_id` | 障碍物 id、OCC 多边形索引、编队前车 id |

几何 / 时序（各 source 填自己有的子集，缺省多为 `1e9`）：

`ttc_sec`、`center_distance_m`、`contour_distance_m`、`buffered_contour_distance_m`、`stop_corridor_distance_m`、`longitudinal_distance_m`、`lateral_distance_m`、`time_to_overlap_sec`、`time_to_min_distance_sec`、`stop_margin_m`、`confidence`、`reason`。

动作约束（默认「不限制」）：

| 字段 | 默认 | 含义 |
|---|---|---|
| `allow_brake` | `true` | `false` = 禁止刹车 |
| `forbid_left` | `false` | `true` = 禁止向左逃 |
| `forbid_right` | `false` | `true` = 禁止向右逃 |

预测碰撞、OCC **不写账本**。编队走默认三位，**不改票**。会改票的是分类预警（侧向 / 后向 / 加塞等）。

### 3.2 Ledger 行为

- 挂在 `SafetyCoDriverModel::risk_ledger`，每帧 `ResetForFrame` 后重建。
- `AddEvidence` 拷贝、补 id、追加。**不按 key 去重合并**。
- `HighestSeverityEvidence` 按 `BetterRiskEvidence` 排序：severity → source 优先级 → 距离/TTC 越小越急 → confidence。
- source 优先级：`CLASSIFIED` = 85，`PLATOON` = 75（`COLLISION` / `OCC_COLLISION` 枚举仍保留，当前不产出）。

SearchSpace **不直接用** `HighestSeverityEvidence`：它另有 primary 门（见第 8 节）。

---

## 4. Severity 分档（各路尺子）

三档语义全库共用；落到哪一档由各检测器自己的尺子决定。

### 4.1 预测障碍碰撞 `COLLISION`

只检测 **预测时域内的车身多边形重叠**。缓冲带 / 近失不报。

`t ≤ warning_ttc_sec`（默认 3.0 s）时写 `CollisionEventDebug`（severity=WARNING）；`warning_ttc < t ≤ horizon` 只填 `collision_info`，供分类告警拦截判断。SearchSpace **不读** 这两路几何结果。

### 4.2 OCC `OCC_COLLISION`

只检测 **预测时域内的车身多边形重叠**。缓冲带 / 近失不报。

`t ≤ warning_ttc_sec`（默认 3.0 s）时写 `CollisionEventDebug`（severity=WARNING）；`warning_ttc < t ≤ horizon` 只填 `collision_info`。SearchSpace **不读** 这两路几何结果。分类告警不读 OCC `collision_info`。

### 4.3 编队 lead 前碰（走分类前车通道）

`PlatoonSafetyTask` **不再**写 `source=PLATOON`，也不再用 THW / 纵向间隙档抬升 severity。  
命中改为 **自车预测轨迹 × lead** 的路径车身碰撞预测（与预测障碍动态碰撞同思路）：

| 项 | 内容 |
|---|---|
| 目标 | lead topic 指定前车（或软门控下唯一一台） |
| 同向 | `platoon.same_direction_heading_deg`（默认 60°）；WARNING/IMM/CRIT 都要过，且在路径碰撞之前 |
| 命中 | `ego_predicted_trajectory` 在 `platoon.warning_ttc_sec` 时域内与 lead 车身多边形重叠（lead 用 `prediction_trajectory`，否则匀加速外推） |
| 闩锁 | `platoon.consecutive_frames`（默认 3） |
| HMI | `front_veh_collision_warn` + `front_warn`（只置位，不清 OD-FCW） |
| 账本 | `CLASSIFIED` + `FRONT_VEHICLE`；WARNING=路径命中；IMMINENT/CRITICAL = **path_ttc AND 所需减速度 AND 近距**（行驶区前车，不含横穿；不用 gap 进档） |

规划已横向绕开 lead → 路径无重叠 → 不告警（即使纵向 gap/TTC 仍紧）。无自车时域轨迹 → 不评估。  
`platoon.require_follow_ipts_mode`：`true` 时要求 IPTS∈{2,3} 且 follow id 精确匹配；`false` 时关闭二者，ID 对不上且仅 1 台 lead 时单车兜底。

`RiskSource::PLATOON` 枚举仍保留（兼容 / 历史），当前任务不再产出。

### 4.4 分类 `CLASSIFIED`（账本，不是 HMI）

HMI 仍用各检测器自己的连续帧闩锁。账本 severity 另算：

| 类型 | 账本 severity | 说明 |
|---|---|---|
| 后向快速接近 | **永远 WARNING** | 不当 primary；仍可投约束票 |
| 前盲区 | **不写账本** | 只置 HMI；Action 看不到这条 |
| 侧向挤压 | Task 内自分级（对向 `>=120°` / 纵向 `vel_x_rel < -0.5` 不报；横向 TTC `3/1.5/0.8`、间隙 `0.70` 远离过快不报 / `0.30/0.10`；**不用碰 TTC**） | 经 `AppendClassifiedEvidenceWithSeverity` 写入；**WARNING 不触发 PreferLateralFirst** |
| 侧向汇入 | Task 内自分级（WARNING 仅横向 TTC；IMM/CRIT 碰 TTC **AND** 横向 TTC `1.5/0.8`） | 同上 |
| 潜在切入 | Task 内自分级（WARNING=横向 TTC **AND** 到达纵向窗 `s+vx_rel·ttc_lat ≤ 车头+v_ego·THW`；IMM/CRIT 碰 TTC **AND** 横向 TTC `1.5/0.8`） | 同上 |
| 侧向 VRU | Task 内自分级（高风险带=WARNING；IMM/CRIT 走间隙或碰 TTC） | 同上 |
| 前车 / 前 VRU | `GradeTtcAndDecelProximity` | TTC **AND** 所需减速度 **AND** 近距（不用 gap；有碰撞不自动 IMM） |
| **编队 lead FCW** | `GradeTtcAndDecelProximity` | 先同向再路径；WARNING=路径命中；IMM/CRIT 与前车共用（不含横穿、不用 gap） |
| **逆行** | `GradeTtcAndDecelProximity` | HMI 仍靠拦截闩锁；IMM/CRIT 与前车/编队共用（不含 gap） |
| 其余（多 VRU、VRU 异常等） | 默认尺子 | TTC ≤ 0.8 → CRITICAL；≤ 1.5 或车身重叠 → IMMINENT；否则 WARNING |

---

## 5. 各功能产出清单

### 5.1 预测障碍碰撞 `PredictionObstacleCollisionTask`

- **不写账本**。
- 填障碍物 `collision_info`（分类告警可用来判断拦截）。
- `t ≤ warning_ttc_sec` 写 `CollisionEventDebug`，不分 IMMINENT / CRITICAL。
- **不写 HMI**，不输出建议减速度。

### 5.2 OCC `OccCollisionTask`

- **不写账本**。
- 填 OCC 多边形 `collision_info`。
- `t ≤ warning_ttc_sec` 写 `CollisionEventDebug`，不分 IMMINENT / CRITICAL。
- 缓冲 / 近路径不报。
- **不写 HMI**，不输出建议减速度。

### 5.3 编队 `PlatoonSafetyTask`（lead → 前车 FCW 通道）

- **HMI**：与前车碰撞相同 → `front_veh_collision_warn` + `front_warn`。
- **账本**：`source=CLASSIFIED`，`hazard_class=FRONT_VEHICLE`，`allow_brake=true`。WARNING=路径命中；IMM/CRIT = path_ttc **AND** 所需减速度 **AND** `hard_brake_distance_m`（不含横穿；不用 gap 进档）。
- **同向**：`platoon.same_direction_heading_deg` 对 WARNING/IMM/CRIT 都生效，且排在路径碰撞之前；对向不报。
- **命中**：`ego_model.PredictedTrajectory()` 采样点车身多边形 vs lead 多边形（有 `prediction_trajectory` 则插值，否则位姿+速度/加速度外推）；时域 ≤ `platoon.warning_ttc_sec`。
- **门控几何**：仍要求 lead 大致在正前（`x>0` 且 `|y|≤2.5`，或 `front_bumper_distance`）才评估；告警与否取决于路径是否仍会撞上。
- **不做**：region / OD type、横穿拦截、gap 抬档；无自车时域轨迹则不报。
- **配置**：`platoon.enabled`、`platoon.require_follow_ipts_mode`、`platoon.same_direction_heading_deg`、`platoon.warning_ttc_sec`（搜索时域）、`imminent_ttc_sec` / `critical_ttc_sec`、`hard_brake_decel_mps2` / `critical_decel_mps2`、`hard_brake_distance_m`、`consecutive_frames`。
- **日志**：`LogClassifiedStatus` → 激活时 `AINFO "platoon lead FCW: ..."`，空闲 `ADEBUG`。

### 5.4 分类 `ClassifiedRiskTask`（11 路 HMI）

- **11 路 HMI**：闩锁成功 → `alarms.*`；其中 **10 路**再写一条 `CLASSIFIED`。`FrontBlindZoneAlarmTask` **只置 HMI，不写账本**。  
- 子任务顺序（抑制依赖先后）见预警文档 §2。
- 编队 lead FCW 在 `RiskAssessmentTask` 流水线中位于 `CollisionRiskTask` **之后**（`PlatoonSafetyTask`），与 OD 前车告警共用 HMI 位（OR 置位）。
- 前车 / 前 VRU 的 `front_driving_area`：**运动目标**与横穿一样须预测碰撞点（碰 TTC，或 soft TTC + `|SL_l+SL_l_dot·ttc| <` 半宽）；**静止**仍走一维 TTC / 同向急刹。
- 逆行同样：`front_driving_area` 内须碰 TTC 或 soft TTC + 横向到达；过速度门后不因 `is_static` 跳过拦截。

| 功能 | HMI | `hazard_class` | 账本约束 |
|---|---|---|---|
| 前车碰撞 | `front_veh_collision_warn` + `front_warn` | FRONT_VEHICLE | 默认可刹 |
| 前方 VRU | `front_vru_collision_warn` + `front_warn` | FRONT_VRU | 默认可刹 |
| 前盲区 | `front_blind_zone_warn` + `front_warn` | **不写** | processed `region.front_blind_area`；`debug==2` 三帧；`debug==1` 消失边沿 1 帧（2 s hold）；同 id FCW/前 VRU 抑制；`v∈[0,15) km/h` |
| 侧向挤压 | `side_squeeze_warn` + 左/右 | SIDE_SQUEEZE | 高危侧区；禁被挤一侧；可刹 |
| 侧向汇入 | `side_merging_warn` + 左/右 | SIDE_MERGING | 切入区∪侧带；**须 `scene_context.ramp` APPROACH/ON**；禁汇入侧；可刹 |
| 侧向 VRU | `side_vru_warn` + 左/右 | SIDE_VRU | **高危侧区**（非广域带）；禁侧；可刹 |
| 后向快速接近 | `rear_fast_approach_veh_warn` + `rear_warn` + 变道侧灯 | REAR_FAST_APPROACH | **禁刹**；只禁变道侧；永远 WARNING；碰 TTC **或** 间隙 TTC |
| 多 VRU | `multiple_vru_warn` | MULTIPLE_VRU | 默认可刹 |
| VRU 异常 | `vru_abnormal_behavior_warn` | VRU_ABNORMAL | 默认可刹 |
| 潜在加塞 | `potential_cut_in_warn` + **仅** `front_warn` | POTENTIAL_CUT_IN | 切入区∪前方行驶区；可禁加塞侧；**汇入已报则仅抑制同侧** |
| 逆行 | `wrong_way_veh_warn` | WRONG_WAY | 可刹；IMM/CRIT = TTC **AND** 减速度 **AND** 近距 |

### 5.5 规划诊断 `PlanningRiskTask`（不进 Ledger）

| 子功能 | 写到哪 |
|---|---|
| 轨迹合法性 | `PrimaryDriverModel.issues` + `trajectory_summary` |
| 画龙 | issues `PLANNER_SWAY` |
| 压线 | issues `PLANNER_CROSSLANE` |
| 道路偏离 | issues `PLANNER_ROAD_DEPARTURE` + **`road_departure_warn`**（可带左/右灯） |

### 5.6 动力学诊断 `DynamicsMonitorTask`（不进 Ledger）

| 子功能 | 写到哪 |
|---|---|
| 湿滑 | `EgoModel.issues` `SLIPPERY_ROAD` |
| 侧翻 | issues `VEHICLE_ROLLOVER` + **`ego_rollover_warn`** |
| 漂移 | issues `VEHICLE_DRIFTING` |
| 制动能力不足 | issues `INSUFFICIENT_BRAKING_CAPACITY` |

帧末 `alarm_hold_` 对 **全部** `alarms.*` 做最短保持（默认 2 s），与各检测器内部连续帧闩锁是两层。

---

## 6. 双门槛（HMI vs 账本）

分类预警故意拆开：

1. **HMI**：检测器几何/运动门槛 + 连续 N 帧 → `alarms.*.active`。可以相对松，给人看。
2. **账本**：同一闩锁触发时写一条 Evidence；severity 按 4.4，约束按 5.4。给 Action 用。

因此会出现：HMI 已经亮着，账本仍是 WARNING → 不开盒，但后向 / 侧向约束可能已生效。

预测 / OCC / 编队没有 HMI。

---

## 7. 动作约束：全账本投票

约束合并发生在 Action（`SearchSpaceTask`），规则由 Risk 的三位决定，写在这里以免两头各说一套。

- 刹车 = **AND**：一条 `allow_brake=false` 就关刹。
- 禁左 / 禁右 = **OR**：一条 `true` 就禁那一侧。
- **不看 severity**：WARNING 后向、WARNING 远处挤压同样投票。
- **没有 primary 豁免**：前方 CRITICAL 不能否决后向禁刹。
- 默认票（可刹、不禁左右）在合并时跳过，避免空转。

当前会改票的只有：

| 票 | 谁 |
|---|---|
| 禁刹 + 禁左右 | 后向快速接近 |
| 禁被挤/汇入/VRU 一侧，可刹 | 挤压、汇入、侧向 VRU |
| 可禁加塞一侧 | 潜在加塞 |
| 默认可刹（不否决他票） | 前车 / 前 VRU 等 `allow_brake=true` |

COLLISION / OCC 的接触方向 **不写入** 这三位。几何「撞在哪侧」和「别往哪逃」目前是断的，禁侧几乎只靠分类。

---

## 8. 下游合同（Action 读 Risk 的方式）

SearchSpace 对 Ledger 做两件事，互不替代：

### 8.1 选 primary（开盒挂名）

必须同时：

- `source ∈ {PLATOON, CLASSIFIED}`
- `severity ≥ IMMINENT`
- 不是 `REAR_FAST_APPROACH`

多条合格时用 `BetterRiskEvidence`。盒上的 `primary_evidence_id` / `source` / `target_id` / `severity` 抄这一条。

WARNING 以及后向接近 **不当 primary**。没有合格证据则 `valid=false`，不开盒。

### 8.2 合约束（关轴）

有 primary 之后，把账本里所有 **非默认票** 做 AND/OR，再和场景合成三轴：

- 刹车轴：`AllowsLongitudinalBrake(level) && 账本 AND`（盒内已看纵向权限，见 Active）；  
- 左右轴：横向权限 + 虚线 + freespace + 侧向开合 hold + 账本禁侧。

### 8.3 搜轨迹时 Risk 还影响顺序

`PreferLateralFirst`：账本出现 **IMMINENT / CRITICAL** 的挤压 / 汇入 / 侧向 VRU，且左右至少一轴开着：

1. 先搜横向（禁侧不会被搜）；
2. 让不开 → 最小够用刹车；
3. 再不够 → 最大减速度紧急刹。

WARNING 侧向只改约束，不改顺序。没有上述条件时，仍是「刹得住就先刹」。  
primary 为 CRITICAL 时，Search 跳过「温和最小刹优先」（见 Active §4.4）。  
后向把三轴全关时，`search_required=false`。

盒的物理尺子（横移上限、最大减速度、时域）来自配置 / 车身能力，**不随 primary 的 TTC 缩放**。时域目前绑死预测碰撞的 `future_trajectory_horizon_sec`（默认 4.0 s）。

---

## 9. 明确不做

- 不在 Risk Task 内裁剪「只留最严重一条」；全量进账本。
- 不根据 `alarms.active` 开动作盒。
- 规划 / 动力学 `ModelIssue` 不进 Ledger，不驱动 SearchSpace。
- `InputHealthTask` 当前不产出。
- 预测 / OCC 的近路径 WARNING 档暂时不写账本。
- Risk 不实现多边形距离、不画可视化、不发 `GuardianOutput` 控制量。

---

## 10. 代码索引

| 内容 | 路径 |
|---|---|
| 流水线 + 摘要 | `tasks/stages/risk_assessment_task.cc`、`stage_info_log.h` |
| 碰撞聚合 | `tasks/risk/collision/collision_risk_task.cc` |
| 预测碰撞 | `tasks/risk/collision/prediction_obstacle_collision_task.cc` |
| OCC | `tasks/risk/collision/occ_collision_task.cc` |
| 分类总装（11 HMI） | `tasks/risk/collision/classified_risk_task.cc` |
| 分类账本/约束 | `tasks/risk/collision/classified_alarm_utils.h` |
| 编队 | `tasks/risk/platoon/platoon_safety_task.cc` |
| 规划诊断 | `tasks/risk/planning/` |
| 动力学诊断 | `tasks/risk/dynamics/` |
| Evidence / Ledger | `common/risk/risk_evidence.h`、`risk_ledger.h` |
| 身份键 | `common/risk/risk_identity.h` |
| 排序 | `common/risk/risk_ordering.cc` |
| 下游开盒 | `tasks/action/search_space_task.cc` |
| 下游先让后刹 | `tasks/action/trajectory_search_task.cc` |
