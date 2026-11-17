# 设计文档 · SafetyGuardian Risk

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | Risk 识别与语义：流水线、三条出口、`RiskEvidence` / `RiskLedger`、各检测器产出、动作约束 |
| 入口 | `RiskAssessmentTask` |
| 上游 | [设计文档-SafetyGuardian-Context.md](./设计文档-SafetyGuardian-Context.md) |
| 配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 代码 | `modules/safety_guardian/tasks/risk/`、`common/risk/` |
| 事实基线 | 2026-10-14 |
| 不在本文 | SearchSpace / 轨迹搜索的完整算法（只写 Risk 必须兑现的下游合同；Action 见 [tasks/action/README.md](../../modules/safety_guardian/tasks/action/README.md)） |

分类预警的 HMI 几何门槛、连续帧闩锁与 ROI 细节见本文 §5.4 与
[分类预警_测试文档.md](./分类预警_测试文档.md)。
本文管账本合同、severity 尺子与约束票；Action 算法见
[SearchSpaceTask算法.md](../../modules/safety_guardian/docs/SearchSpaceTask算法.md)、
[TrajectorySearchTask状态机.md](../../modules/safety_guardian/docs/TrajectorySearchTask状态机.md)、
[TrajectorySearchTask算法.md](../../modules/safety_guardian/docs/TrajectorySearchTask算法.md)。

---

## 1. 结论先行

Risk **只识别、记账、告警**，不选轨迹、不发控制。

每帧所有检测器把结论写入最多三条出口；Action 只读账本，不读 `alarms.active`，也不读 `ModelIssue`。

| 出口 | 类型 | 谁读 | 谁写 |
|---|---|---|---|
| `RiskLedger` / `RiskEvidence` | 动作合同 | `SearchSpaceTask` → 搜轨迹 | 预测前向重叠 + 7 路分类 + 编队 + 规划/动力学（WARNING 记账） |
| `alarms.*` | HMI | 对外 `SafetyOutput`（帧末 hold + 权限门控） | 7 路分类 + 道路偏离 + 侧翻 |
| `ModelIssue` | 诊断 / debug | 日志与可视化 | 规划监控、轨迹合法性、动力学监控（与账本双写） |

Severity 对 Action 的含义：

| Severity | 含义 | 会不会开动作盒 |
|---|---|---|
| WARNING | 记下，可带约束 | 否 |
| IMMINENT | 该动手了 | 是（`FRONT_BLIND_ZONE` 不当 primary，除外） |
| CRITICAL | 同一条链上更紧，排序优先 | 是 |

禁轴（`SuggestedAction.lateral_not_action` / `lon_not_action`）与「开不开盒」独立：WARNING 当不成 primary，但仍可关轴。正向 `min_lateral_offset_m` / `target_deceleration_mps2` 只读 primary，不合票。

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
            → ClassifiedRiskTask（7 路 HMI → SuppressSameIdClassifiedHmiAlarms）
        → PlatoonSafetyTask
        → ObserverEmergencyConfirm（可选；双闪上升沿 WARNING→IMMINENT）
        → FillSuggestedAction（逐条）
        → 帧末 alarm_hold_（默认 1.5 s）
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

顶层合同：`type` / `severity` / `details` / `suggested_action` / `reason` / `upgraded_by_observer_emergency`。身份键仍由 Ledger 在 `AddEvidence` 时补。

| 字段 | 含义 |
|---|---|
| `evidence_key` | `risk/{type}/{target}/{direction}`，稳定语义键 |
| `evidence_id` | `f{frame}/{key}/{occurrence}`，帧内唯一；同 key 可多条 |
| `type` | `RiskType`：障碍分类 / 编队 / 规划 / 动力学 |
| `severity` | `NONE` / `WARNING` / `IMMINENT` / `CRITICAL` |
| `details` | `std::variant`：碰撞 / 侧向接近 / 规划 / 动力学 |
| `suggested_action` | 禁轴合票 + 可选搜索下限 |
| `reason` | 人读原因 |
| `upgraded_by_observer_emergency` | 观察员确认把 WARNING 写成 IMMINENT 时为 true（Hold 内存保持 false） |

`details` 按 type 分组：

| variant | type |
|---|---|
| `ObstacleCollisionDetails` | 前车、前 VRU、前盲区、逆行、后向、编队 lead FCW |
| `ObstacleNearDetails` | 侧向挤压、侧向 VRU |
| `EgoPlanningDetails` | 轨迹合法性、画龙、压线、道路偏离 |
| `EgoDynamicsDetails` | 湿滑、侧翻、漂移、制动不足 |

`SuggestedAction` 两层：

| 字段 | 合票？ | 含义 |
|---|---|---|
| `lateral_not_action` | 全账本 OR（`NOT_BOTH` = 两侧都禁） | `NONE` / `NOT_LEFT` / `NOT_RIGHT` / `NOT_BOTH`。取值是要抑制的一侧，不是躲避方向 |
| `lon_not_action` | 全账本 AND（任一 `BRAKE` 即禁刹） | `NONE` / `BRAKE` |
| `min_lateral_offset_m` | **否**，只读 primary | 横向避让下限；符号 +右 / -左；`nullopt` 用配置 `lateral_shift_m` |
| `target_deceleration_mps2` | **否**，只读 primary | 刹车目标减速度（正值）；`nullopt` 用盒内最大减速度；禁刹时忽略 |

预测碰撞只写 WARNING 的 `CollisionEventDebug` 与 `collision_info`，不写账本（由后面的分类预警写入）。OCC 碰撞同样写 debug 与 `collision_info`；连续帧后写内部 `OCC_BODY_COLLISION`（WARNING）并点方向灯（前/左前/右前只点 `front_warn`），不升 IMM/CRIT，不映射对外分类 alarm 通道。前车、前 VRU、逆行、编队自己的分级照常进账本。HMI 方向灯走 `alarms.front_warn` / `left_warn` / `right_warn`。

### 3.2 Ledger 行为

- 挂在 `SafetyCoDriverModel::risk_ledger`，每帧 `ResetForFrame` 后重建。
- `AddEvidence` 拷贝、补 id、追加。**不按 key 去重合并**。
- `HighestSeverityEvidence` 按 `BetterRiskEvidence` 排序：severity → `RiskType` 优先级（障碍分类 85 > 编队 75 > 动力学 65 > 规划 55）→ details 里的 TTC/间隙 → confidence。

SearchSpace **不直接用** `HighestSeverityEvidence`：它另有 primary 门（见第 8 节）。

---

## 4. Severity 分档（各路尺子）

三档语义全库共用；落到哪一档由各检测器自己的尺子决定。

### 4.1 预测障碍碰撞 `COLLISION`

只检测 **自车轨迹时域内的车身多边形重叠**。对 `PredictedTrajectory` 与 `YawRatePredictedTrajectory` 各算一次，写入**同一份** `collision_info`：取更早的有效 TTC（相等时优先 Predicted）。`CollisionInfo.ego_trajectory_source` 标明命中来自哪条自车轨迹。YawRate 搜窗为 `min(future_trajectory_horizon_sec, yaw_rate_collision_horizon_sec)`（conf 默认 **2.5 s**；`<=0` 禁用）。监控来源由宿主对象区分（预测障碍物 vs OCC 多边形 / `TargetSource`），不另开字段。

`t ≤ warning_ttc_sec`（默认 3.5 s）时写 `CollisionEventDebug`（事件 severity 是 WARNING），并填 `collision_info`。不写账本。`warning_ttc < t ≤ horizon` 只填 `collision_info`。SearchSpace **不读** debug 事件 / `collision_info`，只读账本。

### 4.2 OCC `OCC_COLLISION`

只检测 **自车轨迹时域内的车身多边形重叠**。同样对 Predicted / YawRate 双轨评估后按更早 TTC 合并写入 OCC 多边形自己的 `collision_info`（含 `ego_trajectory_source`）。YawRate 搜窗用 `occ.yaw_rate_collision_horizon_sec`（conf 默认 **2.5 s**）。

`t ≤ warning_ttc_sec`（默认 3.5 s）时写 `CollisionEventDebug`（事件 severity 是 WARNING），并填 `collision_info`。`warning_ttc < t ≤ horizon` 只填 `collision_info`。连续帧闩锁后写内部 `OCC_BODY_COLLISION`（WARNING）并点方向灯；不升 IMM/CRIT。SearchSpace **不读** 该 `RiskType`。

### 4.3 编队 lead 前碰（走分类前车通道）

`PlatoonSafetyTask` 把 `lead_vehicles` 做成 `is_platoon_lead` proxy，碰撞走 `EvaluatePredictionObstacleCollision`，命中走 `AssessFrontVehicleRisk`（与前车同一套入口）。账本 `type=PLATOON_LEAD_FCW`。HMI **OR** 进前车灯。

| 项 | 内容 |
|---|---|
| 目标 | lead topic 指定前车（或软门控下唯一一台） |
| 同向 | `platoon.same_direction_heading_deg`（默认 **60°**）；过门后再评估 |
| 报警 | 走廊 **TTC 只报警**（TTC\<**3.0**）。重叠 TTC\<3.0 可 WARN。同向 ≤60° 后通常在走廊；`Assess` 仍可能 `crossing_hit`，产品不测横穿 |
| 制动 | `inside_ds`（走廊 ∧ 横向对上 ∧ gap `< d_s`，表 − **0.5 m**）或 `required_decel`（走廊：横向重叠+req≥3，不要求 TTC）。重叠 IMM 加码：TTC≤**2.0** / gap / req。无固定 bumper 近距门 |
| 自车车速 | 须 **> 0.2 m/s**；停车 / 蠕行清零连续帧且不报 |
| 闩锁 | `platoon.consecutive_frames`（**2**） |
| HMI | `front_veh_collision_warn` + `front_warn`（只置位，不清 OD-FCW） |
| 账本 | `PLATOON_LEAD_FCW`。lead 恒过 lead_ok；融合帽豁免。conf：`warning_ttc=3.0`、`hard_brake=3.0`、`hard_brake_distance_m=40`、`imminent_ttc=2.0` |

`platoon.require_follow_ipts_mode`：当前 conf **false**；`true` 时要求 IPTS∈{2,3} 且 follow id 精确匹配。

Action 只对障碍 `RiskType` 且 `severity ≥ IMMINENT` 开盒；`PLATOON_LEAD_FCW` 可当 primary，`REAR_FAST_APPROACH` 若 ≥IMM 也可（当前证据固定 WARNING）；`FRONT_BLIND_ZONE` / 四个规划 / 四个动力学不当 primary。

### 4.4 分类 `CLASSIFIED`（账本，不是 HMI）

HMI 仍用各检测器自己的连续帧闩锁。账本 severity 另算：

| 类型 | 账本 severity | 说明 |
|---|---|---|
| 后向快速接近 | 车辆或骑行人；偏离+同侧+间隙 TTC；证据固定 WARNING | 当前不当 primary；不禁刹；只禁变道侧；HMI 点左右灯 |
| 前盲区 | **WARNING + 默认禁轴** | 写账本但不当 primary；Action 开盒看不到它 |
| 侧向挤压 | Task 内自分级（横穿/纵向远离仅抑制 C–F soft/gap/coll/fit；A/B dwell/signal 常开，须 **区域**（高危带）∧ **纵向**（后杠<前杠）∧ **横向**（走廊 ContourGap∈[0,**`presence_max_gap_m`=1.5**]）；WARNING：C 软横 TTC≤3s，或 D 走廊 ContourGap∈[0,**0.7**] 且慢离，或 A 高危停留＞**10s**，或 B 转向意图+同侧高危；IMMINENT：E 侧碰 TTC 达门限且 `SideGapM`<**0.7**，或 D 车身 ContourGap∈[0,**0.50**]，或 F `fit_closing`〔侧碰 TTC<2s、`SideGapM`<1.5、`l_dot`≥**0.7m/s** 连续**3**帧〕） | 写入 `SIDE_SQUEEZE`；禁命中侧；WARNING 仅告警，IMMINENT+ 才可准入横向搜索 |
| 侧向 VRU | Task 内自分级（高风险带=WARNING；IMM 走间隙或碰 TTC）。当前 conf **`upgrade_enabled=true`**；越过车头/车尾且纵向间隙张开 > `min_lon_departing_mps`（现网 **2.0 m/s**）时最高 WARNING | 同上 |
| 前车 / 前 VRU | `GradeTtcAndDecelProximity` | 灯连续 **2** 帧。走廊/横穿 **TTC 只报警**。制动：`inside_ds`（走廊 ∧ 横向对上 ∧ gap`<d_s`）或 `required_decel`（走廊不要求 TTC；横穿还要碰撞 TTC\<报警门限）。重叠：非走廊非横穿 + 车头碰 TTC&lt;报警门限 可 WARN，IMM 加码才制动。无固定 bumper 近距门。前车 `dist=60`/`imminent_ttc=2.0`；前 VRU 横穿无航向门、不排除对向，`dist=25`/`imminent_ttc=2.0`；`hard_brake=3` |
| **编队 lead FCW** | `GradeTtcAndDecelProximity` | 先同向再 `AssessFrontVehicleRisk`。走廊 TTC 只报警（`warning_ttc=3.0`）。产品不测横穿（`crossing_hit` 代码仍会算）。制动：`inside_ds` / 走廊 `required_decel` / 重叠 IMM 加码。无固定 bumper 近距门；`d_s−0.5`，`dist=40`，`imminent_ttc=2.0`，融合帽豁免 |
| **逆行** | `GradeTtcAndDecelProximity` | HMI 靠拦截闩锁；`ttc_sec=3.0`；对向用 `risk.oncoming_imminent_ttc_sec`（2.5）；`hard_brake=3`/`dist=40`/`imminent_ttc=2.5`。现网 **`upgrade_enabled=true`**，目标速度须 **< 2.0 m/s** 才升 IMM |
| 其余（侧向 VRU 等） | `ClassifiedActionSeverity` | TTC ≤ 1.5 → IMMINENT；否则 WARNING。有碰撞不自动升 IMM |

---

## 5. 各功能产出清单

### 5.1 预测障碍碰撞 `PredictionObstacleCollisionTask`

- 填障碍物 `collision_info`（分类告警可用来判断拦截）。
- `t ≤ warning_ttc_sec` 写 `CollisionEventDebug`，事件 severity 是 WARNING。
- **不写账本**，不写 HMI，不输出建议减速度。分类告警在连续帧闩锁后再写账本。

### 5.2 OCC `OccCollisionTask`

- 填 OCC 多边形 `collision_info`。
- `t ≤ warning_ttc_sec` 写 `CollisionEventDebug`，事件 severity 是 WARNING。
- 缓冲 / 近路径不报。
- 连续帧闩锁后：内部账本 `OCC_BODY_COLLISION`（WARNING）+ 方向灯（前/左前/右前只点 `front_warn`；左/右点侧灯）。不升 IMM/CRIT，不映射对外分类 alarm msg。

### 5.3 编队 `PlatoonSafetyTask`（lead → 前车 FCW 通道）

- **HMI**：与前车碰撞相同 → `front_veh_collision_warn` + `front_warn`（OR，不清本帧已亮的前车灯）。
- **账本**：`type=PLATOON_LEAD_FCW`，默认禁轴 `NONE`。走廊 TTC 只报警。产品不测横穿（`Assess` 的 `crossing_hit` 仍会算）。制动走 `inside_ds` / 走廊 `required_decel` / 重叠 IMM 加码。`GradeTtcAndDecelProximity` 定级。已算出所需减速度时填 `target_deceleration_mps2`。
- **同向**：`platoon.same_direction_heading_deg`（**60°**）对 WARNING/IMMINENT 都生效，排在评估之前；对向不报。
- **命中**：proxy + `EvaluatePredictionObstacleCollision` + `AssessFrontVehicleRisk`。lead 恒过 lead_ok。近距制动仅走廊内 `inside_ds`（无固定 bumper 近距门）。
- **车速**：须 **> 0.2 m/s**，否则清零连续帧且不报。
- **配置**：`platoon.enabled`、`min_ego_speed_mps=0.2`、`require_follow_ipts_mode=false`、`same_direction_heading_deg=60`、`warning_ttc_sec=3.0`、`hard_brake_decel_mps2=3.0`、`imminent_ttc_sec=2.0`、`hard_brake_distance_m=40`、`consecutive_frames=2`。
- **日志**：`LogClassifiedStatus` → 激活时 `AINFO "platoon lead FCW: ..."`，空闲 `ADEBUG`。

### 5.4 分类 `ClassifiedRiskTask`（7 路 HMI）

- **7 路 HMI**：闩锁成功 → `alarms.*`；7 路都写一条 Evidence。`FrontBlindZoneAlarmTask` 写 **WARNING + 默认禁轴**，Action 仍看不到它当 primary。  
- 流水线后做 `SuppressSameIdClassifiedHmiAlarms` 同 ID HMI 后处理。
- OCC 内部账本闩锁：`occ.consecutive_frames` 默认 **2**。
- 编队 lead FCW 在 `RiskAssessmentTask` 流水线中位于 `CollisionRiskTask` **之后**（`PlatoonSafetyTask`），与 OD 前车告警共用 HMI 位（OR 置位）。
- 前车 / 前 VRU / 侧向挤压 / 侧向 VRU / 后向快速接近 / 逆行 / 编队 lead：自车车速须严格大于 `min_ego_speed_mps`（默认 0.2 m/s），否则清零连续帧且不报。
- 前车：走廊区 = `front_driving_area` 且非侧/后接触；走廊/横穿 **TTC 只报警**（走廊 TTC `<3.5s`；横穿再加航向 `(15°,165°)` + `crossing_lead_ok`）→ WARNING，只亮灯、**不进搜索**。**制动**：`inside_ds`（走廊 ∧ 横向对上 ∧ gap`<d_s`）或 `required_decel`（走廊：横向重叠+req≥3，不要求 TTC；横穿：还要碰撞 TTC\<报警门限）→ IMM 后 C1/C4。无固定 bumper 近距门。`required_decel` 横向默认当前姿态（`required_decel_use_current_lateral_overlap=false`）；`true` 用预测碰点 `future_lateral_overlap_m`。重叠**报警** = 非走廊非横穿 + 车头碰 TTC `<3.5s` + `corridor_lead_ok`；重叠**制动**仍可 IMM 加码。对向（\|Δh\|≥**150°** → 逆行）不走前车。**不用软 TTC 命中**。
- 前 VRU：走廊/横穿 **TTC 只报警**（横穿**无**航向门）。**制动**：`inside_ds`（走廊 ∧ 横向对上 ∧ gap`<d_s`）或 `required_decel`（走廊不要求 TTC；横穿还要碰撞 TTC\<3.5）。`required_decel` 横向开关同前车、独立 conf。重叠：TTC&lt;3.5 可 WARN，IMM 加码才制动（imm TTC **2.0**）。无固定 bumper 近距门。不排除对向。`hard_brake=3`、`hard_brake_distance_m=25`。
- 逆行：走廊或前碰 + 对向 + `speed≥1.0` + 碰撞 TTC `<3.0s`。过速度门后不因 `is_static` 跳过。**不用软 TTC**。
- 分类 `consecutive_frames` 默认 **2**。

| 功能 | HMI | `RiskType` | 账本禁轴 |
|---|---|---|---|
| 前车碰撞 | `front_veh_collision_warn` + `front_warn` | FRONT_VEHICLE | 默认 `NONE`；可填目标减速度 |
| 前方 VRU | `front_vru_collision_warn` + `front_warn` | FRONT_VRU | 默认 `NONE`；可填目标减速度 |
| 前盲区 | `front_blind_zone_warn` + `front_warn` | FRONT_BLIND_ZONE | WARNING + 默认禁轴；不当 primary |
| 侧向挤压 | `side_squeeze_warn` + 左/右 | SIDE_SQUEEZE | 禁命中侧：`NOT_LEFT` / `NOT_RIGHT`；两侧都命中 → `NOT_BOTH`。这些字段表示禁止侧，不是转向命令 |
| 侧向 VRU | `side_vru_warn` + 左/右 | SIDE_VRU | **高危侧区**（非广域带）；禁侧 `NOT_LEFT` / `NOT_RIGHT`；两侧 → `NOT_BOTH` |
| 后向快速接近 | `rear_fast_approach_veh_warn` + **目标左右灯**（须与偏离侧同侧） | REAR_FAST_APPROACH | **不禁刹**；只禁变道侧；车辆或骑行人；HMI 靠间隙 TTC `<3.0s`；账本固定 WARNING；连续 **2** 帧；须 `ego_rear_area`，且 `v_ego > 0.2 m/s`。偏离来源 `deviation_source_mask=7`。另丢 `fusion_state==2/0`（报警+控制同源，**无** `is_debug` 豁免） |
| 逆行 | `wrong_way_veh_warn` | WRONG_WAY | 须 `v_ego > 0.2 m/s`；默认 `NONE`；可填目标减速度 |

### 5.5 规划诊断 `PlanningRiskTask`（进 Ledger，默认 WARNING，不开盒）

| 子功能 | 写到哪 |
|---|---|
| 轨迹合法性 | `PrimaryDriverModel.issues` + `trajectory_summary` + `EGO_TRAJECTORY_SANITY` |
| 画龙 | issues `PLANNER_SWAY` + `EGO_SWAY` + **`ego_sway_warn`**；二级 **`ego_sway_brake`**（Ledger `IMMINENT`）。须 `v_ego > min_ego_speed_mps`（默认 **1.0** m/s，与压线、道路偏离共用） |
| 压线 | issues `PLANNER_CROSSLANE` + `EGO_CROSSLANE`；底盘 `ipts_function_mode_req=TRAJ_FOLLOW(2)` 时跳过（`skip_crosslane_in_follow_mode`，对齐 safety_monitor）。须 `v_ego > 1 m/s` |
| 道路偏离 | issues `PLANNER_ROAD_DEPARTURE` + `EGO_ROAD_DEPARTURE` + **`road_departure_warn`**（可带左/右灯）。须 `v_ego > 1 m/s`。边界来自车道硬边界、freespace，以及 `processed_occ_polygons` 中 type=3、sub_type=28 的护栏。当前车身裕量车道/FS **0.15 m**、OCC 护栏 **0.6 m**；`road_departure_upgrade_enabled=true`；预测升档 TTC \<**1.7**/0.8→IMM/CRIT（`elka.prediction_*`）；领航越界窗 `leader_untrust` 对车道通道封顶 WARNING |
| 急打转向 | issues `VEHICLE_HARD_STEERING` + `EGO_HARD_STEERING` + **`ego_hard_steering_warn`**。车速（优先底盘）> 1 m/s。κ 双窗：`ResolveSwayPeakPathKappa` — 共享 **`sway_curve_kappa_look_ahead_sec`（2 s）** 峰管抑制与 κ 系数（与画龙同）；**`hard_steering_ff_kappa_look_ahead_sec`（1 s）** 峰只算残差前馈。峰 \|κ\|>`sway_type_b_curve_kappa_on` 抑制。限幅对齐 `STEER_ANGLE_OPTIMIZER`。策略见 [分类预警_测试文档.md](./分类预警_测试文档.md) §11 |

画龙策略见 [分类预警_测试文档.md](./分类预警_测试文档.md) §12。三路径 OR（相对**原始** planning 轨迹）：**A** 振荡（ψ / l / 角点 excess，不含横摆）；**B** `corner_mag ∧ yaw_mag`（同号≤**1.5 s**）；**C** 单次大摆（events≥1 + excess + 近窗 \|yaw\|peak）。单独 mag 不报；长时偏置禁 B。急弯/调头：前瞻峰 \|κ\|>`sway_type_b_curve_kappa_on`（**0.03**）或保持（**2 s**）禁 **B+C**。共用窗 **6 / 0.4 / 14 s**。变道/转向灯 **只抑 B/C**（A 持续；debug `intent_suppress_bc`）。不用手轮/ay。一级 `ego_sway_warn`；二级需 `sway_upgrade_enabled`（现网 **false**）。JSONL：`planner_sway`。

### 5.6 动力学诊断 `DynamicsMonitorTask`（进 Ledger，WARNING，不开盒）

四路均仅 **WARNING**、不禁轴、不开盒。走查：[`tasks/risk/dynamics/`](../../modules/safety_guardian/tasks/risk/dynamics/)。

| 子功能 | 判据摘要 | 写到哪 |
|---|---|---|
| 湿滑 | `|slip|=|(v−v_wheel)/v|`；**四轮 OR**；默认 **10% / >3 帧**；高速雨刮 `wiper==6` 持续 **30 s** 后降门 **7% / >2 帧**（雨刮不单独亮灯）。须 `v > 1 m/s` | issues `SLIPPERY_ROAD` + `EGO_SLIPPERY_ROAD`；内部 `road_slippery_warn`，外发 OR 进 **`ego_rollover_warn`** |
| 侧翻 | LTR=`2·ay·h/(T·g)`；\|LTR\| > **0.4**；h 按 control→EBS 质量在 **1.878～2.08** 插值（20～48 t）；`v>1`、\|ω\|≥0.05；连续 **≥2** 帧 | issues `VEHICLE_ROLLOVER` + `EGO_ROLLOVER` + **`ego_rollover_warn`** |
| 漂移 | 自行车 `yaw_ref`（`steer_rad/steer_ratio`，ratio≈**24.85** 自 truck_config）；排除不足转向；`v>15 kph`、\|ay\|>**4**、舵速≤**2 rad/s**、\|yaw_err\|>**0.6**，持续 **>1.5 s** | issues `VEHICLE_DRIFTING` + `EGO_DRIFTING`；内部 `ego_drifting_warn`，外发 OR 进 **`ego_rollover_warn`** |
| 制动能力不足 | **A∨B∨C**：A 制动跟踪（`a_cmd`=control 与上帧 SG 更严 vs 底盘 ax）；B `ebs_fault` 失效门（当帧）；C `(control_clamped−ebs)/control_clamped` > **0.30**。须 `v>1`（A/C） | issues `INSUFFICIENT_BRAKING_CAPACITY` + `EGO_INSUFFICIENT_BRAKING` + `ego_inssufficient_braking_warn` |

帧末 `alarm_hold_` 对 **全部** `alarms.*` 做最短保持（`risk.min_alarm_hold_sec` 默认 **1.5 s**），与各检测器内部连续帧闩锁是两层。分类 `consecutive_frames` 默认 **2**。`lon_brake.response_time_sec=0.5`、`decel_gain=1.2`、`safety_dist_m=3/3/3/3/4/4.5`。

---

## 6. 双门槛（HMI vs 账本）

分类预警故意拆开：

1. **HMI**：检测器几何/运动门槛 + 连续 N 帧 → `alarms.*.active`。可以相对松，给人看。
2. **账本**：同一闩锁触发时写一条 Evidence；severity 按 4.4，约束按 5.4。给 Action 用。

因此会出现：HMI 已经亮着，账本仍是 WARNING → 不开盒，但后向 / 侧向约束可能已生效。

预测 / OCC / 编队没有 HMI。

---

## 7. 动作约束：全账本投票

约束合并发生在 Action（`SearchSpaceTask`），规则由 Risk 的 `SuggestedAction` 禁轴决定。

- 刹车 = **AND**：一条 `lon_not_action == BRAKE` 就关刹。
- 禁左 / 禁右 = **OR**：`LEFT`/`RIGHT`/`BOTH` 合到对应侧；`BOTH` 等于两侧都禁。
- **不看 severity**：WARNING 后向、WARNING 远处挤压同样投票。
- **没有 primary 豁免**：前方 IMMINENT（或更高档）不能否决后向禁刹。
- 默认票（`NONE`/`NONE`）在合并时跳过，避免空转。
- `min_lateral_offset_m` / `target_deceleration_mps2` **不合票**，只读 primary。

当前会改票的只有：

| 票 | 谁 |
|---|---|
| 禁变道侧（不禁刹） | 后向快速接近 |
| 禁被挤/VRU 一侧，可刹 | 挤压、侧向 VRU；两侧命中 → `BOTH` |
| 默认 `NONE`（不否决他票） | 前车 / 前 VRU / 逆行 / 编队 / 前盲区 / 规划 / 动力学 |

---

## 8. 下游合同（Action 读 Risk 的方式）

SearchSpace 对 Ledger 做两件事，互不替代：

### 8.1 选 primary（开盒挂名）

必须同时：

- `IsPrimarySearchRiskType(type)`：障碍类，且不是 `FRONT_BLIND_ZONE`
- `severity ≥ IMMINENT`

多条合格时用 `BetterRiskEvidence`。盒上的 `primary_evidence_id` / `source`（现为 `RiskType`）/ `target_id` / `severity` 抄这一条。primary 若带 `min_lateral_offset_m` / `target_deceleration_mps2`，Search 用它们当地板，仍受配置横移上限 / 盒内最大减速度封顶。

WARNING、前盲区、规划、动力学 **不当 primary**。`REAR_FAST_APPROACH` 若证据 ≥ IMMINENT 可当 primary（当前证据固定 WARNING，故不开盒）。没有合格证据则 `valid=false`，不开盒。

### 8.2 合约束（关轴）

有 primary 之后，把账本按 type/severity 分档打开/关闭统一动作盒（本车道 / 旁车道 / 仅刹车 / 小刹）。后向只关旁车道变道侧，前方 IMMINENT 时不否决仅刹车。细节见
[SearchSpaceTask算法.md](../../modules/safety_guardian/docs/SearchSpaceTask算法.md) 与
[TrajectorySearchTask算法.md](../../modules/safety_guardian/docs/TrajectorySearchTask算法.md)（现行已不再用五档开盒）。

### 8.3 搜轨迹顺序

Search **只认盒子**：本车道 → 本车道+小刹 → 刹得住才仅刹车 → 刹不住才旁车道 → 旁车道也没有再紧急刹。`prefer_direction` 决定同一档内先试哪一侧。后向不再把整盒关死。

盒的物理尺子（横移上限、最大减速度、时域）来自配置 / 车身能力，**不随 primary 的 TTC 缩放**。时域目前绑死预测碰撞的 `future_trajectory_horizon_sec`（conf 默认 **5.5 s**）。

---

## 9. 明确不做

- 不在 Risk Task 内裁剪「只留最严重一条」；全量进账本。
- 不根据 `alarms.active` 开动作盒。
- 规划 / 动力学进 Ledger（WARNING），**不**驱动 SearchSpace 开盒。
- `InputHealthTask` 当前不产出。
- 预测碰撞只判断 WARNING，不写账本。OCC 碰撞 debug 同样 WARNING；闩锁后写内部 `OCC_BODY_COLLISION`（WARNING）+ 方向灯。账本里的分类预警仍由前车/VRU 等写入。
- Risk 不实现多边形距离、不画可视化、不发 `GuardianOutput` 控制量。

---

## 10. 代码索引

| 内容 | 路径 |
|---|---|
| 流水线 + 摘要 | `tasks/stages/risk_assessment_task.cc`、`stage_info_log.h` |
| 碰撞聚合 | `tasks/risk/collision/collision_risk_task.cc` |
| 预测碰撞 | `tasks/risk/collision/prediction_obstacle_collision_task.cc` |
| OCC | `tasks/risk/collision/occ_collision_task.cc` |
| 分类总装（7 HMI） | `tasks/risk/collision/classified_risk_task.cc` |
| 分类账本/约束 | `tasks/risk/collision/classified_alarm_utils.h` |
| 编队 | `tasks/risk/platoon/platoon_safety_task.cc` |
| 规划诊断 | `tasks/risk/planning/` |
| 动力学诊断 | `tasks/risk/dynamics/` |
| Evidence / Ledger | `common/risk/risk_evidence.h`、`risk_evidence_builder.h`、`risk_ledger.h` |
| 身份键 | `common/risk/risk_identity.h` |
| 排序 | `common/risk/risk_ordering.cc` |
| 下游开盒 | `tasks/action/search_space_task.cc` |
| 下游先让后刹 | `tasks/action/trajectory_search_task.cc` |
