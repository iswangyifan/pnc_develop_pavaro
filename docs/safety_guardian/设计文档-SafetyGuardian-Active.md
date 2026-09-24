# 设计文档 · SafetyGuardian Active

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | Active / 响应动作：开盒、搜轨迹、跟踪、输出门 |
| 入口 | `ResponseActionTask` |
| 配置 | `lateral_escape.*`、`ego_capability_limits.*`、`collision.future_trajectory_horizon_sec` |
| 代码 | `modules/safety_guardian/tasks/action/`、`tasks/stages/response_action_task.cc` |
| 上游 | [Context](./设计文档-SafetyGuardian-Context.md) → [Risk](./设计文档-SafetyGuardian-Risk.md) |
| 事实基线 | 以当前分支代码为准 |

本文的 Active 即代码里的 `ResponseActionTask`。Risk 只记账；Active 只读 `RiskLedger`，不读 `alarms.active`，不读 `ModelIssue`。

---

## 1. 结论先行

Active 把本帧账本收成**一个**统一动作盒（本车道 / 旁车道 × 左 / 右 × 是否叠小刹，外加仅刹车），再在盒里按固定顺序选出一条轨迹并跟住。不保留 AEB / AES / LTCP 功能名，但覆盖这三套的效果。

```text
RiskLedger + WorldModel
  → SearchSpaceTask        开不开盒、各档能不能走
  → TrajectorySearchTask   横向避让 FSM（IDLE/ACTIVE）→ 搜或锁存跟随
  → TrajectoryTrackingTask 同一套 FSM → 填 GuardianOutput
  → ApplyOutputGuards      权限不够则剥掉命令
```

横向避让进退见 [设计文档-SafetyGuardian-状态机.md](./设计文档-SafetyGuardian-状态机.md)。

| 档 | 谁决定开 | 谁真正用 |
|---|---|---|
| 仅刹车 `allow_brake` | 纵向权限 AND 账本硬票；后向 WARNING 软票在前方 IMM+ 时忽略 | Search 第 3 档 |
| 小刹 `allow_small_brake` | 纵向权限 AND 非硬禁刹 | 叠在横向档上 |
| 本车道左/右 | 横向权限 + 剩余宽度（不要求虚线/邻道）AND 账本没禁该侧 | Search 第 1–2 档 |
| 旁车道左/右 | 虚线/邻道/占用（仿 eAES）AND 账本没禁该侧；后向只关变道侧 | Search 第 4–5 档 |
| `allow_left/right` | 本车道 OR 旁车道（兼容别名） | log / 旧字段 |

`search_required = 任一档开着`。全关时盒仍 `valid`，不搜轨迹。

搜索顺序固定：**本车道躲 → 本车道+小刹 → 刹得住才仅刹车 → 刹不住才旁车道（可叠小刹）→ 旁车道也没有再紧急刹**。左右在同一档内按 `prefer_direction`（躲开账本威胁侧）先试。CRITICAL 不跳过旁车道。

---

## 2. 流水线与工作区

```text
ResponseActionTask
  ├─ SearchSpaceTask
  ├─ TrajectorySearchTask
  └─ TrajectoryTrackingTask
```

`ActionWorkspace` 只持有两块数据，没有独立候选仲裁链：

| 结构 | 含义 |
|---|---|
| `TrajectorySearchSpace` | 本帧动作盒 |
| `SelectedTrajectory` | Search 选出的那一条 |

横向几何、动力学、挂车校验在 `tasks/action/lateral_escape/`，跟踪控制在 `tasks/action/control/`，都是 Search / Tracking 的内部算法，**不拥有选择权**。

发布层 `SafetyGuardian::ApplyOutputGuards` 再按 `control_permission.configured_level` 剥刹车 / 转向。输入健康只记账、不挡控制输出。SearchSpace **在盒内**同时看配置的纵向权限（刹车轴）与横向权限（左右轴）；出口门是第二道防御。

帧末 `stage_info::LogResponseActionSummary`：非纯 OBSERVE / 有搜索或有效轨迹时 INFO；SearchSpace 明细默认 DEBUG。

---

## 3. SearchSpace：开盒

一遍扫描账本：选 primary + 收约束票。没有 primary → `valid=false`，后面两步空转。

### 3.1 谁能当 primary

三道门全过才进候选：

| 门 | 过 | 不过 |
|---|---|---|
| 来源 | `PLATOON` / `CLASSIFIED` | 其他（预测 / OCC 不写账本） |
| 紧急度 | **IMMINENT 或 CRITICAL** | WARNING：可改约束，不开盒 |
| 特例 | 其他分类 | **后向快速接近**：永远 WARNING，且即使升档也不当 primary |

多条合格时 `BetterRiskEvidence`：severity → source 优先级（分类 85 > 编队 75）→ 距离/TTC 越小越急 → confidence。

Primary 只决定盒上挂名（`primary_evidence_id` / `source` / `target_id` / `severity`）。约束按 type/severity 分档，见 3.3。

例：前方分类 IMMINENT 当 primary，后向 WARNING 不当 primary；后向只关旁车道变道侧，**不关**前方仅刹车和本车道。

### 3.2 盒参数（跟哪条 primary 无关）

选完 primary 后先盖章（身份来自证据），再定尺（数字来自配置 / 车身）：

| 字段 | 默认来源 | 谁用 |
|---|---|---|
| `required_clearance_m` | `lateral_escape.required_clearance_m` = 0.8 m | 旁车道 freespace 判定 |
| `in_lane_shift_max_m` | 标线剩余宽度，夹到 `in_lane_max_offset_m` = 0.5 m | 本车道带 |
| `neighbor_shift_min/max_m` | 本车道上限之后 … `lateral_shift_m` = 3.5 m | 旁车道带 |
| `small_deceleration_mps2` | `−lateral_escape.decelerate_mps2`，默认 2.0 | 横向叠小刹 |
| `deceleration_max_mps2` | 能力上限，否则配置，再否则 5.0 | 仅刹车封顶 |
| `horizon_sec` | **永远** `collision.future_trajectory_horizon_sec` = 4.0 s | 选定轨迹有效期 |
| `action_start/complete` | 帧时间 / start+horizon | 目前不截断搜索 |
| `search_time_budget_ms` | 结构体默认 40 | 横向截止 |
| `deceleration_min/step` | 0.5 / 0.5 | 所需减速度向上取整 |

CRITICAL 不改五档顺序。OCC / 编队当挂名时，时域仍是预测那根尺。

`warning_only`：**没有**任一搜索档打开，且 **纵向刹车权限未释放** 时置位。TrajectorySearch 见到后出 `type=WARNING`、无点列。有 primary、各档因账本/场景全关但权限已释放时：`warning_only=false`，`search_required=false`，只抄挂名。

### 3.3 约束合并

一次遍历：选 primary，并按 **type + severity** 分档投票。WARNING 不开盒，但能关轴。

- 前车 / 前 VRU / 逆行 / 多 VRU / 异常 VRU / 编队 FCW，IMM+：前方需求，仅刹车保持可开
- 挤压 / 汇入 / 侧 VRU / 加塞：禁命中侧的**本车道和旁车道**
- 后向快速接近：只禁 **旁车道变道侧**；BRAKE 为软票——有前方 IMM+ 时不关仅刹车，无前方需求时关仅刹车；不关本车道、不关小刹
- IMM+ `ForbidsBrake`：硬关仅刹车
- `min_lateral_offset_m` / `target_deceleration_mps2`：所有 IMM+ 取 max，分别抬对应横移带 / 仅刹车下限

没有 primary 时，本遍算出的约束丢弃，不开盒。

### 3.4 各档能不能开

```text
allow_brake = 纵向权限 && !硬禁刹 && !(软禁刹 && !前方IMM+)
allow_small_brake = 纵向权限 && !硬禁刹
allow_in_lane_*  = 横向权限 && 剩余宽度≥步长 && !账本禁该侧 && !本车道占用
allow_neighbor_* = 横向权限 && 虚线/邻道/覆盖 && !占用 && !账本禁该侧（含 hold）
allow_left  = in_lane_left  || neighbor_left
allow_right = in_lane_right || neighbor_right
search_required = allow_brake || allow_left || allow_right
```

本车道不要求虚线、不要求邻道；路沿当硬边界，剩余宽度对标 LOCP `max_offset`。旁车道沿用原 `EvaluateLaneDeny` + 场景 hold。实线 / 无邻道 **只关旁车道**。

`side=+1` 为左（车体 y>0），`-1` 为右。**旁车道**场景侧左右各算一遍：

1. `lateral_escape.enabled`
2. `configured_level >= LONGITUDINAL_LATERAL`（横向权限）
3. 自车 `HasTimeTrajectory()`
4. 车道类型允许跨（仿 EAES）
5. freespace 认为这一侧有空隙（无数据则放行）
6. **侧向开合滞回**：只对旁车道 raw 场景做 `UpdateHold`（默认 `open_frames=1`，`close_frames=3`）

**车道 `EvaluateLaneDeny`（仅旁车道）**

先算看到多远 `end_m`：v < 10 km/h → 10 m；否则 `max(10, v²/(2×2.0))`，v 最高按 90 km/h。

最近一条标线必须是精确的 `LANE_MARK_DASHED`（不是路沿/护栏），且覆盖 `[0, end_m]`。外面还要有邻道或路宽 ≥ 3 m。没有标线 → 禁旁车道该侧。双虚线、一边实一边虚目前都不算可跨。

**freespace `FreeSpaceAllowsSide`**（只挡旁车道，偏松）

空隙宽度 `max(0.8 m, 半车宽)`，默认半宽 1.3 m → 实际常按 1.3 m。

| 情况 | 结果 |
|---|---|
| 无效或没有采样 | **允许** |
| `[0, end_m]` 没有有效采样 | **允许** |
| 任意一个 s 上有一段 interval 从中心盖到 `±free_l` | **允许** |
| 有采样但都不够宽 | 不允许旁车道 |

没车道线禁旁车道、没 freespace 放行。真堵死交给 Search。

刹车轴在盒内已看纵向权限；`ApplyOutputGuards` 出口再剥一遍。

---

## 4. TrajectorySearch：在盒里选一条

本步 **只认盒子**，按固定五档顺序取第一条可行。不重选 primary，不改档位开关，不发控制。`SelectedTrajectory.lateral_band` 区分本车道 / 旁车道。

产出只有 `ActionWorkspace.selected_trajectory`。`lateral_escape/` 是内部几何与动力学，**没有选择权**：Task 决定试哪条、何时停。

横向搜不搜、跟不跟，先过 [状态机](./设计文档-SafetyGuardian-状态机.md)；非 `ACTIVE` 本步直接返回。

### 4.1 入口

每帧先把 `SelectedTrajectory` 和 `lateral_escape_debug` 清空，再跑状态机。非 `ACTIVE` 把 FSM reason 写进 `selected.reason` 后返回。`ACTIVE` 且已锁存逃逸路径则填回选定轨迹（可叠刹车）。其余才开搜：

| 条件 | 结果 |
|---|---|
| `space.valid == false` | 空结果，直接返回 |
| `warning_only` | `type=WARNING`，`valid=true`，没有点 |
| 无 `search_required`，或自车没有时间轨迹 | 只抄挂名（证据 ID / severity / horizon），`valid` 仍是 false |
| 其余 | 开始搜 |

挂名一律来自盒子上的 primary，不是账本里别的约束票。

### 4.2 读什么

| 读 | 用途 |
|---|---|
| `TrajectorySearchSpace` | 各档开关、两套横移尺、小刹/满刹、时域、时间预算 |
| `RiskLedger.FindEvidence(primary_id)` | 估仅刹车所需减速度 |
| 自车预测轨迹 | 刹：沿原路径削速度；让：当参考中心线 |
| `processed_prediction_obstacles` + `processed_occ_polygons` | 横向清距 / 挂车清距 |
| `lane_lines` | 横向扫掠不得压实线 / 路沿 / 护栏 |
| `EgoCapabilityLimits` | 横加、转角、转速、挂车铰接 |

**不读** `alarms.active`、`ModelIssue`、权限（权限已在开盒和出口门）。不回头改盒子。

### 4.3 所需减速度

只看 **primary** 那条证据，自车速度 `v = SpeedMpsOr(0)`：

| 有什么 | 公式 |
|---|---|
| primary 带 `target_deceleration_mps2` 且未禁刹 | 直接用该值（仍受盒内最大减速度封顶） |
| 否则有效 `longitudinal_distance_m` | `v² / (2s)` |
| 否则有效 `ttc > 1e-3` | `v / ttc` |
| 都没有 | 无穷大（当成刹不住） |

有效 = 有限且绝对值 `< 1e8`。距离 ≤ 1 mm 也走 TTC 分支。

侧向障碍的纵向距离可能偏小，会把「刹得住」算得过乐观——这是默认先刹路径的风险，侧向三类用「先让」避开。估出来的减速度 **只用于要不要走最小刹、刹多少**；横向候选自己带配置减速度，不吃这个数。

### 4.4 搜索顺序

固定五档，命中即停，不做多候选打分：

```text
1. 本车道躲（decel=0，尊重 allow_in_lane_*）
2. 本车道躲 + 小刹（allow_small_brake）
3. 仅刹车：allow_brake 且所需减速度 ≤ 上限（刹得住）才出最小刹；否则跳过
4. 旁车道躲 / 旁车道+小刹（刹不住才到这里，对标 AES）
5. 旁车道也没有：allow_brake 则紧急刹降速；否则不发刹
```

同一档内左右按 `prefer_direction`（躲开账本威胁侧）先试。某档对应 `allow_*` 为假则跳过。横向碰撞/动力学/挂车仍走 `EvaluateLateralEscapeOptionWithDynamics`。CRITICAL 与 IMMINENT 同一条链，不在第 3 档提前紧急刹。无自车时间轨迹 → 不搜。每帧清空 `lateral_escape_debug`。

### 4.5 最小刹车

减速度向上取整到盒子步长（默认 min 0.5、step 0.5），再夹到 `deceleration_max`：

```text
decel = min(max, ceil(max(min, required) / step) * step)
```

轨迹：沿自车预测路径把减速度积分进去。`s(t) = min(v²/2a, v·t − ½ a t²)`，到停住后后续采样钉在停车点，速度为 0。**不改横向几何，不再跑碰撞查询**，直接标 `collision_avoidable=true`、`check.collision_free=true`。

含义：盒子已经认为 primary 用这段距离刹得住；Search 相信这个合同，不二次验。点列与「沿当前路刹停」一致，给 Tracking / debug 用。

### 4.6 横向：第一条可行的最小横移

时间预算默认 40 ms（盒子 `search_time_budget_ms`）。超时的候选判失败，继续下一条；全失败再走刹兜底。

**障碍从哪来**

- Prediction：processed 轮廓盒；`!is_static` 才带速度；有加速度则带 `ax/ay`（清距外推用 `v·t + ½a·t²`，对齐 eAES MotionPlanner）。
- OCC：processed 多边形，速度 / 加速度原样带上。
- 再按轨迹 AABB 膨胀过滤（横移上限 + 清距 + buffer + 车身半宽/前后伸出）。动态目标用恒加速外推到轨迹末端时间，做粗包围盒。
- **强制保留**盒子 `target_id` 对应的主目标（MotionPlanner 始终先检主目标，再检其余 OD），避免 AABB 误滤。

**参考线**

自车预测轨迹，s∈[0, `max_consider_path_s_m`]（默认 40 m），约 1 m 抽一个点。

**枚举**

```text
for shift = lateral_shift_min … max  step 0.2 m     // 默认 0.2 … 3.5
  for direction in {+1 左, −1 右}                    // 同档先左后右
    跳过盒子关掉的那一侧
    EvaluateLateralEscapeOptionWithDynamics(...)
    第一条 option.valid → 选中，立刻返回
```

不调用 `EvaluateBestLateralEscapeOption*`，也不用 `SelectLateralEscapeOption`（那套是「每侧先找最好、再比左右」；本 Task 要的是全局第一条最小动作）。

**一条候选要过的关（全过才 `valid`）**

1. **车道 / 路沿**：把车身按横移扫掠成多边形。实线 / 路沿 / 护栏 / `ROAD_BOUNDARY` 与扫掠净空须 ≥ `min_restricted_line_clearance_m`（0.05 m）。虚线不算限制线。`require_lane_boundary=true` 时，没有车道数据或看不到路沿 → 不可驶。这比开盒时的「必须是虚线才开轴」更严：开轴只问能不能跨，这里问扫掠会不会压实线。
2. **障碍清距**：路径查询（可带目标恒速）相对车身（半宽 + `lateral_buffer` 0.2 m）。须 ≥ `required_clearance_m`（0.8 m）。超时当 0。无障碍 → 无穷大，过。
3. **造路径**：沿参考线法向横移。横移用 smoothstep 爬升，爬升长度 `clamp(4·shift, 8, 18)` m。航向按相邻点重算。
4. **牵引车动力学**（`dynamics_validation_enabled`）：曲率 → 前馈转角 `atan(L·κ)·ratio`（轴距 5 m、传动比 18）。横加 `v²κ`、转角、转速不得超过能力上限（默认 3 m/s²、540°、495 °/s）。用的是原预测速度。
5. **挂车**（底盘已挂且 `ego_geometry.trailer.enabled`）：铰接初值来自 TrailerDetection；积分挂车航向；铰接角/角速度不得超过 45° / 25 °/s；挂车扫掠对障碍清距 ≥ 0.5 m，且挂车也不得压限制线。铰接初值没有 → 整条候选失败。

过关后再按 AES 减速度（默认 2.0 m/s²）把路径纵向积分刹停，与最小刹车同一套 `s(t)`。Tracking 跟的是这条已减速的点列。

过关后写入：

| 字段 | 值 |
|---|---|
| `type` | `LATERAL_LEFT` / `LATERAL_RIGHT` |
| `lateral_shift_m` | 该候选横移 |
| `deceleration_mps2` | `min(max(0, −lateral_escape.decelerate_mps2), 盒上限)`，默认 **2.0**，不是所需减速度 |
| `points` | 带曲率 / 前馈转角 / 可选挂车状态的让行路径 |
| `collision_avoidable` | true |
| `check.min_distance_m` | 障碍清距 |

reason：`first feasible minimum-action lateral trajectory`。

### 4.7 紧急刹

横向全失败，且不能走最小刹时：`type=EMERGENCY_BRAKE`，减速度 = 盒上限，轨迹同样只削速度、不改路径。`collision_avoidable=false`，`check.rejection_reason=no collision-free trajectory found`。明确：**最强能用的刹，不保证避开**。

### 4.8 选出的类型

| `ResponseTrajectoryType` | 何时 | 避撞合同 |
|---|---|---|
| `NONE` | 没搜或搜完仍无效 | 无 |
| `WARNING` | `warning_only` | 无点、无命令 |
| `BRAKE` | 最小够用刹 | 相信距离公式，未再查碰撞 |
| `LATERAL_LEFT` / `RIGHT` | 第一条过关的让 | 几何 + 动力学 + 挂车已过 |
| `EMERGENCY_BRAKE` | 让不开且刹不够用 | 未验证 |

`valid_until = 帧时间 + horizon`（默认 4.0 s）。Tracking 目前不按这个截止丢掉轨迹，只抄身份。

---

## 5. TrajectoryTracking：变成命令

本步 **不再搜、不再读账本**。只把 `SelectedTrajectory` 译成候选 `GuardianOutput`。最终发不发出去，是 `ApplyOutputGuards` 的事。

### 5.0 跟踪测试模式（调跟踪器用）

配置 `lateral_escape.tracking_test_use_planning_path`（默认 `false`）：

| 开关 | Tracking 跟随的路径 |
|---|---|
| `false`（生产） | `TrajectorySearchTask` 写入的避让 / 制动 `SelectedTrajectory` |
| `true`（调试） | 与 control `LatController` 相同：原始 `ADCTrajectory.trajectory_point`（`Planning().trajectory`）。**不跟** `path_point`、跟踪误差平移后的 `ego_predicted_trajectory`、`control_adjusted_planning_trajectory`。强制按横向跟踪，不强制制动 |

打开后会覆盖 `action_workspace.selected_trajectory`，方便 debug / visualizer 看到真实跟随对象。**仅用于跟踪闭环调参，量产保持关闭。** 该模式只在 `IsHnpStatusReady`（主功能已激活：CONTROL / MRM）时计算并输出；HNP_OFF / READY / REJECT / FAILURE 或字段缺失时 Reset 跟踪器、不跟规划曲线、不写转角。控制是否下发只看 `control_permission.configured_level`，输入健康不剥转角。

### 5.1 入口

先清空制动 / 转向有效位和数值，并把 `state` 设为 `OBSERVE`，同时清空 `trajectory_tracking_control`。

生产路径（非跟踪测试）先跑与 Search **同一套** [状态机](./设计文档-SafetyGuardian-状态机.md)。非 `ACTIVE`：跟踪器 Reset，reason 用 FSM 的 `lateral_avoidance_reason`，不发转角/刹车。`ACTIVE` 但本帧 `selected` 无效、且锁存路径仍在：从 `followed_escape_path` 填回再跟。

无 `selected.valid` → 控制量保持空，跟踪器 Reset，只清锁存路径（**保持 ACTIVE**，让下一帧 Search 再搜），返回。有有效轨迹则抄追溯：

| `GuardianOutput` | 来自 |
|---|---|
| `selected_trajectory_id` | `trajectory_id`（帧序号） |
| `primary_risk_evidence_id` / `controlling_evidence_id` | `evidence_ids.front()`，即盒子 primary |
| `risk_severity` / `source` / `target_id` / `reason` | 选定轨迹上的挂名 |

挂的是 **SearchSpace 的 primary**，不是禁轴那张约束票。

### 5.2 按类型填命令

| 类型 | `GuardianState` | 制动 | 转向 |
|---|---|---|---|
| `WARNING` | `WARN` | 无 | 无 |
| `BRAKE` | `OVERRIDE` | `decelerate = −deceleration` | 无 |
| `LATERAL_*` | `OVERRIDE` | 同上（AES 默认 −2 m/s²） | `LateralTracker` |
| `EMERGENCY_BRAKE` | `FAILSAFE` | 满减速度 | 无 |
| 横向但跟踪失败 | **改成 `FAILSAFE`** | 改用 **盒子** `deceleration_max` | 关掉 |

`REQUEST_MAIN_FUNCTION` / `CONSTRAIN` / `RECOVER` 本步不写。

横向即使选中，也会带一条制动；AES 不是纯转向。

### 5.3 横向跟踪器（Stanley）

`LateralTracker` 已换成 Apollo L4 `stanley_controller` 的控制律。跨帧记住上一拍转角与数字滤波 / 横向积分状态。无有效轨迹、`WARNING`、纯刹、紧急刹都会 `Reset()`。

配置：`modules/configs/safety_guardian/stanley_controller_conf.pb.txt`（`lateral_escape.stanley_controller_conf_file`）。车体参数（轴距 / 转向比 / 最大方向盘转角）来自 `truck_config.pb.txt`，缺省回落到 `lateral_escape.tractor_wheel_base_m` 等。

失败立刻 `Reset()` 的情况：轨迹无效、点数 < 2、无定位、转向故障、Stanley 配置加载失败。

成功路径（Stanley 控制律，预瞄按路径距离计算，不含 CSV / 自学习 / 导航坐标变换）：

1. 将自车位置投影到最近路径线段，插值匹配点的位置、航向和曲率，求横偏 `e`、当前航向误差 `Normalize(ego_heading − target.theta)`；按 `(v_kph, |κ|)` 查表得预瞄时间，以自车当前速度计算 `lookahead_m = v_mps × preview_time`，从匹配点沿路径累计几何长度并插值得到预瞄点。航向反馈误差 `preview_heading_error = Normalize(ego_heading − lookahead.theta)`（自车航向对预瞄参考航向，不是参考点航向对预瞄航向）。不依赖路径点的 `relative_time`、速度或 `s`；重复点跳过，距离超出剩余路径则取末点，零车速取匹配点。航向按最短角差插值，避免跨 ±π 跳变；调试索引对插值点记录所在线段的起点索引，对顶点记录该顶点索引。
2. 横向反馈：`atan2(-k(v,|e|)·e, clamp(|v|, v_min, 100))`，再乘转向比，输出为方向盘百分比。
3. `|e|>0.25 m` 时清积分；否则 `ki=0.07` 的横向积分项。
4. 航向反馈：`preview_heading_error = Normalize(ego_heading − lookahead.theta)`，即自车航向与预瞄参考航向之差；`heading_err_gain_scheduler(v)` 只作用在这项上。预瞄时间查表恒为 0.3 s。
5. 曲率前馈（`enable_curvature_feedforward`，当前配置打开）：从当前参考点沿路径走 `v × curvature_feedforward_preview_time` 取 κ。等效轴距与 `lat_controller` 相同：`L = L0 · (1 + k_delta(mass) · clamp(v, 1, 20)²)`。**L0 只读** `stanley_controller_conf.pb.txt` 的 `curvature_feedforward_wheel_base`（默认 5.9 m），不跟 `truck_config`；未配或 ≤0 才回落到牵引车几何轴距。`k_delta_gain_scheduler` 默认空载 17000 kg → 0.001、满载 49000 kg → 0.003。再 `atan(L·κ)` 乘转向比，与横向反馈、航向反馈、积分一起夹到 ±100%。路径不够则取末点。
6. 夹到 ±100% 后换成方向盘角度；再按 `steer_gain_scheduler` / `steer_rate_gain_scheduler` 限幅。
7. 可选横摆角速度反馈（默认关，`enable_yaw_rate_feedback`）：用法对齐 `lat_controller`。`e_ω=(ω-κv)-0.5(δv/L-κv)`，MeanFilter(10)，质量自适应 PID（P∈[0.3,1.0]，`ki=0.3`）再乘 `yaw_rate_err_gain_scheduler` 与 `L/v`，大曲率/低速抑制，最后按 `yaw_rate_steer_limit_scheduler` 限幅后叠加。
8. 转角微分项（默认开，`kd_steer=0.2`）：`kd_steer·(δ_meas[k-1]-δ_meas[k])`，抑制 EPS 迟滞/超调；设为 0 关闭。
9. 转角零偏：读 Control `lateral_debug.steering_offset`（与 STEER_ANGLE_OPTIMIZER 同源，方向盘 deg），`v≥0.5 m/s` 且非停车时加到限幅后、转速限制前的输出上。
10. 停车锁转角：`|v| < steer_angle_not_move_threshold`（默认 0.15 m/s）时保持上一拍输出，方向盘不再动。
11. 接管斜率：Guardian 横向控制激活的第一拍，用当前实测方向盘转角作为斜率限制起点，再往目标转角靠，避免第一拍跳变。

输出 `limited_steering_deg`、`steering_rate_degps` 进 `GuardianOutput`。误差与各步转角写入 `trajectory_tracking_control`。ARM/x86 都用 `AINFO SG_CONTROL` 打相同内容；x86 额外写入完整 debug frame JSONL（与 OCC、轨迹等对齐）。车上禁止写 JSONL（见 `modules/safety_guardian/PRINCIPLES.md`）。

### 5.4 跟踪失败 = 失效安全

不沿用半截转向。减速度改成盒子最大，`steering_isvalid=false`，`state=FAILSAFE`，reason 追加 `lateral tracking failed: …`。与 Search 的 `EMERGENCY_BRAKE` 同类：宁肯满刹，不发不可跟的转角。

### 5.5 能力限幅

`LimitCandidateAction`（跟踪成功或失败都会跑）：

- `emergency_brake_required = decelerate_isvalid`
- `emergency_steering_required = steering_isvalid`
- 制动夹到 `[min_allowed_decelerate, max_allowed_decelerate]`（默认 −5 … 0）
- 转角 / 转速再夹一次能力上限

能力 `limits.valid=false` 时跳过夹紧，有效位仍按上面置。

### 5.6 明确不在这里做

- 不自己判进退避让：进退只走 [状态机](./设计文档-SafetyGuardian-状态机.md)（Search 已算过则本序列号不再转）。
- 不按 `valid_until` 丢弃过期轨迹。
- 不根据横偏回退到「换一条让」；失败只满刹并清锁存路径，FSM 仍保持 ACTIVE。
- 不发布 topic；权限剥命令在组件出口。

---

## 6. 输出门

`ApplyOutputGuards` 在组件出口只看配置，不看输入健康 / `released_level`：

| `configured_level` | 刹车命令 | 转向命令 |
|---|---|---|
| MONITOR_ONLY | 剥掉 | 剥掉 |
| ALERT_ONLY | 剥掉 | 剥掉 |
| LONGITUDINAL_BRAKE | 保留 | 剥掉 |
| LONGITUDINAL_LATERAL | 保留 | 保留 |

MONITOR_ONLY 连告警发布也会被挡住（在 conversion 侧）。盒内可能已经搜过轨迹，门只保证发不出去。健康检查仍写入 `released_level` / blockers，只用于 debug。

---

## 7. 典型本帧

**A. 仅前方分类 1.5 s 重叠（IMMINENT）**  
primary = 前车。本车道与旁车道均可 → Search **先试本车道**，不成再本车道+小刹；刹得住才仅刹车，刹不住才旁车道。

**B. 前方 CRITICAL + 后向 WARNING**  
primary 仍是前方。后向只关旁车道变道侧；仅刹车和本车道仍开。Search 先本车道；刹得住才仅刹车，刹不住才旁车道，再没有才紧急刹。

**C. 左侧挤压闩上（账本 IMMINENT，禁左，可刹）**  
primary = 挤压。先搜本车道右；不成 +小刹；刹得住才仅刹车，刹不住才旁车道右。

**D. 前方碰撞 + 左侧挤压**  
约束禁左（本车道+旁车道）。Search 仍先本车道右；刹得住才仅刹车，刹不住才旁车道右，再没有才紧急刹。

**E. 仅分类前车 WARNING**  
不当 primary，不开盒。HMI 可以亮。

**F. 已选出 LATERAL_RIGHT，本帧横偏 > 2 m 或航向误差 > 25°**  
Tracking 失败 → `FAILSAFE`，发盒上最大减速度，不发转角。

**G. 有 primary，配置仅为 ALERT_ONLY**  
账本可刹也被配置关死 → `search_required=false`，`warning_only=true` → Search 出 WARNING，不发控制。

**H. 实线挡旁车道 + 前方 IMMINENT**  
旁车道关、本车道开 → 先本车道微让，不成再刹。

**I. 账本 IMMINENT → 进入 ACTIVE，规划轨迹仍撞障碍**  
Search 搜或锁存跟随；账本清空后只要规划轨迹还撞，保持 ACTIVE，不退出。

**J. ACTIVE 且规划轨迹连续 3 帧无碰撞**  
退出 IDLE，清锁存路径。之后规划轨迹再撞也不会重入，必须重新看到 ≥IMMINENT 证据。

---

## 8. 明确不做

- 不读 `alarms.active` 开盒。
- 不把规划 / 动力学 `issues` 当动作输入。
- 不按 primary 的 TTC 缩放横移 / 减速度上限。
- 横向搜索不取多候选最优，取第一条可行；不用 `SelectLateralEscapeOption` 比左右。
- 最小刹车不再查碰撞；紧急刹不保证避撞。
- Search 横向档默认 decel=0；叠小刹才用 `small_deceleration_mps2`。所需减速度只用于仅刹车档。
- Tracking 不自己换轨迹；进退避让只走 [状态机](./设计文档-SafetyGuardian-状态机.md)。跟丢满刹并清锁存路径，保持 ACTIVE。
- 退出避让只看规划轨迹连续无碰撞，不看账本是否已空；重入必须证据 ≥IMMINENT。
- SearchSpace **会**把门控刹车权限写进 `allow_brake`；出口 `ApplyOutputGuards` 再剥一次。
- 不在 Active 里写 HMI。

---

## 9. 代码索引

| 内容 | 路径 |
|---|---|
| 流水线 + 摘要 | `tasks/stages/response_action_task.cc`、`stage_info_log.h` |
| 开盒 | `tasks/action/search_space_task.cc` |
| 搜轨迹 | `tasks/action/trajectory_search_task.cc` |
| 横向避让 FSM | `common/ego/planning_path_collision.{h,cc}` `UpdateLateralAvoidanceState` |
| FSM 状态 / 锁存路径 | `common/foundation/safety_internal.h` |
| 横向几何 / 清距 | `tasks/action/lateral_escape/lateral_escape_search.cc`、`*_path.cc`、`*_lane.cc`、`*_scene.cc` |
| 动力学 / 挂车 | `tasks/action/lateral_escape/lateral_escape_dynamics.cc` |
| 跟踪 | `tasks/action/control/trajectory_tracking_task.cc` |
| Stanley | `tasks/action/control/lateral_tracker.cc` |
| 盒 / 选定轨迹 | `common/action/trajectory_response.h`、`action_workspace.h` |
| 跟踪诊断 | `common/action/trajectory_tracking_control.h` |
| 输出门 | `safety_guardian.cc` `ApplyOutputGuards` |
| 权限 | `common/permission/control_permission.h` |
| 上游 Risk | [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) |
