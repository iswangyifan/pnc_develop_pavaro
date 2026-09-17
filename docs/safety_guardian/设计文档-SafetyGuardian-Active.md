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

Active 把本帧账本收成一个三轴动作盒，再在盒里选出一条轨迹并跟住。

```text
RiskLedger
  → SearchSpaceTask        开不开盒、三轴能不能走
  → TrajectorySearchTask   刹 / 左 / 右 / 紧急刹
  → TrajectoryTrackingTask 填 GuardianOutput
  → ApplyOutputGuards      权限不够则剥掉命令
```

| 轴 | 谁决定开 | 谁真正用 |
|---|---|---|
| 刹 `allow_brake` | **纵向权限** AND 账本 AND（后向可一票否决） | Search：先刹或让不开再刹 |
| 左 `allow_left` | 场景能让（含横向权限 + hold）**且** 账本没禁左 | Search：横向循环 |
| 右 `allow_right` | 对称 | 对称 |

`search_required = 任一轴开着`。三轴全关时盒仍 `valid`（知道「想动但动不了」），不搜轨迹。

默认搜轨迹顺序：**刹得住就先刹**。账本里有 **IMMINENT/CRITICAL** 侧向挤压 / 汇入 / 侧向 VRU，且左右至少一轴开着时，改为 **先让，让不开再刹**。primary 为 CRITICAL 时跳过「温和最小刹优先」。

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

Primary 只决定盒上挂名（`primary_evidence_id` / `source` / `target_id` / `severity`）。约束收账本里的非默认票（当前只有编队 / 分类会写）。

例：前方分类 IMMINENT 当 primary，后向 WARNING 不当 primary，但会把刹车（以及左右）关掉。

### 3.2 盒参数（跟哪条 primary 无关）

选完 primary 后先盖章（身份来自证据），再定尺（数字来自配置 / 车身）：

| 字段 | 默认来源 | 谁用 |
|---|---|---|
| `required_clearance_m` | `lateral_escape.required_clearance_m` = 0.8 m | 本任务判断 freespace；AES 真正判别再读配置 |
| `lateral_shift_max_m` | `lateral_escape.lateral_shift_m` = 3.5 m | AES：从 `min=0.2` 每 `0.2` 扫到上限 |
| `deceleration_max_mps2` | 能力上限，否则配置，再否则 5.0 | 刹车封顶 |
| `horizon_sec` | **永远** `collision.future_trajectory_horizon_sec` = 4.0 s | 选定轨迹有效期 |
| `action_start/complete` | 帧时间 / start+horizon | 目前不截断搜索 |
| `search_time_budget_ms` | 结构体默认 40 | AES 截止 |
| `deceleration_min/step` | 0.5 / 0.5 | 所需减速度向上取整 |

CRITICAL 不会把横移/减速度放到更大。OCC / 编队当挂名时，时域仍是预测那根 4.0 s 尺。

`warning_only`：**没有**任一搜索轴打开，且 **纵向刹车权限未释放** 时置位（`!search_required && !brake_permission_released`）。TrajectorySearch 见到后出 `type=WARNING`、无点列。有 primary、三轴因账本全关但权限已释放时：`warning_only=false`，`search_required=false`，只抄挂名。

### 3.3 约束合并

只收 **非默认票**（`allow_brake=false` 或禁了某一侧）。语义保守：

- 刹车 = AND，一票否决
- 禁左 / 禁右 = OR
- 不看 severity，没有 primary 豁免

当前会改票的：

| 证据 | allow_brake | forbid_left | forbid_right |
|---|---|---|---|
| 后向快速接近 | false | true | true |
| 挤压 / 汇入 / 侧 VRU | true | 命中侧 | 命中侧 |
| 潜在加塞 | true | 加塞侧 | 加塞侧 |
| 预测 / OCC / 编队 | 默认（跳过） | 默认 | 默认 |

COLLISION / OCC 的接触方向不进这三位。几何撞在哪侧和禁哪侧逃逸是断的。

没有 primary 时，本遍算出的约束丢弃，不开盒。

### 3.4 三轴能不能开（左右独立 + 刹车权限）

```text
allow_brake = AllowsLongitudinalBrake(level) && 账本 AND(allow_brake)
allow_left  = 场景侧通过 && !forbid_left
allow_right = 对称
search_required = allow_brake || allow_left || allow_right
```

`side=+1` 为左（车体 y>0），`-1` 为右。场景侧左右各算一遍，必须全过：

1. `lateral_escape.enabled`
2. `configured_level >= LONGITUDINAL_LATERAL`（横向权限）
3. 自车 `HasTimeTrajectory()`
4. 车道类型允许跨（仿 EAES）
5. freespace 认为这一侧有空隙（无数据则放行）
6. **侧向开合滞回**：对 raw 场景通过做 `UpdateHold`（默认 `open_frames=1`，`close_frames=3`），再与账本 `forbid_*`、**邻道目标物占用**合成

**邻道目标物抑制（`lateral_escape.neighbor.*`，仿 eAES `CheckNeighbor_obj/occ`）**

对 `processed_prediction_obstacles` + `processed_occ_polygons` 做旁车道占用判定，直接关该侧轴，deny code = `neighbor_occupied`。**不写账本、不亮 HMI**。逃逸主体排除用 primary 的 `target_id`（分类 / 编队）。账本 `forbid_*` 与邻道占用都会立刻关轴，不受 lane hold 滞回保护。

**车道 `LaneTypeDeniesSide`**

先算看到多远 `end_m`：v < 10 km/h → 10 m；否则 `max(10, v²/(2×2.0))`，v 最高按 90 km/h。

最近一条标线必须是精确的 `LANE_MARK_DASHED`（不是路沿/护栏），且覆盖 `[0, end_m]`。外面还要有邻道或路宽 ≥ 3 m。没有标线 → 禁该侧。双虚线、一边实一边虚目前都不算可跨。

**freespace `FreeSpaceAllowsSide`**（偏松）

空隙宽度 `max(0.8 m, 半车宽)`，默认半宽 1.3 m → 实际常按 1.3 m。

| 情况 | 结果 |
|---|---|
| 无效或没有采样 | **允许** |
| `[0, end_m]` 没有有效采样 | **允许** |
| 任意一个 s 上有一段 interval 从中心盖到 `±free_l` | **允许** |
| 有采样但都不够宽 | 不允许 |

没车道线禁、没 freespace 放行，松紧不一致。s=2 m 有空隙、s=20 m 堵死，盒仍开；真堵死交给 Search。

刹车轴在盒内已看纵向权限；`ApplyOutputGuards` 出口再剥一遍。

---

## 4. TrajectorySearch：在盒里选一条

本步 **只认盒子**，再按固定优先级试刹 / 左 / 右。不重选 primary，不改三轴开关，不发控制。

产出只有 `ActionWorkspace.selected_trajectory`。`lateral_escape/` 是内部几何与动力学，**没有选择权**：Task 决定试哪条、何时停。

### 4.1 入口

每帧先把 `SelectedTrajectory` 清空。然后：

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
| `TrajectorySearchSpace` | 三轴、横移/减速度尺、时域、时间预算 |
| `RiskLedger.FindEvidence(primary_id)` | 估所需减速度 |
| 全账本 `hazard_class` | 要不要改成先让（见 4.4） |
| 自车预测轨迹 | 刹：沿原路径削速度；让：当参考中心线 |
| `processed_prediction_obstacles` + `processed_occ_polygons` | 横向清距 / 挂车清距 |
| `lane_lines` | 横向扫掠不得压实线 / 路沿 / 护栏 |
| `EgoCapabilityLimits` | 横加、转角、转速、挂车铰接 |

**不读** `alarms.active`、`ModelIssue`、权限（权限已在开盒和出口门）。不回头改盒子。

### 4.3 所需减速度

只看 **primary** 那条证据，自车速度 `v = SpeedMpsOr(0)`：

| 有什么 | 公式 |
|---|---|
| 有效 `longitudinal_distance_m` | `v² / (2s)` |
| 否则有效 `contour_distance_m` | 同上 |
| 距离都无效，且 `ttc > 1e-3` | `v / ttc` |
| 都没有 | 无穷大（当成刹不住） |

有效 = 有限且绝对值 `< 1e8`。距离 ≤ 1 mm 也走 TTC 分支。

侧向障碍的纵向距离可能偏小，会把「刹得住」算得过乐观——这是默认先刹路径的风险，侧向三类用「先让」避开。估出来的减速度 **只用于要不要走最小刹、刹多少**；横向候选自己带配置减速度，不吃这个数。

### 4.4 搜索顺序

`PreferLateralFirst`：账本里出现任一 **IMMINENT / CRITICAL** 的 `SIDE_SQUEEZE` / `SIDE_MERGING` / `SIDE_VRU`，且左右至少一轴开着。WARNING 侧向只改约束，不改搜索顺序。

左右都被盒子关掉时不算「优先让」，退回先刹。

**默认（前向碰撞 / OCC / 编队 / 无侧向优先）：**

```text
若 primary 不是 CRITICAL：
  1. allow_brake 且所需 ≤ 上限 → 立刻出最小刹车，不试横向
  2. 否则按横移从小到大搜左/右
  3. 让不开：若最小刹仍够用 → 最小刹兜底；否则满上限紧急刹

若 primary 是 CRITICAL：
  跳过步骤 1 的「温和最小刹优先」→ 先搜横向（轴开着时）；让不开 → 满上限紧急刹
```

**先让（侧向三类 IMMINENT/CRITICAL 且至少一轴开着）：**

```text
1. 先搜横向（尊重 allow_left / allow_right）
2. 没有可行让 → 最小够用刹车（allow_brake 且所需 ≤ 上限；CRITICAL 则直接紧急刹）
3. 再不够 → 最大减速度紧急刹（不保证避撞）
```

后向把三轴关死 → `search_required=false`，本步不搜。左右场景都过不了、但刹车还开 → 只走刹，不进横向循环。横向循环里某侧被禁就 `continue`。左右都关时 **不进** 横向收集。`allow_brake=false` 且让不开 → 挂名还在，`valid` 仍 false，reason 写刹车兜底被抑制。无自车时间轨迹 → 同样不搜，reason 写明。每帧清空 `lateral_escape_debug`，避免上一帧残留。

命中一条就返回，**没有多候选打分**。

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
5. **挂车**（底盘已挂且 `trailer_collision.enabled`）：铰接初值来自 TrailerDetection；积分挂车航向；铰接角/角速度不得超过 45° / 25 °/s；挂车扫掠对障碍清距 ≥ 0.5 m，且挂车也不得压限制线。铰接初值没有 → 整条候选失败。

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

无 `selected.valid` → 控制量保持空，跟踪器 Reset，返回。有有效轨迹则抄追溯：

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

- 不读 Ledger，不换轨迹。
- 不按 `valid_until` 丢弃过期轨迹（每帧 Search 都会重选）。
- 不根据横偏回退到「换一条让」；失败只满刹。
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

**A. 仅前方预测 1.5 s 重叠（IMMINENT）**  
primary = COLLISION。约束默认。场景左右都能让 → 三轴全开。Search **先刹**（若 `v²/2s` ≤ 5）。

**B. 前方 CRITICAL + 后向 WARNING**  
primary 仍是前方。后向禁刹禁左右 → `search_required=false`。不搜。

**C. 左侧挤压闩上（账本 IMMINENT，禁左，可刹）**  
primary = CLASSIFIED 挤压。先搜右；没有可行右让 → 最小刹车；再不够 → 紧急刹。

**D. 前方碰撞 + 左侧挤压**  
primary 多半是碰撞（同档 source 90>85）。约束禁左。因账本有挤压且右轴开着 → **先试右让**，不成再刹。

**E. 仅分类前车 WARNING**  
不当 primary，不开盒。HMI 可以亮。

**F. 已选出 LATERAL_RIGHT，本帧横偏 > 2 m 或航向误差 > 25°**  
Tracking 失败 → `FAILSAFE`，发盒上最大减速度，不发转角。

**G. 有 primary，配置仅为 ALERT_ONLY**  
账本可刹也被配置关死 → `search_required=false`，`warning_only=true` → Search 出 WARNING，不发控制。

**H. 侧向禁轴 + 前方 IMMINENT**  
primary 多为前方碰撞；若账本禁左/右（后向、侧向分类等），对应轴关闭；无侧向 IMMINENT 三类时仍默认先刹。

---

## 8. 明确不做

- 不读 `alarms.active` 开盒。
- 不把规划 / 动力学 `issues` 当动作输入。
- 不按 primary 的 TTC 缩放横移 / 减速度上限。
- 横向搜索不取多候选最优，取第一条可行；不用 `SelectLateralEscapeOption` 比左右。
- 最小刹车不再查碰撞；紧急刹不保证避撞。
- Search 横向减速度用 `lateral_escape.decelerate_mps2`，不用所需减速度。
- Tracking 不读账本、不换轨迹；跟丢只满刹。
- SearchSpace **会**把门控刹车权限写进 `allow_brake`；出口 `ApplyOutputGuards` 再剥一次。
- 不在 Active 里写 HMI。

---

## 9. 代码索引

| 内容 | 路径 |
|---|---|
| 流水线 + 摘要 | `tasks/stages/response_action_task.cc`、`stage_info_log.h` |
| 开盒 | `tasks/action/search_space_task.cc` |
| 搜轨迹 | `tasks/action/trajectory_search_task.cc` |
| 横向几何 / 清距 | `tasks/action/lateral_escape/lateral_escape_search.cc`、`*_path.cc`、`*_lane.cc`、`*_scene.cc` |
| 动力学 / 挂车 | `tasks/action/lateral_escape/lateral_escape_dynamics.cc` |
| 跟踪 | `tasks/action/control/trajectory_tracking_task.cc` |
| Stanley | `tasks/action/control/lateral_tracker.cc` |
| 盒 / 选定轨迹 | `common/action/trajectory_response.h`、`action_workspace.h` |
| 跟踪诊断 | `common/action/trajectory_tracking_control.h` |
| 输出门 | `safety_guardian.cc` `ApplyOutputGuards` |
| 权限 | `common/permission/control_permission.h` |
| 上游 Risk | [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) |
