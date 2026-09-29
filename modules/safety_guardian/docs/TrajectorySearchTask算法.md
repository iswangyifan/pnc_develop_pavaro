# TrajectorySearchTask 算法

每帧在 `SearchSpaceTask` 给出的 `lat_search_space` 上选一条横向逃逸（或仅刹车），写入 `ActionWorkspace.selected_trajectory`。本文件是该算法的依据：改搜索、叠刹、HOLD/BRAKE 分支时，先改本文件再改代码。

外层 `IDLE/ACTIVE` 与内层 `BRAKE_ONLY / SEARCH / HOLD` 的转移条件见 [TrajectorySearchTask状态机.md](./TrajectorySearchTask状态机.md)。本文件写**转移之后做什么**，不另造 Cn。

实现：

- 入口：`TrajectorySearchTask::Execute`（`tasks/action/trajectory_search_task.cc`）
- 外层状态：`UpdateSearchFsm`（`common/ego/planning_path_collision.cc`）
- 逃逸几何：`tasks/action/lateral_escape/`（`EvaluateLateralEscapeOptionWithDynamics`）
- followed 锁存：`CaptureFollowedEscapePath`（由 `TrajectoryTrackingTask` 在横跟成功后写入）
- 产出结构：`SelectedTrajectory`（`common/action/trajectory_response.h`）、`FollowedEscapePath`（`common/ego/escape_predicted_trajectory.h`）

`l > 0` 为左。横移 `direction = +1` 左，`-1` 右。

## 做什么 / 不做什么

做：

- 跑外层避让状态；`ACTIVE` 内按 C4…C8 走 BRAKE_ONLY / HOLD / SEARCH。
- SEARCH：在 `lat_search_space` 里按步长采样 `(direction, shift_m)`，取**第一条**几何+动力学可行的横移。
- 必要时在逃逸几何上叠纵向智能刹，或纯沿自车预测路径刹。
- 写 `selected_trajectory` 与 mode/reason；不直接发 `GuardianOutput` 控制量（Tracking 负责）。

不做：

- 不算自由 `l`（那是 `SearchSpaceTask`）。
- 不按旧「五档开盒」（本车道/旁车道 allow_*、warning_only、primary 挂名选档）——现行代码已不用那套。
- 不做多候选打分；同偏移优先左（`direction` 降序）。
- 不跨帧改 `lat_search`；followed 由 Tracking 捕获，本 Task 只读。

流水线：`ResponseActionTask` = `SearchSpaceTask` → **`TrajectorySearchTask`** → `TrajectoryTrackingTask`。

## 总流程

```mermaid
flowchart TD
  A["清空 selected + escape debug"] --> B["UpdateSearchFsm"]
  B -->|IDLE| Z["reason=外层 reason 返回"]
  B -->|ACTIVE| C{"C4 前向仅刹?"}
  C -->|是| BR["BRAKE_ONLY 智能刹"]
  C -->|否| D{"已是 BRAKE_ONLY 且非 C8?"}
  D -->|是| BR2["保持 BRAKE_ONLY 智能刹"]
  D -->|否| E{"followed 可 HOLD? C5"}
  E -->|是| H["HOLD 填回 followed 可叠刹"]
  E -->|否| S["mode=SEARCH"]
  S --> F{"free_l / 时间轨迹 / samples"}
  F -->|失败且 followed 可填| H2["HOLD"]
  F -->|失败且 followed 不可填| BR3["BRAKE_ONLY C6"]
  F -->|有 samples| G["SearchFirstFeasibleLatSearch"]
  G -->|命中| OK["写 LATERAL_* selected"]
  G -->|全失败| F2{"followed 可填?"}
  F2 -->|是| H3["HOLD"]
  F2 -->|否| BR4["BRAKE_ONLY C6"]
```

## 常量与配置

| 量 | 来源 | 当前值 | 用途 |
|---|---|---|---|
| 横移采样步长 | 代码 `kLatSearchShiftStepM` | 0.2 m | `lat_search` 内离散偏移 |
| 搜索时预算 | 代码 `kSearchTimeBudgetMs` | 40 ms | 单帧横向评价截止 |
| 侧向仅刹下限 | 代码 `kMinLateralOnlyBrakeMps2` | 2.0 m/s² | 无前向 IMM+ 且 lat_search 不可用时的刹下限 |
| 低速前向仅刹 | `lateral_escape.low_speed_front_brake_only_kph` | 15 | C4 一支；`<0` 关闭 |
| 前向重合时仅刹车 | `lateral_escape.front_critical_overlap_brake_m` | 0.1 m | C4 一支；`<0` 关闭 |
| 规划清确认帧 | `lateral_escape.planning_clear_confirm_frames` | 3 | 外层 C2 |
| 规划路径即将碰撞 TTC | `lateral_escape.planning_collision_ttc_sec` | 4.0 s | C2 `PlanningPathHasImminentCollision` |
| 逃逸路径即将碰撞 TTC | 代码 `kDefaultImminentCollisionTtcSec` | 2.0 s | C5 `EscapePathHasImminentCollision` |
| 候选路径碰撞时域 | `lateral_escape.candidate_collision_horizon_sec` | 2.0 s | SEARCH 评价 LTCP 候选；`<0` 关闭时域帽 |
| 搜索/LTCP 路程帽 | `lateral_escape.max_consider_path_s_m` | 40 m | 搜索轨迹与候选采样上限 |
| OCC 碰撞开关 | `occ.collision_enabled` | **false** | false 时横搜清障、C2/C5 路径碰撞都不吃 OCC（OCC 风险任务、FreeSpace 静态 OCC 同一开关） |
| Stanley | `lateral_escape.stanley_controller_conf_file` | Tracking 用 | 本 Task 不读 |

智能刹命令减速度夹在 `[1, 4] m/s²`（再受能力上限），反应时间 `0.4 s`，`s_brake` 夹在 `[0.1, 100] m`。

## 1. 入口与外层

每帧：

1. `selected_trajectory`、`lateral_escape_debug` 清零。
2. `UpdateSearchFsm`（C1/C2）。同帧只更新一次（`begin_search_fsm_update`）。
3. 非 `ACTIVE`：把 `search_fsm_reason` 写入 `selected.reason`，返回（不写有效轨迹）。

`ACTIVE` 进入后，内层 mode 默认会先被外层置成 `SEARCH`（含刚从 IDLE 进入时）；随后本 Task 再按下面分支改写。

C2 的 `PlanningPathHasImminentCollision`：规划时间轨迹对 **prediction** 做即将重叠（TTC = `planning_collision_ttc_sec`，当前 4 s）。**仅当 `occ.collision_enabled` 为 true** 才再扫 OCC。与风险任务 buffer 独立（用 `planning_*_buffer_m`）。

## 2. ACTIVE 内分支（与 Cn 对应）

判定顺序与状态机文档一致；下面是代码落地动作。

### 2.1 C4 → BRAKE_ONLY（前向仅刹）

`FindFrontBrakeOnlyEvidence` 为真则：

- 清 `followed_escape`、`stitch_`
- `mode = BRAKE_ONLY`
- `FillIntelligentLonBrake`：沿**自车预测时间轨迹**几何削速，`type = BRAKE`

C4 条件（与状态机一致）：

- 存在 `severity ≥ IMMINENT` 且 `EvidenceDirection == FRONT` 的证据；**且**
- `v ≤ low_speed_front_brake_only_kph`，**或**
- 前向碰撞证据的车身横向 overlap `≥ front_critical_overlap_brake_m`

overlap：

```text
overlap = ego_half_width + obstacle_half_width - |obstacle.l|
```

半宽优先用本帧 `lateral_free_l.ego_half_width_m`，否则配置，再否则 1.3 m。`|l|` 优先 processed 障碍 `SL_l`，否则证据里的 `lateral_distance_m`。

### 2.2 ¬C8 保持 BRAKE_ONLY

若上一拍已是 `BRAKE_ONLY`，且**没有**侧向 IMM+ 车身碰撞（LEFT/RIGHT）也没有 `SIDE_SQUEEZE ≥ IMMINENT`：

- 保持 BRAKE_ONLY，再出一帧智能刹
- **不**因前向掉到 WARNING 而进 SEARCH（状态机明文）

`SIDE_MERGING` / `SIDE_VRU` 不计入 C8。

### 2.3 C5 → HOLD

同时满足：

- `followed_escape.valid`
- `¬ EscapePathHasImminentCollision`（逃逸路径相对规划碰撞尺仍无 imminent；固定 2 s TTC。OCC 同样受 `occ.collision_enabled`）
- `target_l ∈ lat_search_space`（`TargetLInLatSearchSpace`）

则 `FillSelectedFromFollowedEscapePath`，`mode = HOLD`，可 `ApplyLonBrakeIfNeeded`。

`target_l`：有 `sticky_target_l_m` 用它，否则 `ego_l + direction * lateral_shift_m`。

若 followed 填回失败，清 `stitch_`，落入 SEARCH。

### 2.4 SEARCH

否则 `mode = SEARCH`。若因 followed 仍撞或 `target_l` 出缝而重搜，reason 分别记 re-search；并把 `stitch_` 设成 followed 上的 stitch（供后续 selected 携带；当前搜索调用里 `prev_stitch` 仍传空，见 §4）。

失败兜底（对应 C6，且尝试过 followed 仍不可填）：

| 条件 | reason 大意 |
|---|---|
| `!free_l.valid` | lat_search unavailable / invalid_reason |
| 无 ego 时间轨迹 | ego time trajectory unavailable |
| `samples` 空 | lat_search_space empty |
| 采样全失败 | no feasible offset |

以上任一：先再试 followed→HOLD；不行则 BRAKE_ONLY + 智能刹。

搜索成功：写 `LATERAL_LEFT` / `LATERAL_RIGHT`，可叠刹；挂最高 severity 证据 ID。**本帧 mode 仍为 SEARCH**；Tracking 横跟成功后 `CaptureFollowedEscapePath`，下一帧才可能 HOLD。

## 3. lat_search 采样

`SampleShiftsFromLatSearch(free_l, 0.2)`：

- `free_l.valid == false` → 空。
- 对每个 `lat_search` 区间，把车身中心 `l` 相对 `ego_l` 转成左右偏移：
  - 左 `+1`：`shift ∈` 由 `[l_min - ego_l, l_max - ego_l]` 导出的正偏移
  - 右 `-1`：对称
- 步长 `max(0.1, 0.2)`；从 `lo`（至少一步）扫到 `hi`（含端点）。
- 排序：`shift` 升序；同 `shift` 时左（`+1`）优先。去重。

`lat_search_available = !samples.empty()`。

## 4. 第一条可行横移

`SearchFirstFeasibleLatSearch`：

1. 自车预测路径 → 搜索用轨迹点（`Collect` + `BuildLateralEscapeSearchTrajectoryPoints`，路程受 `max_consider_path_s_m`）。
2. 障碍多边形：`CollectLateralEscapeObstaclePolygons` 始终收 processed prediction；**仅当 `occ.collision_enabled` 为 true** 才追加 processed OCC。再 `FilterLateralEscapeObstaclePolygonsForSearch`（走廊重叠；动态目标外推时域与下面候选碰撞时域对齐）。
3. 截止时刻 = now + 40 ms。
4. 按 `samples` 顺序调用 `EvaluateLateralEscapeOptionWithDynamics`：
   - 几何：LEAD 参考（或预测路径回退）上的 LTCP 式五次 `l(s)` 逃逸 + 清距 / 路沿 / 实线等（`EvaluateEscapeOption`）
   - 候选碰撞：沿 LTCP 路径 `QueryPathCollision`，时域 `relative_time ≤ candidate_collision_horizon_sec`（当前 **2 s**），路程仍受 40 m 帽。窗口内净空 ≤ 0 即否掉该候选，**没有**再加一层 TTC。`<0` 时只受路程帽。
   - 动力学：曲率、横加、转角/转速、挂车铰接与挂车清距（`ValidateLateralEscapeDynamics`）
   - 超时候选失败，继续下一个
5. **第一条 `option.valid`** 即采用：写 `selected`（点列、direction、shift、`sticky_target_l_m = option.target_l_m`、`stitch`），`collision_avoidable = true`。不再评价后续样本。

实际碰撞时长还被自车预测轨迹 `ego_predicted_trajectory.max_horizon_sec`（当前 4 s）卡住：`min(2 s, 40 m / v, 4 s)`。`lat_search` / `lateral_free_l` **不占 OCC**（见 SearchSpaceTask）。

当前实现传入的 `prev_stitch` 恒为空结构；连续避让的 stitch 状态主要经 `selected.stitch` → Tracking → `followed.stitch` 跨帧。

### 4.1 碰撞对象与时域

本 Task（含外层 C2）用到的路径碰撞有三处，对象和时域不同。`occ.collision_enabled = false` 时三处都不吃 OCC；prediction 始终参与。`lat_search` / `lateral_free_l` 另算，不占 OCC（见 SearchSpaceTask）。

| 检查 | 入口 | 对象 | 时域 | 否决方式 |
|---|---|---|---|---|
| 规划即将碰撞（C2） | `PlanningPathHasImminentCollision` | 规划时间轨迹 vs processed prediction；OCC 受开关 | `planning_collision_ttc_sec` = **4 s**（`<0` 退回 2 s） | TTC 内即将重叠即规划不清 |
| 逃逸即将碰撞（C5） | `EscapePathHasImminentCollision` | followed（或本帧 guardian 预测）vs 同上 | 代码 `kDefaultImminentCollisionTtcSec` = **2 s** | TTC 内即将重叠则不能 HOLD |
| SEARCH 候选清障 | `ComputeClearanceToPolygons` → `QueryPathCollision` | LTCP 候选路径 vs Collect 多边形（prediction 必收；OCC 受开关） | `candidate_collision_horizon_sec` = **2 s**（`relative_time` 帽；`<0` 关闭） | 窗口内净空 ≤ 0 即该候选失败，**不再套一层 TTC** |

SEARCH 有效时长还被路程帽和自车预测轨迹长度卡住：

```text
有效时域 ≈ min(candidate_collision_horizon_sec, max_consider_path_s_m / v, ego_predicted_trajectory.max_horizon_sec)
         = min(2 s, 40 m / v, 4 s)
```

同一 `occ.collision_enabled` 还关 OCC 风险任务和 FreeSpace 静态 OCC，不在本 Task 内。

## 5. 纵向智能刹

### 5.1 何时叠刹 / 纯刹

`ShouldCoupleLonBrake(lat_search_available)`：

- 无任何 `≥ IMMINENT` 风险 → 不叠刹
- 有前向类 IMM+（`FRONT_*` / `PLATOON_LEAD_FCW` / `POTENTIAL_CUT_IN`，或方向 FRONT）→ 叠刹
- 否则（纯侧向 IMM+）：仅当 `!lat_search_available` 才叠刹，且减速度下限 2 m/s²

`ApplyLonBrakeIfNeeded`：在已有横向点列上 `ApplyBrakeAlongGeometry`。  
`FillIntelligentLonBrake`：几何取自车预测时间轨迹，`type = BRAKE`。

### 5.2 减速度

对齐 lon_safety 风格（正值 m/s²）：

```text
v_rel = max(0, v_ego - v_lead_along_ego_heading)
d_min = RSS(v_ego, v_lead)
s_brake = clamp(gap - d_min - 0.4 * v_rel, 0.1, 100)
a = v_rel² / (2 * s_brake)   # 极端近距且车速>1 时直接用上限 4
a = clamp(a, max(1, min_decel), 4) 再夹能力上限
```

证据无效或 gap 无效 → 用上限 4。`min_decel`：有前向 IMM+ 为 0，否则侧向仅刹为 2。

### 5.3 沿几何削速

`ApplyBrakeAlongGeometry`：保持路径形状，按 `s(t) = v t - ½ a t²`（停住后钉在停车点）重采样位置，写 `v`/`a`。

## 6. followed 与下游

| 角色 | 行为 |
|---|---|
| 本 Task | 读 `followed_escape`；HOLD 填回；BRAKE_ONLY / 失败时 `clear_followed_escape_path` |
| Tracking | 横向类型且 Stanley 跟踪成功 → `CaptureFollowedEscapePath`；失败或非横向 → clear |
| 捕获内容 | 点列（世界系原点）、direction、shift、sticky `target_l`、stitch、减速度 |

`FillSelectedFromFollowedEscapePath`：把 followed 变回当前帧下的 `SelectedTrajectory`（含坐标变换）。细节在 `escape_predicted_trajectory.cc`，改捕获/回填规则时同步改那里与本文件。

Tracking 读 `selected` 出转向/减速；本 Task **不**写 `GuardianOutput`。

## 7. 与 SearchSpaceTask 契约

只消费：

- `lateral_free_l.valid` / `invalid_reason`
- `lat_search_space`、`ego_l_m`、`ego_half_width_m`（半宽也用于 C4 overlap）

不重算 occupied/passable。`lat_search` 空或无效 → SEARCH 失败走刹（或 HOLD 旧 followed）。

## 8. 过期说明

不以旧五档开盒、`TrajectorySearchSpace` 档位开关、warning_only 为准。以本文件 + 状态机文档为准。
