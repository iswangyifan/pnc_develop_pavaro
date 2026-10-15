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
- SEARCH：在 `lat_search_space` 里按步长采样 `(direction, shift_m)`，取**第一条**几何+动力学可行的横移。某一侧横加超限后停掉该侧更大偏移，对侧继续。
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
| 未来前向重合时仅刹车 | `lateral_escape.future_front_overlap_brake_m` | 0.5 m | C4 一支；`<0` 独立关闭 |
| 规划清确认帧 | `lateral_escape.planning_clear_confirm_frames` | 3 | 外层 C2 |
| 规划路径即将碰撞 TTC | `lateral_escape.planning_collision_ttc_sec` | 4.0 s | C2 `PlanningPathHasImminentCollision` |
| 逃逸路径即将碰撞 TTC | 代码 `kDefaultImminentCollisionTtcSec` | 2.0 s | C5 `EscapePathHasImminentCollision` |
| 候选路径碰撞时域（运动） | `lateral_escape.candidate_collision_horizon_sec` | 2.0 s | SEARCH 评价 LTCP 候选对**运动**多边形；`<0` 时运动/静物都关闭时域帽 |
| 候选路径碰撞时域（静物） | 代码 `kCandidateStaticCollisionHorizonSec` | 3.0 s | SEARCH 对 `!has_velocity`（processed `is_static` / 静态 OCC）用 3 s；`<0` 的运动帽关闭时静物也不再单独加帽 |
| 搜索/LTCP 路程帽 | `lateral_escape.max_consider_path_s_m` | 40 m | 搜索轨迹与候选采样上限 |
| C2 规划路径 OCC | `lateral_escape.planning_path_occ_enabled` | conf **false** | false 时 C2 只查 prediction，不扫 OCC |
| C5 当前逃逸路径 OCC | `lateral_escape.current_escape_occ_enabled` | conf **false** | false 时 C5 只查 prediction，不扫 OCC |
| SEARCH 候选 OCC | `lateral_escape.search_candidate_occ_enabled` | conf **false** | false 时候选多边形不追加 OCC |
| OCC 风险任务 | `occ.collision_enabled` | **true** | 只关 `OccCollisionTask` 账本/灯，不影响上三处 |
| FreeSpace 静态 OCC | `freespace.occ_enabled` | **true** | 只关 FreeSpace 静态 OCC，本 Task 不读 |
| Stanley | `lateral_escape.stanley_controller_conf_file` | Tracking 用 | 本 Task 不读 |
| 目标 l 限速 | `lateral_escape.target_l_slew_mps` | 0.6 m/s | 触发证据 `severity` 不是 CRITICAL 时，`current_target_l` 向搜索 `target_l` 靠近的 `|dl/dt|`；`≤0` 则本帧贴到 `target_l`（旧行为） |
| CRITICAL 时目标 l 限速 | `lateral_escape.target_l_slew_escape_mps` | 1.5 m/s | 触发证据 `evidence.severity == CRITICAL` 时用这个；`≤0` 则仍用 `target_l_slew_mps` |
| 停稳余量 d_s 相对速度 | `lon_brake.safety_dist_speed_kph` | 0,10,20,40,60,80 km/h | 与 `safety_dist_m` 等长查表 |
| 停稳余量 d_s | `lon_brake.safety_dist_m` | **3.0 / 3.0 / 3.0 / 3.0 / 4.0 / 4.5** m（对 0–80 km/h） | 智能刹与 S-DECEL：`s_brake = gap − d_s − response_time·v_rel`；两端外取端点，中间线性插值 |
| 反应延迟 | `lon_brake.response_time_sec` | **0.5** s | 扣减 `response_time·v_rel`；`<0` 回退 0.4；与 `brake_reaction_time_sec`（hard_stop）无关 |
| 减速度增益 | `lon_brake.decel_gain` | **1.2** | `a_req` 算出后再乘；补偿执行器偏软。`≤0` 当 1.0 |

智能刹与分类告警 S-DECEL 共用 `ComputeLonBrakeKinematics` 的 **`a_req`**（见 §5.2）：\(s_{\mathrm{brake}} = gap - d_s - t_r v_{\mathrm{rel}}\)（\(t_r\)=`lon_brake.response_time_sec`，conf 默认 **0.5**），\(d_s\) 按相对速度查 `lon_brake.safety_dist_*`（conf：0–40 km/h → **3.0** m，60 → **4.0**，80 → **4.5**），\(a_{\mathrm{req}} = (v_{\mathrm{rel}}^{2}/(2 s_{\mathrm{brake}}) - a_{\mathrm{lead}}) \times\) `decel_gain`（**1.2**）。命令再夹 `[1, 4] m/s²`（再受能力上限）。前车航向速度 \(v_{\mathrm{lead}}\) 下限 `-2 m/s`。`a_lead` 为新切向加速度投到障碍物所在位置的路径切线，只取刹车（夹到 `[-7, 0]`，死区 `0.3`）。账本 `d_rss_m` 仍单独写 RSS，**不进**这套分母。

## 1. 入口与外层

每帧：

1. `selected_trajectory`、`lateral_escape_debug` 清零。
2. `UpdateSearchFsm`（C1/C2）。已确认的 IMMINENT/CRITICAL evidence 当帧进入 ACTIVE，不再累计动作进入确认；同帧只更新一次（`begin_search_fsm_update`）。
3. 非 `ACTIVE`：把 `search_fsm_reason` 写入 `selected.reason`，返回（不写有效轨迹）。

`ACTIVE` 进入后，内层 mode 默认会先被外层置成 `SEARCH`（含刚从 IDLE 进入时）；随后本 Task 再按下面分支改写。

C2 的 `PlanningPathHasImminentCollision`：规划时间轨迹对 **prediction** 做即将重叠（TTC = `planning_collision_ttc_sec`，当前 4 s）。**仅当 `lateral_escape.planning_path_occ_enabled` 为 true** 才再扫 OCC。与 `occ.collision_enabled`（风险任务）独立；buffer 用 `planning_*_buffer_m`。

仅当本帧没有 IMMINENT/CRITICAL evidence 时，规划 clear 才累计退出确认。
风险重新出现、规划轨迹缺失或规划仍碰撞都清零计数；连续3帧满足无高风险且规划clear才退出。

## 2. ACTIVE 内分支（与 Cn 对应）

判定顺序与状态机文档一致；下面是代码落地动作。

### 2.1 C4 → BRAKE_ONLY（前向仅刹）

`FindFrontBrakeOnlyEvidence` 为真则：

- 清 `followed_escape`、`stitch_`
- `mode = BRAKE_ONLY`
- `FillIntelligentLonBrake`：沿**自车预测时间轨迹**几何削速，`type = BRAKE`

C4 的三个入口（与状态机一致）：

- 存在 `severity ≥ IMMINENT`、`EvidenceDirection == FRONT` 的证据，且 `v ≤ low_speed_front_brake_only_kph`。
- 存在 `severity ≥ IMMINENT` 的目标证据，目标当前中心在自车前杠前方，且当前车身横向 overlap `≥ front_critical_overlap_brake_m`。支持 `ObstacleCollisionDetails` 和 `ObstacleNearDetails`，不要求证据方向为 FRONT，因此车头前方的 SIDE_VRU 也受此门限约束。
- 存在 `severity ≥ IMMINENT` 的 `ObstacleCollisionDetails`，目标预测碰撞在牵引车 `FRONT / FRONT_LEFT / FRONT_RIGHT`，且 `collision_info.future_overlap_valid`、`future_lateral_overlap_m ≥ future_front_overlap_brake_m`（默认 0.5 m）。该分支位于当前重叠分支之后、HOLD/SEARCH 之前；命中清理 followed/stitch 并输出 BRAKE_ONLY。

未来重叠沿用下面的横向投影交集公式，但将自车、障碍物位姿同时替换为产生该次碰撞的时刻位姿。`PredictionObstacleCollisionTask` 计算并保存到 `collision_info`；PREDICTED/YAW_RATE 两套自车轨迹合并时，指标随最终选中的较早碰撞一起保留。静态目标使用其当前固定位置与未来自车位置。使用原始车身尺寸，不膨胀碰撞 buffer；指标是整车横向投影交集，不是接触点或实际多边形交集宽度。仅当前碰撞、挂车碰撞或无效几何不产生有效指标。调试 JSON 的 `prediction_obstacles[].collision_info` 同步输出这两个字段。

overlap：

```text
dx, dy = obstacle.xy - ego.loc_xy
x_body = dx*cos(ego.loc_heading) + dy*sin(ego.loc_heading)
y_body = -dx*sin(ego.loc_heading) + dy*cos(ego.loc_heading)
heading_rel = obstacle.heading - ego.loc_heading
half_y = (|length*sin(heading_rel)| + |width*cos(heading_rel)|) / 2
overlap = min(ego_half_width, y_body + half_y)
        - max(-ego_half_width, y_body - half_y)
# x_body >= ego_front_offset_m，overlap >= 门限时只刹不横搜/跟随
```

半宽优先用本帧 `lateral_free_l.ego_half_width_m`，否则配置，再否则 1.3 m。
目标优先取 processed 当前位姿，否则原始目标；缺失/无效目标不按此重叠分支命中。
此处计算当前车身横向投影区间的交集，不使用避让路径 `SL_l`，也不膨胀碰撞buffer。

### 2.2 ¬C8 保持 BRAKE_ONLY

若上一拍已是 `BRAKE_ONLY`，且**没有**侧向 IMM+ 车身碰撞（LEFT/RIGHT）也没有 `SIDE_SQUEEZE ≥ IMMINENT`：

- 保持 BRAKE_ONLY，再出一帧智能刹
- **不**因前向掉到 WARNING 而进 SEARCH（状态机明文）

`SIDE_MERGING` / `SIDE_VRU` 不计入 C8。

### 2.3 C5 → HOLD

同时满足：

- `followed_escape.valid`
- `¬ EscapePathHasImminentCollision`（逃逸路径相对规划碰撞尺仍无 imminent；固定 2 s TTC。OCC 受 `lateral_escape.current_escape_occ_enabled`）
- `target_l ∈ lat_search_space`（`TargetLInLatSearchSpace`）

则 `FillSelectedFromFollowedEscapePath`，`mode = HOLD`，可 `ApplyLonBrakeIfNeeded`。

C5 的 `target_l`：**搜索想去的绝对 l**（`sticky_target_l_m`；否则 `ego_l + direction * lateral_shift_m`）。**不要**用限速后的 `current_target_l` 判是否还在缝里，否则 sticky 已出缝时会继续朝非法目标爬。

HOLD 回填铺路径用 `current_target_l`（见 §4.2），不是直接铺到 sticky。

若 followed 填回失败，清 `stitch_`，落入 SEARCH。

### 2.4 SEARCH

否则 `mode = SEARCH`。若因 followed 仍撞或 `target_l` 出缝而重搜，reason 分别记 re-search；并把 `stitch_` 设成 followed 上的 stitch（供后续 selected 携带；当前搜索调用里 `prev_stitch` 仍传空，见 §4）。重搜采样见 §3：有上一拍非 0 sticky 时先评该点，再从该 l 向左右扩，不从 `ego_l` 按最小 `|shift|` 重开。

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

`SampleShiftsFromLatSearch(free_l, 0.2, seed_l)`：

- `free_l.valid == false` → 空。
- 对每个 `lat_search` 区间，把车身中心 `l` 相对 `ego_l` 转成左右偏移：
  - 左 `+1`：`shift ∈` 由 `[l_min - ego_l, l_max - ego_l]` 导出的正偏移
  - 右 `-1`：对称
- 步长 `max(0.1, 0.2)`；从 `lo`（至少一步）扫到 `hi`（含端点）。
- 样本绝对 l：`target_l = ego_l + direction * shift`。去重（同 direction + 同 shift）。

种子 `seed_l`（上一拍搜索 sticky）：

- 来源：`FollowedEscapeTargetL`（`sticky_target_l_m`；否则 `ego_l + direction * lateral_shift_m`）。
- **启用**：`followed.valid` 且 `|seed_l| > ε`（`ε = 0.05 m`，避免把缝合点 `≈0` 当种子）。无 followed / BRAKE_ONLY 清状态 / `|seed|≤ε` → **不启用**，排序与现在一样：`shift` 升序，同 shift 左优先。
- **先评原 sticky**：种子在本帧 `lat_search` 内则插入该绝对 l（即使不在 0.2 m 格子上），距离为 0，排第一。不在缝里 **不评** 非法点，只把种子当排序原点。
- **启用时排序**：`|target_l - seed_l|` 升序（从种子向左右扩）。同距时优先上一拍相对自车的那一侧（`seed_l - ego_l` 的符号）；再同侧则 `shift` 小的先。

`lat_search_available = !samples.empty()`。这只改 SEARCH 试探顺序。C5 HOLD（followed 不撞且 sticky 仍在缝）不变。

## 4. 第一条可行横移

`SearchFirstFeasibleLatSearch`：

1. 自车预测路径 → 搜索用轨迹点（`Collect` + `BuildLateralEscapeSearchTrajectoryPoints`，路程受 `max_consider_path_s_m`）。
2. 障碍多边形：`CollectLateralEscapeObstaclePolygons` 始终收 processed prediction；**仅当 `lateral_escape.search_candidate_occ_enabled` 为 true** 才追加 processed OCC。再 `FilterLateralEscapeObstaclePolygonsForSearch`（走廊重叠；动态目标外推 2 s、静物 3 s，与下面候选碰撞时域对齐）。
3. 截止时刻 = now + 40 ms。
4. 按 `samples` 顺序调用 `EvaluateLateralEscapeOptionWithDynamics`：
   - 几何：LEAD 参考（或预测路径回退）上的 LTCP 式五次 `l(s)` 逃逸 + 清距 / 路沿 / 实线等（`EvaluateEscapeOption`）
   - 候选碰撞：沿 LTCP 路径 `QueryPathCollision`。运动多边形时域 `relative_time ≤ candidate_collision_horizon_sec`（当前 **2 s**）；静物（`!has_velocity`）**3 s**。路程仍受 40 m 帽。窗口内净空 ≤ 0 即否掉该候选，**没有**再加一层 TTC。配置 `<0` 时运动/静物都只受路程帽。
   - 动力学：曲率、横加、转角/转速、挂车铰接与挂车清距（`ValidateLateralEscapeDynamics`）
   - 超时：该候选失败，继续下一个（不停侧）
5. **横加超限则停该侧**：相对 **采样原点**（启用种子则为 `seed_l`，否则 `ego_l`）的 l 增大 / l 减小。该方向上横加失败后，**不再评价该方向上 `|l - 原点|` 更大的点**。另一方向照常。种子自身（`l ≈ 原点`）横加失败不停两侧。碰撞、路沿、实线、转角/转速、挂车、超时**不停侧**。无种子时原点是 `ego_l`，与「停更大 LEFT/RIGHT shift」一致。
   - LTCP 解析横加：`ltcp excessive lateral acceleration`
   - 动力学滚出横加：`lateral acceleration exceeds capability limit`
6. **第一条 `option.valid`** 即采用：写 `selected` 的 direction、`sticky_target_l_m = option.target_l_m`（搜索目标）、stitch、可行性标记。**候选评价仍按一步铺到 `option.target_l` 的完整 LTCP**（几何 / 碰撞 / 动力学）。发出去的点列再按 §4.2 限速到 `current_target_l` 重铺。不再评价后续样本。有上一拍 sticky 且该点仍可行时，第一条就是它，sticky 不跳到缝 `l=0`。

实际碰撞时长还被自车预测轨迹 `ego_predicted_trajectory.max_horizon_sec`（当前 4 s）和路程帽卡住：

```text
运动有效时域 ≈ min(2 s, 40 m / v, 4 s)
静物有效时域 ≈ min(3 s, 40 m / v, 4 s)
```

`lat_search` / `lateral_free_l` 只另占 OCC **铁栏杆**（见 SearchSpaceTask），普通 OCC 多边形不占。SEARCH 静物 3 s 与 SearchSpace 静物路程窗对齐，避免 `lat_search` 看见了、候选 2 s 又看不见。

当前实现传入的 `prev_stitch` 恒为空结构；连续避让的 stitch 状态主要经 `selected.stitch` → Tracking → `followed.stitch` 跨帧。

### 4.2 `current_target_l` 限速

搜索 `target_l`（sticky）可以帧间跳变；真正铺路径、给 Stanley 跟踪的是限速后的 `current_target_l`。

```text
v_l = (evidence.severity == CRITICAL) ? target_l_slew_escape_mps : target_l_slew_mps
      （evidence = HighestSeverityEvidence；CRITICAL → 紧急档，否则舒适档。对应速度 ≤0 则退回另一档；两档都 ≤0 则 current = target）
dt  = clamp(本帧时间戳差, 0.05, 0.2)；无效则 0.1
start = 上一拍 current（无则 ego_l）
current = start + clip(target_l - start, ± v_l·dt)
路径终点 = current；lateral_shift_m = |current - ego_l|
候选 ID 仍用搜索 target_l / sticky，避免每帧改 ID
```

规则：

1. **搜索仍评完整 `target_l`**。限速只作用在选中之后要发出去的路径，以及 HOLD 回填。
2. **必须按 `current` 重铺**。只改 sticky、沿用搜索点列等于没限速。
3. **起步**：本轮还没有 current（清 followed / BRAKE_ONLY 后再搜）从 `ego_l` 起步，同一帧走一步限速，避免第一帧跳满。
4. **current 只跟 sticky `target_l` 和 `|dl/dt|` 有关**：朝 sticky 限速靠近，不夹 `lat_search`，也不做同侧回收瞬移。current 可以暂时出缝。
5. **C5 / C7 仍看 sticky `target_l`**。sticky 出缝 → 重搜新 target，current 从当前位置朝新目标限速（可反向）。
6. 触发证据 `severity == CRITICAL` 用 `target_l_slew_escape_mps`，否则用 `target_l_slew_mps`。

`FollowedEscapePath` / `SelectedTrajectory` 同时存 sticky 与 current。Tracking 捕获两者；BRAKE_ONLY / 清 followed 时 current 一起清。

### 4.3 碰撞对象与时域

本 Task（含外层 C2）用到的路径碰撞有三处，对象和时域不同。prediction 始终参与；OCC 各用自己的开关，互不影响。`lat_search` / `lateral_free_l` 另算，只占 OCC 铁栏杆，不占普通 OCC（见 SearchSpaceTask）。

| 检查 | 入口 | 对象 | 时域 | 否决方式 |
|---|---|---|---|---|
| 规划即将碰撞（C2） | `PlanningPathHasImminentCollision` | 规划时间轨迹 vs processed prediction；OCC 受 `lateral_escape.planning_path_occ_enabled` | `planning_collision_ttc_sec` = **4 s**（`<0` 退回 2 s） | TTC 内即将重叠即规划不清 |
| 当前逃逸即将碰撞（C5） | `EscapePathHasImminentCollision` | 正在跟的逃逸路径（或本帧 guardian 预测）vs 同上；OCC 受 `lateral_escape.current_escape_occ_enabled` | 代码 `kDefaultImminentCollisionTtcSec` = **2 s** | TTC 内即将重叠则不能 HOLD |
| SEARCH 候选清障 | `ComputeClearanceToPolygons` → `QueryPathCollision` | LTCP 候选路径 vs Collect 多边形（prediction 必收；OCC 受 `lateral_escape.search_candidate_occ_enabled`） | 运动：`candidate_collision_horizon_sec` = **2 s**；静物：代码 **3 s**（`relative_time` 帽；配置 `<0` 关闭） | 窗口内净空 ≤ 0 即该候选失败，**不再套一层 TTC** |

SEARCH 有效时长还被路程帽和自车预测轨迹长度卡住：

```text
运动 ≈ min(candidate_collision_horizon_sec, max_consider_path_s_m / v, ego_predicted_trajectory.max_horizon_sec)
     = min(2 s, 40 m / v, 4 s)
静物 ≈ min(3 s, 40 m / v, 4 s)
```

OCC 风险任务用 `occ.collision_enabled`，FreeSpace 静态 OCC 用 `freespace.occ_enabled`，都不在本 Task 内，也不和上表三处共用。

## 5. 纵向智能刹

### 5.1 何时叠刹 / 纯刹

`ShouldCoupleLonBrake(lat_search_available)`：

- 无任何 `≥ IMMINENT` 风险 → 不叠刹（预测障碍账本还要求 `is_debug_obstacle == 1` 且 `fusion_state ≠ 8` 才能进 IMM+，见 PredictionObstacleProcessTask §1.1）
- 有前向类 IMM+（`FRONT_*` / `PLATOON_LEAD_FCW` / `POTENTIAL_CUT_IN`，或方向 FRONT）→ 叠刹
- 否则（纯侧向 IMM+）：仅当 `!lat_search_available` 才叠刹，且减速度下限 2 m/s²

`ApplyLonBrakeIfNeeded`：在已有横向点列上 `ApplyBrakeAlongGeometry`。  
`FillIntelligentLonBrake`：几何取自车预测时间轨迹，`type = BRAKE`。

### 5.2 减速度

`a_req` 在 `common/risk/lon_brake_decel.h` 的 `ComputeLonBrakeKinematics`。分类告警和智能制动统一通过 `ComputeObstacleLonBrakeKinematics` 取得沿参考路径的输入：障碍物速度读取绝对 `SL_s_dot`，加速度为新切向估计沿障碍物位置路径切线的投影，自车速度沿自身位置的路径切线投影。投影无效时，速度和加速度一致回退到自车航向。分类告警 `GradeTtcAndDecelProximity` 用同一个 **未夹上限** 的 `a_req` 去比 3 / 5。

避撞式（正值 m/s²），分母是安全距不是 RSS：

```text
v_lead = max(-2, SL_s_dot)               # 障碍物沿路径的绝对速度；投影无效时用航向回退
v_rel  = max(0, v_ego_s - v_lead)         # 自车沿自身位置路径切线的速度
d_s    = LonBrakeSafetyDistM(v_rel, lon_brake.safety_dist_speed_kph, lon_brake.safety_dist_m)
         # 默认 0–40 km/h → 2.0 m，60–80 → 3.5 m；表空/不等长则回退 RssSafeDistanceBufferM
s_brake = clamp(gap - d_s - 0.5 * v_rel, 0.1, 100)  # lon_brake.response_time_sec=0.5
a_kin  = v_rel² / (2 * s_brake)
a_lead = clamp(a_t·cos(θ_motion - θ_path), -7, 0)  # 无加速度/非有限/死区<0.3 → 0；加速不减 req
a_req  = (a_kin - a_lead) * decel_gain    # lon_brake.decel_gain，默认 1.2；≤0 当 1.0
gap    = FrontHardBrakeGapM               # 当前保险杠间距：SL_s − 前杠 − 沿路径半长；无 Frenet 用 x − 半长 − 前杠。不用未来重叠 path_s

# 仅智能刹命令
a = 上限 4                                # 仅当 s_brake 已钉在 0.1 且车速>1
a = clamp(a_req, max(1, min_decel), 4) 再夹能力上限
```

证据无效或 gap 无效 → 命令用上限 4。`min_decel`：有前向 IMM+ 为 0，否则侧向仅刹为 2。`d_rss_m` 仍按 RSS 写入 FRONT 证据，不参与 `a_req`。

### 5.3 沿几何削速

`ApplyBrakeAlongGeometry`：保持路径形状，按 `s(t) = v t - ½ a t²`（停住后钉在停车点）重采样位置，写 `v`/`a`。

## 6. followed 与下游

| 角色 | 行为 |
|---|---|
| 本 Task | 读 `followed_escape`；HOLD 填回；BRAKE_ONLY / 失败时 `clear_followed_escape_path` |
| Tracking | 横向类型且 Stanley 跟踪成功 → `CaptureFollowedEscapePath`；失败或非横向 → clear |
| 捕获内容 | 点列（世界系原点）、direction、shift、sticky `target_l`、`current_target_l`、stitch、减速度 |

`FillSelectedFromFollowedEscapePath`：把 followed 变回当前帧下的 `SelectedTrajectory`（含坐标变换）。细节在 `escape_predicted_trajectory.cc`，改捕获/回填规则时同步改那里与本文件。

Tracking 读 `selected` 出转向/减速；本 Task **不**写 `GuardianOutput`。

## 7. 与 SearchSpaceTask 契约

只消费：

- `lateral_free_l.valid` / `invalid_reason`
- `lat_search_space`、`ego_l_m`、`ego_half_width_m`（半宽也用于 C4 overlap）

不重算 occupied/passable。`lat_search` 空或无效 → SEARCH 失败走刹（或 HOLD 旧 followed）。

## 8. 过期说明

不以旧五档开盒、`TrajectorySearchSpace` 档位开关、warning_only 为准。以本文件 + 状态机文档为准。
