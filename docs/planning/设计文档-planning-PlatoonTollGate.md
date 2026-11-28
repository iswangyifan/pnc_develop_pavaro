# 设计文档 — planning — PlatoonTollGate（编队收费站通行）

代码位置：`modules/planning/scenarios/platoon_toll_gate/`
配置文件：`conf/pnc/planning/scenarios/platoon_toll_gate_scenario_config.pb.txt`
适用读者：测试工程师、系统工程师

---

## 1. 功能描述

编队跟随车（follower）通过高速收费站的纵向停车与通行策略。核心是**按收费模式差异化确定停车位置**，并用**收费杆状态**决定何时放行。

- **入场**：编队场景（`PLATOON`）中，自车车尾距收费站停止线进入 `(-15m, 45m)` 区间，或领航车下发收费站控制指令 → 切入 `PLATOON_TOLL_GATE`。
- **Stage 循环**：`TOLL_GATE_CREEP_STAGE`（缓行）与 `TOLL_GATE_STOP_STAGE`（停车）互为跳转。两者共用同一套「是否需要在停止线处停车」的判据。
- **停车位置**：
  - **ETC 通道** —— 车头前端**越过停止线 2.2m** 停车（保证 ETC 摄像头能拍到车牌）；
  - **非 ETC 通道** —— 车头前端停在**停止线前 0.64m**（人工窗口缴费位）。
- **停车触发**：
  - **ETC** —— 仅在检测到收费杆落下时停车，否则缓慢通过；
  - **非 ETC** —— 无论收费杆状态**一律先停车**，再按驻停条件放行。
- **放行判据**：
  - **ETC** —— 收费杆不再落下即通行；
  - **非 ETC** —— 「驻停时长」与「收费杆持续抬起时长」双条件同时满足。
- **兜底**：领航车下发 `TOLL_GATE_CONTROL_CREEP` 可强制放行，跳过一切停车与驻停等待。
- **退场**：驶离停止线 15m 以上且无收费站控制指令 → 回到 `PLATOON` / `LANE_FOLLOW`；MRM、人工急刹、远程急停等 → `EMERGENCY_STOP`。

---

## 2. 接口说明

### 2.1 输入接口

来自 `platoon_state`，经 `PlatoonInstruction` 转换为 `planning::PlatoonCommand`（`modules/common/proto/planning/platoon.proto`）。

| 字段 | 枚举值 | 本场景中的作用 |
|---|---|---|
| `platoon_toll_station_mode_set` | `MODE_NULL(0)` `MODE_MANUAL(1)` `MODE_CARD(2)` `MODE_ETC(3)` `MODE_NO(4)` `MODE_UNKNOWN(5)` | 收费模式。**仅 `MODE_ETC` 走 ETC 分支，其余 5 个值全部按非 ETC 处理** |
| `toll_gate_control_req` | `TOLL_GATE_CONTROL_NONE(0)` `TOLL_GATE_CONTROL_STOP(1)` `TOLL_GATE_CONTROL_CREEP(2)` | 领航车收费站控制指令。`STOP` = 匀减速停车；`CREEP` = 强制放行。**电平信号**，持续下发期间才生效 |

### 2.2 感知输入

| 来源 | 字段 | 说明 |
|---|---|---|
| `toll_access.toll_gate_status`（`toll_access.proto`） | `barrier_arm_visible` `barrier_arm_raised` | 收费杆状态，取值 1/0，其他值无效 |
| `em_lanes` | `lane_info.road_mark`，`roadmark_type == 301` | 收费站停止线。取横向偏差 `|l| < 5m` 且纵向最近的一条 |

**收费杆判据（关键）**：

| `visible` | `raised` | 判定 | 代码字段 |
|:---:|:---:|---|---|
| 1 | 0 | 落杆，不可通行 | `barrier_lowered = true` |
| 1 | 1 | 抬杆，可通行 | `barrier_raised = true` |
| 0 | 任意 | **按抬杆处理，可通行** | `barrier_raised = true` |

即 `barrier_raised = !barrier_lowered`。**只有杆可见且检测为落下才认为不可通行**，杆不可见时不阻塞通行。该判据在 `BuildTollGateContext()` 中集中定义一次，所有下游逻辑复用，不得在别处重复实现。

### 2.3 PlanningStatus 接口

本场景写入 `planning_status.platoon_toll_gate_status`（`planning_status.proto`）。均为跨帧状态，**进入场景时整体清空**（`PlatoonTollGateScenario` 构造函数），保证每个收费站从干净状态开始。

| 字段 | 类型 | 含义 |
|---|---|---|
| `local_stop_fence_point` | `Point2D` | 领航车 `STOP` 指令的匀减速停车点（local 坐标系缓存） |
| `etc_passed_stop_line` | `bool` | ETC 通道车头已越过停止线，处于限速通行状态 |
| `non_etc_stop_start_time` | `double` | 非 ETC 通道停稳时刻（s） |
| `non_etc_barrier_lowered_seen` | `bool` | 驻停期间出现过落杆，按人工缴费计时（只置位不复位） |
| `non_etc_barrier_raised_start_time` | `double` | 收费杆持续抬起的起始时刻（s），落杆时清空 |
| `non_etc_stop_finished` | `bool` | 本次收费站驻停已完成，可放行 |
| `non_etc_restop_offset` | `double` | 放行后又看到落杆时的就近停车位（车头相对停止线，正值为越过），复位时清空 |
| `non_etc_release_lowered_start_time` | `double` | 放行后连续看到落杆的起始时刻（s），不满足重新停车条件时清空 |

另外缓行阶段每帧开头强制写 `lane_break_decider_status = FOLLOW`。

### 2.4 参数配置

`PlatoonTollGateScenarioConfig`（`planning_scenario_config.proto`）：

| 参数 | proto 默认值 | 当前配置值 | 含义 |
|---|---|---|---|
| `max_stop_deceleration` | 2.0 | 2.0 | 领航车 `STOP` 指令的匀减速度，m/s² |
| `target_creep_speed` | 1.0 | **1.67** | 收费站默认通行速度，m/s（≈6 km/h） |
| `etc_stop_line_offset` | 3.2 | **2.2** | ETC 车头前端相对停止线的停车偏移，m（正值 = 越过停止线） |
| `non_etc_stop_line_offset` | -0.64 | **-0.64** | 非 ETC 车头前端相对停止线的停车偏移，m（负值 = 停止线前） |
| `etc_pass_creep_speed` | 1.0 | **1.3** | ETC 越过停止线后的限速，m/s |
| `non_etc_min_stop_duration` | 20.0 | **20.0** | 非 ETC 观测到落杆时的人工缴费驻停时间，s |
| `non_etc_confirm_stop_duration` | 5.0 | **5.0** | 非 ETC 收费杆持续抬起的确认时间，s |
| `stop_distance` | 0.0 | — | **已废弃**，停车位置改用上述 offset |

代码内 `constexpr` 常量（`toll_gate_util.h/.cc`，修改需重新编译）：

| 常量 | 值 | 含义 |
|---|---|---|
| `kPassStopLineBuffer` | 1.0 m | 越线判定缓冲，规避刹停控制误差误判，见 §5.3 |
| `kStopSpeedThreshold` | 0.3 m/s | 停稳判据 |
| `kStopPositionTolerance` | 2.0 m | 停稳位置判据（车头距目标停车位） |
| `kLateralDistanceThreshold` | 5.0 m | 停止线横向匹配阈值 |
| `kBackSearchDistance` / `kBackSearchBuffer` | 1.0 / 2.5 m | 停止线后向搜索窗口，见 §5.2 |
| `kVirtualStopWallBuffer` | 5.0 m | 速度规划对虚拟停车墙的固定缓冲，见 §5.1 |
| `kStopWallLength` / `kStopWallWidth` | 0.5 / 12.0 m | 停车墙尺寸，宽度覆盖整个收费通道 |

相关 gflags：

| Flag | 值 | 说明 |
|---|---|---|
| `toll_gate_following_safe_distance_extra` | 6.0 m | 收费站场景跟车最小安全距离额外增量（叠加在 `default_following_safe_distance = 10.0` 上） |
| `longitudinal_safe_distance` | 5.0 m | 纵向安全距离 |
| `longitudinal_jerk_lower_bound` | -4.0 m/s³ | 匀减速停车过渡段的 jerk 下限 |

---

## 3. 入退场条件

判定位置：`modules/planning/patterns/platoon/platoon_pattern.cc` → `Process()` 的 `switch(scenario_type)`。

**收费站距离计算**（`CalculateTollGateDistance()`）：
优先取领航车参考线，无则取当前参考线；遍历 `roadmark_type == 301` 的停止线，滤除 `s < ego_end_s - 20.0`（车尾后方 20m 外），在 `|l| < 5.0` 中取横向最近的一条，返回 `distance = stop_line_s - ego_end_s`。**找不到有效停止线时返回 `kMathBigEpsilon = 1e6`**，因此不会误入场景。

### 3.1 入场条件

由 `PLATOON` 场景切入，满足其一：

1. `toll_gate_control_req != TOLL_GATE_CONTROL_NONE`（领航车下发收费站指令）；
2. `-15.0 < toll_gate_distance < 45.0`。

> 仅从 `PLATOON` 场景切入。`LANE_FOLLOW` / `VEHICLE_FOLLOW` 需先进入 `PLATOON`。

**初始 Stage**：`TOLL_GATE_CREEP_STAGE`（`.pb.txt` 中 `stage_type` 首个列出项）。

### 3.2 退场条件

**正常退场**（需同时满足）：

1. `toll_gate_control_req == TOLL_GATE_CONTROL_NONE`；
2. `toll_gate_distance > 45.0` 或 `< -15.0`。

退场后：编队模式 → `PLATOON`，自动驾驶模式 → `LANE_FOLLOW`。

**紧急退场**（优先级更高，满足其一即转 `EMERGENCY_STOP`）：

- `HNPStatus` 为 `HNP_MRM_1` / `HNP_MRM_2` / `HNP_MRM_3`；
- 领航车或本车人工急刹（`manual_emergency_brake`）；
- 远程急停（`EmergencyStopByRemote`）；
- `emergency_counter_ > 2`（连续 2 帧领航车参考线不可用或领航车失效）。

---

## 4. 具体实现方案

### 4.1 Stage 总览

| Stage | 说明 | 跳转条件 |
|---|---|---|
| `TOLL_GATE_CREEP_STAGE` | 缓行阶段。不需要停车时停留于此，按巡航速度通行 | 需要在停止线处停车 → `TOLL_GATE_STOP_STAGE` |
| `TOLL_GATE_STOP_STAGE` | 停车阶段。建停车墙、驻停计时 | 可以放行 → `TOLL_GATE_CREEP_STAGE` |

**设计要点**：两个 Stage 的跳转判据与停车墙建立判据**共用同一个函数** `UpdateTollGateStopDecision()` 的返回值 `need_stop`。若二者不一致，会出现「缓行阶段建墙停车 → 判定可走 → 回缓行阶段又建墙」的振荡。后续改动务必保持这一约束。

```
                need_stop = true
   CREEP ─────────────────────────────► STOP
     ▲                                    │
     └────────────────────────────────────┘
                need_stop = false
```

### 4.2 停车决策核心：UpdateTollGateStopDecision()

`toll_gate_util.cc`，每帧由当前 Stage 调用**一次**（Scenario 每帧只执行一个 Stage 的 `Process()`），返回「本帧是否需要在停止线处停车」。

判定顺序（自上而下，命中即返回）：

| # | 条件 | 返回 | 副作用 |
|---|---|---|---|
| 0 | 非 ETC、非 `CREEP`：已放行（`non_etc_stop_finished`，或没在重新停车且 `HasPassedStopTarget()`），且 `barrier_lowered` 连续 ≥1s（`kRestopLoweredConfirmTime`），且车头在停止线后 4m（`kNonEtcBarrierZone`）以内 | 不返回，继续往下 | 清空驻停状态，记 `non_etc_restop_offset` = 车头 + max(0.5m, v²/2) − 停止线 |
| 0' | 非 ETC 且 `non_etc_restop_offset` 已置位 | 不返回 | 本帧 `stop_line_offset` 取 max(默认偏移, 重新停车位)，停车墙和越线判定都按它 |
| 1 | `force_creep`（领航车 `CREEP`）或 `HasPassedStopTarget()` | `false` 放行 | 清空非 ETC 驻停状态 |
| 2 | `is_etc` | `barrier_lowered` | 清空非 ETC 驻停状态 |
| 3 | `non_etc_stop_finished`（本次已驻停完成） | `false` 放行 | — |
| 4 | `!has_stop_line`（找不到停止线） | `false` 不停车 | — |
| 5 | 非 ETC 且尚未停稳 | `true` 保持停车 | — |
| 6 | 非 ETC 已停稳 | 见下方双条件 | 更新计时 |

**非 ETC 放行双条件**（需同时满足）：

```
required_stop_duration = barrier_lowered_seen 且未在重新停车 ? non_etc_min_stop_duration(20s) : 0
stopped_time           = now - non_etc_stop_start_time
barrier_raised_time    = now - non_etc_barrier_raised_start_time   （落杆时该计时清空重算）

放行 ⇔ stopped_time ≥ required_stop_duration
      且 barrier_raised_start_time 已置位
      且 barrier_raised_time ≥ non_etc_confirm_stop_duration(5s)
```

`barrier_lowered_seen` 是**只置位不复位**的锁存：驻停期间只要出现过一次落杆，就永久要求等满 20s，从而实现「20s 内即使抬杆也不起步」。

典型时序（以停稳时刻为 0）：

| 场景 | 起步时刻 | 受哪个条件约束 |
|---|---|---|
| 全程抬杆，或全程杆不可见 | 5s | 抬杆持续 5s |
| 落杆，第 8s 抬起 | 20s | 驻停总时长 20s |
| 落杆，第 18s 抬起 | 23s | 抬杆持续 5s |
| 落杆，第 30s 抬起 | 35s | 抬杆持续 5s |
| 落杆且持续不抬起 | **不起步** | 需领航车 `CREEP` |

**放行后重新停车**（第 0 行）：杆被前车挡住或漏检时按抬杆处理，驻停 5s 就会放行。起步后车头还没过收费杆（停止线后 4m 内）又连续 1s 看到落杆，就在车头前方 max(0.5m, v²/2) 处就近停车，之后只等抬杆 5s，不再等满 20s（L4-43440）。要连续 1s 是因为过杆时杆出视野，感知会落/抬来回闪（单段 0.3–0.7s），单帧触发会在杆下误停，再锁 20s（L4-44711）。重新停车进行中不重算停车位，否则停车位每帧跟着车前移、停不下来（同 5.4）。

### 4.3 TOLL_GATE_CREEP_STAGE

#### 4.3.1 参考线选取

`LaneDecider::PlatooningProcess()` —— 编队模式下沿领航车轨迹生成的参考线；取 `GetPrioritizedReferenceLineInfos().front()`。

每帧开头强制 `lane_break_decider_status = FOLLOW`，避免上一帧的断队状态残留。

#### 4.3.2 速度控制

`UpdateEtcPassCreepSpeed()` 维护 `etc_passed_stop_line` 标志并返回本帧巡航速度：

```
if (!is_etc || barrier_raised)        etc_passed_stop_line = false
else if (has_stop_line)               etc_passed_stop_line = HasPassedStopLine()
（找不到停止线时沿用上一帧结果）

cruise_speed = etc_passed_stop_line ? etc_pass_creep_speed(1.3) : target_creep_speed(1.67)
```

即 **ETC 通道在收费杆落下且车头已越过停止线 1m 时降速至 1.3 m/s**，收费杆不再落下即恢复 1.67 m/s。标志位存于 `PlanningStatus`，可跨 Stage 重建保持。

> 该限速实际主要生效在 **STOP 阶段**：ETC 落杆时缓行阶段会立刻跳到停车阶段，从停止线爬到 +2.2m 的全过程都在停车阶段内，因此两个 Stage 都调用了本函数。

#### 4.3.3 停车决策

`need_stop == true` 时调用 `BuildStopDecisionAtStopLine()`，虚拟障碍物 id 前缀 `8500000`。

#### 4.3.4 task 执行

| Task | 说明 |
|---|---|
| `LATERAL_SHIFT_DECIDER` | 横向偏移决策（`enabled: true`） |
| `PATH_BOUND_DECIDER` | SL 路径边界 |
| `PATH_OPTIMIZER` | QP 路径优化 |
| `PATH_DECIDER` | 路径障碍物 nudge/stop/ignore |
| `ST_GRAPH_DECIDER` | ST 图构建，停车墙在此映射为 `STOP` 类型 ST boundary |
| `SPEED_DECIDER` | ST 图动态规划 |
| `SPEED_OPTIMIZER` | 分段 jerk 速度优化 |

`MULTI_CANDI_TRAJ_OPTIMIZER` 显式 `enabled: false`。之后执行 `LaneBreakDecider::Process()`（断队决策）。

#### 4.3.5 跳转条件

**继续留在缓行阶段（满足其一）**：

- `force_creep`（领航车 `CREEP`）—— 强制放行，不进停车阶段；
- `need_stop == false` 且指令非 `STOP`。

**跳转到 `TOLL_GATE_STOP_STAGE`（`force_creep` 为假，且满足其一）**：

- `toll_gate_control_req == TOLL_GATE_CONTROL_STOP`；
- `need_stop == true`。

### 4.4 TOLL_GATE_STOP_STAGE

#### 4.4.1 参考线选取

同 4.3.1。

#### 4.4.2 双停车决策

本阶段可能同时存在两个停车决策，**由 `SPEED_DECIDER` 取更近的一个生效**：

**(a) 领航车指令匀减速停车** `BuildStopDecisionConstantDecel()` —— 仅在 `toll_gate_control_req == TOLL_GATE_CONTROL_STOP` 时建立，虚拟障碍物 id 前缀 `8400000`。停车点按当前运动学状态外推：

设 `dec = max_stop_deceleration = 2.0`，`v` 为当前车速，`a` 为当前加速度，`j = longitudinal_jerk_lower_bound = -4.0`：

- 若 `a ≤ -dec`（已在足够减速）：
  ```
  travel_distance = v² / (2·dec)
  ```
- 若 `a > -dec`（需先把加速度降到 -dec，存在 jerk 过渡段）：
  ```
  t₁ = (a - (-dec)) / (-j)
  v₁ = max(0, v + a·t₁ + 0.5·j·t₁²)
  travel_distance = v·t₁ + 0.5·a·t₁² + j·t₁³/6 + v₁² / (2·dec)
  ```

最终 `stop_line_s = ego_front_edge_s + travel_distance + 5.0`（`kDistanceBuffer`）。

**(b) 收费站停止线停车** `BuildStopDecisionTollGateStop()` —— `need_stop == true` 时建立，虚拟障碍物 id 前缀 `8700000`，位置由 §4.5 计算。

#### 4.4.3 速度控制

同 4.3.2，调用 `UpdateEtcPassCreepSpeed()`。

#### 4.4.4 task 执行

与缓行阶段完全一致（见 4.3.4）。`LaneBreakDecider::Process()` 同样每帧执行。

#### 4.4.5 跳转条件

**跳转回 `TOLL_GATE_CREEP_STAGE`**：

- `force_creep == true` → 直接跳转；或
- `toll_gate_control_req != TOLL_GATE_CONTROL_STOP` 且 `need_stop == false`。

**继续留在停车阶段（满足其一）**：

- `toll_gate_control_req == TOLL_GATE_CONTROL_STOP`；
- `need_stop == true`（含非 ETC 驻停计时未满）。

### 4.5 停车位置计算

`BuildStopDecisionAtStopLine()`。找不到停止线时**不建停车墙**直接返回。

停车墙障碍物建在 `stop_line_s` 处（长 0.5m、宽 12m），停车决策点：

```
stop_distance = -(stop_line_offset + kVirtualStopWallBuffer)
stop_point_s  = stop_line_s - stop_distance = stop_line_s + stop_line_offset + 5.0
```

速度规划对虚拟停车墙固定保留 5m 缓冲（见 §5.1），因此车头前端最终停在：

```
front_edge_final = stop_point_s - 5.0 = stop_line_s + stop_line_offset
```

| 收费模式 | `stop_line_offset` | `stop_distance` 入参 | 车头最终位置 |
|---|---|---|---|
| ETC | +2.2 | -7.2 | 停止线**后方** 2.2m |
| 非 ETC | -0.64 | -4.36 | 停止线**前方** 0.64m |

**停车墙前有其他目标**（L4-47429）：停车墙在领航车车身范围内时，速度规划把跟车目标改成停车墙，不跟领航车。自车和停车墙之间有其他目标（社会车、行人、锥桶等任何类型）时，保留该目标、刹停在它后方；这时不向控制下发定点停车距离（保持 -1），控制按轨迹跟踪。控制的定点停车输出也与轨迹跟踪取制动更强者，不会比轨迹要求刹得轻。墙前目标按位置找最近的一个（只算实体障碍物，不算虚拟墙和领航车），不按决策距离比：领航车停下后会拿到距离为 0 的停车决策，按距离比会把墙前社会车挤掉（L4-47985）。

---

## 5. 补充说明

### 5.1 5m 虚拟停车墙缓冲

`st_boundary_mapper.cc` 的 `GenerateStopStBoundary()` 对 `is_virtual()` 的停车墙**硬编码** `stop_dist_buffer = 5.0`，速度规划会在该缓冲外停车。因此停车决策点必须比期望停车位再往前推 5m，车头才会停在目标位置——这是 `stop_distance = -(offset + 5.0)` 的由来。

> 该 5m 是 `.cc` 中的硬编码常量，不在配置里。若上游改动，`kVirtualStopWallBuffer` 需同步修改，否则停车位置整体偏移。

### 5.2 停止线后向搜索窗口

ETC 需要越过停止线停车，若沿用「只搜索车头前方停止线」的逻辑，越线后会立刻丢失目标。搜索窗口按停车偏移动态放宽：

```
keep_behind          = is_etc ? stop_line_offset : kNonEtcBarrierZone(4.0)
back_search_distance = max(kBackSearchDistance(1.0), keep_behind + kBackSearchBuffer(2.5))
```

| 收费模式 | 后向搜索距离 |
|---|---|
| ETC | max(1.0, 2.2+2.5) = **4.7 m** |
| 非 ETC | max(1.0, 4.0+2.5) = **6.5 m** |

ETC 停在 +2.2m 时停止线仍在窗口内（2.2 < 4.7），可持续维持停车墙。非 ETC 过了停止线、到收费杆前还可能重新停车，窗口放到 6.5m，车头在停止线后 4m 内停住时停止线仍找得到。

### 5.3 越线判定缓冲

两个越线判定，缓冲都是 `kPassStopLineBuffer = 1.0m`，规避刹停控制误差误判：

| 判定 | 阈值（车头前端） | 用途 |
|---|---|---|
| `HasPassedStopLine()` | 停止线 + 1.0m | ETC 越线限速（§4.3.2） |
| `HasPassedStopTarget()` | max(停止线, 目标停车位) + 1.0m | 撤停车决策（§4.2 第 1 条） |

撤停车决策必须看目标停车位：ETC 目标在线后 2.2m，若只看停止线，车头过 +1.0m 就放行，落杆时停不到 +2.2m。非 ETC 目标在线前，max 取停止线，阈值仍是 +1.0m。

「已通过」的可观测窗口：ETC `(3.2m, 4.7m]`，非 ETC `(1.0m, 6.5m]`。窗口漏判不影响下一个收费站——入场景时会整体清空状态。

### 5.4 匀减速停车点的跨帧缓存

`BuildStopDecisionConstantDecel()` 首帧按运动学外推算出停车点后，转换到 **local 坐标系**存入 `local_stop_fence_point`；后续帧直接读缓存，经 local → vehicle 坐标变换后投影回 SL。

- **原因**：停车点若每帧按当前车速重算，会随自车前进不断前移，导致车永远停不下来。
- **坐标变换**：`FLAGS_use_utm_coordinate` 为假时才做 `TransformLocalToVehicleCoord` / `TransformVehicleToLocalCoord`；为真时直接使用 UTM 坐标。
- **失效保护**：缓存点若已在车头后方（`stop_fence_sl.s() ≤ ego_front_edge_s`）则视为无效，重新计算。

### 5.5 跟车安全距离增大

`PlatoonInstruction::Update()` 中，场景为 `PLATOON_TOLL_GATE` 时最小跟车安全距离取
`default_following_safe_distance(10.0) + toll_gate_following_safe_distance_extra(6.0) = 16.0m`，
其余场景为 10.0m。收费站排队时跟车更保守。

### 5.6 断队决策交互

`LaneBreakDecider` 中，id 含 `8700000` / `8500000` 的收费站停车墙 `debounce_buffer = 0.0`（其余障碍物为 5.0/10.0）；收费站场景下停稳判据放宽为 `speed < 0.1`（其余场景 0.5）。自车在收费站停稳且停车墙在缓冲内持续 5 帧 → 置 `BREAK`，规划轨迹置零，与领航车断开跟随。

### 5.7 已知约束

| # | 约束 | 说明 |
|---|---|---|
| 1 | 落杆持续不抬起时不放行 | 杆**可见且落下**并持续保持时，自车会一直停在收费站，恢复手段是领航车 `CREEP` 指令。杆不可见不会触发此情况（按抬杆处理） |
| 2 | 非 ETC 一律停车 | ETC 车道被误配成非 ETC 时会多停 ≥5s，依赖 `platoon_toll_station_mode_set` 下发准确 |
| 3 | `CREEP` 为电平语义 | 领航车撤回指令后收费杆判据重新接管，可能再次停车 |
| 4 | 依赖地图停止线 | `roadmark_type == 301` 缺失时既不入场景也不建停车墙，退化为普通跟车 |
| 5 | 停车位置精度 | 非 ETC 目标 0.64m 余量较小，实车控制误差可能导致压线 |
| 6 | 收费杆误报落杆 | 判据偏向放行；自车越过停止线后误报落杆持续 ≥1s 仍会触发就近停车，停下后杆不可见或抬杆 5s 即放行 |
| 7 | 杆被遮挡时先放行 | 非 ETC 驻停期间杆被前车挡住或漏检，5s 后放行，靠第 4.2 节「放行后重新停车」兜底；车头过停止线 4m 后不再管，收费杆离停止线更远时兜不住 |

---

## 6. 调试与日志

`planning.conf` 中 `--minloglevel` 默认为 3，ADEBUG 不落盘；调试时改为 `0`。日志文件 `output/.../pnc/log/pnc.planning.log`。

| 关键字 | 输出内容 |
|---|---|
| `Toll gate context` | 收费模式、收费杆状态、`force_creep`、车头 s、停止线 s 与偏移 |
| `Toll gate stop decision: pass` | 因强制放行或已越线而放行 |
| `Toll gate non-ETC: approaching stop line` | 非 ETC 正在接近停止线，尚未停稳 |
| `Toll gate non-ETC: start waiting` | 非 ETC 停稳，驻停计时开始 |
| `Toll gate non-ETC stopped_time` | 驻停时长/要求、抬杆持续时长/要求、落杆锁存 |
| `Toll gate non-ETC: stop finished` | 驻停完成放行 |
| `Toll gate non-ETC: barrier lowered after release for` | 放行后落杆已连续多久（ADEBUG） |
| `Toll gate non-ETC: barrier lowered after release, restop` | 放行后落杆持续够久，重新停车位（相对停止线）、车头相对停止线、车速、落杆时长 |
| `Create stop wall for toll gate` | 停车墙 id、停止线 s、偏移、`stop_distance` |
| `keep target obstacle before stop wall` | 停车墙前有其他目标，保留它为跟车目标（id、停车墙 s、领航车 s） |
| `skip stop wall behind target obstacle` | 同上，本帧不下发定点停车距离 |
| `ETC lane, ego passed stop line` | ETC 越线限速生效 |
| `need_stop_at_stop_line_` | 停车阶段本帧停车决策 |

配套实车测试用例见 `docs/platooning/实车测试需求-收费站通行策略.md`。
