# TrajectorySearchTask状态机

一张图：外层 `IDLE/ACTIVE`（是否出手），ACTIVE 内 `BRAKE_ONLY / SEARCH / HOLD`（怎么出手）。`ACTIVE` 不是「只在横向」。改本文件后，按条件表改代码，不要另造转移。

转移之后各 mode 做什么（采样、几何、叠刹、followed）见 [TrajectorySearchTask算法.md](./TrajectorySearchTask算法.md)。

函数命名：
- 状态机入口：`UpdateSearchFsm`（外层 C1/C2）；ACTIVE 内 mode 由 `TrajectorySearchTask::Execute` 按 C4…C8 选定
- 枚举：`SearchFsmState { IDLE, ACTIVE }`，`SearchFsmMode { NONE, BRAKE_ONLY, SEARCH, HOLD }`

`○` 是 Stateflow 连接结。进入 `ACTIVE` 先到 `○`。边上的 `1:` `2:` `3:` 是**同一源出边的判定顺序**（先真先跳，后面不再判）。

## 状态图

```mermaid
stateDiagram-v2
  [*] --> IDLE

  IDLE --> ACTIVE: C1
  ACTIVE --> IDLE: C2

  state ACTIVE {
    [*] --> J
    state "○" as J

    J --> BRAKE_ONLY: 1 C4
    J --> HOLD: 2 C5
    J --> SEARCH: 3 else

    SEARCH --> HOLD: 1 C5
    SEARCH --> BRAKE_ONLY: 2 C6

    HOLD --> BRAKE_ONLY: 1 C4
    HOLD --> SEARCH: 2 C7

    BRAKE_ONLY --> SEARCH: 1 C8
  }
```

## 转移优先级

同一源有多条出边时，按下表序号判定。

| 源 | 顺序 | 条件 | 目标 |
|---|---|---|---|
| ○（进 ACTIVE） | 1 | C4 | BRAKE_ONLY |
| | 2 | C5 | HOLD |
| | 3 | else（¬C4 ∧ ¬C5） | SEARCH |
| SEARCH | 1 | C5 | HOLD |
| | 2 | C6 | BRAKE_ONLY |
| | — | 两条都假 | 留在 SEARCH |
| HOLD | 1 | C4 | BRAKE_ONLY |
| | 2 | C7 | SEARCH |
| | — | 两条都假 | 留在 HOLD |
| BRAKE_ONLY | 1 | C8 | SEARCH |
| | — | ¬C8 | 留在 BRAKE_ONLY |

`BRAKE_ONLY` 在 ¬C8 时保持，不因前向掉到 WARNING 而进 `SEARCH`。

## 条件表

| ID | 转移 | 条件 |
|---|---|---|
| C1 | IDLE → ACTIVE | `MaxSeverity ≥ IMMINENT` **或** `followed_escape.valid` 连续满足2帧；条件消失清零，同一帧重复调用只计一次 |
| C2 | ACTIVE → IDLE | 规划路径连续 N 帧无 imminent 碰撞。`N = planning_clear_confirm_frames`（当前 3）。规划轨迹缺失、`PlanningPathHasImminentCollision`、或 `clear_count < N` 时保持 ACTIVE。 |
| C4 | ○/HOLD → BRAKE_ONLY | FRONT `severity ≥ IMMINENT` **且**（`v ≤ low_speed_front_brake_only_kph`（当前 15）**或** 车身横向 overlap `≥ front_critical_overlap_brake_m`（当前 0.1 m）） |
| C5 | ○/SEARCH → HOLD | `followed.valid` **且** 逃逸路径不撞 **且** `target_l ∈ lat_search`；**或** 搜索失败但 followed 仍可填。这里的 `target_l` 是搜索 sticky，**不是**限速后的 `current_target_l` |
| C6 | SEARCH → BRAKE_ONLY | 搜索失败 **且** followed 不可填（lat_search 无效/空、无 ego 时间轨迹、无可行偏移） |
| C7 | HOLD → SEARCH | followed 仍撞 **或** `target_l ∉ lat_search`（同样看 sticky）。进 SEARCH 后的试探顺序见算法 §3（先评上一拍非 0 sticky，再从其 l 向左右扩），转移条件本身不变 |
| C8 | BRAKE_ONLY → SEARCH | ¬C4 **且**（LEFT/RIGHT 碰撞 `≥ IMMINENT` **或** `SIDE_SQUEEZE ≥ IMMINENT`）。否则保持 BRAKE_ONLY。 |

`SIDE_MERGING` / `SIDE_VRU` 不计入 C8。
