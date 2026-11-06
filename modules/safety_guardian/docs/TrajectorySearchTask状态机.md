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
首次 SEARCH 也必须通过 C8 的横向动作准入；进入 ACTIVE 本身不授权横向动作。

## 条件表

| ID | 转移 | 条件 |
|---|---|---|
| C1 | IDLE → ACTIVE | `MaxSeverity ≥ IMMINENT` **或** `followed_escape.valid`：**当帧进入 ACTIVE**（风险侧已按分类 `consecutive_frames` 确认过，动作层不再累加入 ACTIVE 确认）。同一 `sequence_num` 重复调用只更新一次（`begin_search_fsm_update`） |
| C2 | ACTIVE → IDLE | 本帧无 IMMINENT/CRITICAL evidence，且规划路径连续 N 帧无 imminent 碰撞。`N = planning_clear_confirm_frames`（当前 3）。高风险重新出现、规划缺失或仍碰撞都清零确认计数。已进入前向停车保持时，还要求 `StopHoldCanRelease`（输入新鲜且原目标近距占用解除，且规划起步无碰撞）。 |
| C4 | ○/HOLD → BRAKE_ONLY | FRONT `severity ≥ IMMINENT` 且低速（当前15 kph）；或 IMMINENT+ 目标当前中心在前杠前方、当前车身横向投影交集 `≥ front_critical_overlap_brake_m`（当前0.1 m），支持 SIDE_VRU 等近距证据，不依赖避让路径SL_l；或 IMMINENT+ 碰撞证据的目标在牵引车 FRONT/FRONT_LEFT/FRONT_RIGHT 预测碰撞，且同一碰撞时刻未膨胀车身横向投影交集 `≥ future_front_overlap_brake_m`（默认0.5 m）。未来重叠指标必须有效，负门限独立关闭该分支。已进入前向停车保持且本帧无 IMMINENT 风险时，优先继续 BRAKE_ONLY。 |
| C5 | ○/SEARCH → HOLD | `followed.valid` **且** 逃逸路径不撞 **且** `target_l ∈ lat_search`；**或** 搜索失败但 followed 仍可填。这里的 `target_l` 是搜索 sticky，**不是**限速后的 `current_target_l` |
| C6 | SEARCH → BRAKE_ONLY | 搜索失败 **且** followed 不可填（lat_search 无效/空、无 ego 时间轨迹、无可行偏移） |
| C7 | HOLD → SEARCH | followed 仍撞 **或** `target_l ∉ lat_search`（同样看 sticky）。进 SEARCH 后的试探顺序见算法 §3（先评上一拍非 0 sticky，再从其 l 向左右扩），转移条件本身不变 |
| C8 | 首次横向准入 / BRAKE_ONLY → SEARCH | ¬C4，且有明确 IMMINENT+ 侧碰或 SIDE_SQUEEZE/SIDE_VRU；或者有前向 IMMINENT+ 风险，使用本帧实际制动值及响应延迟复核后仍碰撞。纯制动可避免、预测/路径不足均保持 BRAKE_ONLY。已实际开始的横向避让和 ELKA 恢复按原连续性逻辑执行。 |

纯制动检查覆盖原风险 TTC 与停车过程，使用主路径，不使用已偏移的 SG 逃逸路径。
详见算法文档 §2.2；风险升级逻辑与制动请求算法保持不变。

## 前向制动后的停车保持

只有前向车辆、VRU 或逆行目标已经触发 BRAKE，且纵向命令通过最终输出门控实际下发，才记录保持来源。车速降至 `lon_brake.stop_hold_enter_speed_mps`（默认 0.5 m/s）后进入保持；普通盲区 WARNING 不会建立保持。

本帧前向风险因最低车速门槛或自车预测停车而消失时，仍下发 `lon_brake.stop_hold_decel_mps2`（默认 2.0 m/s²，命令为负值），受原有能力和权限门控。该处理优先于急弯准入分支。保持动作引用原制动证据 ID，不向本帧风险账本添加碰撞证据。

保持期间本帧风险重新出现时，仍按原分支选择响应轨迹，但选中动作的减速度幅值不得低于停车保持值；更强的智能刹/紧急刹仍保留。纵向命令和响应轨迹的制动时序一起更新，能力上限与输出门控继续生效。

释放需要 C2 连续确认，并检查原目标是否仍占用**规划路径弯走廊**的车头前方释放段：沿 `planning_ego_predicted` 路径（过短则沿末端姿态延伸，无路径则用车头朝向射线）取 `s ∈ [ego_front, ego_front + 低速安全间距 + stop_hold_release_margin]`（默认车头前约 4 m），半宽为 `ego_half_width + collision_buffer`，与原目标外扩多边形相交则仍阻挡。不再使用车体直线矩形。目标离开该走廊后，还要确认规划起步没有其它碰撞（`planning.IsClear()`）。新鲜的空目标输入可以参与释放，输入过期或规划缺失不能确认释放。FSM 退出/重置、时间回退或 HNP 输出受抑制时清除保持记录。
