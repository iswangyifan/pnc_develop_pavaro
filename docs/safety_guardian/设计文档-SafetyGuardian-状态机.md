# 设计文档 · SafetyGuardian 状态机

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | 横向避让：IDLE / ACTIVE{SEARCH, HOLD} |
| 配置 | `lateral_escape.planning_clear_confirm_frames` |
| 代码 | `common/ego/planning_path_collision.{h,cc}`、`common/foundation/safety_internal.h`、`tasks/action/trajectory_search_task.cc` |
| 上游 | [Risk](./设计文档-SafetyGuardian-Risk.md) → [Active](./设计文档-SafetyGuardian-Active.md) |
| 事实基线 | 以当前分支代码为准 |

Search 与 Tracking 都调 `UpdateLateralAvoidanceState`；同一 `frame.sequence_num()` 只转一次，后到的 Task 读已算好的状态。ACTIVE 内的 SEARCH / HOLD 由 `TrajectorySearchTask` 每帧决定。

进入看 **账本**，退出看 **未修正的规划预测轨迹** 会不会车身重叠。对齐 LTCP Mode A：规划轨迹碰撞 TTC ≤ 2 s 视为仍有 imminent 碰撞；退出确认帧对齐 `locp_exit_active_confirm_cycles`。

ACTIVE 里是否重搜，看 **锁存逃逸路径** 是否还有几何 imminent（车身重叠 TTC ≤ 2 s），不看账本。

```text
        ┌─────────────────────────────────────────────────┐
        │                      IDLE                        │
        │              不搜、不跟、不发横向控制               │
        └────────────────┬────────────────▲────────────────┘
                         │ 进入           │ 退出
                         │ evidence≥IMM   │ 规划轨迹连续 N 帧无碰撞
                         ▼                │   （清 followed_escape_path）
        ┌────────────────┴────────────────┴────────────────┐
        │                     ACTIVE                        │
        │  账本仍≥IMM：沿逃逸几何纵向刹车                     │
        │  规划仍碰撞 / 无规划预测 / 确认帧未满 → 留在本态     │
        │                                                   │
        │   ┌────────────┐  逃逸仍碰撞   ┌────────────┐     │
        │   │   SEARCH   │ ───────────► │    HOLD    │     │
        │   │ 搜 s_end l │ ◄─────────── │ 跟拼接点   │     │
        │   └────────────┘  搜到新路径   └────────────┘     │
        │         ▲ 刚进入 / 锁存丢失          │ 逃逸已清     │
        └─────────┴───────────────────────────┴─────────────┘
```

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> ACTIVE: 账本 MaxSeverity ≥ IMMINENT
  IDLE --> ACTIVE: 已锁存 followed_escape_path
  state ACTIVE {
    [*] --> SEARCH
    SEARCH --> HOLD: 搜到可行 s_end l
    HOLD --> SEARCH: 逃逸路径仍有几何 imminent
    SEARCH --> SEARCH: 无可行解，暂留原锁存
  }
  ACTIVE --> ACTIVE: 规划轨迹仍碰撞 / 无规划预测
  ACTIVE --> ACTIVE: 规划已清、确认帧未满
  ACTIVE --> IDLE: 规划轨迹连续 N 帧无碰撞
  ACTIVE --> IDLE: Reset / 跟踪测试且 HNP 未就绪
```

**IDLE ↔ ACTIVE 转移**

| 当前 | 条件 | 下一态 | 副作用 |
|---|---|---|---|
| IDLE | `RiskLedger.MaxSeverity() ≥ IMMINENT` | ACTIVE / SEARCH | reason = `enter avoidance: evidence at or above imminent` |
| IDLE | 已锁存 `followed_escape_path.valid` | 先升 ACTIVE / SEARCH，再走 ACTIVE 退出逻辑 | 给 Tracking 锁存后的后续帧用；同帧若规划已清且确认帧=1 会立刻退出 |
| IDLE | 其余（含仅有规划轨迹碰撞、仅 WARNING） | IDLE / NONE | reason = `no risk at or above imminent`；确认计数清零 |
| ACTIVE | 没有 `planning_ego_predicted_trajectory` 时间轨迹 | 留 ACTIVE | 确认计数清零 |
| ACTIVE | 规划轨迹车身重叠且 TTC ≤ 2 s | 留 ACTIVE | 确认计数清零；reason 含 `planning path still collides` |
| ACTIVE | 规划无碰撞，累计清帧 `< N` | 留 ACTIVE | `note_planning_clear_exit_frame` 每序列号 +1 |
| ACTIVE | 规划无碰撞，累计清帧 `≥ N` | IDLE / NONE | **清掉** `followed_escape_path`；确认计数清零；reason = `planning path has no imminent collision` |
| 任意 | `TrajectoryTrackingTask::Reset()`，或跟踪测试且 HNP 未就绪 | IDLE / NONE | `reset_lateral_avoidance()`：路径、状态、mode、确认计数、本帧闸门全部清掉 |

`N = max(1, lateral_escape.planning_clear_confirm_frames)`，默认 **3**，配置项 `lateral_escape.planning_clear_confirm_frames`。

**ACTIVE 内 SEARCH / HOLD**

| 当前 | 条件 | 下一 mode | 行为 |
|---|---|---|---|
| SEARCH 或刚进入 | 尚无锁存路径 | SEARCH | 从自车/拼接点按 `lat_search` 搜 `s_end` 的绝对 Frenet `l`；多项式起点用拼接点，不是自车当前位置 |
| SEARCH | 搜到可行 `s_end l` | HOLD | 锁存新路径与 `sticky_target_l` |
| HOLD | 锁存逃逸 **没有** 几何 imminent | HOLD | 复用锁存路径，在 live LEAD 上按 `sticky_target_l` 再生；**不重搜、不叠偏移** |
| HOLD | 锁存逃逸仍有几何 imminent | SEARCH | 拼接点沿用锁存 stitch，重新采样 `lat_search` 的 `s_end l`（可更大或更小，不要求单调加大 `|l|`） |
| SEARCH | 无可行解，但锁存仍在 | 留 SEARCH | 本帧继续输出原锁存路径 |
| Tracking 跟丢 | 只 `ClearFollowedEscapePath` | 保持 ACTIVE | 下一帧 Search 再搜 |

重搜用 `EscapePathHasImminentCollision`：沿再生/锁存逃逸路径放车身盒，**不叠跟踪偏移**（偏移是给控制用的自车预测，会把路径拉回当前自车，无法判断逃逸几何是否还撞）。几何 imminent 与规划退出判据相同（TTC ≤ 2 s）。不看账本；frame 26 那种账本已掉到 WARNING、逃逸仍撞障碍的情况也会重搜。

**规划轨迹碰撞（退出判据）**

`PlanningPathHasImminentCollision`：沿 **未修正** 的 `planning_ego_predicted_trajectory` 放牵引车/挂车车身盒，对当前 processed prediction 轮廓盒与 OCC 多边形做路径查询。车身净空 ≤ 0 且接触时间 ∈ [0, 2 s] 即视为仍有 imminent 碰撞。不看逃逸轨迹、不看账本。

退出 **不清** 本序列号的 FSM 闸门，避免同帧 Tracking 再看到 IDLE 后被证据重新拉进 ACTIVE。退出后再进，必须重新看到 ≥IMMINENT 证据；规划轨迹单独碰撞不能重入。

debug JSONL `lateral_escape` 带 `avoidance_state` / `avoidance_mode` / `avoidance_reason` / `planning_clear_exit_count`。可视化把 SEARCH / HOLD 画在 ACTIVE 框内。
