# common/debug

D 负责人区域：可视化、回放与场景闭环。

## 当前代码

- `debug_frame.h`：可视化和回放使用的 debug frame 契约。
- `debug_frame_builder.h/.cc`：从 Frame 和 GuardianOutput 构建 debug frame。
- `debug_frame_jsonl_writer.h/.cc`：将 debug frame 序列化为 JSONL。仅 x86 logsim / 离线 replay 写盘（完整 debug frame，含 `trajectory_tracking_control`）。控制中间量 ARM/x86 都用 `AINFO SG_CONTROL` 写相同内容；车上禁止写 JSONL，见 `PRINCIPLES.md`。
- `*_debug.h`：各任务/模块的 debug 数据结构。

## 可以自由修改

- debug frame builder
- debug jsonl writer
- web visualizer
- scenario report
- scenario eval
- performance analysis tools

## 对外产物

- DebugFrame
- debug jsonl
- scenario report
- visualizer UI
- regression summary

## 当前关键 debug 字段

DebugFrame 应尽量记录算法真实使用的中间量，而不是让前端重新推断业务语义。

WorldModel / obstacle 相关字段：

- `prediction_obstacles[].classification`：processing 后的分类。常见值为 `static`、`dynamic`；多边形压到牵引车/挂车车身（区域互斥后只剩 `ego_body_area`）为 `filtered_ego_body`；仅雷达或 fusion 未置位且 `is_debug!=1` 被 policy 丢掉为 `filtered_radar_only`；`message_source` 为 1/2（领航车）丢掉为 `filtered_lead_message_source`；尺寸无效（长或宽非有限数，或 ≤ 0.001 m），或 `fusion_state` 正好为 8（仅 OCC）/10（OCC|radar）且仅保留在 raw 输入中的目标为 `invalid_geometry`。
- `prediction_obstacles[].classification_reason`：为什么被判成该分类，例如 prediction `is_static` 标志、速度阈值、或车身重叠导致其它区域标志被抑制。
- `prediction_obstacles[].history_motion_state`：每个目标的记忆状态 `unknown/static/moving`（历史或原逻辑静止均可确认）；持续的不确定观测保持已确认状态，连续可靠运动才能退出静止。`history_motion_state_source` 为最后确认来源 `history/legacy/unknown`，`history_dimensions_stable` 为尺寸质量门；最终静止取 `history_is_static OR legacy_is_static`。`history_timestamp_sec/history_span_sec` 是预测消息采样时间和窗口跨度；`history_motion_valid/history_speed_mps/history_displacement_m/history_fit_residual_m` 用于核查整段历史回归与静止证据。
- `prediction_obstacles[].used_by_freespace`：是否被 `FreeSpaceTask` 当作静态占用扣除。
- `prediction_obstacles[].used_by_lateral_escape`：是否进入横向避让障碍物集合。
- `prediction_obstacles[].has_acceleration` / `ax` / `ay`：processed 障碍物上 Kalman 写出的世界系加速度（`use_kinematic_trajectory` 碰撞查询实际使用这组值）。邻道 / `|l|` 过大时 `ay` 会被置 0。无 processed 时回退 raw。
- `prediction_obstacles[].accel_x_rel` / `accel_y_rel`：自车坐标系相对加速度（纵/横）；邻道清 `ay` 后仍保留 Kalman 横加，便于对照。
- `world_model.*_count`：WorldModel 派生结果统计，包括 prediction 静态/动态数量、OCC 静态/动态数量、freespace 消费的静态障碍物数量、lateral escape 消费的障碍物数量。

可视化约定：

- prediction obstacle 默认按分类上色：静态为青色、动态为橙色、未分类为紫色。
- 如果 obstacle 触发风险，风险颜色优先覆盖分类颜色。
- 暂停时显示 `static/dynamic + id` 标签。
- 鼠标悬停显示分类、原因、轨迹数量、是否进入 freespace 和 lateral escape。

## 不负责

- 不改变风险判定规则。
- 不改变动作仲裁规则。
- 不发明和算法不一致的展示语义。
